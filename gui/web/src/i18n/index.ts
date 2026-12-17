import {observeAsync, reportAsyncError} from "../utils/async";
import i18n, {type Callback, type i18n as I18nInstance, type ResourceLanguage} from "i18next";
import {initReactI18next} from "react-i18next";
import LanguageDetector from "i18next-browser-languagedetector";

// Supported UI languages. French is the source language the app was authored
// in, so it stays the primary fallback; English is the first translation.
export const SUPPORTED_LANGUAGES = [
  {code: "fr", label: "Français"},
  {code: "en", label: "English"},
] as const;

export type LanguageCode = (typeof SUPPORTED_LANGUAGES)[number]["code"];

export const FALLBACK_LANGUAGES: readonly LanguageCode[] = ["fr", "en"];
const STORAGE_KEY = "mowglinext.lang";

export type LocaleLoaders = Record<LanguageCode, () => Promise<ResourceLanguage>>;

/** Thrown when neither the detected locale nor any supported fallback could load. */
export class InitialLocaleLoadError extends Error {
  readonly attempts: readonly LanguageCode[];
  readonly failures: readonly unknown[];

  constructor(attempts: readonly LanguageCode[], failures: readonly unknown[]) {
    super(`Unable to load any UI locale (tried ${attempts.join(", ")})`);
    this.name = "InitialLocaleLoadError";
    this.attempts = attempts;
    this.failures = failures;
  }
}

const DEFAULT_LOCALE_LOADERS: LocaleLoaders = {
  fr: () => import("./locales/fr.json").then((mod) => mod.default as ResourceLanguage),
  en: () => import("./locales/en.json").then((mod) => mod.default as ResourceLanguage),
};

export function normalizeSupportedLanguage(raw: string | null | undefined): LanguageCode | null {
  if (!raw) return null;
  const base = raw.trim().toLowerCase().split(/[-_]/)[0];
  for (const {code} of SUPPORTED_LANGUAGES) {
    if (code === base) return code;
  }
  return null;
}

export interface LanguageDetectionEnv {
  storage?: Pick<Storage, "getItem"> | null;
  navigator?: {language?: string; languages?: readonly string[]} | null;
}

/**
 * Mirrors i18next-browser-languagedetector's `localStorage` → `navigator`
 * order so we can fetch only the active locale chunk before `i18n.init()`
 * without pulling both bundles onto the first-paint critical path.
 */
export function detectInitialLanguage(env?: LanguageDetectionEnv): LanguageCode {
  const storage = env && "storage" in env ? env.storage : safeLocalStorage();
  const nav = env && "navigator" in env ? env.navigator : safeNavigator();

  const candidates: (string | null | undefined)[] = [];
  if (storage) {
    try {
      candidates.push(storage.getItem(STORAGE_KEY));
    } catch {
      // Storage access may throw in restricted browser contexts.
    }
  }
  if (nav?.languages) {
    for (const lang of nav.languages) {
      candidates.push(lang);
    }
  }
  candidates.push(nav?.language);

  for (const candidate of candidates) {
    const normalized = normalizeSupportedLanguage(candidate);
    if (normalized) return normalized;
  }
  return FALLBACK_LANGUAGES[0];
}

function safeLocalStorage(): Pick<Storage, "getItem"> | null {
  try {
    return typeof window !== "undefined" ? window.localStorage : null;
  } catch {
    return null;
  }
}

function safeNavigator(): {language?: string; languages?: readonly string[]} | null {
  return typeof navigator !== "undefined" ? navigator : null;
}

export interface LazyI18nOptions {
  loaders?: LocaleLoaders;
  detect?: () => LanguageCode;
  useDetector?: boolean;
  useReactPlugin?: boolean;
}

export interface LazyI18nHandle {
  i18n: I18nInstance;
  ready: Promise<void>;
  loadLocale: (lang: LanguageCode) => Promise<void>;
}

/**
 * Configure an i18next instance to fetch only the active locale upfront,
 * lazy-load the other locale before switching languages, and lazily fetch the
 * fallback locale only if a translation key is ever missing.
 */
export function initLazyI18n(instance: I18nInstance, options: LazyI18nOptions = {}): LazyI18nHandle {
  const loaders = options.loaders ?? DEFAULT_LOCALE_LOADERS;
  const detect = options.detect ?? detectInitialLanguage;
  const useDetector = options.useDetector ?? true;
  const useReactPlugin = options.useReactPlugin ?? true;

  const pendingLoads = new Map<LanguageCode, Promise<void>>();

  const loadLocaleIntoInitialized = (lang: LanguageCode): Promise<void> => {
    if (instance.hasResourceBundle(lang, "translation")) {
      return Promise.resolve();
    }
    const existing = pendingLoads.get(lang);
    if (existing) {
      return existing;
    }
    const loadPromise = loaders[lang]()
      .then((bundle) => {
        instance.addResourceBundle(lang, "translation", bundle, true, true);
      })
      .finally(() => {
        pendingLoads.delete(lang);
      });
    pendingLoads.set(lang, loadPromise);
    return loadPromise;
  };

  const initialLang = detect();
  let initializing = false;
  let initialized = false;

  const ready = (async () => {
    // Try the preferred locale first, then any other supported locale, before
    // resolving so a failed initial chunk never leaves the app rendering raw
    // translation keys.
    const candidates: LanguageCode[] = [
      initialLang,
      ...SUPPORTED_LANGUAGES.map(({code}) => code).filter((code) => code !== initialLang),
    ];
    const failures: unknown[] = [];
    let initialBundle: ResourceLanguage | null = null;
    let loadedLanguage: LanguageCode = initialLang;
    for (const lang of candidates) {
      try {
        initialBundle = await loaders[lang]();
        loadedLanguage = lang;
        break;
      } catch (error) {
        failures.push(error);
      }
    }
    if (failures.length > 0 && initialBundle) {
      // The preferred locale failed but a supported fallback loaded: keep the
      // diagnostic without making the operator stare at raw keys.
      reportAsyncError(failures[failures.length - 1]);
    }

    let configured = instance;
    if (useDetector) {
      configured = configured.use(LanguageDetector);
    }
    if (useReactPlugin) {
      configured = configured.use(initReactI18next);
    }

    initializing = true;
    try {
      await configured.init({
        ...(useDetector ? {} : {lng: initialLang}),
        resources: initialBundle ? {[loadedLanguage]: {translation: initialBundle}} : {},
        // Fallback chain (covers both directions if a key is ever missing):
        // a missing English key falls back to French (the source language), and a
        // missing French key falls back to English instead of showing a raw key.
        fallbackLng: [...FALLBACK_LANGUAGES],
        supportedLngs: SUPPORTED_LANGUAGES.map((l) => l.code),
        // Map regional codes (e.g. "en-US", "fr-CA") onto the base language.
        nonExplicitSupportedLngs: true,
        load: "languageOnly",
        saveMissing: true,
        missingKeyHandler: (_lngs, ns) => {
          if (ns !== "translation") return;
          for (const fallback of FALLBACK_LANGUAGES) {
            if (!instance.hasResourceBundle(fallback, "translation")) {
              observeAsync(loadLocaleIntoInitialized(fallback));
            }
          }
        },
        react: {
          // Re-render subscribed components automatically when a missing-key
          // fallback locale finishes loading and is added to the store.
          bindI18nStore: "added",
        },
        interpolation: {
          // React already escapes values, so i18next must not double-escape.
          escapeValue: false,
        },
        detection: {
          order: ["localStorage", "navigator"],
          lookupLocalStorage: STORAGE_KEY,
          caches: ["localStorage"],
        },
      });
    } finally {
      initializing = false;
    }

    const resolved = normalizeSupportedLanguage(instance.resolvedLanguage ?? instance.language);
    if (!initialBundle) {
      throw new InitialLocaleLoadError(candidates, failures);
    }
    if (failures.length === 0 && resolved && resolved !== loadedLanguage
        && !instance.hasResourceBundle(resolved, "translation")) {
      try {
        await loadLocaleIntoInitialized(resolved);
      } catch (error) {
        reportAsyncError(error);
      }
    }
    const effectiveLanguage = resolved && instance.hasResourceBundle(resolved, "translation")
      ? resolved : loadedLanguage;
    const syncDocumentLanguage = (lang: string | null | undefined, fallback: LanguageCode) => {
      if (typeof document === "undefined") return;
      const next = normalizeSupportedLanguage(lang) ?? fallback;
      if (document.documentElement.lang !== next) {
        document.documentElement.lang = next;
      }
    };
    syncDocumentLanguage(effectiveLanguage, loadedLanguage);
    instance.on("languageChanged", (lng) => syncDocumentLanguage(lng, effectiveLanguage));
    initialized = true;
  })();

  const loadLocale = async (lang: LanguageCode): Promise<void> => {
    if (!initialized) {
      await ready;
    }
    return loadLocaleIntoInitialized(lang);
  };

  const baseChangeLanguage = instance.changeLanguage.bind(instance);
  // Latest user-requested language change. A change whose locale chunk is still
  // loading must not override a newer request that finished first.
  let latestChangeRequest = 0;
  instance.changeLanguage = ((lng?: string, callback?: Callback) => {
    // i18next.init() invokes this.changeLanguage() internally; bypass the
    // `await ready` gate during init so it does not deadlock on itself.
    if (initializing) {
      return baseChangeLanguage(lng, callback);
    }
    const requestId = ++latestChangeRequest;
    return (async () => {
      if (!initialized) {
        await ready;
      }
      const target = normalizeSupportedLanguage(lng) ?? (lng ? FALLBACK_LANGUAGES[0] : detect());
      try {
        await loadLocaleIntoInitialized(target);
      } catch (error) {
        if (requestId !== latestChangeRequest) {
          // A newer request owns the language now; a failure of this one is moot.
          callback?.(null, instance.t);
          return instance.t;
        }
        if (callback) {
          callback(error, instance.t);
          return instance.t;
        }
        throw error;
      }
      if (requestId !== latestChangeRequest) {
        // Superseded by a newer request while loading: leave that one in charge.
        callback?.(null, instance.t);
        return instance.t;
      }
      return baseChangeLanguage(lng, callback);
    })();
  }) as I18nInstance["changeLanguage"];

  observeAsync(ready);

  return {i18n: instance, ready, loadLocale};
}

const singleton = initLazyI18n(i18n);

export const i18nReady = singleton.ready;
export const loadLocale = singleton.loadLocale;

export default i18n;
