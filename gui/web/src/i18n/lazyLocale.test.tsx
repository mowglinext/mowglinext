import {describe, expect, it, vi} from "vitest";
import {act, render, screen, waitFor} from "@testing-library/react";
import i18next, {type ResourceLanguage} from "i18next";
import {I18nextProvider, useTranslation} from "react-i18next";
import {
  detectInitialLanguage,
  InitialLocaleLoadError,
  initLazyI18n,
  normalizeSupportedLanguage,
  type LocaleLoaders,
} from "./index";

function createTestLoaders(overrides?: Partial<Record<"fr" | "en", ResourceLanguage>>) {
  const enBundle: ResourceLanguage = overrides?.en ?? {
    greeting: "Hello",
    onlyEn: "English only",
  };
  const frBundle: ResourceLanguage = overrides?.fr ?? {
    greeting: "Bonjour",
    onlyFr: "Français uniquement",
  };
  const fr = vi.fn(() => Promise.resolve(frBundle));
  const en = vi.fn(() => Promise.resolve(enBundle));
  return {loaders: {fr, en} satisfies LocaleLoaders, spies: {fr, en}};
}

describe("detectInitialLanguage", () => {
  it("normalizes regional language tags and rejects unsupported codes", () => {
    expect(normalizeSupportedLanguage("en-US")).toBe("en");
    expect(normalizeSupportedLanguage("FR_ca")).toBe("fr");
    expect(normalizeSupportedLanguage("de-DE")).toBeNull();
    expect(normalizeSupportedLanguage("")).toBeNull();
    expect(normalizeSupportedLanguage(null)).toBeNull();
  });

  it("prefers localStorage over navigator and falls back to French", () => {
    const storageWithEn = {getItem: () => "en-GB"};
    expect(detectInitialLanguage({storage: storageWithEn, navigator: {language: "fr-FR"}})).toBe("en");

    const storageEmpty = {getItem: () => null};
    expect(detectInitialLanguage({storage: storageEmpty, navigator: {languages: ["de-DE", "en-US"], language: "de-DE"}})).toBe("en");
    expect(detectInitialLanguage({storage: storageEmpty, navigator: {languages: ["es-ES"], language: "de-DE"}})).toBe("fr");
  });

  it("handles localStorage errors gracefully", () => {
    const throwingStorage = {
      getItem: () => {
        throw new Error("storage blocked");
      },
    };
    expect(detectInitialLanguage({storage: throwingStorage, navigator: {language: "en-US"}})).toBe("en");
  });
});

describe("initLazyI18n", () => {
  it("loads only the active English locale on startup", async () => {
    const {loaders, spies} = createTestLoaders();
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders,
      detect: () => "en",
      useDetector: false,
    });
    await handle.ready;

    expect(spies.en).toHaveBeenCalledTimes(1);
    expect(spies.fr).not.toHaveBeenCalled();
    expect(handle.i18n.hasResourceBundle("en", "translation")).toBe(true);
    expect(handle.i18n.hasResourceBundle("fr", "translation")).toBe(false);
    expect(handle.i18n.t("greeting")).toBe("Hello");
  });

  it("loads only the active French locale on startup", async () => {
    const {loaders, spies} = createTestLoaders();
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders,
      detect: () => "fr",
      useDetector: false,
    });
    await handle.ready;

    expect(spies.fr).toHaveBeenCalledTimes(1);
    expect(spies.en).not.toHaveBeenCalled();
    expect(handle.i18n.t("greeting")).toBe("Bonjour");
  });

  it("loads the target locale before emitting languageChanged so there is no untranslated flash", async () => {
    let resolveFr!: (bundle: ResourceLanguage) => void;
    const frLoader = vi.fn(
      () =>
        new Promise<ResourceLanguage>((resolve) => {
          resolveFr = resolve;
        }),
    );
    const enLoader = vi.fn(() => Promise.resolve({greeting: "Hello"}));
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders: {fr: frLoader, en: enLoader},
      detect: () => "en",
      useDetector: false,
    });
    await handle.ready;

    const observedDuringEvent: string[] = [];
    handle.i18n.on("languageChanged", () => {
      observedDuringEvent.push(handle.i18n.t("greeting"));
    });

    const switching = handle.i18n.changeLanguage("fr");
    expect(frLoader).toHaveBeenCalledTimes(1);
    // Language has not flipped while the bundle is still in flight.
    expect(handle.i18n.language).toBe("en");
    expect(observedDuringEvent).toEqual([]);

    resolveFr({greeting: "Bonjour"});
    await switching;

    expect(handle.i18n.language).toBe("fr");
    expect(observedDuringEvent).toEqual(["Bonjour"]);
    expect(document.documentElement.lang).toBe("fr");
  });

  it("falls back to the other locale when the initial locale fails to load", async () => {
    const consoleError = vi.spyOn(console, "error").mockImplementation(() => {});
    try {
      const fr = vi.fn<() => Promise<ResourceLanguage>>().mockRejectedValue(new Error("fr offline"));
      const en = vi.fn(() => Promise.resolve({greeting: "Hello"}));
      const handle = initLazyI18n(i18next.createInstance(), {
        loaders: {fr, en},
        detect: () => "fr",
        useDetector: false,
      });
      await handle.ready;

      expect(fr).toHaveBeenCalledTimes(1);
      expect(en).toHaveBeenCalledTimes(1);
      expect(handle.i18n.t("greeting")).toBe("Hello");
      expect(handle.i18n.resolvedLanguage).toBe("en");
      expect(document.documentElement.lang).toBe("en");
    } finally {
      consoleError.mockRestore();
    }
  });

  it("falls back to French when the initial English locale fails to load", async () => {
    const consoleError = vi.spyOn(console, "error").mockImplementation(() => {});
    try {
      const fr = vi.fn(() => Promise.resolve({greeting: "Bonjour"}));
      const en = vi.fn<() => Promise<ResourceLanguage>>().mockRejectedValue(new Error("en offline"));
      const handle = initLazyI18n(i18next.createInstance(), {
        loaders: {fr, en},
        detect: () => "en",
        useDetector: false,
      });
      await handle.ready;

      expect(en).toHaveBeenCalledTimes(1);
      expect(fr).toHaveBeenCalledTimes(1);
      expect(handle.i18n.t("greeting")).toBe("Bonjour");
      expect(document.documentElement.lang).toBe("fr");
    } finally {
      consoleError.mockRestore();
    }
  });

  it("rejects ready when every locale fails so boot can show the recovery screen", async () => {
    const consoleError = vi.spyOn(console, "error").mockImplementation(() => {});
    try {
      const fr = vi.fn<() => Promise<ResourceLanguage>>().mockRejectedValue(new Error("fr offline"));
      const en = vi.fn<() => Promise<ResourceLanguage>>().mockRejectedValue(new Error("en offline"));
      const handle = initLazyI18n(i18next.createInstance(), {
        loaders: {fr, en},
        detect: () => "fr",
        useDetector: false,
      });

      await expect(handle.ready).rejects.toBeInstanceOf(InitialLocaleLoadError);
      expect(fr).toHaveBeenCalledTimes(1);
      expect(en).toHaveBeenCalledTimes(1);
      expect(handle.i18n.hasResourceBundle("fr", "translation")).toBe(false);
      expect(handle.i18n.hasResourceBundle("en", "translation")).toBe(false);
    } finally {
      await Promise.resolve();
      consoleError.mockRestore();
    }
  });

  it("lets the newest language request win when an older one is still loading", async () => {
    let resolveEn!: (bundle: ResourceLanguage) => void;
    const enLoader = vi.fn(
      () =>
        new Promise<ResourceLanguage>((resolve) => {
          resolveEn = resolve;
        }),
    );
    const frLoader = vi.fn(() => Promise.resolve({greeting: "Bonjour"}));
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders: {fr: frLoader, en: enLoader},
      detect: () => "fr",
      useDetector: false,
    });
    await handle.ready;

    const toEnglish = handle.i18n.changeLanguage("en");
    const backToFrench = handle.i18n.changeLanguage("fr");
    await backToFrench;
    expect(handle.i18n.language).toBe("fr");

    resolveEn({greeting: "Hello"});
    await toEnglish;
    expect(handle.i18n.language).toBe("fr");
    expect(handle.i18n.t("greeting")).toBe("Bonjour");
  });

  it("does not report a failed older language request once a newer one has won", async () => {
    let rejectEn!: (error: Error) => void;
    const enLoader = vi.fn(
      () =>
        new Promise<ResourceLanguage>((_resolve, reject) => {
          rejectEn = reject;
        }),
    );
    const frLoader = vi.fn(() => Promise.resolve({greeting: "Bonjour"}));
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders: {fr: frLoader, en: enLoader},
      detect: () => "fr",
      useDetector: false,
    });
    await handle.ready;

    const toEnglish = handle.i18n.changeLanguage("en");
    await handle.i18n.changeLanguage("fr");

    rejectEn(new Error("offline"));
    await expect(toEnglish).resolves.toBeDefined();
    expect(handle.i18n.language).toBe("fr");
  });

  it("lazily fetches the fallback locale on a missing key and re-renders React components (en -> fr)", async () => {
    const {loaders, spies} = createTestLoaders();
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders,
      detect: () => "en",
      useDetector: false,
    });
    await handle.ready;

    function MissingKeyProbe() {
      const {t} = useTranslation();
      return <span data-testid="probe">{t("onlyFr")}</span>;
    }

    render(
      <I18nextProvider i18n={handle.i18n}>
        <MissingKeyProbe/>
      </I18nextProvider>,
    );

    await waitFor(() => {
      expect(screen.getByTestId("probe")).toHaveTextContent("Français uniquement");
    });
    expect(spies.fr).toHaveBeenCalledTimes(1);

    // Keys missing from both locales must not re-fetch endlessly.
    expect(handle.i18n.t("does.not.exist")).toBe("does.not.exist");
    expect(spies.fr).toHaveBeenCalledTimes(1);
    expect(spies.en).toHaveBeenCalledTimes(1);
  });

  it("lazily fetches the fallback locale in the reverse direction (fr -> en)", async () => {
    const {loaders, spies} = createTestLoaders();
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders,
      detect: () => "fr",
      useDetector: false,
    });
    await handle.ready;

    function MissingKeyProbe() {
      const {t} = useTranslation();
      return <span data-testid="probe">{t("onlyEn")}</span>;
    }

    render(
      <I18nextProvider i18n={handle.i18n}>
        <MissingKeyProbe/>
      </I18nextProvider>,
    );

    await waitFor(() => {
      expect(screen.getByTestId("probe")).toHaveTextContent("English only");
    });
    expect(spies.en).toHaveBeenCalledTimes(1);
  });

  it("deduplicates concurrent loads and allows retry after a transient failure", async () => {
    const frLoader = vi
      .fn<() => Promise<ResourceLanguage>>()
      .mockRejectedValueOnce(new Error("offline"))
      .mockResolvedValueOnce({greeting: "Bonjour"});
    const enLoader = vi.fn(() => Promise.resolve({greeting: "Hello"}));
    const handle = initLazyI18n(i18next.createInstance(), {
      loaders: {fr: frLoader, en: enLoader},
      detect: () => "en",
      useDetector: false,
    });
    await handle.ready;

    await expect(handle.i18n.changeLanguage("fr")).rejects.toThrow("offline");
    expect(handle.i18n.language).toBe("en");

    await act(async () => {
      await Promise.all([handle.loadLocale("fr"), handle.loadLocale("fr")]);
    });
    expect(frLoader).toHaveBeenCalledTimes(2);
    await handle.i18n.changeLanguage("fr");
    expect(handle.i18n.t("greeting")).toBe("Bonjour");
  });
});
