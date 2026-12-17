import {useRef, useState} from "react";
import {Spin} from "antd";
import {useAsyncHandler} from "../hooks/useAsyncHandler";
import {useTranslation} from "react-i18next";
import {SUPPORTED_LANGUAGES, type LanguageCode} from "../i18n";

/**
 * Compact FR/EN segmented toggle for the app header.
 *
 * The active language is auto-detected on first load (localStorage choice, then
 * navigator.language); this lets the user override it manually. The choice is
 * persisted to localStorage by the language detector.
 */
export function LanguageSwitcher() {
  const asyncHandler = useAsyncHandler();
  const {i18n, t} = useTranslation();
  const current = (i18n.resolvedLanguage ?? i18n.language ?? "fr").slice(0, 2);
  const [pendingCode, setPendingCode] = useState<LanguageCode | null>(null);
  const latestRequest = useRef(0);

  const selectLanguage = asyncHandler(async (code: LanguageCode) => {
    const request = ++latestRequest.current;
    setPendingCode(code);
    try {
      await i18n.changeLanguage(code);
    } finally {
      if (latestRequest.current === request) {
        setPendingCode(null);
      }
    }
  });

  return (
    <div
      role="group"
      aria-label={t("language.label")}
      aria-busy={pendingCode !== null}
      style={{
        display: "inline-flex",
        alignItems: "center",
        gap: 2,
        padding: 2,
        borderRadius: 999,
        background: "rgba(255, 255, 255, 0.04)",
        border: "1px solid rgba(236, 255, 244, 0.10)",
      }}
    >
      {SUPPORTED_LANGUAGES.map(({code, label}) => {
        const active = current === code;
        const pending = pendingCode === code;
        return (
          <button
            key={code}
            type="button"
            onClick={() => selectLanguage(code)}
            aria-label={label}
            aria-pressed={active}
            aria-busy={pending}
            style={{
              position: "relative",
              border: "none",
              cursor: pending ? "progress" : "pointer",
              borderRadius: 999,
              padding: "4px 9px",
              fontSize: 11,
              fontWeight: 700,
              letterSpacing: "0.04em",
              textTransform: "uppercase",
              lineHeight: 1.1,
              background: active
                ? "linear-gradient(135deg, #7CFFB2 0%, #45D688 100%)"
                : pending
                  ? "rgba(124, 255, 178, 0.12)"
                  : "transparent",
              color: active ? "#02110D" : pending ? "rgba(236, 255, 244, 0.82)" : "rgba(236, 255, 244, 0.6)",
              opacity: pending ? 0.78 : 1,
              transition: "background 0.15s, color 0.15s, opacity 0.15s",
            }}
          >
            <span style={{opacity: pending ? 0 : 1}}>{code.toUpperCase()}</span>
            {pending && (
              <span
                aria-hidden="true"
                style={{
                  position: "absolute",
                  inset: 0,
                  display: "flex",
                  alignItems: "center",
                  justifyContent: "center",
                }}
              >
                <Spin size="small"/>
              </span>
            )}
          </button>
        );
      })}
    </div>
  );
}

export default LanguageSwitcher;
