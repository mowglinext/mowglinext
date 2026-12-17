import {App} from "antd";
import {act, fireEvent, render, screen, waitFor} from "@testing-library/react";
import {afterEach, describe, expect, it, vi} from "vitest";
import i18next, {type ResourceLanguage} from "i18next";
import {I18nextProvider} from "react-i18next";
import {initLazyI18n} from "../i18n";
import {LanguageSwitcher} from "./LanguageSwitcher";

const BUNDLES = {
  fr: {
    language: {label: "Langue"},
    asyncButton: {errorOccurred: "Une erreur est survenue"},
  },
  en: {
    language: {label: "Language"},
    asyncButton: {errorOccurred: "An error occured"},
  },
} satisfies Record<"fr" | "en", ResourceLanguage>;

async function renderSwitcher(enLoader?: () => Promise<ResourceLanguage>) {
  const fr = vi.fn(() => Promise.resolve(BUNDLES.fr));
  const en = vi.fn(enLoader ?? (() => Promise.resolve(BUNDLES.en)));
  const handle = initLazyI18n(i18next.createInstance(), {
    loaders: {fr, en},
    detect: () => "fr",
    useDetector: false,
  });
  await handle.ready;
  const view = render(
    <App>
      <I18nextProvider i18n={handle.i18n}>
        <LanguageSwitcher/>
      </I18nextProvider>
    </App>,
  );
  return {...view, handle, spies: {fr, en}};
}

afterEach(() => {
  vi.restoreAllMocks();
});

describe("LanguageSwitcher", () => {
  it("shows a busy state while the target locale chunk loads and clears it after switching", async () => {
    let resolveEn!: (bundle: ResourceLanguage) => void;
    const pendingEn = new Promise<ResourceLanguage>((resolve) => {
      resolveEn = resolve;
    });
    const {handle} = await renderSwitcher(() => pendingEn);
    const english = screen.getByRole("button", {name: "English"});
    const french = screen.getByRole("button", {name: "Français"});

    expect(french).toHaveAttribute("aria-pressed", "true");
    expect(english).toHaveAttribute("aria-busy", "false");

    fireEvent.click(english);
    await waitFor(() => expect(english).toHaveAttribute("aria-busy", "true"));
    expect(english).toHaveAttribute("aria-pressed", "false");
    expect(french).toHaveAttribute("aria-pressed", "true");

    await act(async () => {
      resolveEn(BUNDLES.en);
      await pendingEn;
    });
    await waitFor(() => {
      expect(english).toHaveAttribute("aria-busy", "false");
      expect(english).toHaveAttribute("aria-pressed", "true");
      expect(french).toHaveAttribute("aria-pressed", "false");
    });
    expect(handle.i18n.language).toBe("en");
  });

  it("keeps the newest selection consistent when toggled rapidly", async () => {
    let resolveEn!: (bundle: ResourceLanguage) => void;
    const pendingEn = new Promise<ResourceLanguage>((resolve) => {
      resolveEn = resolve;
    });
    const {handle} = await renderSwitcher(() => pendingEn);
    const english = screen.getByRole("button", {name: "English"});
    const french = screen.getByRole("button", {name: "Français"});

    fireEvent.click(english);
    await waitFor(() => expect(english).toHaveAttribute("aria-busy", "true"));

    // Switch back to the already-loaded locale before the English chunk arrives.
    fireEvent.click(french);
    await waitFor(() => {
      expect(french).toHaveAttribute("aria-busy", "false");
      expect(english).toHaveAttribute("aria-busy", "false");
    });
    expect(french).toHaveAttribute("aria-pressed", "true");
    expect(handle.i18n.language).toBe("fr");

    await act(async () => {
      resolveEn(BUNDLES.en);
      await pendingEn;
      await Promise.resolve();
    });
    expect(handle.i18n.language).toBe("fr");
    expect(french).toHaveAttribute("aria-pressed", "true");
    expect(english).toHaveAttribute("aria-busy", "false");
  });

  it("keeps the existing error toast and clears busy when a locale fails", async () => {
    const consoleError = vi.spyOn(console, "error").mockImplementation(() => {});
    const {handle} = await renderSwitcher(() => Promise.reject(new Error("offline")));

    try {
      fireEvent.click(screen.getByRole("button", {name: "English"}));
      await screen.findByText("Une erreur est survenue");
      expect(screen.getByText("offline")).toBeInTheDocument();
      const english = screen.getByRole("button", {name: "English"});
      await waitFor(() => expect(english).toHaveAttribute("aria-busy", "false"));
      expect(handle.i18n.language).toBe("fr");
    } finally {
      consoleError.mockRestore();
    }
  });
});
