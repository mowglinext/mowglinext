import '@testing-library/jest-dom/vitest'
import i18n, {loadLocale} from '../i18n'

// Pin the UI language to English so component tests are deterministic
// regardless of the jsdom navigator locale, and assert against one consistent
// language. Also preload French for unit tests that call i18n.getFixedT('fr')
// synchronously (e.g. areaLabel.test.ts, settingsSearch.test.ts).
await Promise.all([i18n.changeLanguage('en'), loadLocale('fr')])

// Mock window.matchMedia for antd's responsive observer
Object.defineProperty(window, 'matchMedia', {
    writable: true,
    value: (query: string) => ({
        matches: false,
        media: query,
        onchange: null,
        addListener: () => {},
        removeListener: () => {},
        addEventListener: () => {},
        removeEventListener: () => {},
        dispatchEvent: () => false,
    }),
});
