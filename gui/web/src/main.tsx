import '@ant-design/v5-patch-for-react-19';
import React from 'react'
import ReactDOM from 'react-dom/client'
import {createHashRouter, Navigate, RouterProvider,} from "react-router-dom";
import AppShell from "./components/AppShell.tsx";
import {App, ConfigProvider, theme} from "antd";
import {Spinner} from "./components/Spinner.tsx";
import {MotionConfig} from "framer-motion";
import {PALETTE} from "./theme/colors.ts";
import {ThemeProvider, useThemeMode} from "./theme/ThemeContext.tsx";
import {NotificationCenterProvider} from "./hooks/NotificationCenterProvider";
import {TimeFormatProvider} from "./hooks/TimeFormatProvider";
import {i18nReady} from "./i18n";
import {useTranslation} from "react-i18next";
import enUS from "antd/locale/en_US";
import frFR from "antd/locale/fr_FR";
import dayjs from "dayjs";
import "dayjs/locale/fr";
import {observeAsync} from "./utils/async";
import {scheduleIdlePrefetch} from "./utils/prefetchMap";

// Lazy-load each page so the first paint only ships the shell + the route
// the user actually opens. Everything else streams in on demand.
const loadSettingsPage    = () => import("./pages/SettingsPage.tsx");
const loadLogsPage        = () => import("./pages/LogsPage.tsx");
const loadMowgliNextPage  = () => import("./pages/MowgliNextPage.tsx");
const loadMapPage         = () => import("./pages/MapPage.tsx");
const loadOnboardingPage  = () => import("./pages/OnboardingPage.tsx");
const loadSchedulePage    = () => import("./pages/SchedulePage.tsx");
const loadDiagnosticsPage = () => import("./pages/DiagnosticsPage.tsx");
const loadStatisticsPage  = () => import("./pages/StatisticsPage.tsx");
const loadFleetPage       = () => import("./pages/FleetPage.tsx");
const loadConceptRoot     = () => import("./concept/ConceptRoot.tsx");

// MapPage mounts react-map-gl which dynamically imports mapbox-gl only after
// mount. Prefetching both eliminates the two-step waterfall when opening /map.
const loadMapChunks = () => Promise.all([loadMapPage(), import("mapbox-gl")]);

const SettingsPage     = React.lazy(loadSettingsPage);
const LogsPage         = React.lazy(loadLogsPage);
const MowgliNextPage   = React.lazy(loadMowgliNextPage);
const MapPage          = React.lazy(loadMapPage);
const OnboardingPage   = React.lazy(loadOnboardingPage);
const SchedulePage     = React.lazy(loadSchedulePage);
const DiagnosticsPage  = React.lazy(loadDiagnosticsPage);
const StatisticsPage   = React.lazy(loadStatisticsPage);
const FleetPage        = React.lazy(loadFleetPage);
const ConceptRoot      = React.lazy(loadConceptRoot);

function initialHashPath(): string {
    const raw = window.location.hash.replace(/^#/, "").split("?")[0];
    return !raw || raw === "/" ? "/mowglinext" : raw;
}

// Kick off the active route's chunk download in parallel with the initial
// locale chunk so waiting on i18nReady adds no extra network round trip.
function preloadInitialRoute(path: string): Promise<void> {
    const loaders: Record<string, () => Promise<unknown>> = {
        "/mowglinext": loadMowgliNextPage,
        "/map": loadMapChunks,
        "/settings": loadSettingsPage,
        "/logs": loadLogsPage,
        "/onboarding": loadOnboardingPage,
        "/schedule": loadSchedulePage,
        "/diagnostics": loadDiagnosticsPage,
        "/parameters": loadDiagnosticsPage,
        "/statistics": loadStatisticsPage,
        "/fleet": loadFleetPage,
    };
    const loader = loaders[path];
    if (!loader) {
        return Promise.resolve();
    }
    // Settles (never rejects) once the chunk is in or has failed, so callers
    // can order speculative work behind it.
    return Promise.resolve().then(loader).then(() => {}, () => {});
}

const router = createHashRouter([
    // Standalone design-concept playground. It is 100% mocked data, so it is
    // only mounted in dev builds and never ships to the robot.
    ...(import.meta.env.DEV ? [{
        path: "/concept",
        element: <ConceptRoot/>,
    }] : []),
    {
        path: "/",
        element: <AppShell/>,
        children: [
            {
                element: <SettingsPage/>,
                path: "/settings",
            },
            {
                element: <LogsPage/>,
                path: "/logs",
            },
            {
                element: <MowgliNextPage/>,
                path: "/mowglinext",
            },
            {
                element: <MapPage/>,
                path: "/map",
            },
            {
                element: <OnboardingPage/>,
                path: "/onboarding",
            },
            {
                element: <SchedulePage/>,
                path: "/schedule",
            },
            {
                element: <DiagnosticsPage/>,
                path: "/diagnostics",
            },
            {
                element: <StatisticsPage/>,
                path: "/statistics",
            },
            {
                // The parameters editor moved into Diagnostics (advanced users).
                element: <Navigate to="/diagnostics?tab=parameters" replace/>,
                path: "/parameters",
            },
            {
                element: <FleetPage/>,
                path: "/fleet",
            }
        ]
    },
]);

function ThemedApp() {
    const {i18n} = useTranslation();
    const french = (i18n.resolvedLanguage ?? i18n.language ?? "fr").startsWith("fr");
    dayjs.locale(french ? "fr" : "en");
    const {colors} = useThemeMode();

    return (
        <ConfigProvider locale={french ? frFR : enUS} theme={{
            algorithm: theme.darkAlgorithm,
            token: {
                colorPrimary: colors.primary,
                colorSuccess: colors.success,
                colorWarning: colors.warning,
                colorError: colors.danger,
                colorInfo: colors.info,
                colorBgContainer: colors.bgCard,
                colorBgLayout: colors.bgBase,
                colorBorder: colors.border,
                colorText: colors.text,
                colorTextSecondary: colors.textSecondary,
                colorTextDescription: colors.textSecondary,
                colorTextPlaceholder: colors.muted,
                borderRadius: 12,
                fontFamily: '"Satoshi", "Inter", -apple-system, BlinkMacSystemFont, sans-serif',
                fontFamilyCode: '"Space Grotesk", "JetBrains Mono", ui-monospace, monospace',
            },
            components: {
                Card: {
                    colorBorderSecondary: 'transparent',
                },
                Button: {
                    borderRadius: 10,
                    controlHeight: 38,
                    controlHeightSM: 30,
                    fontWeight: 600,
                    primaryShadow: '0 8px 24px -10px rgba(124, 255, 178, 0.55)',
                    defaultBg: 'rgba(255, 255, 255, 0.04)',
                    defaultBorderColor: 'rgba(236, 255, 244, 0.10)',
                    defaultColor: colors.text,
                    colorPrimaryHover: colors.primaryLight,
                    colorPrimaryActive: colors.primaryDark,
                    colorPrimaryTextHover: '#02110D',
                    colorTextLightSolid: '#02110D',
                    dangerShadow: '0 8px 24px -10px rgba(255, 107, 122, 0.45)',
                },
                Input: {
                    colorBgContainer: colors.bgElevated,
                    activeBorderColor: colors.accent,
                    hoverBorderColor: colors.accent,
                },
                InputNumber: {
                    colorBgContainer: colors.bgElevated,
                    colorBorder: colors.muted,
                },
                Switch: {
                    colorTextQuaternary: PALETTE.switchTrack,
                    colorTextTertiary: PALETTE.switchTrackHover,
                    handleBg: colors.text,
                    colorPrimary: colors.primaryDark,
                },
                Select: {
                    colorBgContainer: colors.bgElevated,
                },
            },
        }}>
            <App style={{height: "100%"}}>
                <MotionConfig reducedMotion="user">
                    <NotificationCenterProvider>
                        <TimeFormatProvider>
                            <React.Suspense fallback={<Spinner/>}>
                                <RouterProvider router={router}/>
                            </React.Suspense>
                        </TimeFormatProvider>
                    </NotificationCenterProvider>
                </MotionConfig>
            </App>
        </ConfigProvider>
    );
}

/** Language-free recovery when every locale chunk failed to load. */
function LocaleLoadErrorScreen({onRetry}: {onRetry: () => void}) {
    return (
        <main role="alert" style={{
            minHeight: "100dvh",
            display: "flex",
            flexDirection: "column",
            alignItems: "center",
            justifyContent: "center",
            gap: 14,
            padding: 24,
            boxSizing: "border-box",
            background: "#02110D",
            color: "#ECFFF4",
            fontFamily: '"Satoshi", "Inter", -apple-system, BlinkMacSystemFont, sans-serif',
            textAlign: "center",
        }}>
            <div aria-hidden="true" style={{
                fontSize: 22,
                fontWeight: 800,
                letterSpacing: "-0.02em",
            }}>
                Mowgli<span style={{color: "#7CFFB2"}}>Next</span>
            </div>
            <p lang="fr" style={{margin: 0, fontSize: 14, color: "rgba(236, 255, 244, 0.78)"}}>
                Impossible de charger l’interface. Vérifiez votre connexion puis réessayez.
            </p>
            <p lang="en" style={{margin: 0, fontSize: 14, color: "rgba(236, 255, 244, 0.58)"}}>
                Unable to load the interface. Check your connection and try again.
            </p>
            <button
                type="button"
                onClick={onRetry}
                style={{
                    marginTop: 6,
                    border: "none",
                    borderRadius: 999,
                    padding: "9px 20px",
                    cursor: "pointer",
                    fontSize: 13,
                    fontWeight: 700,
                    color: "#02110D",
                    background: "linear-gradient(135deg, #7CFFB2 0%, #45D688 100%)",
                }}
            >
                Réessayer · Retry
            </button>
        </main>
    );
}

function renderLocaleLoadError() {
    ReactDOM.createRoot(document.getElementById('root')!).render(
      <React.StrictMode>
          <LocaleLoadErrorScreen onRetry={() => window.location.reload()}/>
      </React.StrictMode>,
    );
}

const startPath = initialHashPath();
const initialRouteLoaded = preloadInitialRoute(startPath);

observeAsync(i18nReady.then(
  () => {
    ReactDOM.createRoot(document.getElementById('root')!).render(
      <React.StrictMode>
          <ThemeProvider>
              <ThemedApp/>
          </ThemeProvider>
      </React.StrictMode>,
    );
    if (startPath !== "/map") {
        // Only once the page being opened has its own chunk: browser idle is
        // not network idle, and the map chunks must not share a weak link with it.
        void initialRouteLoaded.then(() => scheduleIdlePrefetch(loadMapChunks));
    }
  },
  () => {
    renderLocaleLoadError();
  },
));
