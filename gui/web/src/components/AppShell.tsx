import {observeAsync} from "../utils/async";
import {isJsonObject} from "../utils/json";
import {useAsyncHandler} from "../hooks/useAsyncHandler";
import {type ReactNode, useEffect, useLayoutEffect, useMemo, useRef, useState} from "react";
import {useMatches, useNavigate, useOutlet} from "react-router-dom";
import {AnimatePresence, motion, LayoutGroup} from "framer-motion";
import {
  Home, Map as MapIcon, Calendar, Compass, Settings, Terminal, Rocket, Activity,
  MoreHorizontal, X, Users,
} from "lucide-react";

import {useTranslation} from "react-i18next";

import {MowerStatus} from "./MowerStatus.tsx";
import {NotificationBell} from "./NotificationBell.tsx";
import {LanguageSwitcher} from "./LanguageSwitcher.tsx";
import {LiveStatusStrip} from "./LiveStatusStrip.tsx";
import {HardwareBackendBadge} from "./HardwareBackendBadge.tsx";
import {IOSInstallBanner} from "./IOSInstallBanner.tsx";
import {useIOSInstallPrompt} from "../hooks/useIOSInstallPrompt.ts";
import {useAutoNotifications} from "../hooks/useNotificationCenter.tsx";
import {useHighLevelStatus} from "../hooks/useHighLevelStatus.ts";
import {useEmergency} from "../hooks/useEmergency.ts";
import {useStatus} from "../hooks/useStatus.ts";
import {useHostUpdater} from "../hooks/useHostUpdater";
import {useIsMobile} from "../hooks/useIsMobile";
import {useThemeMode} from "../theme/ThemeContext.tsx";
import {BRAND_GRADIENT} from "../theme/colors.ts";
import {httpBase} from "../utils/apiHost.ts";
import {KEYFRAMES_CSS} from "./dashboard";
import "../concept/concept.css";

/**
 * Premium tech-garden shell shared by the whole app.
 *
 * Desktop -> 88px fixed side-rail on the left + the page content in a
 *            comfortable max-width column with a sticky top status strip.
 * Mobile   -> bottom-nav with a sliding lime pill + slim top header.
 *
 * All surfaces inherit the /concept tokens (data-concept scope on body).
 */

interface NavItem {
  key: string;            // path
  labelKey: string;       // i18n key
  shortLabelKey?: string; // for the bottom-nav
  icon: typeof Home;
  showInBottom?: boolean;
}

const NAV: NavItem[] = [
  {key: '/mowglinext',  labelKey: 'nav.home',        shortLabelKey: 'nav.home',      icon: Home,     showInBottom: true},
  {key: '/map',         labelKey: 'nav.map',                                          icon: MapIcon,  showInBottom: true},
  {key: '/schedule',    labelKey: 'nav.schedule',    shortLabelKey: 'nav.schedule',  icon: Calendar, showInBottom: true},
  {key: '/diagnostics', labelKey: 'nav.diagnostics', shortLabelKey: 'nav.diagShort', icon: Activity, showInBottom: true},
  {key: '/statistics',  labelKey: 'nav.stats',                                        icon: Compass,  showInBottom: false},
  {key: '/fleet',       labelKey: 'nav.fleet',                                        icon: Users,    showInBottom: false},
  {key: '/settings',    labelKey: 'nav.settings',                                     icon: Settings, showInBottom: false},
  {key: '/logs',        labelKey: 'nav.logs',                                         icon: Terminal, showInBottom: false},
  {key: '/onboarding',  labelKey: 'nav.onboarding', shortLabelKey: 'nav.setupShort',                                   icon: Rocket,   showInBottom: false},
];

// Title falls back to the nav label key where they coincide; statistics has a
// fuller title than its short nav label.
const PAGE_META: Record<string, {titleKey: string; subtitleKey?: string}> = {
  '/mowglinext':  {titleKey: 'nav.home',                 subtitleKey: 'pageMeta.home.subtitle'},
  '/map':         {titleKey: 'nav.map',                  subtitleKey: 'pageMeta.map.subtitle'},
  '/schedule':    {titleKey: 'nav.schedule',             subtitleKey: 'pageMeta.schedule.subtitle'},
  '/diagnostics': {titleKey: 'nav.diagnostics',          subtitleKey: 'pageMeta.diagnostics.subtitle'},
  '/statistics':  {titleKey: 'pageMeta.statistics.title', subtitleKey: 'pageMeta.statistics.subtitle'},
  '/fleet':       {titleKey: 'nav.fleet',                subtitleKey: 'pageMeta.fleet.subtitle'},
  '/settings':    {titleKey: 'nav.settings',             subtitleKey: 'pageMeta.settings.subtitle'},
  '/logs':        {titleKey: 'nav.logs',                 subtitleKey: 'pageMeta.logs.subtitle'},
  '/onboarding':  {titleKey: 'nav.onboarding'},
};

/**
 * Auto-notifications hook (BT-state derived push notifications). A leaf beside
 * the frame: telemetry must not re-render the shell and the page inside it, and
 * a mobile/desktop switch must not remount it (that would repeat an alert).
 */
function AutoNotifications() {
  const {highLevelStatus} = useHighLevelStatus();
  const emergency = useEmergency();
  const hwStatus = useStatus();
  useAutoNotifications({
    emergencyActive: highLevelStatus.emergency === true || emergency.active_emergency === true,
    emergencyLatched: emergency.latched_emergency ?? false,
    rainDetected: hwStatus.rain_detected ?? false,
    state: highLevelStatus.state_name,
  });
  return null;
}

export function AppShell() {
  return <><AutoNotifications/><ShellFrame/></>;
}

function ShellFrame() {
  const asyncHandler = useAsyncHandler();
  const {colors} = useThemeMode();
  const {t} = useTranslation();
  const navigate = useNavigate();
  const route = useMatches();
  const isMobile = useIsMobile();

  const currentPath = route.length > 1 ? route[1].pathname : '/mowglinext';
  const metaKeys = PAGE_META[currentPath];
  const meta = {
    title: metaKeys ? t(metaKeys.titleKey) : 'MowgliNext',
    subtitle: metaKeys?.subtitleKey ? t(metaKeys.subtitleKey) : undefined,
  };

  // Empty path -> dashboard. Without this `/` renders the shell with an
  // empty Outlet, which looks broken (the previous Root had this redirect
  // and we lost it in the AppShell rewrite).
  useEffect(() => {
    if (route.length === 1 && route[0].pathname === '/') {
      observeAsync(navigate({pathname: '/mowglinext'}, {replace: true}));
    }
  }, [route, navigate]);

  // Onboarding gate (kept from the previous Root)
  const [configChecked, setConfigChecked] = useState(false);
  useEffect(() => {
    if (configChecked) return;
    let active = true;
    observeAsync((async () => {
      try {
        const res = await fetch(`${httpBase()}/api/settings/status`);
        if (!active) return;
        if (!res.ok) throw new Error('Onboarding status unavailable');
        const data: unknown = await res.json();
        if (!active) return;
        if (!isJsonObject(data) || typeof data.onboarding_completed !== 'boolean') {
          throw new Error('Invalid onboarding status');
        }
        if (data.onboarding_completed === false && currentPath !== '/onboarding') {
          observeAsync(navigate({pathname: '/onboarding'}));
        }
      } catch (error) {
        if (active) console.error('Failed to check onboarding status', error);
      }
      if (active) setConfigChecked(true);
    })());
    return () => { active = false; };
  }, [configChecked, currentPath, navigate]);

  // Bottom-nav items: the primary destinations live in the bar; the rest are
  // reachable through a "More" overflow sheet so nothing is unreachable on mobile.
  const bottomItems = useMemo(() => NAV.filter(n => n.showInBottom), []);
  const overflowItems = useMemo(() => NAV.filter(n => !n.showInBottom), []);
  const [moreOpen, setMoreOpen] = useState(false);

  // iOS "Add to Home Screen" hint — only ever shows on iOS Safari outside
  // standalone mode, and stays dismissed for the session (sessionStorage).
  const {showPrompt: showInstallBanner, dismiss: dismissInstallBanner} = useIOSInstallPrompt();

  if (isMobile) {
    return (
      <div data-concept style={{
        display: 'flex', flexDirection: 'column',
        // The frame never scrolls; only main does. Unlike hidden, clip also
        // prevents focused selects from shifting this frame horizontally.
        height: '100%', background: colors.bgBase, overflow: 'clip',
      }}>
        <style>{KEYFRAMES_CSS}</style>
        <AuroraBackdrop/>
        <LiveStatusStrip/>

        <header style={{
          display: 'flex', flexWrap: 'wrap', alignItems: 'center', justifyContent: 'space-between',
          padding: '0 16px 6px',
          paddingTop: 'max(env(safe-area-inset-top, 0px), 6px)',
          minHeight: 56,
          background: 'rgba(2, 17, 13, 0.94)',
          borderBottom: `1px solid ${colors.borderSubtle}`,
          flexShrink: 0,
          position: 'relative', zIndex: 10,
        }}>
          <div>
            <div className="mn-display" style={{
              fontSize: 22, fontWeight: 400, color: colors.text,
              letterSpacing: '-0.01em', lineHeight: 1.1,
            }}>
              {meta.title}
            </div>
            {meta.subtitle && (
              <div style={{fontSize: 11, color: 'rgba(236, 255, 244, 0.42)', marginTop: 1}}>
                {meta.subtitle}
              </div>
            )}
          </div>
          <div style={{display: 'flex', alignItems: 'center', gap: 6}}>
            <LanguageSwitcher/>
            <NotificationBell/>
          </div>
          <div style={{width:'100%', display:'flex', flexWrap:'wrap', alignItems:'center', justifyContent:'space-between', gap:8, marginTop:4}}>
            <HardwareBackendBadge/>
            <MowerStatus/>
          </div>
        </header>

        {showInstallBanner && <IOSInstallBanner onDismiss={dismissInstallBanner}/>}

        <main style={{
          flex: 1, overflow: 'auto', minHeight: 0,
          padding: '12px 14px calc(110px + env(safe-area-inset-bottom, 0px))',
          position: 'relative', zIndex: 1,
        }}>
          <AnimatedOutlet currentPath={currentPath}/>
        </main>

        <MobileMoreSheet
          open={moreOpen}
          items={overflowItems}
          activePath={currentPath}
          onClose={() => setMoreOpen(false)}
          onNavigate={(k) => { setMoreOpen(false); observeAsync(navigate({pathname: k})); }}
        />

        <MobileBottomNav
          items={bottomItems}
          activePath={currentPath}
          onNavigate={asyncHandler((k) => navigate({pathname: k}))}
          onMore={() => setMoreOpen(true)}
          moreActive={overflowItems.some(n => n.key === currentPath) || moreOpen}
        />
      </div>
    );
  }

  // ─── Desktop ───
  return (
    <div data-concept style={{
      display: 'flex',
      height: '100%', minHeight: '100%', overflow: 'hidden',
      background: colors.bgBase,
      position: 'relative',
    }}>
      <style>{KEYFRAMES_CSS}</style>
      <AuroraBackdrop/>

      <DesktopSideRail
        items={NAV}
        activePath={currentPath}
        onNavigate={asyncHandler((k) => navigate({pathname: k}))}
      />

      <div style={{
        flex: 1, minWidth: 0, height: '100%',
        display: 'flex', flexDirection: 'column',
        marginLeft: 88,
        position: 'relative', zIndex: 1,
      }}>
        <LiveStatusStrip/>
        <header style={{
          display: 'flex', alignItems: 'center', justifyContent: 'space-between',
          padding: '18px 32px',
          background: 'rgba(2, 17, 13, 0.94)',
          borderBottom: `1px solid ${colors.borderSubtle}`,
          position: 'sticky', top: 0, zIndex: 30, overflow: 'visible',
        }}>
          <div>
            <div className="mn-display" style={{
              fontSize: 28, fontWeight: 400, color: colors.text,
              letterSpacing: '-0.015em', lineHeight: 1.05,
            }}>
              {meta.title}
            </div>
            {meta.subtitle && (
              <div style={{fontSize: 12, color: 'rgba(236, 255, 244, 0.42)', marginTop: 2}}>
                {meta.subtitle}
              </div>
            )}
          </div>
          <div style={{display: 'flex', alignItems: 'center', gap: 12}}>
            <HardwareBackendBadge/>
            <LanguageSwitcher/>
            <NotificationBell/>
            <MowerStatus/>
          </div>
        </header>
        <main style={{flex: 1, overflow: 'auto', minHeight: 0, padding: '24px 32px 48px'}}>
          <AnimatedOutlet currentPath={currentPath}/>
        </main>
      </div>
    </div>
  );
}

// ─────────────────────────────────────────────────────────────────────
// Sub-shells
// ─────────────────────────────────────────────────────────────────────

function AuroraBackdrop() {
  return (
    <div aria-hidden style={{
      position: 'fixed', inset: -100, pointerEvents: 'none',
      background:
        "radial-gradient(circle at 18% 14%, rgba(69, 214, 232, 0.18) 0%, transparent 38%)," +
        "radial-gradient(circle at 80% 80%, rgba(124, 255, 178, 0.22) 0%, transparent 42%)," +
        "radial-gradient(circle at 50% 50%, rgba(107, 127, 255, 0.05) 0%, transparent 65%)",
      filter: 'blur(8px)', zIndex: 0,
    }}/>
  );
}

function AnimatedOutlet({currentPath}: {currentPath: string}) {
  // Snapshot the outlet ELEMENT here instead of rendering a live <Outlet/>.
  // AnimatePresence (mode="wait") keeps the outgoing motion.div mounted while
  // it fades out; a live <Outlet/> inside it subscribes to router context and
  // re-renders the exiting div with the NEW route's content — a redirect
  // during initial load then leaves the page blank or stuck mid-fade. With
  // useOutlet() the element is captured per render/location, so the cached
  // exiting div keeps the OLD page and the freshly keyed div gets the new one.
  const outlet = useOutlet();
  // Scrolling pages must grow with their content so main's bottom padding
  // follows the final control instead of sitting behind overflowing children.
  // Map needs a definite height. Logs flex to fill the viewport but may grow
  // on short screens, keeping main's bottom clearance after the final control.
  const fillViewport = currentPath === '/map';
  const isLogs = currentPath === '/logs';
  return (
    <AnimatePresence mode="wait">
      <motion.div
        key={currentPath}
        initial={{opacity: 0, y: 10}}
        animate={{opacity: 1, y: 0}}
        exit={{opacity: 0, y: -6}}
        transition={{duration: 0.28, ease: [0.2, 0.7, 0.2, 1]}}
        style={{minHeight: '100%', height: fillViewport ? '100%' : undefined,
          display: isLogs ? 'flex' : undefined, flexDirection: isLogs ? 'column' : undefined}}
      >
        {outlet}
      </motion.div>
    </AnimatePresence>
  );
}

// ─── Side-rail ───
interface RailProps {
  items: NavItem[];
  activePath: string;
  onNavigate: (k: string) => void;
  onMore?: () => void;
  moreActive?: boolean;
}

function DesktopSideRail({items, activePath, onNavigate}: RailProps) {
  const {t} = useTranslation();
  const navigate = useNavigate();
  return (
    <aside style={{
      position: 'fixed', top: 0, bottom: 0, left: 0, width: 88,
      display: 'flex', flexDirection: 'column',
      paddingTop: 24, paddingBottom: 24,
      background: 'linear-gradient(180deg, rgba(2, 17, 13, 0.92), rgba(2, 17, 13, 0.84))',
      borderRight: '1px solid rgba(236, 255, 244, 0.07)',
      zIndex: 40,
    }}>
      <div style={{
        display: 'flex', flexDirection: 'column', alignItems: 'center', gap: 6,
        marginBottom: 24,
      }}>
        <div style={{
          width: 44, height: 44, borderRadius: 14,
          background: BRAND_GRADIENT,
          color: '#02110D',
          display: 'flex', alignItems: 'center', justifyContent: 'center',
          fontFamily: 'Satoshi', fontWeight: 900, fontSize: 22, lineHeight: 1,
          boxShadow: '0 10px 24px -8px rgba(124, 255, 178, 0.5)',
        }}>
          m
        </div>
        <div style={{
          fontSize: 9, color: 'rgba(236, 255, 244, 0.42)',
          letterSpacing: '0.18em', textTransform: 'uppercase', fontWeight: 700,
        }}>
          Mowgli
        </div>
      </div>

      <LayoutGroup>
        <nav style={{display: 'flex', flexDirection: 'column', gap: 4, padding: '0 12px', flex: 1, overflowY: 'auto'}}>
          {items.map(({key, labelKey, shortLabelKey, icon: Icon}) => {
            const isActive = key === activePath;
            return (
              <button
                key={key}
                onClick={() => onNavigate(key)}
                aria-label={t(labelKey)}
                aria-current={isActive ? 'page' : undefined}
                style={{
                  position: 'relative',
                  display: 'flex', flexDirection: 'column',
                  alignItems: 'center', justifyContent: 'center', gap: 4,
                  padding: '12px 4px 10px',
                  borderRadius: 14,
                  background: 'transparent',
                  border: 'none', cursor: 'pointer',
                  color: isActive ? '#02110D' : 'rgba(236, 255, 244, 0.62)',
                  fontSize: 9, fontWeight: 700,
                  letterSpacing: '0.06em', textTransform: 'uppercase',
                  zIndex: 1,
                  transition: 'color 0.15s',
                }}
              >
                {isActive && (
                  <motion.span
                    layoutId="app-rail-pill"
                    style={{
                      position: 'absolute', inset: 0,
                      background: BRAND_GRADIENT,
                      borderRadius: 14,
                      boxShadow: '0 12px 26px -6px rgba(124, 255, 178, 0.5), inset 0 1px 0 rgba(255, 255, 255, 0.32)',
                      zIndex: -1,
                    }}
                    transition={{type: 'spring', stiffness: 380, damping: 32}}
                  />
                )}
                <Icon size={18} strokeWidth={isActive ? 2.4 : 2}/>
                <span title={t(labelKey)} style={{maxWidth: "100%", overflow: "hidden", textOverflow: "ellipsis", whiteSpace: "nowrap"}}>{t(shortLabelKey ?? labelKey)}</span>
              </button>
            );
          })}
        </nav>
      </LayoutGroup>
      <RunningVersionSummary onClick={() => void navigate('/settings?section=updates')}/>
    </aside>
  );
}

// The footer describes the verified running release, never the update target.
function RunningVersionSummary({onClick, mobile = false}: {onClick: () => void; mobile?: boolean}) {
  const {t} = useTranslation();
  const {data, error} = useHostUpdater();
  const active = data?.state.active;
  const matched = !error && data?.runtime?.identity === 'matched' && active;
  const version = matched ? (active.source.track === 'stable' ? active.release_tag || active.id : active.revision.slice(0, 8))
    : t(!error && ['mixed', 'custom', 'drifted'].includes(data?.runtime?.identity ?? '') ? 'hostUpdater.summaryCustom' : 'hostUpdater.summaryUnknown');
  const track = matched ? (active.source.track === 'custom' ? active.source.branch : t(`hostUpdater.tracks.${active.source.track}`)) : t('hostUpdater.installed');
  const description = t('hostUpdater.runningSummary', {version, track});
  return <button data-testid="running-version-summary" onClick={onClick} aria-label={description} title={description} style={{
    display:'flex', flexDirection:mobile ? 'row' : 'column', alignItems:'center', justifyContent:'center', gap:5,
    margin:mobile ? 0 : '12px 8px 0', padding:'12px 2px', minHeight:48, gridColumn:'1 / -1',
    background:'transparent', border:'none', borderTop:'1px solid rgba(236,255,244,0.1)',
    color:'#7CFFB2', cursor:'pointer', minWidth:0,
  }}><span style={{fontSize:12, fontWeight:700}}>{version}</span><span style={{fontSize:10, color:'rgba(236,255,244,0.75)', maxWidth:'100%', whiteSpace:'nowrap', overflow:'hidden', textOverflow:'ellipsis'}}>{track}</span></button>;
}

// ─── Mobile bottom nav ───
const bottomNavBtnStyle = (isActive: boolean): React.CSSProperties => ({
  position: 'relative',
  display: 'flex', flexDirection: 'column',
  alignItems: 'center', justifyContent: 'center', gap: 2,
  padding: '10px 4px 8px',
  borderRadius: 999,
  background: 'transparent', border: 'none', cursor: 'pointer',
  color: isActive ? '#02110D' : 'rgba(236, 255, 244, 0.66)',
  fontSize: 10, fontWeight: 600,
  letterSpacing: '0.02em',
  zIndex: 1,
  transition: 'color 0.15s',
});

const bottomNavPill = (
  <motion.span
    layoutId="app-bottom-pill"
    style={{
      position: 'absolute', inset: 0,
      background: BRAND_GRADIENT,
      borderRadius: 999,
      boxShadow: '0 6px 20px -6px rgba(124, 255, 178, 0.55), inset 0 1px 0 rgba(255, 255, 255, 0.3)',
      zIndex: -1,
    }}
    transition={{type: 'spring', stiffness: 380, damping: 32}}
  />
);

function MobileBottomNav({items, activePath, onNavigate, onMore, moreActive}: RailProps) {
  const {t} = useTranslation();
  const {displayMode} = useThemeMode();
  const columns = items.length + (onMore ? 1 : 0);
  return (
    <nav style={{
      position: 'fixed', left: 0, right: 0, bottom: 0,
      paddingBottom: 'calc(env(safe-area-inset-bottom, 0px) + 10px)',
      paddingTop: 10,
      paddingLeft: 14, paddingRight: 14,
      background: 'linear-gradient(180deg, rgba(2, 17, 13, 0) 0%, rgba(2, 17, 13, 0.85) 30%, rgba(2, 17, 13, 0.97) 100%)',
      backdropFilter: displayMode === 'visual' ? 'blur(22px) saturate(140%)' : undefined,
      WebkitBackdropFilter: displayMode === 'visual' ? 'blur(22px) saturate(140%)' : undefined,
      zIndex: 50,
    }}>
      <LayoutGroup>
        <div style={{
          display: 'grid',
          gridTemplateColumns: `repeat(${columns}, 1fr)`,
          gap: 2, padding: 6,
          background: 'rgba(255, 255, 255, 0.04)',
          border: '1px solid rgba(236, 255, 244, 0.08)',
          borderRadius: 999,
          backdropFilter: displayMode === 'visual' ? 'blur(28px)' : undefined,
          WebkitBackdropFilter: displayMode === 'visual' ? 'blur(28px)' : undefined,
        }}>
          {items.map(({key, labelKey, shortLabelKey, icon: Icon}) => {
            const isActive = key === activePath;
            return (
              <button key={key} onClick={() => onNavigate(key)} aria-label={t(labelKey)} style={bottomNavBtnStyle(isActive)}>
                {isActive && bottomNavPill}
                <Icon size={18} strokeWidth={isActive ? 2.4 : 2}/>
                <span>{t(shortLabelKey ?? labelKey)}</span>
              </button>
            );
          })}
          {onMore && (
            <button onClick={onMore} aria-label={t('nav.more')} style={bottomNavBtnStyle(!!moreActive)}>
              {moreActive && bottomNavPill}
              <MoreHorizontal size={18} strokeWidth={moreActive ? 2.4 : 2}/>
              <span>{t('nav.more')}</span>
            </button>
          )}
        </div>
      </LayoutGroup>
    </nav>
  );
}

// ─── Mobile "More" overflow sheet ───
interface MoreSheetProps {
  open: boolean;
  items: NavItem[];
  activePath: string;
  onClose: () => void;
  onNavigate: (k: string) => void;
}

function MobileMoreSheet({open, items, activePath, onClose, onNavigate}: MoreSheetProps) {
  const {t} = useTranslation();
  const navigate = useNavigate();
  const {displayMode} = useThemeMode();

  const dialogRef = useRef<HTMLDialogElement>(null);
  // Native modal dialogs move/contain focus, make the rest of the document
  // inert, and restore the opener when closed (including on navigation).
  useLayoutEffect(() => {
    const dialog = dialogRef.current;
    if (!dialog) return;
    if (open) dialog.showModal();
    else dialog.close();
    return () => { dialog.close(); };
  }, [open]);

  return (
    <dialog
      ref={dialogRef}
      aria-label={t('nav.more')}
      onCancel={e => { e.preventDefault(); onClose(); }}
      onKeyDown={e => {
        if (e.key !== 'Tab') return;
        const buttons = e.currentTarget.querySelectorAll<HTMLButtonElement>('button:not(:disabled)');
        const first = buttons[0], last = buttons[buttons.length - 1];
        if (e.shiftKey && document.activeElement === first) {
          e.preventDefault();
          last?.focus();
        } else if (!e.shiftKey && document.activeElement === last) {
          e.preventDefault();
          first?.focus();
        }
      }}
      style={{position: 'fixed', inset: 0, margin: 0, padding: 0, border: 'none', width: '100%', height: '100%', maxWidth: 'none', maxHeight: 'none', background: 'transparent'}}
    >
    <AnimatePresence>
      {open && (
        <>
          <motion.div
            initial={{opacity: 0}} animate={{opacity: 1}} exit={{opacity: 0}}
            onClick={onClose}
            style={{position: 'fixed', inset: 0, background: 'rgba(2, 17, 13, 0.6)', zIndex: 60}}
          />
          <motion.div
            initial={{y: '100%'}} animate={{y: 0}} exit={{y: '100%'}}
            transition={{type: 'spring', stiffness: 420, damping: 38}}
            style={{
              position: 'fixed', left: 0, right: 0, bottom: 0, zIndex: 61,
              padding: '14px 14px calc(env(safe-area-inset-bottom, 0px) + 18px)',
              background: 'rgba(6, 24, 18, 0.97)',
              backdropFilter: displayMode === 'visual' ? 'blur(24px) saturate(140%)' : undefined,
              WebkitBackdropFilter: displayMode === 'visual' ? 'blur(24px) saturate(140%)' : undefined,
              borderTop: '1px solid rgba(236, 255, 244, 0.1)',
              borderRadius: '20px 20px 0 0',
            }}
          >
            <div style={{display: 'flex', alignItems: 'center', justifyContent: 'space-between', marginBottom: 12}}>
              <span style={{fontSize: 13, fontWeight: 600, color: 'rgba(236, 255, 244, 0.66)'}}>{t('nav.more')}</span>
              <button autoFocus onClick={onClose} aria-label={t('nav.close')} style={{
                background: 'transparent', border: 'none', cursor: 'pointer', color: 'rgba(236, 255, 244, 0.66)',
                display: 'flex', padding: 4,
              }}>
                <X size={20}/>
              </button>
            </div>
            <div style={{display: 'grid', gridTemplateColumns: 'repeat(2, 1fr)', gap: 10}}>
              {items.map(({key, labelKey, shortLabelKey, icon: Icon}) => {
                const isActive = key === activePath;
                return (
                  <button key={key} onClick={() => onNavigate(key)} style={{
                    display: 'flex', alignItems: 'center', gap: 12,
                    padding: '14px 16px', borderRadius: 14, cursor: 'pointer',
                    background: isActive ? 'rgba(124, 255, 178, 0.14)' : 'rgba(255, 255, 255, 0.04)',
                    border: `1px solid ${isActive ? 'rgba(124, 255, 178, 0.4)' : 'rgba(236, 255, 244, 0.08)'}`,
                    color: isActive ? '#7CFFB2' : 'rgba(236, 255, 244, 0.82)',
                    fontSize: 14, fontWeight: 600,
                  }}>
                    <Icon size={20}/>
                    <span title={t(labelKey)} style={{maxWidth: "100%", overflow: "hidden", textOverflow: "ellipsis", whiteSpace: "nowrap"}}>{t(shortLabelKey ?? labelKey)}</span>
                  </button>
                );
              })}
              <RunningVersionSummary mobile onClick={() => { onClose(); void navigate('/settings?section=updates'); }}/>

            </div>
          </motion.div>
        </>
      )}
    </AnimatePresence>
    </dialog>
  );
}

export default AppShell;

// Type alias for callers that previously imported Root.
export {AppShell as Root};
export type {ReactNode};
