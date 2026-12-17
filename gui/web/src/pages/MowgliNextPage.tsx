import {hasEmergency, emergencyIsKnown, emergencyClearanceUnverified} from '../utils/statusTelemetry';
import {useAsyncHandler} from "../hooks/useAsyncHandler";
import {useBladeTelemetry} from "../hooks/useBladeTelemetry";
import {motorDisplayValue} from "../utils/motorTelemetry";
import {StatusMowerIllustration} from "../components/dashboard/StatusMowerIllustration";
import "../components/dashboard/healthCard.css";
import {liveAreaLabel} from "../utils/areaLabel.ts";
import type {ReactNode} from "react";
import {useMemo, useRef, useState} from "react";
import {App, Button} from "antd";
import {motion} from "framer-motion";
import {useNavigate} from "react-router-dom";
import {useTranslation} from "react-i18next";
import type {TFunction} from "i18next";
import {Sparkles, ChevronRight, Wifi, Droplets, Thermometer} from "lucide-react";

import {useIsMobile} from "../hooks/useIsMobile";
import {useHighLevelStatus} from "../hooks/useHighLevelStatus.ts";
import {useCoverageSession} from "../hooks/useCoverageSession.ts";
import {usePower} from "../hooks/usePower.ts";
import {useStatus} from "../hooks/useStatus.ts";
import {BladeDirectionDisplay} from "../components/BladeDirectionDisplay.tsx";
import {useGnssStatus} from "../hooks/useGnssStatus.ts";
import {useEmergency} from "../hooks/useEmergency.ts";
import {useSettings} from "../hooks/useSettings.ts";
import {useDiagnosticsSnapshot} from "../hooks/useDiagnosticsSnapshot.ts";
import {useMowingMap} from "../hooks/useMowingMap.ts";
import {useMowProgress} from "../hooks/useMowProgress.ts";
import {useFusionOdom} from "../hooks/useFusionOdom.ts";
import {rasterizeMowProgress} from "../utils/mowProgress.ts";
import {useMowerAction} from "../components/MowerActions.tsx";
import {computeBatteryPercent, hasBatteryReading} from "../utils/battery.ts";
import {deriveGpsStatus} from "../utils/gpsStatus.ts";
import {deriveIsMoving, isSessionActive} from "../utils/mowerMotion.ts";
import {dashboardActivity} from "../utils/dashboardActivity";
import {deriveChargeHold} from "../utils/chargeHold.ts";

import {GlassCard} from "../concept/components/GlassCard.tsx";
import {BatteryRing} from "../concept/components/BatteryRing.tsx";
import {StatusOrb} from "../concept/components/StatusOrb.tsx";
import {ActionCluster, type ChargeHold} from "../concept/components/ActionCluster.tsx";
import {LiveMapMini} from "../concept/components/LiveMapMini.tsx";
import type {MiniArea, MiniProgress} from "../concept/components/LiveMapMini.tsx";
import {ProgressRibbon} from "../concept/components/ProgressRibbon.tsx";
import {SoilWetBanner} from "../components/dashboard/SoilWetBanner.tsx";
import {DigEscalationBanner} from "../components/dashboard/DigEscalationBanner.tsx";
import {StopReasonBanner} from "../components/dashboard/StopReasonBanner.tsx";
import {isCoverageScanPaused} from "../components/dashboard/scanPaused.ts";
import {WeatherChip} from "../concept/components/WeatherChip.tsx";
import {useWeather} from "../hooks/useWeather.ts";
import {useHardwareBackend} from "../hooks/useHardwareBackend.ts";
import {
  formatMavrosBoardIdentity,
  formatMavrosFirmwareVersion,
  mavrosAutopilotName,
  useMavrosInfo,
} from "../hooks/useMavrosInfo.ts";
import {NoiseTexture} from "../concept/components/NoiseTexture.tsx";
import {staggerParent, riseFade, popIn, springSnap} from "../concept/motion.ts";

/**
 * Real-data Dashboard, rebuilt on top of the /concept components.
 *
 * Mobile -> single column; Desktop -> 1.2fr / 1fr layout (hero left,
 * live map + stats right). The page itself sits inside AppShell which
 * provides the side-rail + header chrome.
 */

function useMowerData(backend?: string) {
  const {t} = useTranslation();
  const {highLevelStatus} = useHighLevelStatus();
  const coverageSession = useCoverageSession();
  const power = usePower();
  const status = useStatus();
  const blade = useBladeTelemetry(backend);
  const gnss = useGnssStatus();
  const emergency = useEmergency();
  const {settings} = useSettings();
  const areaMap = useMowingMap();

  const isCharging = highLevelStatus.is_charging ?? status.is_charging ?? false;
  const isEmergency = hasEmergency(emergency, highLevelStatus);
  const commandEmergency = highLevelStatus.emergency ?? emergency.active_emergency ?? false;
  const batteryPercent = computeBatteryPercent(
    highLevelStatus.battery_percent, power.v_battery, settings,
  );
  const gpsStatus = deriveGpsStatus(gnss);

  const stateName = isEmergency ? "EMERGENCY" : highLevelStatus.state_name ?? (
    isCharging ? "CHARGING" : ""
  );

  // Motion is derived from the NUMERIC high-level state, which status_nodes.cpp
  // publishes reliably every tick (2=AUTONOMOUS, 3=RECORDING, 4=MANUAL_MOWING).
  // The old string allowlist omitted state=2 substates (PLANNING,
  // OBSTACLE_BACKOFF, DYNAMIC_OBSTACLE_CLEARED, AREA_UNREACHABLE) and carried a
  // phantom SKIP_STRIP, so every planning/backoff phase read as "idle" mid-mow.
  const stateNum = highLevelStatus.state ?? -1;
  const scanPaused = isCoverageScanPaused(highLevelStatus);
  const isMoving = deriveIsMoving(stateNum, isCharging);

  return {
    state: stateName,
    statusKnown: (highLevelStatus.state !== undefined && highLevelStatus.state !== 0) || isEmergency || isCharging,
    emergencyKnown: emergencyIsKnown(emergency, highLevelStatus),
    clearanceUnverified: emergencyClearanceUnverified(emergency, highLevelStatus),
    battery: batteryPercent,
    batteryKnown: (hasBatteryReading(power.v_battery) && Number.isFinite(batteryPercent)),
    charging: isCharging,
    // The charging/contact bit is also true on a full docked mower. The BT's
    // IDLE_DOCKED name can follow a failed return, so it is not dock evidence.
    docked: power.charger_enabled ?? status.is_charging ?? highLevelStatus.is_charging,
    settings,
    emergency: isEmergency,
    commandEmergency,
    commandState: highLevelStatus.state_name ?? (commandEmergency ? "EMERGENCY" : isCharging ? "CHARGING" : "IDLE_DOCKED"),
    gps: gpsStatus.percent,
    gpsLabel: gpsStatus.label,
    vBattery: power.v_battery ?? NaN,
    // Battery charge current (shown while docked/charging) vs. blade motor
    // current (shown on the Blades tile) are DIFFERENT signals — keep them
    // separate so the Blades tile doesn't read the charger.
    current: typeof power.charge_current === "number" && Number.isFinite(power.charge_current)
      ? power.charge_current : undefined,
    bladeCurrent: blade.current,
    rpm: blade.rpm,
    escTemp: blade.escTemp,
    motorTemp: blade.motorTemp,
    rain: status.rain_detected ?? false,
    rainKnown: status.rain_detected !== undefined,
    isMoving,
    activity: dashboardActivity(highLevelStatus),
    scanPaused,
    stopReason: highLevelStatus.stop_reason ?? "",
    sessionActive: isSessionActive(stateNum),
    stopDetail: highLevelStatus.stop_detail ?? "",
    toolWidth: settings?.tool_width as number | undefined,
    batteryFullPercent: (settings?.battery_full_percent as number | undefined) ?? 95,
    batteryManualResumePercent: (settings?.battery_manual_resume_percent as number | undefined) ?? 30,
    batteryLowPercent: (settings?.battery_low_percent as number | undefined) ?? 20,
    coverageSessionActive: coverageSession.session_active ?? false,
    currentAreaIndex: highLevelStatus.current_area ?? null,
    currentArea: highLevelStatus.current_area != null
      ? liveAreaLabel(t, areaMap, highLevelStatus.current_area)
      : undefined,
    // Firmware <-> image compatibility (from the hardware_bridge handshake).
    // null until the first Status arrives, so the health card stays quiet
    // rather than flashing a false "incompatible" on load.
    firmwareCompatible: status.firmware_compatible ?? null,
    firmwareVersion: status.firmware_version ?? "",
  };
}

export const MowgliNextPage = () => {
  const asyncHandler = useAsyncHandler();
  const actionInFlight = useRef(false);
  const [actionPending, setActionPending] = useState(false);
  const {t} = useTranslation();
  const isMobile = useIsMobile();
  const navigate = useNavigate();
  const {modal, notification} = App.useApp();
  const mowerAction = useMowerAction();
  const hardware = useHardwareBackend();
  const data = useMowerData(hardware.loading ? undefined : hardware.backend);
  const mavros = useMavrosInfo(!hardware.loading && hardware.backend === "mavros");
  const {snapshot} = useDiagnosticsSnapshot();
  const map = useMowingMap();

  const coverage = snapshot?.coverage ?? [];
  // Show the area the robot is ACTUALLY mowing, not always area 0 — otherwise
  // the progress bar / ETA report area 0's grid while it mows area 2.
  const activeArea = coverage.find(c => c.area_index === data.currentAreaIndex);
  const todayMowedM2 = activeArea ? activeArea.mowed_cells : 0;
  const totalArea = activeArea ? activeArea.total_cells : 0;
  const coveragePct = totalArea > 0 ? todayMowedM2 / totalArea : 0;

  // ── Normalised garden view (ALL areas + robot + mow progress) ──
  //
  // Build ONE bbox over every recorded area's outer ring, then map areas,
  // holes, the robot and the mow-progress grid through the SAME transform so
  // they overlay coherently. Was previously working_area[0] only, which made a
  // multi-area field render just the first zone on the dashboard.
  // Rebuilt only when the map changes; the robot moves on top of it (LiveMapCard).
  const garden = useMemo(() => {
    const workingAreas = map.working_area ?? [];
    const validAreas = workingAreas.filter(a => (a.area?.points?.length ?? 0) >= 3);
    const dock = typeof map.dock_x === "number" && Number.isFinite(map.dock_x)
      && typeof map.dock_y === "number" && Number.isFinite(map.dock_y)
      ? {x: map.dock_x, y: map.dock_y} : undefined;
    const bbox = (() => {
      let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
      validAreas.forEach(a => (a.area?.points ?? []).forEach(p => {
        const x = p.x ?? 0, y = p.y ?? 0;
        if (x < x0) x0 = x;
        if (y < y0) y0 = y;
        if (x > x1) x1 = x;
        if (y > y1) y1 = y;
      }));
      if (!isFinite(x0)) return null;
      // Docks can sit outside the mowing polygons. Expand the shared bounds
      // instead of clipping the marker or clamping it to a false position.
      if (dock) {
        x0 = Math.min(x0, dock.x); x1 = Math.max(x1, dock.x);
        y0 = Math.min(y0, dock.y); y1 = Math.max(y1, dock.y);
      }
      return {x0, y0, dx: (x1 - x0) || 1, dy: (y1 - y0) || 1};
    })();
    // Map frame -> unit square with a 10 % inset (matches the old look). Non-
    // uniform per-axis scale — the robot dot, area rings and mow-progress raster
    // all ride the same distortion, so they stay aligned.
    const norm = (x: number, y: number): {x: number; y: number} => bbox
      ? {x: (x - bbox.x0) / bbox.dx * 0.8 + 0.1, y: 1 - ((y - bbox.y0) / bbox.dy * 0.8 + 0.1)}
      : {x: 0.5, y: 0.5};

    const polygons: MiniArea[] = bbox ? validAreas.map(a => ({
      outer: (a.area?.points ?? []).map(p => norm(p.x ?? 0, p.y ?? 0)),
      holes: (a.obstacles ?? [])
        .filter(h => (h.points?.length ?? 0) >= 3)
        .map(h => (h.points ?? []).map(p => norm(p.x ?? 0, p.y ?? 0))),
    })) : [];

    return {polygons, bbox, norm, dock: dock && bbox ? norm(dock.x, dock.y) : undefined};
  }, [map]);
  const {bbox, norm} = garden;

  // Real mowed-cell overlay: same OccupancyGrid MapPage renders, rasterised
  // once per grid message (throttled to ~1 Hz) and placed in the same unit
  // space. The raster (heavy) is memoised on grid identity; the unit-rect math
  // (cheap) re-runs when the bbox moves.
  const mowGrid = useMowProgress();
  const raster = useMemo(() => rasterizeMowProgress(mowGrid), [mowGrid]);
  const progress = useMemo((): MiniProgress | null => {
    if (!raster || !bbox) return null;
    const gW = raster.width * raster.resolution;
    const gH = raster.height * raster.resolution;
    const left = norm(raster.originX, 0).x;
    const right = norm(raster.originX + gW, 0).x;
    const top = norm(0, raster.originY + gH).y;   // max map-y -> smaller unit-y
    const bottom = norm(0, raster.originY).y;
    return {url: raster.dataUrl, x: left, y: top, w: right - left, h: bottom - top};
  }, [raster, bbox, norm]);

  const phase: "idle" | "playing" | "returning" | "alert" =
    data.commandEmergency ? "alert" :
    data.activity === "returning" ? "returning" :
    data.isMoving ? "playing" : "idle";
  const chargeHold: ChargeHold | undefined = deriveChargeHold(
    data.commandState, data.battery, data.batteryManualResumePercent, data.batteryLowPercent,
    data.batteryFullPercent, data.coverageSessionActive,
  );
  const isResumingMowing = data.commandState === "RESUMING_UNDOCKING";

  // ── ETA estimate ──
  //
  // A rough cutting-only estimate for the exact current area's summary.
  // No nominal speed/width fallback: missing measurements cannot establish ETA.
  // The summary API counts the map server's fixed 5 cm cells.
  const remainingCells = Math.max(0, totalArea - todayMowedM2);
  const remainingM2 = remainingCells * 0.05 * 0.05;
  const withEstimate = (text: (minutes: number) => ReactNode) => (
    <CuttingEstimate remainingM2={remainingM2} toolWidthM={data.toolWidth} text={text}
                     active={data.activity === "mowing" && data.isMoving && !data.scanPaused && !data.emergency}/>
  );
  const activityLabel = data.activity ? t(`mowgliNextPage.activity.${data.activity}`) : undefined;

  // Headline mirrors the subline's branch order: SCAN_PAUSED gets the operator
  // explanation first while the mission remains active; otherwise a moving mower
  // gets its ETA/mowing copy instead of falling through to the idle text.
  const headline = data.clearanceUnverified
    ? t("telemetry.emergencyClearanceUnverified")
    : !data.statusKnown && !data.emergency
    ? t("telemetry.statusUnknown")
    : data.emergency
    ? t('mowgliNextPage.emergencyStop')
    : data.scanPaused
    ? <>{t('mowgliNextPage.headlineScanPausedPrefix')}<em style={{fontStyle: 'italic', color: 'var(--amber, #FFB84D)'}}>{t('mowgliNextPage.headlineScanPausedEmphasis')}</em>{t('mowgliNextPage.headlineScanPausedSuffix')}</>
    : isResumingMowing
      ? t('mowgliNextPage.headlineResumingMowing')
    : data.isMoving
      ? withEstimate(minutes => minutes > 0
        ? t('mowgliNextPage.cuttingEstimate', {value: minutes})
        : activityLabel)
    : chargeHold
      ? <>{t('mowgliNextPage.headlineMowingPausedPrefix')}<span style={{
          background: 'var(--grad-primary, linear-gradient(135deg, #7CFFB2, #2BAA66))',
          WebkitBackgroundClip: 'text', backgroundClip: 'text',
          WebkitTextFillColor: 'transparent', color: 'transparent',
        }}>{(data.batteryKnown ? t('mowgliNextPage.headlinePercent', {value: Math.round(data.battery)}) : '—')}</span></>
    : data.charging
      ? <>{t('mowgliNextPage.headlineChargingPrefix')}<span style={{
          background: 'var(--grad-primary, linear-gradient(135deg, #7CFFB2, #2BAA66))',
          WebkitBackgroundClip: 'text', backgroundClip: 'text',
          WebkitTextFillColor: 'transparent', color: 'transparent',
        }}>{(data.batteryKnown ? t('mowgliNextPage.headlinePercent', {value: Math.round(data.battery)}) : '—')}</span></>
      : <>{t('mowgliNextPage.headlineIdlePrefix')}<em style={{fontStyle: 'italic', color: 'var(--lime, #7CFFB2)'}}>{t('mowgliNextPage.headlineIdleEmphasis')}</em>{t('mowgliNextPage.headlineIdleSuffix')}</>;

  const subline = data.clearanceUnverified
    ? t("telemetry.emergencyClearanceUnverified")
    : !data.statusKnown && !data.emergency
    ? t("telemetry.statusUnknown")
    : data.emergency
    ? t('mowgliNextPage.sublineEmergency')
    : data.scanPaused
    ? t('mowgliNextPage.sublineScanPaused')
    : isResumingMowing
      ? t('mowgliNextPage.sublineResumingMowing')
    : data.isMoving
      ? withEstimate(minutes => minutes > 0
        ? t('mowgliNextPage.cuttingEstimateScope', {area: data.currentArea ?? t('mowgliNextPage.activeZone')})
        : t('mowgliNextPage.activityDetail', {activity: activityLabel, area: data.currentArea ?? t('mowgliNextPage.activeZone')}))
      : chargeHold
        ? chargeHold.autoResume
          ? t('mowgliNextPage.sublineChargeHold')
          : t('mowgliNextPage.sublineManualChargeHold')
        : data.charging
      ? t('mowgliNextPage.sublineCharging', {current: data.current?.toFixed(1) ?? '—'})
      : t('mowgliNextPage.sublineIdle');

  // The hero "stop" affordance latches the firmware EMERGENCY — this is the
  // real e-stop, not a soft pause. Gate it behind an explicit confirm so a
  // mistap can't latch the safety system. The dispatched command is unchanged.
  const fireEmergency = mowerAction("emergency", {Emergency: 1});
  const confirmEmergency = () => {
    modal.confirm({
      title: t('mowgliNextPage.emergencyStop'),
      content: t('mowgliNextPage.emergencyConfirmBody'),
      okText: t('mowgliNextPage.emergencyStop'),
      okType: "danger",
      cancelText: t('mowgliNextPage.cancel'),
      onOk: () => fireEmergency(),
    });
  };

  // One lock for every normal Home command, including a banner flow that
  // awaits operator acknowledgement and multiple service responses.
  const runCommand = async (fn: () => Promise<unknown>) => {
    // The ref also blocks a second click before React commits disabled controls.
    // Emergency stop uses its independent confirmation/request path above.
    if (actionInFlight.current) return;
    actionInFlight.current = true;
    setActionPending(true);
    try {
      await fn();
    } finally {
      actionInFlight.current = false;
      setActionPending(false);
    }
  };

  // ActionCluster uses plain onClick callbacks. The banner keeps its own
  // AsyncButton error feedback while sharing runCommand's pending lifetime.
  const withFeedback = (fn: () => Promise<unknown>) => async () => {
    try {
      await runCommand(fn);
    } catch (e: unknown) {
      notification.error({
        message: t('mowgliNextPage.actionFailed'),
        description: e instanceof Error ? e.message : undefined,
      });
    }
  };

  const actions = {
    onStart: withFeedback(mowerAction("high_level_control", {Command: 1})),
    // Pause = STOP (COMMAND_STOP=8 → StopHoldSequence: mower off, halt in place,
    // Nav2 left up so the mission can resume via START, no dock drive). The
    // separate Home control keeps HOME (Command 2 → return to dock).
    onPause: withFeedback(mowerAction("high_level_control", {Command: 8})),
    onResume: withFeedback(mowerAction("high_level_control", {Command: 1})),
    onCancelMowing: withFeedback(mowerAction("high_level_control", {Command: 8})),
    onHome: withFeedback(mowerAction("high_level_control", {Command: 2})),
    onStop: confirmEmergency,
    // Clear a latched emergency from the Dashboard. Without this the robot is
    // stuck: the BT EmergencyGuard halts before MainLogic, so Play (Command 1)
    // is inert while latched. Firmware is the safety authority — it only clears
    // the latch if the physical trigger is no longer asserted.
    onRearm: withFeedback(mowerAction("emergency", {Emergency: 0})),
  };

  return (
    <div style={{position: 'relative', minHeight: '100%'}}>
      <NoiseTexture/>
      <motion.div
        variants={staggerParent(0.06, 0.06)}
        initial="hidden" animate="show"
        style={{
          position: 'relative', zIndex: 1,
          maxWidth: isMobile ? 560 : 1280, margin: '0 auto',
        }}
      >
        {/* greeting strip */}
        <motion.header variants={riseFade} style={{
          display: 'flex', alignItems: 'baseline', justifyContent: 'space-between',
          marginBottom: isMobile ? 18 : 24,
        }}>
          <div>
            <div style={{
              fontSize: 11, color: 'rgba(236,255,244,0.42)',
              letterSpacing: '0.06em', textTransform: 'uppercase', fontWeight: 600,
            }}>
              {greetingFor(t)}
            </div>
            <div className="mn-display" style={{
              fontSize: isMobile ? 26 : 34,
              color: 'var(--ink, #ECFFF4)', fontWeight: 400,
              letterSpacing: '-0.02em', lineHeight: 1.05, marginTop: 4,
            }}>
              {data.emergency ? t('mowgliNextPage.emergencyStop') : data.scanPaused ? t('mowgliNextPage.mowgliScanPaused') : data.isMoving ? activityLabel : data.charging ? t('mowgliNextPage.mowgliCharging') : t('mowgliNextPage.welcomeBack')}
            </div>
          </div>
          <StatusOrb
            tone={data.emergency ? "alert" : data.isMoving ? "live" : data.charging ? "charging" : "resting"}
            size={10}
            label={data.emergency ? t('mowgliNextPage.orbAlert') : !data.statusKnown && !data.emergency ? t("telemetry.statusUnknown") : data.scanPaused ? t('mowgliNextPage.orbScanPaused') : data.isMoving ? activityLabel : data.charging ? t('mowgliNextPage.orbCharging') : t('mowgliNextPage.orbIdle')}
          />
        </motion.header>

        {/* Repeat-dig escalation: hardware_bridge halted the mission — the
            operator needs to know why nothing is moving and how to clear it */}
        <DigEscalationBanner variants={riseFade} commandPending={actionPending} runCommand={runCommand}/>
        <StopReasonBanner reason={data.stopReason} detail={data.stopDetail}
                          sessionActive={data.sessionActive} variants={riseFade}/>

        {/* IrriSense: the garden is wet — warn before anyone starts a mow */}
        <SoilWetBanner variants={riseFade}/>

        {/* layout */}
        {isMobile ? (
          <div style={{display: 'flex', flexDirection: 'column', gap: 14}}>
            <motion.div variants={popIn}>
              <HeroCard
                data={data} phase={phase} actions={actions} actionPending={actionPending} chargeHold={chargeHold}
                headline={headline} subline={subline}
                coveragePct={coveragePct}
                todayMowedM2={todayMowedM2} totalArea={totalArea}
              />
            </motion.div>
            <motion.div variants={riseFade}><LiveMapCard garden={garden} progress={progress} onViewMap={asyncHandler(() => navigate("/map"))}/></motion.div>
            <motion.div variants={riseFade}><TilesRow data={data}/></motion.div>
            <motion.div variants={riseFade}><HealthCard data={data} hardware={hardware} mavros={mavros}/></motion.div>
          </div>
        ) : (
          <div style={{display: 'grid', gridTemplateColumns: '1.2fr 1fr', gap: 22, alignItems: 'start'}}>
            <div style={{display: 'flex', flexDirection: 'column', gap: 18}}>
              <motion.div variants={popIn}>
                <HeroCard
                  data={data} phase={phase} actions={actions} actionPending={actionPending} chargeHold={chargeHold}
                  headline={headline} subline={subline}
                  coveragePct={coveragePct}
                  todayMowedM2={todayMowedM2} totalArea={totalArea}
                  large
                />
              </motion.div>
              <motion.div variants={riseFade}><HealthCard data={data} hardware={hardware} mavros={mavros}/></motion.div>
            </div>
            <div style={{display: 'flex', flexDirection: 'column', gap: 18}}>
              <motion.div variants={riseFade}><LiveMapCard garden={garden} progress={progress} height={300} onViewMap={asyncHandler(() => navigate("/map"))}/></motion.div>
              <motion.div variants={riseFade}><TilesRow data={data}/></motion.div>
            </div>
          </div>
        )}
      </motion.div>
    </div>
  );
};

// ─────────────────────────────────────────────────────────────────────
// Composed sub-cards
// ─────────────────────────────────────────────────────────────────────

interface HeroCardProps {
  data: ReturnType<typeof useMowerData>;
  phase: "idle" | "playing" | "returning" | "alert";
  actions: {
    onStart: () => void; onPause: () => void;
    onHome: () => void; onStop: () => void; onRearm: () => void;
    onResume: () => void; onCancelMowing: () => void;
  };
  chargeHold?: ChargeHold;
  actionPending: boolean;
  headline: React.ReactNode;
  subline: React.ReactNode;
  coveragePct: number;
  todayMowedM2: number;
  totalArea: number;
  large?: boolean;
}

function HeroCard({
  data, phase, actions, chargeHold, actionPending, headline, subline, coveragePct, todayMowedM2, totalArea, large,
}: HeroCardProps) {
  const {t} = useTranslation();
  return (
    <GlassCard variant="glow" padding={0}>
      <div style={{
        position: 'relative',
        padding: large ? '30px 28px 26px' : '24px 22px 22px',
        background:
          "radial-gradient(circle at 80% -20%, rgba(124,255,178,0.18) 0%, transparent 55%)," +
          "radial-gradient(circle at -20% 110%, rgba(69,214,232,0.16) 0%, transparent 50%)",
      }}>
        <div style={{display: 'grid', gridTemplateColumns: '1fr auto', gap: large ? 24 : 18, alignItems: 'center'}}>
          <div style={{minWidth: 0}}>
            <div style={{
              fontSize: 11, color: 'var(--lime, #7CFFB2)', fontWeight: 700,
              letterSpacing: '0.12em', textTransform: 'uppercase',
            }}>
              {data.currentArea ? t('mowgliNextPage.mowgliWithZone', {area: data.currentArea}) : t('mowgliNextPage.mowgliNoZone')}
            </div>
            <h1 className="mn-display" style={{
              fontSize: large ? 38 : 30,
              lineHeight: 1.05, marginTop: 8,
              fontWeight: 400, letterSpacing: '-0.025em',
              color: 'var(--ink, #ECFFF4)',
            }}>
              {headline}
            </h1>
            <p style={{
              fontSize: large ? 14 : 13, color: 'rgba(236,255,244,0.66)',
              marginTop: 10, lineHeight: 1.55, maxWidth: 460,
            }}>
              {subline}
            </p>
          </div>
          <BatteryRing
            percent={data.batteryKnown ? data.battery : undefined}
            size={large ? 156 : 124}
            thickness={large ? 11 : 9}
            charging={data.charging}
          >
            <div className="mn-num" style={{
              fontSize: large ? 38 : 30, fontWeight: 400, lineHeight: 1,
              color: 'var(--ink, #ECFFF4)', letterSpacing: '-0.02em',
            }}>
              {data.batteryKnown ? Math.round(data.battery) : "—"}
            </div>
            <div style={{
              fontSize: 10, color: 'rgba(236,255,244,0.42)',
              letterSpacing: '0.1em', textTransform: 'uppercase',
              fontWeight: 600, marginTop: 2,
            }}>
              {t('mowgliNextPage.battery')}
            </div>
          </BatteryRing>
        </div>

        {totalArea > 0 && (() => {
          // Grid is published at 5 cm; cells × cellArea = m².
          const cellAreaM2 = 0.05 * 0.05;
          const mowedM2 = todayMowedM2 * cellAreaM2;
          const totalM2 = totalArea * cellAreaM2;
          const pct = Math.round(coveragePct * 100);
          return (
            <div style={{marginTop: large ? 22 : 18}}>
              <div style={{
                display: 'flex', alignItems: 'baseline', justifyContent: 'space-between',
                marginBottom: 8,
              }}>
                <span style={{
                  fontSize: 11, color: 'rgba(236,255,244,0.42)',
                  letterSpacing: '0.08em', textTransform: 'uppercase', fontWeight: 600,
                }}>
                  {t('mowgliNextPage.coverageProgress', {pct})}
                </span>
                <span style={{fontSize: 12, color: 'rgba(236,255,244,0.66)', fontWeight: 600, fontFamily: '"Space Grotesk", monospace'}}>
                  {mowedM2.toFixed(0)}<span style={{color: 'rgba(236,255,244,0.42)'}}> / {totalM2.toFixed(0)} m²</span>
                </span>
              </div>
              <ProgressRibbon value={coveragePct} segments={24}/>
            </div>
          );
        })()}

        <div style={{marginTop: large ? 28 : 22}}>
          <ActionCluster pending={actionPending} phase={phase} chargeHold={chargeHold} {...actions}/>
        </div>
      </div>
    </GlassCard>
  );
}

interface CuttingEstimateProps {
  active: boolean;
  remainingM2: number;
  toolWidthM: number | undefined;
  /** Receives 0 when no estimate can be established. */
  text: (minutes: number) => ReactNode;
}

/** Holds the odometry subscription itself, so a speed sample renders this text and not the whole page. */
function CuttingEstimate({active, remainingM2, toolWidthM, text}: CuttingEstimateProps) {
  const speedMs = useFusionOdom()?.twist?.twist?.linear?.x;
  const minutes = active
    && typeof toolWidthM === "number" && Number.isFinite(toolWidthM) && toolWidthM > 0
    && typeof speedMs === "number" && Number.isFinite(speedMs) && speedMs > 0.05 && remainingM2 > 0
    ? Math.max(1, Math.round(remainingM2 / (toolWidthM * speedMs) / 60))
    : 0;
  return <>{text(minutes)}</>;
}

interface LiveMapCardProps {
  garden: {
    polygons: MiniArea[];
    /** Map frame -> unit square; only meaningful once there is a bbox. */
    norm: (x: number, y: number) => {x: number; y: number};
    bbox: object | null;
    dock?: {x: number; y: number};
  };
  progress: MiniProgress | null;
  height?: number;
  onViewMap?: () => void;
}

/** Holds the odometry subscription itself, so a moving robot renders this card and not the whole page. */
function LiveMapCard({garden, progress, height = 220, onViewMap}: LiveMapCardProps) {
  const {t} = useTranslation();
  const {polygons, norm, bbox, dock} = garden;
  const odom = useFusionOdom();
  const pose = odom?.pose?.pose?.position;
  const ori = odom?.pose?.pose?.orientation;
  const robotYawDeg = ori
    ? (Math.atan2(2 * (ori.w * ori.z + ori.x * ori.y),
                  1 - 2 * (ori.y * ori.y + ori.z * ori.z)) * 180) / Math.PI
    : 0;
  const robot = (pose && Number.isFinite(pose.x) && Number.isFinite(pose.y) && bbox)
    ? {...norm(pose.x, pose.y), heading: robotYawDeg}
    : undefined;
  const hasArea = polygons.length > 0;
  return (
    <GlassCard padding={0} style={{overflow: 'hidden'}}>
      <div style={{
        display: 'flex', alignItems: 'baseline', justifyContent: 'space-between',
        padding: '16px 22px 8px',
      }}>
        <div>
          <div style={{
            fontSize: 11, color: 'rgba(236,255,244,0.42)',
            letterSpacing: '0.08em', textTransform: 'uppercase', fontWeight: 600,
          }}>
            {t('mowgliNextPage.liveMap')}
          </div>
          <div className="mn-display" style={{
            fontSize: 18, fontWeight: 400, marginTop: 2,
            color: 'var(--ink, #ECFFF4)', letterSpacing: '-0.01em',
          }}>
            {!robot ? t('liveMapMini.positionUnknown') : !progress ? t('liveMapMini.coverageUnavailable') : t('mowgliNextPage.livePath')}
          </div>
        </div>
        <button onClick={onViewMap} style={{
          display: 'inline-flex', alignItems: 'center', gap: 4,
          background: 'transparent', border: 'none',
          fontSize: 12, fontWeight: 600, color: 'var(--lime, #7CFFB2)', cursor: 'pointer',
        }}>
          {t('mowgliNextPage.viewMap')}
          <ChevronRight size={14} strokeWidth={2.4}/>
        </button>
      </div>
      {hasArea ? (
        <LiveMapMini
          polygons={polygons}
          progress={progress}
          robot={robot}
          dock={dock}
          height={height}
        />
      ) : (
        // No recorded area — show an honest empty state rather than
        // LiveMapMini's decorative default polygon + fake robot.
        <div style={{
          height, display: 'flex', flexDirection: 'column',
          alignItems: 'center', justifyContent: 'center', gap: 6,
          padding: '0 22px 22px', textAlign: 'center',
        }}>
          <div className="mn-display" style={{fontSize: 15, color: 'var(--ink, #ECFFF4)'}}>
            {t('liveMapMini.noAreaYet')}
          </div>
          <div style={{fontSize: 12, color: 'rgba(236,255,244,0.42)'}}>
            {t('liveMapMini.noAreaHint')}
          </div>
        </div>
      )}
    </GlassCard>
  );
}

function TilesRow({data}: {data: ReturnType<typeof useMowerData>}) {
  const {t} = useTranslation();
  return (
    <div style={{display: 'grid', gridTemplateColumns: 'repeat(2, 1fr)', gap: 10}}>
      <StatTile label="GPS" value={`${Math.round(data.gps)}`} unit="%"
                hint={data.gpsLabel} accent="cyan" icon={<Wifi size={14}/>}/>
      <StatTile label={t('mowgliNextPage.blades')} value={!Number.isFinite(data.rpm) ? "—" : data.rpm > 0 ? Math.round(data.rpm).toString() : t('mowgliNextPage.bladesOff')}
                unit={data.rpm > 0 ? 'rpm' : ''} hint={<>{motorDisplayValue(data.bladeCurrent, 1)} A · <BladeDirectionDisplay compact/></>}
                accent="amber" icon={<Sparkles size={14}/>}/>
      <StatTile label={t('mowgliNextPage.motor')} value={motorDisplayValue(data.motorTemp)} unit="°c"
                hint={`ESC ${motorDisplayValue(data.escTemp)} °C`}
                accent={data.motorTemp > 55 ? "amber" : "lime"}
                icon={<Thermometer size={14}/>}/>
      <StatTile label={t('mowgliNextPage.rain')} value={!data.rainKnown ? '—' : data.rain ? t('mowgliNextPage.rainDetected') : t('mowgliNextPage.dry')} unit=""
                hint={!data.rainKnown ? t('telemetry.statusUnknown') : data.rain ? t('mowgliNextPage.mowingPaused') : t('mowgliNextPage.goodConditions')}
                accent={!data.rainKnown ? "cyan" : data.rain ? "amber" : "lime"}
                icon={<Droplets size={14}/>}/>
    </div>
  );
}

interface StatTileProps {
  label: string;
  value: string;
  unit: string;
  hint: ReactNode;
  accent: "lime" | "cyan" | "amber" | "rose";
  icon: React.ReactNode;
}

function StatTile({label, value, unit, hint, accent, icon}: StatTileProps) {
  const accentColor =
    accent === "lime"  ? "var(--lime, #7CFFB2)" :
    accent === "cyan"  ? "var(--aurora-cyan, #45D6E8)" :
    accent === "amber" ? "var(--amber, #F3A85C)" :
    "var(--rose, #FF6B7A)";
  return (
    <motion.div whileHover={{y: -2}} whileTap={{scale: 0.97}} transition={springSnap}>
      <GlassCard padding={14} style={{position: 'relative', overflow: 'hidden'}}>
        <span aria-hidden style={{
          position: 'absolute', top: -18, right: -18,
          width: 72, height: 72, borderRadius: 72,
          background: `radial-gradient(circle, ${accentColor}, transparent 70%)`,
          opacity: 0.25, pointerEvents: 'none',
        }}/>
        <div style={{
          display: 'flex', alignItems: 'center', gap: 8,
          fontSize: 10, fontWeight: 600,
          color: 'rgba(236,255,244,0.66)', letterSpacing: '0.08em', textTransform: 'uppercase',
        }}>
          <span style={{color: accentColor}}>{icon}</span>
          {label}
        </div>
        <div style={{display: 'flex', alignItems: 'baseline', gap: 4, marginTop: 8}}>
          <div className="mn-num" style={{
            fontSize: 30, color: 'var(--ink, #ECFFF4)', lineHeight: 1,
          }}>
            {value}
          </div>
          {unit && (
            <div style={{
              fontSize: 12, color: 'rgba(236,255,244,0.42)', fontWeight: 600,
              fontFamily: '"Space Grotesk", monospace', textTransform: 'lowercase',
              letterSpacing: '0.04em',
            }}>{unit}</div>
          )}
        </div>
        <div style={{fontSize: 10, color: 'rgba(236,255,244,0.42)', marginTop: 6, lineHeight: 1.3}}>
          {hint}
        </div>
      </GlassCard>
    </motion.div>
  );
}

type HealthRow = {id: string; k: string; ok: boolean; note: string; action?: ReactNode};

type DashboardHardware = ReturnType<typeof useHardwareBackend>;
type DashboardMavros = ReturnType<typeof useMavrosInfo>;

export function HealthCard({data, hardware, mavros}: {
  data: ReturnType<typeof useMowerData>;
  hardware: DashboardHardware;
  mavros: DashboardMavros;
}) {
  const asyncHandler = useAsyncHandler();
  const {t} = useTranslation();
  const navigate = useNavigate();
  const weather = useWeather();
  const rows: HealthRow[] = [
    {id: 'gnss', k: t('mowgliNextPage.gpsSignal'),         ok: data.gps > 0,           note: data.gpsLabel},
    {id: 'rain', k: data.rain ? t('mowgliNextPage.rainDetectedRow') : data.rainKnown ? t('mowgliNextPage.noRain') : t('telemetry.statusUnknown'),
                              ok: data.rainKnown && !data.rain, note: data.rain ? t('mowgliNextPage.mowingPausedShort') : data.rainKnown ? '' : t('telemetry.statusUnknown')},
    {id: 'emergency', k: data.clearanceUnverified ? t('telemetry.emergencyClearanceUnverified') : data.emergency ? t('mowgliNextPage.alertActive') : data.emergencyKnown ? t('mowgliNextPage.noAlerts') : t('telemetry.statusUnknown'),
                              ok: data.emergencyKnown && !data.emergency, note: data.emergency ? t('mowgliNextPage.toRearm') : data.emergencyKnown ? '' : t('telemetry.statusUnknown')},
    ...(Number.isFinite(data.motorTemp) ? [{id: 'motor-temperature', k: t('mowgliNextPage.motorTemp', {temp: motorDisplayValue(data.motorTemp)}),
                              ok: data.motorTemp < 55,    note: data.motorTemp >= 55 ? t('mowgliNextPage.runningHot') : t('mowgliNextPage.nominal')}] : []),
  ];
  // STM32 firmware compatibility belongs exclusively to the native Mowgli
  // backend. MAVROS leaves those Status fields unset/false, which must never
  // be interpreted as an incompatible autopilot firmware.
  // Firmware compatibility row — only shown once the bridge has reported a
  // verdict (firmwareCompatible !== null). When incompatible, it reads red and
  // tells the operator to reflash; mowing is blocked by PreFlightCheck.
  if (!hardware.loading && hardware.backend === "mowgli" && data.firmwareCompatible !== null) {
    rows.push({
      id: 'firmware',
      k: data.firmwareCompatible
        ? t('mowgliNextPage.firmwareOk')
        : t('mowgliNextPage.firmwareIncompatible'),
      ok: data.firmwareCompatible,
      note: data.firmwareCompatible
        ? t('mowgliNextPage.firmwareVersion', {version: data.firmwareVersion || '?'})
        : t('mowgliNextPage.firmwareReflash', {version: data.firmwareVersion || '?'}),
      // When incompatible, offer a one-click jump to the flash screen (opens the
      // onboarding firmware step with the prebuilt flash form ready to go).
      action: data.firmwareCompatible ? undefined : (
        <Button
          type="primary"
          size="small"
          onClick={asyncHandler(() => navigate('/settings?section=updates'))}
        >
          {t('mowgliNextPage.firmwareFlashCta')}
        </Button>
      ),
    });
  }
  if (!hardware.loading && hardware.backend === "mavros") {
    const provider = mavrosAutopilotName(mavros.vehicle?.autopilot);
    const firmware = formatMavrosFirmwareVersion(mavros.vehicle);
    const board = formatMavrosBoardIdentity(mavros.vehicle);
    rows.push({
      id: 'fcu-connection',
      k: mavros.state.connected
        ? t('mowgliNextPage.mavrosFcuConnected')
        : t('mowgliNextPage.mavrosFcuDisconnected'),
      ok: mavros.state.connected === true,
      note: [provider, firmware].filter(Boolean).join(' · ') || t('mowgliNextPage.mavrosWaitingInfo'),
    });
    if (board) {
      rows.push({
        id: 'fcu-board',
        k: t('mowgliNextPage.mavrosAutopilotBoard'),
        ok: mavros.state.connected === true,
        note: board,
      });
    }
  }
  return (
    <GlassCard padding={20} className="health-card">
      <div style={{
        display: 'flex', alignItems: 'center', justifyContent: 'space-between',
        marginBottom: 14,
      }}>
        <div style={{
          fontSize: 11, color: 'rgba(236,255,244,0.42)',
          letterSpacing: '0.08em', textTransform: 'uppercase', fontWeight: 600,
        }}>
          {t('mowgliNextPage.healthCheck')}
        </div>
        {weather?.available && (
          <WeatherChip condition={weather.condition} tempC={weather.temp_c} rainSoon={weather.is_raining}/>
        )}
      </div>
      <div className="health-card-body">
        <div style={{display: 'flex', flexDirection: 'column', gap: 10}}>
          {rows.map(r => (
            <div key={r.id} style={{display: 'flex', alignItems: 'center', gap: 12, flexWrap: 'wrap'}}>
              <span style={{
                width: 8, height: 8, borderRadius: 4,
                background: r.ok ? 'var(--lime, #7CFFB2)' : 'var(--rose, #FF6B7A)',
                boxShadow: r.ok ? '0 0 8px rgba(124,255,178,0.4)' : '0 0 8px rgba(255,107,122,0.4)',
                flexShrink: 0,
              }}/>
              <div style={{flex: '1 1 90px', minWidth: 0}}>
                <div style={{fontSize: 13, fontWeight: 600, color: 'var(--ink, #ECFFF4)'}}>{r.k}</div>
                <div style={{fontSize: 11, color: 'rgba(236,255,244,0.42)'}}>{r.note}</div>
              </div>
              {r.action && <div style={{flexShrink: 0}}>{r.action}</div>}
            </div>
          ))}
        </div>
        <StatusMowerIllustration settings={data.settings} docked={data.docked}/>
      </div>
      <Button type="link" onClick={asyncHandler(() => navigate('/settings?section=updates'))} style={{paddingLeft: 0, marginTop: 10}}>
        {t('updates.title')}
      </Button>
    </GlassCard>
  );
}

// ─────────────────────────────────────────────────────────────────────
// Utilities
// ─────────────────────────────────────────────────────────────────────

function greetingFor(t: TFunction) {
  const h = new Date().getHours();
  if (h < 6)  return t('mowgliNextPage.greetingNight');
  if (h < 12) return t('mowgliNextPage.greetingMorning');
  if (h < 18) return t('mowgliNextPage.greetingAfternoon');
  return t('mowgliNextPage.greetingEvening');
}

export default MowgliNextPage;
