import {useCallback, useEffect, useLayoutEffect, useRef, useState} from "react";
import type {TwistStamped} from "../../../types/ros.ts";
import type {IJoystickUpdateEvent} from "react-joystick-component/build/lib/Joystick";

const JOY_SEND_INTERVAL_MS = 100;
// A joystick "stop" is held this long before the zero-velocity command goes
// out, and a "move" in the meantime cancels it. On a phone the widget's stop
// (window pointerup) fires spuriously mid-drag every second or so; forwarding
// it straight away sent 0.25 -> 0 -> 0.25 within ~20 ms, the firmware braked
// on every zero and re-accelerated under its ramp limit, and the mower drove
// in stop-jerk-drive steps (field capture 2026-10-15). Well inside the
// firmware's 200 ms cmd_vel watchdog, so a genuine release still stops
// within the same safety envelope: at most ~3 cm of extra coast at 0.25 m/s.
const JOY_STOP_DEBOUNCE_MS = 120;
// How long a sustained non-MANUAL_MOWING state must persist before we tear
// down the manual UI. A single stray guard frame (EMERGENCY/battery/boundary
// blip emits one non-MANUAL tick) must NOT collapse manual mode and kill the
// joystick socket mid-drive — only a genuine, sustained exit should.
const MANUAL_EXIT_DEBOUNCE_MS = 1200;
const MAX_LINEAR_MPS = 0.25;
const MAX_ANGULAR_RAD_S = 0.6;

interface UseManualModeOptions {
    mowerAction: (action: string, params: Record<string, unknown>) => () => Promise<void>;
    joyStream: {
        sendJsonMessage: (msg: unknown, keep?: boolean) => void;
        start: (uri: string) => void;
        motionSession?: () => {connected: boolean; generation: number};
    };
    stateName?: string;
}

const neutralTwist = (): TwistStamped => ({
    header: {stamp: {sec: 0, nanosec: 0}, frame_id: ""},
    twist: {linear: {x: 0, y: 0, z: 0}, angular: {z: 0, x: 0, y: 0}},
});

export function useManualMode({mowerAction, joyStream, stateName}: UseManualModeOptions) {
    const [manualMode, setManualMode] = useState(() => stateName === "MANUAL_MOWING");
    const exitTimerRef = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
    const lastTwistRef = useRef<TwistStamped | null>(null);
    const joyIntervalRef = useRef<ReturnType<typeof setInterval> | undefined>(undefined);
    const gestureRef = useRef(false);
    const gestureGenerationRef = useRef<number | undefined>(undefined);
    const stopBlockedRef = useRef(false);
    const stopPendingRef = useRef(false);
    const intentRef = useRef(0);
    const mountedRef = useRef(true);
    const previousStateRef = useRef(stateName);
    const eligibleRef = useRef(false);
    const {sendJsonMessage, motionSession} = joyStream;

    const neutralizeMotion = useCallback(() => {
        clearInterval(joyIntervalRef.current);
        joyIntervalRef.current = undefined;
        lastTwistRef.current = null;
        gestureRef.current = false;
        gestureGenerationRef.current = undefined;
        // Best effort only: an unavailable socket cannot attest physical STOP.
        // Never queue a Twist for a later WebSocket reconnection.
        try { sendJsonMessage(neutralTwist(), false); } catch { /* stream unavailable */ }
    }, [sendJsonMessage]);

    useLayoutEffect(() => {
        eligibleRef.current = stateName === "MANUAL_MOWING" || stateName === "RECORDING" ||
            (stateName === undefined && manualMode);
        if (previousStateRef.current !== stateName) {
            neutralizeMotion();
            if (eligibleRef.current && !stopPendingRef.current) stopBlockedRef.current = false;
            previousStateRef.current = stateName;
        }
    }, [stateName, manualMode, neutralizeMotion]);

    useEffect(() => {
        if (stateName === "MANUAL_MOWING") {
            clearTimeout(exitTimerRef.current);
            exitTimerRef.current = undefined;
            if (!stopBlockedRef.current) setManualMode(true);
            return;
        }
        if (manualMode && exitTimerRef.current === undefined) {
            exitTimerRef.current = setTimeout(() => {
                exitTimerRef.current = undefined;
                setManualMode(false);
            }, MANUAL_EXIT_DEBOUNCE_MS);
        }
    }, [stateName, manualMode]);

    const lastTwistRef = useRef<TwistStamped | null>(null);
    const joyIntervalRef = useRef<ReturnType<typeof setInterval> | undefined>(undefined);
    const joyStopTimerRef = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
    const cancelPendingJoyStop = useCallback(() => {
        clearTimeout(joyStopTimerRef.current);
        joyStopTimerRef.current = undefined;
    }, []);

    const startJoyInterval = useCallback(() => {
        clearInterval(joyIntervalRef.current);
        joyIntervalRef.current = setInterval(() => {
            if (lastTwistRef.current) {
                joyStream.sendJsonMessage(lastTwistRef.current);
            }
        }, JOY_SEND_INTERVAL_MS);
    }, [joyStream]);

    const stopJoyInterval = useCallback(() => {
        clearInterval(joyIntervalRef.current);
        joyIntervalRef.current = undefined;
    }, []);

    // Cleanup on unmount — stop joy interval and any pending exit debounce
    useEffect(() => {
        return () => {
            clearInterval(joyIntervalRef.current);
            clearTimeout(joyStopTimerRef.current);
            clearTimeout(exitTimerRef.current);
            neutralizeMotion();
        };
    }, [neutralizeMotion]);

    const handleManualMode = async () => {
        if (stopPendingRef.current) throw new Error("STOP request is still pending");
        const intent = ++intentRef.current;
        neutralizeMotion();
        await mowerAction("high_level_control", {Command: 7})();
        if (!mountedRef.current || intent !== intentRef.current) return;
        // The BT owns blade authorization. Starting this UI never enables it
        // directly, and still requires a fresh joystick pointer-down.
        stopBlockedRef.current = false;
        setManualMode(true);
    };

    const handleStopIntent = useCallback(() => {
        ++intentRef.current;
        stopBlockedRef.current = true;
        clearTimeout(exitTimerRef.current);
        exitTimerRef.current = undefined;
        cancelPendingJoyStop();
        stopJoyInterval();
        lastTwistRef.current = null;
        setManualMode(false);
    }, [neutralizeMotion]);

    const handleStopManualMode = async () => {
        handleStopIntent();
        stopPendingRef.current = true;
        try {
            await mowerAction("high_level_control", {Command: 8})();
            await mowerAction("mow_enabled", {mow_enabled: 0, mow_direction: 0})();
        } finally {
            stopPendingRef.current = false;
        }
    };

    const gestureAllowed = useCallback(() => {
        const session = motionSession?.();
        return mountedRef.current && eligibleRef.current && !stopBlockedRef.current &&
            (!session || (session.connected && session.generation === gestureGenerationRef.current));
    }, [motionSession]);

    const handleJoyStart = useCallback(() => {
        neutralizeMotion();
        const session = motionSession?.();
        if (!mountedRef.current || !eligibleRef.current || stopBlockedRef.current || (session && !session.connected)) return;
        gestureGenerationRef.current = session?.generation;
        gestureRef.current = true;
    }, [motionSession, neutralizeMotion]);

    const handleJoyMove = useCallback((event: IJoystickUpdateEvent) => {
        if (!gestureRef.current) return;
        if (!gestureAllowed()) { neutralizeMotion(); return; }
        const msg: TwistStamped = {
            header: {stamp: {sec: 0, nanosec: 0}, frame_id: ""},
            twist: {
                linear: {x: (event.y ?? 0) * MAX_LINEAR_MPS, y: 0, z: 0},
                angular: {x: 0, y: 0, z: (event.x ?? 0) * -MAX_ANGULAR_RAD_S},
            },
        };
        // A move right after a (spurious) stop keeps the drive going: drop
        // the pending zero instead of braking.
        cancelPendingJoyStop();
        lastTwistRef.current = msg;
        try { sendJsonMessage(msg, false); } catch { neutralizeMotion(); return; }
        if (joyIntervalRef.current === undefined) {
            joyIntervalRef.current = setInterval(() => {
                if (!gestureAllowed()) { neutralizeMotion(); return; }
                if (lastTwistRef.current) {
                    try { sendJsonMessage(lastTwistRef.current, false); } catch { neutralizeMotion(); }
                }
            }, JOY_SEND_INTERVAL_MS);
        }
    }, [joyStream, startJoyInterval, cancelPendingJoyStop]);

    const handleJoyStop = useCallback(() => {
        if (joyStopTimerRef.current !== undefined) {
            return; // a stop is already pending
        }
        joyStopTimerRef.current = setTimeout(() => {
            joyStopTimerRef.current = undefined;
            const msg: TwistStamped = {
                header: {stamp: {sec: 0, nanosec: 0}, frame_id: ""},
                twist: {linear: {x: 0, y: 0, z: 0}, angular: {z: 0, x: 0, y: 0}},
            };
            lastTwistRef.current = null;
            stopJoyInterval();
            joyStream.sendJsonMessage(msg);
        }, JOY_STOP_DEBOUNCE_MS);
    }, [joyStream, stopJoyInterval]);

    return {manualMode, handleManualMode, handleStopManualMode, handleStopIntent, handleJoyStart, handleJoyMove, handleJoyStop};
}
