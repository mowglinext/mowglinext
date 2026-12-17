import {act, renderHook} from '@testing-library/react';
import {afterEach, beforeEach, describe, expect, it, vi} from 'vitest';
import type {MultiplexStatus} from './multiplexedSocket';

const mock = vi.hoisted(() => ({
    listeners: new Map<string, Set<(data: unknown) => void>>(),
    statusListeners: new Set<(status: MultiplexStatus) => void>(),
}));
vi.mock('react-use-websocket', () => ({default: () => ({sendJsonMessage: () => {}})}));
vi.mock('./multiplexedSocket.ts', () => ({
    getMultiplexedSocket: () => ({
        subscribe: (topic: string, listener: (data: unknown) => void) => {
            const set = mock.listeners.get(topic) ?? new Set();
            mock.listeners.set(topic, set); set.add(listener);
            return () => { set.delete(listener); };
        },
        onStatusChange: (listener: (status: MultiplexStatus) => void) => {
            mock.statusListeners.add(listener);
            return () => mock.statusListeners.delete(listener);
        },
    }),
    isMultiplexableSubscribeUri: () => true,
    topicFromSubscribeUri: (uri: string) => uri.split('/').pop(),
}));
import {DISPLAY_TICK_MS} from './useCoalescedState';
import {useEmergency, useEmergencyState} from './useEmergency';
import {usePowerState} from './usePower';
import {useHighLevelStatus} from './useHighLevelStatus';
import {useStatus} from './useStatus';
import {useTopic} from './useTopic';
import {isStatusEdge} from '../utils/telemetryEdges';

const emit = (topic: string, value: unknown) =>
    act(() => mock.listeners.get(topic)?.forEach(listener => listener(value)));
const connection = (status: MultiplexStatus) =>
    act(() => mock.statusListeners.forEach(listener => listener(status)));
const advance = (ms: number) => act(() => { vi.advanceTimersByTime(ms); });

/** renderHook plus a render count. */
function renderCounted<T>(hook: () => T) {
    let renders = 0;
    const view = renderHook(() => { renders++; return hook(); });
    return {...view, renders: () => renders};
}

/** A 10 Hz stream, as hardware_bridge publishes it: same state, new stamp and readings. */
let stamp = 0;
const emergencyFrame = (over: Record<string, unknown> = {}) =>
    ({stamp: {sec: ++stamp, nanosec: 0}, active_emergency: false, latched_emergency: false, lift_duration_sec: stamp / 100, ...over});

beforeEach(() => {
    vi.useFakeTimers({toFake: ['setTimeout', 'clearTimeout', 'performance', 'Date']});
    mock.listeners.clear(); mock.statusListeners.clear(); stamp = 0;
    // No tick pending from an earlier case; the first repeated frame then ticks at once and the next ones wait.
    vi.advanceTimersByTime(10 * DISPLAY_TICK_MS);
});
afterEach(() => { vi.runOnlyPendingTimers(); vi.useRealTimers(); });

describe('emergency delivery is never coalesced (safety)', () => {
    // No timer advances in these cases: whatever is asserted was rendered by the frame itself.
    it.each([
        ['useEmergency', () => useEmergency()],
        ['useEmergencyState', () => useEmergencyState().emergency],
    ])('%s renders every assertion and clear with its own frame, in the middle of a tick', (_name, hook) => {
        const {result} = renderHook(hook);
        for (let i = 0; i < 4; i++) emit('emergency', emergencyFrame());

        emit('emergency', emergencyFrame({active_emergency: true}));
        expect(result.current.active_emergency).toBe(true);
        emit('emergency', emergencyFrame({active_emergency: true, latched_emergency: true}));
        expect(result.current.latched_emergency).toBe(true);
        emit('emergency', emergencyFrame({latched_emergency: true}));
        expect(result.current).toMatchObject({active_emergency: false, latched_emergency: true, clearanceUnverified: true});
        emit('emergency', emergencyFrame());
        expect(result.current).toMatchObject({active_emergency: false, latched_emergency: false, clearanceUnverified: true});
        emit('emergency', emergencyFrame({latched_emergency: true}));
        expect(result.current.latched_emergency).toBe(true);
    });

    it('renders a single-frame transient that is gone in the next one', () => {
        const seen: (boolean | undefined)[] = [];
        renderHook(() => { seen.push(useEmergency().active_emergency); });
        emit('emergency', emergencyFrame());
        emit('emergency', emergencyFrame({active_emergency: true}));
        emit('emergency', emergencyFrame());
        expect(seen).toEqual([undefined, false, true, false]);
    });

    it.each(['reason', 'stop_button', 'a_field_added_later'])('treats a change of %s as an edge', (field) => {
        const {result} = renderHook(() => useEmergencyState().telemetry.data as Record<string, unknown>);
        emit('emergency', emergencyFrame({latched_emergency: true}));
        emit('emergency', emergencyFrame({latched_emergency: true, [field]: field === 'reason' ? 'LIFT' : true}));
        expect(result.current[field]).toBe(field === 'reason' ? 'LIFT' : true);
    });

    it('accumulates an assertion even when assert and clear land in one React batch', () => {
        const {result} = renderHook(useEmergency);
        act(() => mock.listeners.get('emergency')!.forEach(listener => {
            listener(emergencyFrame({active_emergency: true}));
            listener(emergencyFrame());
        }));
        expect(result.current).toMatchObject({active_emergency: false, clearanceUnverified: true});
    });

    it('renders an invalid frame and a lost connection at once, keeping the emergency', () => {
        const {result} = renderHook(useEmergencyState);
        emit('emergency', emergencyFrame({latched_emergency: true}));
        emit('emergency', {active_emergency: 'broken'});
        expect(result.current.telemetry.condition).toBe('invalid');
        emit('emergency', emergencyFrame({latched_emergency: true}));
        expect(result.current.telemetry.condition).toBe('valid');
        connection('closed');
        expect(result.current.telemetry.condition).toBe('disconnected');
        expect(result.current.emergency.latched_emergency).toBe(true);
    });
});

describe('high-level emergency delivery is never coalesced (safety)', () => {
    it('renders every emergency assertion and clear of highLevelStatus with its own frame, in the middle of a tick', () => {
        const {result} = renderHook(() => useHighLevelStatus().highLevelStatus);
        for (let i = 0; i < 4; i++) emit('highLevelStatus', {state: 2, emergency: false});

        emit('highLevelStatus', {state: 2, emergency: true});
        expect(result.current.emergency).toBe(true);
        emit('highLevelStatus', {state: 2, emergency: false});
        expect(result.current).toMatchObject({emergency: false, clearanceUnverified: true});
    });
});

describe('repeated telemetry is coalesced', () => {
    it('renders nothing for frames that repeat the emergency state', () => {
        const {renders} = renderCounted(useEmergency);
        emit('emergency', emergencyFrame());
        const before = renders();
        for (let i = 0; i < 50; i++) { advance(100); emit('emergency', emergencyFrame()); }
        expect(renders()).toBe(before);
    });

    it('advances receipt times on the display tick, exact to the last frame when the stream dies', () => {
        const {result, renders} = renderCounted(useEmergencyState);
        emit('emergency', emergencyFrame());
        const before = renders();
        for (let i = 0; i < 50; i++) { advance(100); emit('emergency', emergencyFrame()); }
        const lastFrameAt = performance.now();
        expect(renders() - before).toBeLessThanOrEqual(11); // 50 frames over 5 s
        // Never behind by more than one tick, so no staleness window can trip early.
        expect(lastFrameAt - result.current.telemetry.lastValidReceiptAt!).toBeLessThanOrEqual(DISPLAY_TICK_MS);
        advance(60_000);
        expect(result.current.telemetry.lastValidReceiptAt).toBe(lastFrameAt);
        expect(result.current.telemetry.stampIdentity).toContain(String(stamp));
    });

    it('renders a stream that resumes after a pause at once, even in the middle of a tick', () => {
        const {result} = renderHook(() => ({emergency: useEmergencyState(), power: usePowerState()}));
        emit('emergency', emergencyFrame());
        advance(6000);
        // Another topic has just used up this tick.
        emit('power', {v_battery: 28}); emit('power', {v_battery: 27.9});
        emit('emergency', emergencyFrame());
        expect(result.current.emergency.telemetry.lastValidReceiptAt).toBe(performance.now());
    });

    it('renders status flags at once and blade readings not at all', () => {
        const {result, renders} = renderCounted(useStatus);
        emit('status', {mower_status: 255, rain_detected: false, mower_motor_rpm: 3000});
        const before = renders();
        emit('status', {mower_status: 255, rain_detected: false, mower_motor_rpm: 3010});
        advance(10 * DISPLAY_TICK_MS);
        expect(renders()).toBe(before);
        emit('status', {mower_status: 255, rain_detected: true, mower_motor_rpm: 3020});
        expect(result.current.rain_detected).toBe(true);
    });

    it('renders a blade start or stop at once', () => {
        const {result} = renderHook(() => useTopic<Record<string, unknown>>('status', {}, {isEdge: isStatusEdge}));
        emit('status', {mower_motor_rpm: 0});
        emit('status', {mower_motor_rpm: 40});
        expect(result.current.data.mower_motor_rpm).toBe(40);
        emit('status', {mower_motor_rpm: 2000});
        emit('status', {mower_motor_rpm: 3000});
        expect(result.current.data.mower_motor_rpm).toBe(2000);
        advance(DISPLAY_TICK_MS);
        expect(result.current.data.mower_motor_rpm).toBe(3000);
        emit('status', {mower_motor_rpm: 0});
        expect(result.current.data.mower_motor_rpm).toBe(0);
    });

    it('lets different topics share one commit per tick', () => {
        let commits = 0;
        renderHook(() => { commits++; usePowerState(); useEmergencyState(); });
        const power = (volts: number) => ({v_battery: volts, v_charge: 0, charge_current: 0, charger_enabled: false});
        emit('power', power(28)); emit('emergency', emergencyFrame());
        advance(DISPLAY_TICK_MS);
        // The tick just passed; both topics now wait for the same next one.
        emit('power', power(27.95)); emit('emergency', emergencyFrame());
        const before = commits;
        emit('power', power(27.9)); emit('emergency', emergencyFrame());
        advance(DISPLAY_TICK_MS);
        expect(commits - before).toBeLessThanOrEqual(1);
    });

    it('does not render after unmount', () => {
        const {unmount, renders} = renderCounted(useEmergencyState);
        emit('emergency', emergencyFrame()); emit('emergency', emergencyFrame()); emit('emergency', emergencyFrame());
        const before = renders();
        unmount(); advance(10 * DISPLAY_TICK_MS);
        expect(renders()).toBe(before);
    });
});
