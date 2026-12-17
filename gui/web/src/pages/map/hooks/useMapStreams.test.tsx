import {StrictMode, createRef, useLayoutEffect, useRef, useState} from 'react';
import {act, renderHook} from '@testing-library/react';
import {afterEach, beforeEach, describe, expect, it, vi} from 'vitest';
import type {Map as MapboxMap} from 'mapbox-gl';
import {useMapStreams} from './useMapStreams';
import {useManualMode} from './useManualMode';
import type {TwistStamped} from '../../../types/ros';

type Stream = {start: ReturnType<typeof vi.fn<(uri: string) => void>>; stop: ReturnType<typeof vi.fn<() => void>>; sendJsonMessage: ReturnType<typeof vi.fn<(message: unknown, keep?: boolean) => void>>; open: () => void; error: () => void; data: (payload: unknown) => void};
const mock = vi.hoisted(() => ({
    stateName: 'IDLE',
    streams: [] as Stream[],
    highStart: vi.fn<(uri: string) => void>(), highStop: vi.fn<() => void>(),
}));
vi.mock('../../../hooks/useWS.ts', () => ({useWS: (onError: (error: Error) => void, onInfo: (message: string) => void, onData: (payload: unknown) => void) => {
    const latest = useRef(onData);
    useLayoutEffect(() => { latest.current = onData; }, [onData]);
    const [stream] = useState(() => {
        const value = {start: vi.fn<(uri: string) => void>(), stop: vi.fn<() => void>(), sendJsonMessage: vi.fn<(message: unknown, keep?: boolean) => void>(), open: () => onInfo("Stream connected"), error: () => onError(new Error("Stream closed")), data: (payload: unknown) => latest.current(payload)};
        mock.streams.push(value);
        return value;
    });
    return stream;
}}));
vi.mock('../../../hooks/useHighLevelStatus.ts', () => ({useHighLevelStatus: () => ({
    highLevelStatus: {state_name: mock.stateName}, start: mock.highStart, stop: mock.highStop,
})}));
vi.mock('../../../utils/lidarMap.ts', () => ({rasterizeLidarMap: () => ({dataUrl: 'data:', originX: 0, originY: 0, width: 1, height: 1, resolution: 1})}));
vi.mock('../../../theme/ThemeContext.tsx', () => ({useThemeMode: () => ({displayMode: 'balanced'})}));

describe('map stream dependency transitions', () => {
    beforeEach(() => { mock.streams.length = 0; mock.stateName = 'IDLE'; mock.highStart.mockClear(); mock.highStop.mockClear(); vi.useFakeTimers(); });
    afterEach(() => vi.useRealTimers());

    const options = (): Parameters<typeof useMapStreams>[0] => ({
        editMap: false, settings: {datum_lon: '2', datum_lat: '48'}, offsetX: 0, offsetY: 0,
        datum: [2, 48, 0],
        setFeatures: vi.fn(), setEditMap: vi.fn(), setMapKey: vi.fn(),
        mapInstanceRef: createRef<MapboxMap>(),
    });
    const starts = () => mock.streams.reduce((sum, stream) => sum + stream.start.mock.calls.length, mock.highStart.mock.calls.length);
    const stops = () => mock.streams.reduce((sum, stream) => sum + stream.stop.mock.calls.length, mock.highStop.mock.calls.length);

    it('does not reconnect on settings object churn and stops cleanly through StrictMode replay', () => {
        const initial = options();
        const {rerender, unmount} = renderHook(props => useMapStreams(props), {initialProps: initial, wrapper: StrictMode});
        const beforeStarts = starts();
        const beforeStops = stops();
        rerender({...initial, settings: {...initial.settings}});
        expect(starts()).toBe(beforeStarts);
        expect(stops()).toBe(beforeStops);
        rerender({...initial, editMap: true});
        expect(starts()).toBe(beforeStarts);
        expect(stops()).toBeGreaterThan(beforeStops);
        rerender(initial);
        expect(starts()).toBeGreaterThan(beforeStarts);
        const beforeUnmount = stops();
        unmount();
        expect(stops()).toBeGreaterThan(beforeUnmount);
        const afterUnmount = stops();
        act(() => { vi.runAllTimers(); });
        expect(stops()).toBe(afterUnmount);
    });

    it('keeps the 1200 ms manual-exit debounce without repeated joy starts on telemetry renders', () => {
        mock.stateName = 'MANUAL_MOWING';
        const initial = options();
        const {rerender, result, unmount} = renderHook(props => useMapStreams(props), {initialProps: initial});
        const joy = result.current.joyStream;
        expect(joy.start).toHaveBeenCalledOnce();
        rerender({...initial, settings: {...initial.settings}});
        expect(joy.start).toHaveBeenCalledOnce();
        mock.stateName = 'IDLE';
        rerender(initial);
        act(() => { vi.advanceTimersByTime(1199); });
        expect(joy.stop).not.toHaveBeenCalled();
        mock.stateName = 'MANUAL_MOWING';
        rerender(initial);
        act(() => { vi.advanceTimersByTime(1); });
        expect(joy.stop).not.toHaveBeenCalled();
        mock.stateName = 'IDLE';
        rerender(initial);
        act(() => { vi.advanceTimersByTime(1200); });
        expect(joy.stop).toHaveBeenCalledOnce();
        unmount();
    });
    it('never queues motion or revives a held gesture across a publisher reconnect', () => {
        mock.stateName = 'MANUAL_MOWING';
        const initial = options();
        const {result, unmount} = renderHook(() => {
            const streams = useMapStreams(initial);
            const manual = useManualMode({mowerAction: () => () => Promise.resolve(), joyStream: streams.joyStream, stateName: mock.stateName});
            return {streams, manual};
        });
        const raw = mock.streams.find(s => s.start === result.current.streams.joyStream.start)!;
        const move = {type: 'move' as const, x: 0, y: 1, direction: null, distance: null};
        const nonzero = () => raw.sendJsonMessage.mock.calls.filter(([m]) => (m as TwistStamped).twist?.linear?.x !== 0).length;
        act(() => { result.current.manual.handleJoyStart(); result.current.manual.handleJoyMove(move); vi.advanceTimersByTime(200); });
        expect(raw.sendJsonMessage).not.toHaveBeenCalled();
        act(() => raw.open());
        act(() => { vi.advanceTimersByTime(200); });
        expect(nonzero()).toBe(0);
        act(() => { result.current.manual.handleJoyStart(); result.current.manual.handleJoyMove(move); });
        expect(nonzero()).toBe(1);
        // Disconnect and reconnect before even one repeat timer gets a turn.
        act(() => { raw.error(); raw.open(); result.current.manual.handleJoyMove(move); vi.advanceTimersByTime(500); });
        expect(nonzero()).toBe(1);
        act(() => { result.current.manual.handleJoyStart(); result.current.manual.handleJoyMove(move); });
        expect(nonzero()).toBe(2);
        expect(raw.sendJsonMessage.mock.calls.every(([, keep]) => keep === false)).toBe(true);
        unmount();
        const count = nonzero();
        act(() => { vi.runAllTimers(); });
        expect(nonzero()).toBe(count);
    });

    const streamOf = (topic: string) => mock.streams.find(
        stream => stream.start.mock.calls.some(([uri]) => uri.endsWith(`/subscribe/${topic}`)))!;
    const pose = (x: number | undefined, y: number, heading: number) => ({pose: {pose: {position: {x, y}}}, motion_heading: heading});

    it('publishes poses to the live store only: no hook render, no change of the static map features', () => {
        const initial = options();
        let renders = 0;
        const {result} = renderHook(() => { renders++; return useMapStreams(initial); });
        const listener = vi.fn();
        result.current.livePose.subscribe(listener);
        vi.mocked(initial.setFeatures).mockClear();
        const before = renders;
        act(() => streamOf('pose').data(pose(1, 2, 0.5)));
        expect(result.current.livePose.get()).toEqual({x: 1, y: 2, heading: 0.5});
        // Throttled, but the last pose always arrives.
        act(() => { streamOf('pose').data(pose(3, 4, 1)); streamOf('pose').data(pose(5, 6, 1)); vi.advanceTimersByTime(1000); });
        expect(result.current.livePose.get()).toEqual({x: 5, y: 6, heading: 1});
        expect(listener).toHaveBeenCalledTimes(2);
        // A malformed pose leaves the previous good one on screen.
        act(() => { streamOf('pose').data(pose(undefined, 9, 0)); vi.advanceTimersByTime(1000); });
        expect(result.current.livePose.get()).toEqual({x: 5, y: 6, heading: 1});
        expect(renders).toBe(before);
        expect(initial.setFeatures).not.toHaveBeenCalled();
    });

    it('keeps the last pose while the map is edited', () => {
        const initial = options();
        const {result, rerender} = renderHook(props => useMapStreams(props), {initialProps: initial});
        act(() => streamOf('pose').data(pose(1, 2, 0)));
        rerender({...initial, editMap: true});
        expect(result.current.livePose.get()).toEqual({x: 1, y: 2, heading: 0});
    });

    it('draws the LiDAR scan until the LiDAR map replaces it, then drops the subscription', () => {
        vi.stubGlobal('requestAnimationFrame', (callback: FrameRequestCallback) => { callback(0); return 1; });
        const initial = options();
        const {result, rerender, unmount} = renderHook(props => useMapStreams(props), {initialProps: initial});
        const lidar = streamOf('lidar');
        const scan = {ranges: [1, 1], angle_min: 0, angle_increment: 0.1, range_min: 0.1, range_max: 12};
        act(() => { streamOf('pose').data(pose(0, 0, 0)); lidar.data(scan); });
        expect(result.current.lidarCollection.features).toHaveLength(2);

        // Editing hides the scan; leaving the editor brings it back.
        rerender({...initial, editMap: true});
        expect(lidar.stop).toHaveBeenCalledTimes(1);
        expect(result.current.lidarCollection.features).toHaveLength(0);
        rerender(initial);
        expect(lidar.start).toHaveBeenCalledTimes(2);
        expect(lidar.stop).toHaveBeenCalledTimes(1);

        act(() => { lidar.data(scan); lidar.data(scan); });
        act(() => streamOf('lidarMap').data({info: {width: 1, height: 1}, data: [0]}));
        expect(result.current.lidarMapImage).not.toBeNull();
        expect(lidar.stop).toHaveBeenCalledTimes(2);
        // No trailing scan frame may repaint the points under the map.
        act(() => { vi.advanceTimersByTime(5000); });
        expect(result.current.lidarCollection.features).toHaveLength(0);

        // The map stays, so the scan stays off through another edit session.
        rerender({...initial, editMap: true}); rerender(initial);
        expect(lidar.start).toHaveBeenCalledTimes(2);
        unmount();
        vi.unstubAllGlobals();
    });

    it('releases the LiDAR scan on unmount and never subscribes without a datum', () => {
        const initial = options();
        const {rerender, unmount} = renderHook(props => useMapStreams(props), {initialProps: {...initial, settings: {}}});
        expect(streamOf('lidar')).toBeUndefined();
        rerender(initial);
        const lidar = streamOf('lidar');
        expect(lidar.start).toHaveBeenCalledOnce();
        unmount();
        expect(lidar.stop).toHaveBeenCalledOnce();
    });
});
