import {act, renderHook} from "@testing-library/react";
import {afterEach, beforeEach, describe, expect, it, vi} from "vitest";
import type {OccupancyGrid} from "../../../types/ros.ts";
import type {GridGeometry} from "../../../utils/occupancyGrid.ts";
import {gridCorners, useGridImageStream} from "./useGridImageStream.ts";

const ws = vi.hoisted(() => ({onData: null as null | ((payload: unknown) => void)}));
vi.mock("../../../hooks/useWS.ts", () => ({
    useWS: (_onError: unknown, _onInfo: unknown, onData: (payload: unknown) => void) => {
        ws.onData = onData;
        return {start: vi.fn(), stop: vi.fn()};
    },
}));

function grid(width: number, height: number, tag: number): OccupancyGrid {
    return {
        info: {width, height, resolution: 0.5, origin: {position: {x: 1, y: 2, z: 0}}},
        data: new Array(width * height).fill(tag),
    } as unknown as OccupancyGrid;
}

const datum: [number, number, number] = [48.8566, 2.3522, 0];

describe("useGridImageStream", () => {
    let frames: FrameRequestCallback[];
    beforeEach(() => {
        frames = [];
        vi.stubGlobal("requestAnimationFrame", (cb: FrameRequestCallback) => frames.push(cb));
        vi.stubGlobal("cancelAnimationFrame", vi.fn());
    });
    afterEach(() => vi.unstubAllGlobals());

    const runFrame = () => act(() => frames.splice(0).forEach((cb) => cb(0)));

    it("paints the latest grid once per frame into one persistent canvas", () => {
        const canvases: HTMLCanvasElement[] = [];
        const painted: number[] = [];
        const draw = vi.fn((canvas: HTMLCanvasElement, g: OccupancyGrid): GridGeometry => {
            canvases.push(canvas);
            painted.push((g.data as number[])[0]);
            return {width: g.info!.width!, height: g.info!.height!, resolution: 0.5, originX: 1, originY: 2};
        });
        const {result} = renderHook(() => useGridImageStream(draw, 0, 0, datum));
        expect(result.current.image).toBeNull();

        act(() => {
            ws.onData!(grid(4, 2, 1));
            ws.onData!(grid(4, 2, 2));
        });
        expect(frames).toHaveLength(1);
        runFrame();
        expect(painted).toEqual([2]);
        const first = result.current.image!;
        expect(first.version).toBe(1);
        expect(first.coordinates).toEqual(gridCorners(
            {width: 4, height: 2, resolution: 0.5, originX: 1, originY: 2}, 0, 0, datum));

        act(() => ws.onData!(grid(6, 2, 3)));
        runFrame();
        const second = result.current.image!;
        expect(second.version).toBe(2);
        expect(second.canvas).toBe(first.canvas);
        expect(new Set(canvases).size).toBe(1);
        expect(second.coordinates).not.toEqual(first.coordinates);
    });

    it("ignores empty grids and keeps the last image when nothing is painted", () => {
        let paint = true;
        const draw = vi.fn((): GridGeometry | null =>
            paint ? {width: 1, height: 1, resolution: 0.5, originX: 0, originY: 0} : null);
        const {result} = renderHook(() => useGridImageStream(draw, 0, 0, datum));
        act(() => ws.onData!(grid(0, 3, 0)));
        expect(frames).toHaveLength(0);
        act(() => ws.onData!(grid(1, 1, 100)));
        runFrame();
        const image = result.current.image;
        paint = false;
        act(() => ws.onData!(grid(1, 1, 0)));
        runFrame();
        expect(result.current.image).toBe(image);
    });
});
