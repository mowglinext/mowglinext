import {render} from "@testing-library/react";
import type {ReactNode} from "react";
import {beforeEach, describe, expect, it, vi} from "vitest";
import {GridCanvasSource} from "./GridCanvasSource.tsx";
import type {GridImage} from "../hooks/useGridImageStream.ts";

const fake = vi.hoisted(() => {
    const listeners = new Set<() => void>();
    const source = {play: vi.fn(), pause: vi.fn()};
    const layers = new Set<string>();
    const map = {
        style: {},
        getSource: vi.fn(() => source),
        getLayer: vi.fn((id: string) => (layers.has(id) ? {id} : undefined)),
        once: vi.fn((_event: string, fn: () => void) => listeners.add(fn)),
        off: vi.fn((_event: string, fn: () => void) => listeners.delete(fn)),
    };
    const sourceProps: Record<string, unknown>[] = [];
    return {listeners, layers, source, map, sourceProps};
});

vi.mock("react-map-gl/mapbox", () => ({
    useMap: () => ({current: {getMap: () => fake.map}}),
    Source: ({children, ...props}: { children?: ReactNode } & Record<string, unknown>) => {
        fake.sourceProps.push(props);
        return <>{children}</>;
    },
}));

const canvas = document.createElement("canvas");
const coordinates: GridImage["coordinates"] = [[0, 1], [1, 1], [1, 0], [0, 0]];

function renderFrame() {
    for (const fn of [...fake.listeners]) {
        fake.listeners.delete(fn);
        fn();
    }
}

describe("GridCanvasSource", () => {
    beforeEach(() => {
        fake.listeners.clear();
        fake.source.play.mockClear();
        fake.source.pause.mockClear();
        fake.sourceProps.length = 0;
        fake.layers.clear();
    });

    it("is a static canvas source on the stream's canvas", () => {
        render(<GridCanvasSource id="mow-progress" image={{canvas, coordinates, version: 1}}><span/></GridCanvasSource>);
        expect(fake.sourceProps[fake.sourceProps.length - 1]).toMatchObject({type: "canvas", id: "mow-progress", canvas, coordinates, animate: false});
    });

    it("uploads the canvas for one rendered frame after each paint", () => {
        const {rerender, unmount} = render(
            <GridCanvasSource id="lidar-map" image={{canvas, coordinates, version: 1}}><span/></GridCanvasSource>);
        expect(fake.map.getSource).toHaveBeenCalledWith("lidar-map");
        expect(fake.source.play).toHaveBeenCalledTimes(1);
        expect(fake.source.pause).not.toHaveBeenCalled();
        renderFrame();
        expect(fake.source.pause).toHaveBeenCalledTimes(1);

        // Same paint, new coordinates object: no extra upload.
        rerender(<GridCanvasSource id="lidar-map" image={{canvas, coordinates: [...coordinates], version: 1}}><span/></GridCanvasSource>);
        expect(fake.source.play).toHaveBeenCalledTimes(1);

        rerender(<GridCanvasSource id="lidar-map" image={{canvas, coordinates, version: 2}}><span/></GridCanvasSource>);
        expect(fake.source.play).toHaveBeenCalledTimes(2);
        // Unmounting before the frame rendered still leaves the source paused.
        unmount();
        expect(fake.listeners.size).toBe(0);
        expect(fake.source.pause).toHaveBeenCalledTimes(3);
    });

    it("puts its layers under the named layer once that layer is on the map", () => {
        const Probe = (props: { beforeId?: string }) => <span data-before={props.beforeId ?? "none"}/>;
        const image = {canvas, coordinates, version: 1};
        const {container, rerender} = render(
            <GridCanvasSource id="lidar-map" image={image} beneath="mow-progress-layer"><Probe/></GridCanvasSource>);
        expect(container.querySelector("span")?.dataset.before).toBe("none");
        fake.layers.add("mow-progress-layer");
        rerender(<GridCanvasSource id="lidar-map" image={image} beneath="mow-progress-layer"><Probe/></GridCanvasSource>);
        expect(container.querySelector("span")?.dataset.before).toBe("mow-progress-layer");
    });
});
