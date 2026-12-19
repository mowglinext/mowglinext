import {describe, expect, it, vi} from "vitest";
import {drawOccupancyGrid, paintOccupancyGrid} from "./occupancyGrid.ts";
import {mowProgressPaint} from "./mowProgress.ts";
import {drawLidarMap, lidarMapHasStructure, lidarMapPaint} from "./lidarMap.ts";
import {OccupancyGrid} from "../types/ros.ts";
import mapPageSource from "../pages/MapPage.tsx?raw";

function grid(width: number, height: number, data: number[]): OccupancyGrid {
    return {
        info: {width, height, resolution: 0.1, origin: {position: {x: 1, y: 2, z: 0}}},
        data,
    } as unknown as OccupancyGrid;
}

describe("paintOccupancyGrid", () => {
    it("flips rows so grid row 0 (min map Y) lands at the bottom of the image", () => {
        // 1 column, 2 rows: bottom cell mowed, top cell not.
        const painted = paintOccupancyGrid(grid(1, 2, [100, 0]), mowProgressPaint);
        expect(painted).not.toBeNull();
        const px = painted!.pixels;
        expect(px[3]).toBe(0);      // image row 0 (top) = grid row 1 -> transparent
        expect(px[4 + 3]).toBe(150); // image row 1 (bottom) = grid row 0 -> mowed
    });

    it("returns null for an empty or degenerate grid", () => {
        expect(paintOccupancyGrid(grid(0, 3, []), mowProgressPaint)).toBeNull();
        expect(paintOccupancyGrid({} as OccupancyGrid, mowProgressPaint)).toBeNull();
    });

    it("keeps width = X cells and height = Y cells (Invariant 14)", () => {
        const painted = paintOccupancyGrid(grid(3, 2, [0, 0, 0, 0, 0, 0]), mowProgressPaint);
        expect(painted!.width).toBe(3);
        expect(painted!.height).toBe(2);
        expect(painted!.pixels.length).toBe(3 * 2 * 4);
    });
});

describe("drawOccupancyGrid", () => {
    // jsdom has canvases but no ImageData.
    if (typeof ImageData === "undefined") {
        vi.stubGlobal("ImageData", class {
            constructor(readonly data: Uint8ClampedArray, readonly width: number, readonly height: number) {}
        });
    }

    function canvasWith(ctx: Partial<CanvasRenderingContext2D> | null) {
        const canvas = document.createElement("canvas");
        vi.spyOn(canvas, "getContext").mockReturnValue(ctx as CanvasRenderingContext2D);
        return canvas;
    }

    it("puts the painted pixels into the caller's canvas and returns the geometry", () => {
        const putImageData = vi.fn();
        const canvas = canvasWith({putImageData});
        // 1 column, 2 rows: bottom cell mowed, top cell not.
        const geometry = drawOccupancyGrid(canvas, grid(1, 2, [100, 0]), mowProgressPaint);
        expect(geometry).toEqual({width: 1, height: 2, resolution: 0.1, originX: 1, originY: 2});
        expect([canvas.width, canvas.height]).toEqual([1, 2]);
        const image = putImageData.mock.calls[0][0] as ImageData;
        expect(Array.from(image.data)).toEqual(
            Array.from(paintOccupancyGrid(grid(1, 2, [100, 0]), mowProgressPaint)!.pixels));
        expect(image.data[3]).toBe(0);       // top row = max map Y (Invariant 14)
        expect(image.data[4 + 3]).toBe(150); // bottom row = grid row 0
    });

    it("leaves the canvas untouched without a 2D context or a grid", () => {
        const canvas = canvasWith(null);
        canvas.width = 7;
        expect(drawOccupancyGrid(canvas, grid(3, 2, [0, 0, 0, 0, 0, 0]), mowProgressPaint)).toBeNull();
        expect(drawOccupancyGrid(canvasWith({putImageData: vi.fn()}), grid(0, 3, []), mowProgressPaint)).toBeNull();
        expect(canvas.width).toBe(7);
    });
});

describe("mowProgressPaint", () => {
    it("paints only cells at or above 100", () => {
        expect(mowProgressPaint(100)).toEqual([124, 255, 178, 150]);
        expect(mowProgressPaint(99)).toBeNull();
        expect(mowProgressPaint(-1)).toBeNull();
    });

    it("does not apply a second opacity reduction in the MapPage raster layer", () => {
        const layerPaint = mapPageSource.match(
            /id=\{"mow-progress-layer"\} paint=\{\{([\s\S]*?)\}\}\/>/,
        )?.[1];

        expect(layerPaint).toContain('"raster-opacity": 1');
    });
});

describe("lidarMapPaint", () => {
    it("leaves unknown transparent, washes free, inks occupied", () => {
        expect(lidarMapPaint(-1)).toBeNull();
        const free = lidarMapPaint(0)!;
        const occupied = lidarMapPaint(100)!;
        expect(free[3]).toBeLessThan(occupied[3]);
        expect(occupied[3]).toBeGreaterThan(200);
    });

    it("treats the 50 % mark as occupied", () => {
        expect(lidarMapPaint(50)).toEqual(lidarMapPaint(100));
        expect(lidarMapPaint(49)).toEqual(lidarMapPaint(0));
    });
});

describe("lidarMapHasStructure / drawLidarMap", () => {
    it("treats a grid with only free and unknown cells as no map yet", () => {
        const empty = grid(2, 2, [0, -1, 0, -1]);
        expect(lidarMapHasStructure(empty)).toBe(false);
        expect(drawLidarMap(document.createElement("canvas"), empty)).toBeNull();
    });

    it("recognises a single occupied cell as a map", () => {
        expect(lidarMapHasStructure(grid(2, 2, [0, -1, 100, -1]))).toBe(true);
    });
});
