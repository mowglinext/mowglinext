import {useCallback, useRef, useState} from "react";
import {useWS} from "../../../hooks/useWS.ts";
import {OccupancyGrid} from "../../../types/ros.ts";
import {GridGeometry} from "../../../utils/occupancyGrid.ts";
import {transpose} from "../../../utils/map.tsx";

export type GridCorners = [[number, number], [number, number], [number, number], [number, number]];

export type GridImage = {
    /** The canvas the grid is painted into; the same element for the stream's life. */
    canvas: HTMLCanvasElement;
    /** Mapbox image-source corners: [top-left, top-right, bottom-right, bottom-left]. */
    coordinates: GridCorners;
    /** Bumped on every paint: the canvas source must re-upload its texture. */
    version: number;
};

type Datum = [number, number, number];

/** Map a painted grid's map-frame geometry to Mapbox lon/lat corners. */
export function gridCorners(geometry: GridGeometry, offsetX: number, offsetY: number, datum: Datum): GridCorners {
    const {originX, originY, resolution} = geometry;
    const gridWidth = geometry.width * resolution;
    const gridHeight = geometry.height * resolution;
    return [
        transpose(offsetX, offsetY, datum, originY + gridHeight, originX),
        transpose(offsetX, offsetY, datum, originY + gridHeight, originX + gridWidth),
        transpose(offsetX, offsetY, datum, originY, originX + gridWidth),
        transpose(offsetX, offsetY, datum, originY, originX),
    ];
}

/**
 * One OccupancyGrid WebSocket stream rendered as a Mapbox canvas source. The
 * latest grid waits in a ref and is painted at most once per animation frame
 * into one persistent canvas: the pixel pass is too heavy for the WebSocket
 * message handler (it would stall pose frames), and a burst of grids collapses
 * to one paint. No PNG is encoded or decoded. Used for the mow-progress
 * overlay and the LiDAR anchor map.
 */
export function useGridImageStream(
    draw: (canvas: HTMLCanvasElement, grid: OccupancyGrid) => GridGeometry | null,
    offsetX: number,
    offsetY: number,
    datum: Datum,
) {
    const [image, setImage] = useState<GridImage | null>(null);
    const canvasRef = useRef<HTMLCanvasElement | null>(null);
    const pendingRef = useRef<{ grid: OccupancyGrid; offsetX: number; offsetY: number; datum: Datum } | null>(null);
    const rafRef = useRef<number | null>(null);

    const stream = useWS<string>(
        () => {},
        () => {},
        (e) => {
            const grid = (e as unknown) as OccupancyGrid;
            if (!grid.info || !grid.data) return;
            if ((grid.info.width ?? 0) === 0 || (grid.info.height ?? 0) === 0) return;
            pendingRef.current = {grid, offsetX, offsetY, datum};
            if (rafRef.current != null) return;
            rafRef.current = requestAnimationFrame(() => {
                rafRef.current = null;
                const pending = pendingRef.current;
                pendingRef.current = null;
                if (!pending) return;
                const canvas = canvasRef.current ?? (canvasRef.current = document.createElement("canvas"));
                const geometry = draw(canvas, pending.grid);
                if (!geometry) return;
                const coordinates = gridCorners(geometry, pending.offsetX, pending.offsetY, pending.datum);
                setImage((prev) => ({canvas, coordinates, version: (prev?.version ?? 0) + 1}));
            });
        },
    );

    const cancel = useCallback(() => {
        if (rafRef.current != null) {
            cancelAnimationFrame(rafRef.current);
            rafRef.current = null;
        }
    }, []);

    return {image, stream, cancel};
}

export type UseGridImageStream = ReturnType<typeof useGridImageStream>;
