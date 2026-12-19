import {Children, cloneElement, isValidElement, useEffect, type ReactNode} from "react";
import type {CanvasSource} from "mapbox-gl";
import {Source, useMap} from "react-map-gl/mapbox";
import type {GridImage} from "../hooks/useGridImageStream.ts";

/** Uploads the canvas again after a paint. A static canvas source (animate
 * false) reads its canvas only while playing, so play for one rendered frame. */
function CanvasRefresh({id, version}: { id: string; version: number }) {
    const map = useMap().current?.getMap();
    useEffect(() => {
        const source = map?.style ? map.getSource<CanvasSource>(id) : undefined;
        if (!map || !source) return;
        source.play();
        const pause = () => source.pause();
        map.once("render", pause);
        return () => {
            map.off("render", pause);
            pause();
        };
    }, [map, id, version]);
    return null;
}

/**
 * An occupancy grid painted into a canvas (useGridImageStream) as a Mapbox
 * source. Its layers are added when the grid's first message arrives, so two
 * grids would stack in arrival order: `beneath` names a layer they must stay
 * under whenever it is already on the map.
 */
export function GridCanvasSource({id, image, beneath, children}: {
    id: string;
    image: GridImage;
    beneath?: string;
    children: ReactNode;
}) {
    const map = useMap().current?.getMap();
    const beforeId = beneath && map?.style && map.getLayer(beneath) ? beneath : undefined;
    return (
        <Source type={"canvas"} id={id} canvas={image.canvas} coordinates={image.coordinates} animate={false}>
            {Children.map(children, (child) =>
                isValidElement<{ beforeId?: string }>(child) ? cloneElement(child, {beforeId}) : child)}
            <CanvasRefresh id={id} version={image.version}/>
        </Source>
    );
}
