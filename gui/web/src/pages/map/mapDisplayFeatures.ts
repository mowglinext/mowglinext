import type {Feature, FeatureCollection, LineString} from "geojson";
import type {RobotGeometry} from "../../hooks/useRobotDescription.ts";
import type {TrackedObstacle} from "../../types/ros.ts";
import {
    DockFeatureBase,
    DynObstacleFeature,
    LineFeatureBase,
    MowerFeatureBase,
    MowingFeature,
    MowingFeatureBase,
    RobotPartFeature,
} from "../../types/map.ts";
import {drawLine, drawRobotSilhouette, itranspose, transpose} from "../../utils/map.tsx";
import {getMowerHeadingRad, hasValidMapPosition} from "./components/mapImageMarkerMath.ts";
import type {LivePose} from "./livePose.ts";

type DisplayFeature = Feature & {id?: string | number};
type Datum = [number, number, number];

/** Mapbox sees only plain GeoJSON, never our feature classes. */
const toDisplayFeature = (feature: MowingFeature): DisplayFeature => ({
    type: "Feature",
    id: feature.id,
    geometry: feature.geometry,
    properties: feature.properties,
});

/** Build the GeoJSON source for the display-only map layers that stand still:
 * paths, plan, recording and dock. Image readiness hides the complete existing
 * dock representation; until then, marker and heading remain together as the
 * fallback.
 */
export function buildMapDisplayFeatures(
    features: Record<string, MowingFeature>,
    dockImageReady: boolean,
    makeDockHeading: (dock: DockFeatureBase) => LineString,
    dockHeadingColor: string,
): FeatureCollection {
    const displayFeatures: DisplayFeature[] = Object.values(features)
        .filter((feature) => !(feature instanceof MowingFeatureBase))
        .filter((feature) => !dockImageReady || (feature.id !== "dock" && feature.id !== "dock-heading"))
        .map(toDisplayFeature);

    const dock = features.dock;
    if (!dockImageReady && dock instanceof DockFeatureBase) {
        displayFeatures.push({
            type: "Feature",
            id: "dock-heading",
            geometry: makeDockHeading(dock),
            properties: {color: dockHeadingColor, width: 3, feature_type: "dock-heading"},
        });
    }

    return {type: "FeatureCollection", features: displayFeatures};
}

export interface MowerPlacement {
    longitude: number;
    latitude: number;
    headingRad: number;
}

/** Where the assembled mower image can be drawn, or undefined while it cannot
 * (no URDF yet, or a malformed pose) and buildMowerFeatures stands in for it. */
export function assembledMowerPlacement(
    pose: LivePose | null, offsetX: number, offsetY: number, datum: Datum, robot: RobotGeometry,
): MowerPlacement | undefined {
    if (!pose || !robot.fromUrdf) return undefined;
    const position = transpose(offsetX, offsetY, datum, pose.y, pose.x);
    const headingRad = getMowerHeadingRad(
        [position, drawLine(offsetX, offsetY, datum, pose.y, pose.x, pose.heading)],
        (lng, lat) => itranspose(offsetX, offsetY, datum, lat, lng));
    if (!hasValidMapPosition(position) || headingRad === undefined) return undefined;
    return {longitude: position[0], latitude: position[1], headingRad};
}

/** The drawn robot: centre point, heading line and the URDF silhouette (chassis
 * + drive wheels + blade), so it matches the sensors-page model exactly. */
export function buildMowerFeatures(
    pose: LivePose, offsetX: number, offsetY: number, datum: Datum, robot: RobotGeometry,
): Feature[] {
    const position = transpose(offsetX, offsetY, datum, pose.y, pose.x);
    const headingEnd = drawLine(offsetX, offsetY, datum, pose.y, pose.x, pose.heading);
    const silhouette = drawRobotSilhouette(offsetX, offsetY, datum, pose.y, pose.x, pose.heading, robot);
    return [
        new MowerFeatureBase(position),
        new RobotPartFeature("mower-footprint", silhouette.chassis, "#00a6ff"),
        new RobotPartFeature("mower-wheel-l", silhouette.wheelL, "#0b2e3f"),
        new RobotPartFeature("mower-wheel-r", silhouette.wheelR, "#0b2e3f"),
        new RobotPartFeature("mower-blade", silhouette.blade, "#ff6b6b"),
        new LineFeatureBase("mower-heading", [position, headingEnd], "#ff0000", "heading"),
    ].map(toDisplayFeature);
}

/** Tracked obstacles as semi-transparent polygons. */
export function buildDynObstacleFeatures(
    obstacles: TrackedObstacle[], offsetX: number, offsetY: number, datum: Datum,
): FeatureCollection {
    return {
        type: "FeatureCollection",
        features: obstacles.flatMap((obstacle) => {
            const points = obstacle.polygon?.points ?? [];
            if (points.length < 3) return [];
            const ring = points.map(p => transpose(offsetX, offsetY, datum, p.y ?? 0, p.x ?? 0));
            // Close the polygon ring (GeoJSON requires first == last)
            ring.push(ring[0]);
            return [toDisplayFeature(new DynObstacleFeature(`dyn-obs-${obstacle.id}`, ring, obstacle.id ?? 0))];
        }),
    };
}
