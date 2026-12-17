import {useLayoutEffect, useMemo} from "react";
import type {Feature, FeatureCollection} from "geojson";
import type {GeoJSONSource} from "mapbox-gl";
import {Layer, Source, useMap} from "react-map-gl/mapbox";
import type {RobotGeometry} from "../../../hooks/useRobotDescription.ts";
import {FLEET_PEER_COLOR} from "../../../utils/fleetPeers.ts";
import {useLivePose, type LivePoseStore} from "../livePose.ts";
import {assembledMowerPlacement, buildMowerFeatures} from "../mapDisplayFeatures.ts";
import {AssembledMowerMarker} from "./AssembledMowerMarker.tsx";

const NO_ROBOTS: FeatureCollection = {type: "FeatureCollection", features: []};

interface LiveRobotProps {
    livePose: LivePoseStore;
    robot: RobotGeometry;
    offsetX: number;
    offsetY: number;
    datum: [number, number, number];
}

/** The mower image at the live pose; nothing until it can be placed. */
export function LiveMowerMarker({livePose, robot, offsetX, offsetY, datum, settings}: LiveRobotProps & {
    settings: Record<string, unknown>;
}) {
    const pose = useLivePose(livePose);
    const placement = assembledMowerPlacement(pose, offsetX, offsetY, datum, robot);
    return placement ? <AssembledMowerMarker values={settings} robot={robot} {...placement}/> : null;
}

/** Feeds the live pose into the source it is a child of. It creates nothing on the
 * map: a pose landing while a new style loads must not decide the layer order. */
function LiveRobotData({source, livePose, robot, offsetX, offsetY, datum, peers}: LiveRobotProps & {
    peers: Feature[];
    /** Injected by the parent Source. */
    source?: string;
}) {
    const map = useMap().current?.getMap();
    const pose = useLivePose(livePose);
    // While the mower image stands in for the drawing, a pose changes nothing here.
    const features = useMemo(() => pose && !assembledMowerPlacement(pose, offsetX, offsetY, datum, robot)
        ? [...buildMowerFeatures(pose, offsetX, offsetY, datum, robot), ...peers]
        : peers, [pose, offsetX, offsetY, datum, robot, peers]);
    // A style change replaces the source object, which must then be filled again.
    // Layout timing fills the source before the frame that created it can paint.
    const target = source && map?.style ? map.getSource<GeoJSONSource>(source) : undefined;
    useLayoutEffect(() => {
        target?.setData({type: "FeatureCollection", features});
    }, [target, features]);
    return null;
}

/**
 * Everything that moves on the map — this robot while its image is not shown,
 * and the fleet's other robots — in a source of its own. Mapbox re-tiles a
 * GeoJSON source as a whole on every change, so a pose must never share one with
 * the coverage path.
 *
 * Render it right AFTER the display-features Source: `beforeId` puts two of its
 * layers among that source's, and the rest belong right above them. Not inside
 * it: a Source unmounts its children while a new style loads.
 */
export function LiveRobotLayers({colors, ...live}: LiveRobotProps & {
    /** See peerDisplayFeatures. */
    peers: Feature[];
    colors: {mower: string; mowerOutline: string; halo: string};
}) {
    return (
        <Source type={"geojson"} id={"live-robots"} data={NO_ROBOTS}>
            <Layer type={"line"} id={"mower-heading-line"} beforeId={"dock-halo"}
                filter={['==', ['geometry-type'], 'LineString']}
                layout={{'line-cap': 'round', 'line-join': 'round'}}
                paint={{
                    'line-color': ['get', 'color'],
                    'line-width': ['get', 'width'],
                }}/>
            <Layer type={"symbol"} id={"fleet-peer-label"} beforeId={"dock-label"}
                filter={['==', ['get', 'feature_type'], 'fleet-peer']}
                layout={{
                    'text-field': ['get', 'name'],
                    'text-size': 11,
                    'text-font': ['Open Sans Bold'],
                    'text-offset': [0, 1.4],
                    'text-anchor': 'top',
                }}
                paint={{
                    'text-color': FLEET_PEER_COLOR,
                    'text-halo-color': colors.halo,
                    'text-halo-width': 1.5,
                }}/>
            {/* Mower footprint (robot shape from URDF) */}
            <Layer type={"fill"} id={"mower-footprint-fill"}
                filter={['==', ['get', 'feature_type'], 'mower-footprint']}
                paint={{
                    'fill-color': ['get', 'color'],
                    'fill-opacity': 0.55,
                }}/>
            <Layer type={"line"} id={"mower-footprint-outline"}
                filter={['==', ['get', 'feature_type'], 'mower-footprint']}
                paint={{
                    'line-color': colors.mowerOutline,
                    'line-width': 2,
                }}/>
            {/* Mower center point */}
            <Layer type={"circle"} id={"mower-point"}
                filter={['==', ['get', 'feature_type'], 'mower']}
                paint={{
                    'circle-radius': 4,
                    'circle-color': colors.mower,
                    'circle-stroke-color': colors.halo,
                    'circle-stroke-width': 1.5,
                }}/>
            {/* Other robots' center points */}
            <Layer type={"circle"} id={"display-points-halo"}
                filter={['==', ['get', 'feature_type'], 'fleet-peer']}
                paint={{
                    'circle-radius': 8,
                    'circle-color': colors.halo,
                    'circle-opacity': 0.9,
                }}/>
            <Layer type={"circle"} id={"display-points"}
                filter={['==', ['get', 'feature_type'], 'fleet-peer']}
                paint={{
                    'circle-radius': 5,
                    'circle-color': ['get', 'color'],
                }}/>
            <LiveRobotData {...live}/>
        </Source>
    );
}
