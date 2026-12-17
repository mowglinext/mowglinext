import {settingsCoordinate} from '../../../utils/settingsContract';
import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { Map as MapboxMap } from "mapbox-gl";
import { useWS } from "../../../hooks/useWS.ts";
import { useHighLevelStatus } from "../../../hooks/useHighLevelStatus.ts";
import {
    AbsolutePose,
    CoveragePlanPreview,
    LaserScan,
    Map as MapType,
    ObstacleArray,
    Path,
    TrackedObstacle,
} from "../../../types/ros.ts";
import {
    MowingFeature,
    PathFeature,
} from "../../../types/map.ts";
import { transpose } from "../../../utils/map.tsx";
import { rasterizeMowProgress } from "../../../utils/mowProgress.ts";
import { rasterizeLidarMap } from "../../../utils/lidarMap.ts";
import { GridImage, useGridImageStream } from "./useGridImageStream.ts";
import {createLivePoseStore, type LivePose} from "../livePose.ts";
import {useLatestThrottle} from "./useLatestThrottle.ts";
import {useThemeMode} from "../../../theme/ThemeContext.tsx";
import {MAP_RENDER_BUDGETS} from "./mapRenderBudget.ts";

export type MowProgressImage = GridImage;

const NO_SCAN: GeoJSON.FeatureCollection = {type: "FeatureCollection", features: []};

interface UseMapStreamsOptions {
    editMap: boolean;
    settings: Record<string, unknown>;
    offsetX: number;
    offsetY: number;
    datum: [number, number, number];
    setFeatures: React.Dispatch<React.SetStateAction<Record<string, MowingFeature>>>;
    setEditMap: React.Dispatch<React.SetStateAction<boolean>>;
    setMapKey: React.Dispatch<React.SetStateAction<string>>;
    mapInstanceRef: React.RefObject<MapboxMap | null>;
}

interface LidarRenderFrame {
    scan: LaserScan;
    pose: LivePose;
}

export function useMapStreams({
    editMap,
    settings,
    offsetX,
    offsetY,
    datum,
    setFeatures,
    setEditMap,
    setMapKey,
    mapInstanceRef,
}: UseMapStreamsOptions) {
    const [map, setMap] = useState<MapType | undefined>(undefined);
    const [path, setPath] = useState<CoveragePlanPreview | undefined>(undefined);
    const [plan, setPlan] = useState<Path | undefined>(undefined);
    const [lidarCollection, setLidarCollection] = useState<GeoJSON.FeatureCollection>(NO_SCAN);
    const [dynamicObstacles, setDynamicObstacles] = useState<TrackedObstacle[]>([]);
    // Debounce timer for tearing down the teleop joy stream. A single stray
    // non-MANUAL_MOWING/non-RECORDING frame (guard blip ahead of MainLogic) must
    // NOT kill teleop mid-drive — we only stop the joy stream after the mower has
    // stayed out of a joy-eligible state for a sustained window.
    const joyStopTimerRef = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);

    const highLevelStatus = useHighLevelStatus();
    const {displayMode} = useThemeMode();
    const renderBudget = MAP_RENDER_BUDGETS[displayMode];

    // Latest received pose, whole: the LiDAR scan is placed with it.
    const robotPoseRef = useRef<LivePose | null>(null);
    const [livePose] = useState(createLivePoseStore);
    const poseRender = useLatestThrottle<AbsolutePose>((pose) => {
        // position.x/y are optional on the wire. The old `?.x!` claimed
        // otherwise and drew the robot at NaN on a malformed pose; drop the
        // frame instead — the previous good pose stays on screen.
        const x = pose.pose?.pose?.position?.x;
        const y = pose.pose?.pose?.position?.y;
        if (x === undefined || y === undefined) return;
        livePose.set({x, y, heading: pose.motion_heading ?? 0});
    }, renderBudget.poseIntervalMs);

    const poseStream = useWS<AbsolutePose>(
        () => {
        },
        () => {
        },
        (e) => {
            const pose = e;
            robotPoseRef.current = {
                x: pose.pose?.pose?.position?.x ?? 0,
                y: pose.pose?.pose?.position?.y ?? 0,
                heading: pose.motion_heading ?? 0,
            };
            poseRender.push(pose);
        }
    );

    const mapStream = useWS<MapType>(
        () => {
        },
        () => {
        },
        (e) => {
            const parse = e;
            setMap(parse);
            setMapKey("live");
        }
    );

    const pathStream = useWS<CoveragePlanPreview>(
        () => {
        },
        () => {
        },
        (e) => {
            const parse = e;
            setPath(parse);
        }
    );

    const planStream = useWS<Path>(
        () => {
        },
        () => {
        },
        (e) => {
            const parse = e;
            setPlan(parse);
        }
    );

    const motionSession = useRef({connected: false, generation: 0});
    const rawJoyStream = useWS<string>(
        () => { motionSession.current.connected = false; motionSession.current.generation++; },
        () => { motionSession.current.connected = true; motionSession.current.generation++; },
        () => {},
    );
    const {sendJsonMessage: sendRawJoy} = rawJoyStream;
    const readMotionSession = useCallback(() => motionSession.current, []);
    const sendJoyMessage = useCallback((message: unknown) => {
        if (motionSession.current.connected) sendRawJoy(message, false);
    }, [sendRawJoy]);
    const joyStream = useMemo(() => ({
        ...rawJoyStream,
        motionSession: readMotionSession,
        // Commands are live input, never a queue to replay after reconnect.
        sendJsonMessage: sendJoyMessage,
    }), [rawJoyStream, sendJoyMessage, readMotionSession]);

    // Mow-progress overlay and the LiDAR anchor map are both OccupancyGrids
    // rasterized off the message handler (see useGridImageStream).
    const mowProgress = useGridImageStream(rasterizeMowProgress, offsetX, offsetY, datum);
    const lidarMap = useGridImageStream(rasterizeLidarMap, offsetX, offsetY, datum);
    const lidarRender = useLatestThrottle<LidarRenderFrame>(({scan, pose}) => {
        if (!scan.ranges) return;

        const rays: GeoJSON.Feature[] = [];
        const angleMin = scan.angle_min ?? 0;
        const angleInc = scan.angle_increment ?? 0;
        const rangeMin = scan.range_min ?? 0;
        const rangeMax = scan.range_max ?? 12;

        // Scan rays live in the lidar_link frame, which is mounted on the
        // chassis with a static base_footprint→lidar_link transform
        // (lidar_x/y forward+lateral offset, lidar_yaw heading offset — see
        // mowgli_robot.yaml). Compose that mount transform with the robot
        // pose so points land at their true map position instead of being
        // drawn as if the lidar sat at base_footprint with zero yaw.
        const lidarX = settingsCoordinate(settings["lidar_x"]) || 0;
        const lidarY = settingsCoordinate(settings["lidar_y"]) || 0;
        const lidarYaw = settingsCoordinate(settings["lidar_yaw"]) || 0;
        const cosH = Math.cos(pose.heading);
        const sinH = Math.sin(pose.heading);

        // Downsample: take every Nth point for performance
        const step = Math.max(1, Math.floor(scan.ranges.length / 90));
        for (let i = 0; i < scan.ranges.length; i += step) {
            const range = scan.ranges[i];
            if (range < rangeMin || range > rangeMax) continue;

            // Point in the lidar frame (lidar_yaw folded into the ray angle).
            const angle = angleMin + i * angleInc + lidarYaw;
            const px = range * Math.cos(angle);
            const py = range * Math.sin(angle);
            // lidar_link → base_footprint (rotate by lidar_yaw, translate by mount offset).
            const bx = lidarX + px;
            const by = lidarY + py;
            // base_footprint → map (rotate by robot heading, translate by pose).
            const endX = pose.x + bx * cosH - by * sinH;
            const endY = pose.y + bx * sinH + by * cosH;
            const endLonLat = transpose(offsetX, offsetY, datum, endY, endX);

            rays.push({
                type: "Feature",
                properties: { intensity: range < rangeMax * 0.8 ? "hit" : "far" },
                geometry: {
                    type: "Point",
                    coordinates: endLonLat,
                },
            });
        }
        setLidarCollection({
            type: "FeatureCollection",
            features: rays,
        });
    }, renderBudget.lidarIntervalMs);

    const lidarStream = useWS<LaserScan>(
        () => {
        },
        () => {
        },
        (e) => {
            const pose = robotPoseRef.current;
            if (!pose) return;
            lidarRender.push({scan: e, pose});
        }
    );

    const obstaclesStream = useWS<ObstacleArray>(
        () => {},
        () => {},
        (e) => {
            const parsed = e;
            if (parsed.obstacles) {
                // Only show persistent obstacles (status=1)
                setDynamicObstacles(parsed.obstacles.filter(o => o.status === 1));
            }
        }
    );

    const recordingTrajectoryStream = useWS<Path>(
        () => {
        },
        () => {
        },
        (e) => {
            const path = e;
            if (!path.poses || path.poses.length === 0) {
                // Recording cleared — remove trajectory feature
                setFeatures((oldFeatures) => {
                    const newFeatures = { ...oldFeatures };
                    delete newFeatures["recording-trajectory"];
                    return newFeatures;
                });
                return;
            }
            // Draw the recording trajectory as a line on the map
            const coords = path.poses.map(p =>
                transpose(offsetX, offsetY, datum, p.pose?.position?.y ?? 0, p.pose?.position?.x ?? 0)
            );
            setFeatures((oldFeatures) => ({
                ...oldFeatures,
                ["recording-trajectory"]: new PathFeature(
                    "recording-trajectory",
                    coords,
                    "#ff6600",
                    2,
                ),
            }));
        }
    );

    const {start: poseStart, stop: poseStop} = poseStream;
    const {start: mapStart, stop: mapStop} = mapStream;
    const {start: pathStart, stop: pathStop} = pathStream;
    const {start: joyStart, stop: joyStop} = joyStream;
    const {start: planStart, stop: planStop} = planStream;
    const {start: lidarStart, stop: lidarStop} = lidarStream;
    const {start: obstaclesStart, stop: obstaclesStop} = obstaclesStream;
    const {start: recordingStart, stop: recordingStop} = recordingTrajectoryStream;
    const {start: highLevelStart, stop: highLevelStop} = highLevelStatus;
    const {start: progressStart, stop: progressStop} = mowProgress.stream;
    const {start: lidarMapStart, stop: lidarMapStop} = lidarMap.stream;
    const {cancel: cancelProgress} = mowProgress;
    const {cancel: cancelLidarMap} = lidarMap;
    const stateName = highLevelStatus.highLevelStatus.state_name;
    useEffect(() => {
        // A later socket reopen cannot authorize a gesture from an old mode.
        motionSession.current.generation++;
    }, [stateName]);

    const datumLongitude = settings["datum_lon"];
    const datumLatitude = settings["datum_lat"];
    // Keep lidar layer on top of draw layers
    useEffect(() => {
        const m = mapInstanceRef.current;
        if (!m) return;
        try {
            if (m.getLayer("lidar-points")) {
                m.moveLayer("lidar-points");
            }
        } catch { /* layer may not exist yet */ }
    }, [lidarCollection, mapInstanceRef]);

    // Start/stop the view-mode streams. Triggered by EITHER editMap leaving
    // edit mode OR the datum becoming available — deliberately ONE effect,
    // not two: this used to be split into this editMap-keyed effect plus a
    // second, separately-declared datum-keyed effect below that ALSO called
    // start() on the exact same 8 streams. Both fired around the same time
    // on a normal page load (editMap starts false, datum usually arrives a
    // moment later), so every stream got torn down and re-subscribed twice
    // in quick succession — exactly the "re-subscribe storm" the datum-only
    // dependency comment below was already written to avoid once, just
    // reopened via a second effect duplicating the same start() calls.
    // Field-reported 2026-09-28: the "map" topic (large — full areas +
    // corridors + dock) pushing two ~1.35 MB updates within half a second,
    // slowing the browser down. Keyed on the datum VALUES only (not the
    // whole `settings` object, which gets a new identity on every poll) —
    // see the removed effect's own comment for why that distinction matters.
    useEffect(() => {
        if (editMap) {
            mapStop();
            poseStop();
            pathStop();
            planStop();
            poseRender.cancel();
            obstaclesStop();
            recordingStop();
            highLevelStop();
            setPath(undefined);
            setPlan(undefined);
            return;
        }
        if (
            datumLongitude == undefined ||
            datumLatitude == undefined
        ) {
            return;
        }
        highLevelStart("/api/mowglinext/subscribe/highLevelStatus");
        poseStart("/api/mowglinext/subscribe/pose");
        mapStart("/api/mowglinext/subscribe/map");
        pathStart("/api/mowglinext/subscribe/path");
        planStart("/api/mowglinext/subscribe/plan");
        obstaclesStart("/api/mowglinext/subscribe/obstacles");
        progressStart("/api/mowglinext/subscribe/mowProgress");
        lidarMapStart("/api/mowglinext/subscribe/lidarMap");
    }, [editMap, datumLongitude, datumLatitude, poseStart, mapStart, pathStart, joyStart, planStart, obstaclesStart, recordingStart, highLevelStart, progressStart, lidarMapStart, poseStop, mapStop, pathStop, joyStop, planStop, obstaclesStop, recordingStop, highLevelStop, progressStop, lidarMapStop, poseRender]);

    // Once fusion_graph publishes its LiDAR map the map REPLACES the raw scan
    // points: the points are what the map is built from, and drawing both just
    // hides the walls under a moving cloud. So the scan is only subscribed to
    // while its points can be shown.
    const drawsScan = !editMap && datumLongitude != undefined && datumLatitude != undefined && lidarMap.image == null;
    useEffect(() => {
        if (!drawsScan) return;
        lidarStart("/api/mowglinext/subscribe/lidar");
        return () => {
            lidarStop();
            lidarRender.cancel();
            setLidarCollection(NO_SCAN);
        };
    }, [drawsScan, lidarStart, lidarStop, lidarRender]);

    // Start joy + recording trajectory streams on RECORDING state
    useEffect(() => {
        if (stateName === "RECORDING") {
            clearTimeout(joyStopTimerRef.current);
            joyStopTimerRef.current = undefined;
            joyStart("/api/mowglinext/publish/joy");
            recordingStart("/api/mowglinext/subscribe/recordingTrajectory");
            setEditMap(false);
            return;
        }
        if (stateName === "MANUAL_MOWING") {
            clearTimeout(joyStopTimerRef.current);
            joyStopTimerRef.current = undefined;
            joyStart("/api/mowglinext/publish/joy");
            return;
        }
        // Leaving a joy-eligible state: DEBOUNCE the joy teardown so a single
        // stray guard frame (EMERGENCY/battery/boundary blip) can't kill teleop
        // mid-drive. The recording-trajectory cleanup can happen immediately —
        // it's only visual and re-subscribes instantly if RECORDING returns.
        if (joyStopTimerRef.current === undefined) {
            joyStopTimerRef.current = setTimeout(() => {
                joyStopTimerRef.current = undefined;
                joyStop();
            }, 1200);
        }
        recordingStop();
        // Clear trajectory feature when leaving recording mode
        setFeatures((oldFeatures) => {
            const newFeatures = { ...oldFeatures };
            delete newFeatures["recording-trajectory"];
            return newFeatures;
        });
    }, [stateName, joyStart, joyStop, recordingStart, recordingStop, setEditMap, setFeatures]);

    // Clear the joy-stop debounce on unmount so it can't fire after teardown.
    useEffect(() => {
        return () => clearTimeout(joyStopTimerRef.current);
    }, []);

    // Cleanup all streams on unmount
    useEffect(() => {
        return () => {
            poseStop();
            mapStop();
            pathStop();
            joyStop();
            planStop();
            poseRender.cancel();
            obstaclesStop();
            progressStop();
            cancelProgress();
            lidarMapStop();
            cancelLidarMap();
            recordingStop();
            highLevelStop();
        };
    }, [poseStop, mapStop, pathStop, joyStop, planStop, obstaclesStop, recordingStop, highLevelStop, progressStop, lidarMapStop, poseRender, cancelProgress, cancelLidarMap]);

    return {
        map,
        livePose,
        dynamicObstacles,
        setMap,
        path,
        plan,
        lidarCollection,
        mowProgressImage: mowProgress.image,
        lidarMapImage: lidarMap.image,
        highLevelStatus,
        joyStream,
    };
}
