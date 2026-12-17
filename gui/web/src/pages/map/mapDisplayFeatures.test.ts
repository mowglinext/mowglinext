import {describe, expect, it} from "vitest";
import type {RobotGeometry} from "../../hooks/useRobotDescription.ts";
import {DockFeatureBase, MowingAreaFeature, PathFeature} from "../../types/map.ts";
import {
    assembledMowerPlacement,
    buildDynObstacleFeatures,
    buildMapDisplayFeatures,
    buildMowerFeatures,
} from "./mapDisplayFeatures.ts";

describe("buildMapDisplayFeatures image fallbacks", () => {
    const makeDockHeading = (dock: DockFeatureBase) => ({
        type: "LineString" as const,
        coordinates: [dock.getCoordinates(), [1, 2]],
    });
    const makeFeatures = () => ({
        area: new MowingAreaFeature("area", 1),
        dock: new DockFeatureBase([1, 1], Math.PI / 2),
        path: new PathFeature("path", [[0, 0], [1, 1]], "green"),
    });

    it("keeps the dock drawing until its image is ready, and never draws editable polygons", () => {
        const collection = buildMapDisplayFeatures(makeFeatures(), false, makeDockHeading, "orange");
        expect(collection.features.map(({id}) => id)).toEqual(["dock", "path", "dock-heading"]);
    });

    it("hides the dock marker and generated heading together after image decode", () => {
        const collection = buildMapDisplayFeatures(makeFeatures(), true, makeDockHeading, "orange");
        expect(collection.features.map(({id}) => id)).toEqual(["path"]);
    });

    it("restores both dock fallbacks if the image is no longer ready", () => {
        const features = makeFeatures();
        expect(buildMapDisplayFeatures(features, true, makeDockHeading, "orange").features).toHaveLength(1);
        expect(buildMapDisplayFeatures(features, false, makeDockHeading, "orange").features).toHaveLength(3);
    });

    it("keeps the old zero-heading fallback but never promotes an image without heading data", () => {
        const features = {...makeFeatures(), dock: new DockFeatureBase([1, 1])};
        const collection = buildMapDisplayFeatures(features, false, makeDockHeading, "orange");
        expect(collection.features.map(({id}) => id)).toContain("dock-heading");
    });
});

const datum: [number, number, number] = [48, 2, 0];
const robot: RobotGeometry = {
    baseLength: 0.54, baseWidth: 0.4, baseHeight: 0.19, chassisCenterX: 0.18, wheelRadius: 0.04, wheelWidth: 0.04,
    wheelTrack: 0.32, wheelXOffset: 0, casterRadius: 0.03, casterXOffset: 0.4, casterTrack: 0.36, bladeRadius: 0.09,
    fromUrdf: true,
};

describe("live robot", () => {
    it("places the assembled mower at the pose and heading", () => {
        const placement = assembledMowerPlacement({x: 3, y: 4, heading: 1.2}, 0, 0, datum, robot)!;
        expect(placement.headingRad).toBeCloseTo(1.2, 5);
        expect(placement.longitude).toBeGreaterThan(2);
        expect(placement.latitude).toBeGreaterThan(48);
    });

    it.each([
        ["before any pose", null, robot],
        ["before the URDF", {x: 3, y: 4, heading: 0}, {...robot, fromUrdf: false}],
        ["on a malformed position", {x: Number.NaN, y: 4, heading: 0}, robot],
        ["on a malformed heading", {x: 3, y: 4, heading: Number.NaN}, robot],
    ])("has no placement %s", (_when, pose, geometry) => {
        expect(assembledMowerPlacement(pose, 0, 0, datum, geometry)).toBeUndefined();
    });

    it("draws marker, silhouette and heading line together, as plain GeoJSON", () => {
        const features = buildMowerFeatures({x: 0, y: 0, heading: 0}, 0, 0, datum, robot);
        expect(features.map(({id, geometry, properties}) => [id, geometry.type, properties?.feature_type as string])).toEqual([
            ["mower", "Point", "mower"],
            ["mower-footprint", "Polygon", "mower-footprint"],
            ["mower-wheel-l", "Polygon", "mower-footprint"],
            ["mower-wheel-r", "Polygon", "mower-footprint"],
            ["mower-blade", "Polygon", "mower-footprint"],
            ["mower-heading", "LineString", "heading"],
        ]);
        expect(features.every(feature => Object.getPrototypeOf(feature) === Object.prototype)).toBe(true);
    });
});

describe("buildDynObstacleFeatures", () => {
    it("closes each ring and skips obstacles that have no area", () => {
        const points = [{x: 0, y: 0, z: 0}, {x: 1, y: 0, z: 0}, {x: 1, y: 1, z: 0}];
        const {features} = buildDynObstacleFeatures(
            [{id: 7, polygon: {points}}, {id: 8, polygon: {points: points.slice(1)}}, {id: 9}], 0, 0, datum);
        expect(features).toHaveLength(1);
        expect(features[0]).toMatchObject({id: "dyn-obs-7", properties: {feature_type: "dyn-obstacle", obs_id: 7, obs_label: "7"}});
        const ring = (features[0].geometry as GeoJSON.Polygon).coordinates[0];
        expect(ring).toHaveLength(4);
        expect(ring[3]).toEqual(ring[0]);
    });
});
