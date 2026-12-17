import {useLayoutEffect} from "react";
import type {Feature} from "geojson";
import type {ReactElement, ReactNode} from "react";
import {render} from "@testing-library/react";
import {beforeEach, describe, expect, it, vi} from "vitest";
import type {RobotGeometry} from "../../../hooks/useRobotDescription.ts";
import {createLivePoseStore} from "../livePose.ts";
import {LiveRobotLayers} from "./LiveRobots";

interface FakeSource {
  id: string;
  data: unknown;
  setData: (data: unknown) => void;
}

const state = vi.hoisted(() => ({
  style: {} as object | null,
  sources: new Map<string, FakeSource>(),
}));

vi.mock("react-map-gl/mapbox", async () => {
  const React = await import("react");
  return {
    Source: ({id, data, children}: {id: string; data: unknown; children?: ReactNode}) => {
      let source = state.sources.get(id);
      if (!source) {
        const created: FakeSource = {id, data, setData: () => {}};
        created.setData = vi.fn((next: unknown) => {
          created.data = next;
        });
        source = created;
        state.sources.set(id, source);
      }
      return React.createElement(
        React.Fragment,
        null,
        React.Children.map(children, (child) =>
          React.isValidElement(child)
            ? React.cloneElement(child as ReactElement<{source?: string}>, {source: id})
            : child,
        ),
      );
    },
    Layer: () => null,
    useMap: () => ({
      current: {
        getMap: () => ({
          style: state.style,
          getSource: (id: string) => state.sources.get(id),
        }),
      },
    }),
  };
});

const robot: RobotGeometry = {
  baseLength: 0.54, baseWidth: 0.4, baseHeight: 0.19, chassisCenterX: 0.18,
  wheelRadius: 0.04, wheelWidth: 0.04, wheelTrack: 0.32, wheelXOffset: 0,
  casterRadius: 0.03, casterXOffset: 0.4, casterTrack: 0.36, bladeRadius: 0.09,
  fromUrdf: false,
};

const peers: Feature[] = [{
  type: "Feature",
  geometry: {type: "Point", coordinates: [2.01, 48.01]},
  properties: {feature_type: "fleet-peer", name: "West", color: "#ff0"},
}];

let paintSnapshots: unknown[] = [];

/** A layout effect runs before paint, after the live-robots source was created. */
function PaintProbe() {
  useLayoutEffect(() => {
    paintSnapshots.push(state.sources.get("live-robots")?.data);
  });
  return null;
}

function featureTypes(snapshot: unknown): string[] {
  const collection = snapshot as {features?: Array<{properties?: {feature_type?: string}}>};
  return (collection.features ?? []).map((feature) => feature.properties?.feature_type ?? "");
}

describe("LiveRobotLayers source data", () => {
  beforeEach(() => {
    state.style = {};
    state.sources.clear();
    paintSnapshots = [];
  });

  it("fills the source before its first paint and after a style change replaces it", () => {
    const livePose = createLivePoseStore();
    livePose.set({x: 1, y: 2, heading: 0.5});
    const props = {
      livePose,
      robot,
      offsetX: 0,
      offsetY: 0,
      datum: [48, 2, 0] as [number, number, number],
      peers,
      colors: {mower: "#fff", mowerOutline: "#000", halo: "#0f0"},
    };

    const view = render(
      <>
        <LiveRobotLayers {...props}/>
        <PaintProbe/>
      </>,
    );

    expect(paintSnapshots).toHaveLength(1);
    expect(featureTypes(paintSnapshots[0])).toEqual(expect.arrayContaining(["mower", "mower-footprint", "heading", "fleet-peer"]));
    expect(featureTypes(paintSnapshots[0])).toHaveLength(7);

    // A map style change replaces the map's source object; the next commit must
    // seed it before that frame paints instead of with an empty collection.
    state.style = {};
    state.sources.clear();
    paintSnapshots = [];
    view.rerender(
      <>
        <LiveRobotLayers {...props}/>
        <PaintProbe/>
      </>,
    );

    expect(paintSnapshots).toHaveLength(1);
    expect(featureTypes(paintSnapshots[0])).toEqual(expect.arrayContaining(["mower", "mower-footprint", "heading", "fleet-peer"]));
    expect(featureTypes(paintSnapshots[0])).toHaveLength(7);
    expect(paintSnapshots[0]).toEqual(state.sources.get("live-robots")?.data);
  });
});
