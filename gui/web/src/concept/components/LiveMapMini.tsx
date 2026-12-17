import {memo} from "react";
import {motion} from "framer-motion";
import {useThemeMode} from "../../theme/ThemeContext.tsx";

/**
 * Dashboard-scale live garden view. Quiet polygon, soft fill, single
 * focal robot dot with a Gaussian-blur halo + sonar pulse, contour
 * lines as ambient texture. No labels inside the canvas -- the data
 * lives in the surrounding glass card.
 */

export interface MiniArea {
  /** Outer ring in normalised units (0..1). */
  outer: {x: number; y: number}[];
  /** Obstacle holes in normalised units (0..1) — punched out via even-odd. */
  holes?: {x: number; y: number}[][];
}

/** Mow-progress overlay image placed in the same normalised 0..1 space. */
export interface MiniProgress {
  /** PNG data URL (mowed cells lime, unmowed transparent). */
  url: string;
  /** Rect in normalised units (0..1): top-left corner + size. */
  x: number;
  y: number;
  w: number;
  h: number;
}

interface LiveMapMiniProps {
  /** Polygon in normalised units (0..1). Legacy single-area / demo path. */
  polygon?: {x: number; y: number}[];
  /** All recorded areas (outer ring + holes), normalised 0..1. Takes
   *  precedence over `polygon` when non-empty. */
  polygons?: MiniArea[];
  /** Geographic coverage is drawn only from the real progress grid. */
  progress?: MiniProgress | null;
  /** Robot position 0..1. */
  robot?:   {x: number; y: number; heading: number};
  /** Saved dock in the same normalised space. Omitted until known. */
  dock?: {x: number; y: number};
  height?: number;
}

/** Build an SVG path (M/L … Z) from a normalised ring. */
function ringPath(ring: {x: number; y: number}[], toX: (x: number) => number, toY: (y: number) => number): string {
  if (ring.length === 0) return "";
  return ring.map((p, i) => `${i === 0 ? "M" : "L"} ${toX(p.x).toFixed(1)} ${toY(p.y).toFixed(1)}`).join(" ") + " Z";
}

const DEFAULT_POLY = [
  {x: 0.18, y: 0.20},
  {x: 0.62, y: 0.10},
  {x: 0.86, y: 0.32},
  {x: 0.82, y: 0.68},
  {x: 0.55, y: 0.84},
  {x: 0.22, y: 0.74},
  {x: 0.12, y: 0.46},
];

interface GardenLayersProps {
  polygon: {x: number; y: number}[];
  polygons?: MiniArea[];
  progress: MiniProgress | null;
  w: number;
  h: number;
}

/** Areas and mowed cells. Memoised apart from the robot: its position changes
 *  several times a second, the garden almost never. */
const GardenLayers = memo(function GardenLayers({polygon, polygons, progress, w, h}: GardenLayersProps) {
  const toX = (x: number) => x * w;
  const toY = (y: number) => y * h;

  // Prefer the real multi-area set; fall back to the single legacy polygon.
  const areas: MiniArea[] = (polygons && polygons.length > 0)
    ? polygons
    : [{outer: polygon}];

  // One even-odd path per area (outer ring + hole rings) so obstacles are
  // punched out. The union drives the clip for the coverage/progress overlay.
  const areaPaths = areas.map(a =>
    [ringPath(a.outer, toX, toY), ...(a.holes ?? []).map(hole => ringPath(hole, toX, toY))]
      .filter(Boolean)
      .join(" ")
  );
  const clipPathD = areaPaths.join(" ");

  return (
    <>
      {/* areas -- soft fill + clean edge, holes punched via even-odd */}
      {areaPaths.map((d, i) => (
        <motion.path
          key={i}
          d={d}
          fillRule="evenodd"
          fill="url(#lawnFill)"
          stroke="url(#lawnEdge)"
          strokeWidth={1.4}
          strokeLinejoin="round"
          initial={{pathLength: 0, opacity: 0}}
          animate={{pathLength: 1, opacity: 1}}
          transition={{duration: 1.2, ease: [0.2, 0.7, 0.2, 1], delay: 0.2}}
        />
      ))}

      {/* overlay clipped to the union of all areas */}
      <defs>
        <clipPath id="polyClip"><path d={clipPathD} clipRule="evenodd"/></clipPath>
      </defs>
      <g clipPath="url(#polyClip)">
        {progress && (
          // Real mowed-cell overlay (same raster MapPage draws). Non-uniform
          // scale matches the page's per-axis normalisation, so preserve none.
          <motion.image
            href={progress.url}
            x={toX(progress.x)} y={toY(progress.y)}
            width={progress.w * w} height={progress.h * h}
            preserveAspectRatio="none"
            style={{imageRendering: "pixelated"}}
            initial={{opacity: 0}} animate={{opacity: 1}}
            transition={{duration: 0.4}}
          />
        )}
      </g>
    </>
  );
});

export function LiveMapMini({
  polygon = DEFAULT_POLY,
  polygons,
  progress = null,
  robot,
  dock,
  height = 200,
}: LiveMapMiniProps) {
  const {displayMode} = useThemeMode();
  const w = 600;
  const h = height * (w / 600);
  const toX = (x: number) => x * w;
  const toY = (y: number) => y * h;

  return (
    <div style={{position: "relative", width: "100%", height, overflow: "hidden"}}>
      <svg
        data-testid="live-map-mini"
        viewBox={`0 0 ${w} ${h}`}
        width="100%"
        height={height}
        preserveAspectRatio="xMidYMid meet"
        style={{display: "block"}}
      >
        <defs>
          <radialGradient id="lawnFill" cx="50%" cy="50%" r="55%">
            <stop offset="0%" stopColor="rgba(124, 255, 178, 0.22)"/>
            <stop offset="100%" stopColor="rgba(124, 255, 178, 0.06)"/>
          </radialGradient>
          <linearGradient id="lawnEdge" x1="0" y1="0" x2="1" y2="1">
            <stop offset="0%" stopColor="rgba(124, 255, 178, 1)"/>
            <stop offset="100%" stopColor="rgba(69, 214, 232, 0.6)"/>
          </linearGradient>
          <filter id="robotGlow">
            <feGaussianBlur stdDeviation="6"/>
            <feComposite in2="SourceGraphic" operator="over"/>
          </filter>
        </defs>

        {/* contour atmosphere */}
        <g fill="none" stroke="rgba(124,255,178,0.07)" strokeWidth={0.7}>
          <path d={`M -20 ${h * 0.4} Q ${w * 0.3} ${h * 0.3}, ${w * 0.55} ${h * 0.42} T ${w + 20} ${h * 0.36}`}/>
          <path d={`M -20 ${h * 0.55} Q ${w * 0.35} ${h * 0.46}, ${w * 0.6} ${h * 0.6} T ${w + 20} ${h * 0.54}`}/>
          <path d={`M -20 ${h * 0.7} Q ${w * 0.4} ${h * 0.62}, ${w * 0.65} ${h * 0.76} T ${w + 20} ${h * 0.7}`}/>
        </g>

        <GardenLayers polygon={polygon} polygons={polygons} progress={progress} w={w} h={h}/>

        {/* robot dot */}
        {robot && <g data-testid="mini-map-robot" transform={`translate(${toX(robot.x)} ${toY(robot.y)})`}>
          {/* outer glow */}
          <circle r={14} fill="rgba(124,255,178,0.55)" filter="url(#robotGlow)"/>
          {/* heading wedge -- ENU yaw (0=+X east, 90=+Y north). Arrow base
              points up in SVG; canvas flips Y so up == north. Mapping is
              rotate(90 - heading): heading 0 (east) -> +90 -> right;
              heading 90 (north) -> 0 -> up. */}
          <g transform={`rotate(${90 - robot.heading})`}>
            <path d="M 0 -16 L -4 -4 L 4 -4 Z" fill="var(--lime)" opacity={0.9}/>
          </g>
          {/* core */}
          <circle r={5.5} fill="var(--bg-deep)" stroke="var(--lime)" strokeWidth={1.6}/>
          <circle r={3.2} fill="var(--lime)"/>
          {displayMode === "visual" && (
            <motion.circle
              r={5.5}
              fill="none"
              stroke="rgba(124,255,178,0.65)"
              strokeWidth={1}
              initial={{r: 5.5, opacity: 0.55}}
              animate={{r: [5.5, 28], opacity: [0.55, 0]}}
              transition={{duration: 1.8, ease: "easeOut", repeat: Infinity}}
            />
          )}
        </g>}

        {/* Only draw a dock supplied by the map; no decorative fallback. */}
        {dock && <g data-testid="mini-map-dock" transform={`translate(${toX(dock.x)} ${toY(dock.y)})`}>
          <rect x={-6} y={-3} width={12} height={6} rx={2}
                fill="rgba(243, 168, 92, 0.14)"
                stroke="var(--amber)" strokeWidth={1}/>
          <circle cx={0} cy={0} r={1.2} fill="var(--amber)"/>
        </g>}
      </svg>
    </div>
  );
}
