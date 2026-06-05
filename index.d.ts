// Type definitions for str8-path.
//
// Geometry arguments/results are JSTS geometries. They're typed loosely here as
// `JstsGeometry` to avoid coupling to a specific JSTS type-resolution setup;
// pass real `jsts.geom.*` instances at runtime.

export type JstsGeometry = any;

export interface PathResult {
  /** The path as a JSTS LineString. */
  line: JstsGeometry;
  /** Total Euclidean length of the path. */
  length: number;
  /** Clearance (distance to the nearest wall) along the path interior. */
  clearance: { min: number; mean: number };
  /** The path as plain points, source end first. */
  points: { x: number; y: number }[];
}

export interface FindPathOptions {
  /**
   * 0 = shortest / taut, 1 = hug the centre of the corridor. The dial mostly
   * bites where there's a choice (holes, open space); on a hole-free polygon the
   * skeleton route is unique and inherently central. Default 0.5.
   */
  centrality?: number;
  /** Round the path (clearance-safe). Default true. */
  smooth?: boolean;
}

export interface PathFinderOptions {
  /**
   * Boundary sampling resolution for region sources/sinks, as a divisor of the
   * container's larger span (higher = finer). Default 60.
   */
  boundarySamples?: number;
}

/**
 * Routes central paths through a polygon via its straight skeleton (str8) using
 * JSTS geometries for input/output.
 */
export class PathFinder {
  /** Load the str8 WASM and JSTS once. Await before constructing. Idempotent. */
  static init(): Promise<void>;

  /** @param polygon a JSTS Polygon (with optional holes) — the container. */
  constructor(polygon: JstsGeometry, options?: PathFinderOptions);

  /**
   * Central path from `source` to `sink` (any JSTS geometries — Point,
   * LineString, Polygon, Multi*), boundary-to-boundary. Returns null if no path.
   */
  findPath(source: JstsGeometry, sink: JstsGeometry, options?: FindPathOptions): PathResult | null;

  /** The precomputed straight skeleton: flat (x,y,time) vertices + face index lists. */
  readonly skeleton: { vertices: Float32Array; faces: number[][] };
}
