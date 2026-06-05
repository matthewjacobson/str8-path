import { init as str8Init, buildFromPolygon } from '@matthewjacobson/str8';
import { loadJsts, makeGeo } from './geo.js';
import {
  buildSkeletonGraph, projectPointToSegment, pointInRing, dijkstra,
  stringPull, smoothPath, pathStats, dist2d,
} from './internals.js';

const EPS_TIME = 1e-6;
let jstsRef = null;

/**
 * Routes "nice" central paths through a polygon via its straight skeleton.
 *
 * ```js
 * await PathFinder.init();
 * const pf = new PathFinder(containerPolygon);     // a jsts Polygon (+holes)
 * const result = pf.findPath(source, sink);        // any jsts Geometry each
 * // result: { line, length, clearance: {min, mean}, points } | null
 * ```
 */
export class PathFinder {
  /** Load the str8 WASM and jsts once. Idempotent; await before constructing. */
  static async init() {
    const [, jsts] = await Promise.all([str8Init(), loadJsts()]);
    jstsRef = jsts;
  }

  /**
   * @param {object} polygon  a jsts Polygon (with optional holes) — the container.
   * @param {object} [options]
   * @param {number} [options.boundarySamples=60] sampling resolution along region
   *   boundaries, as a fraction of the container's larger span (higher = finer).
   */
  constructor(polygon, options = {}) {
    if (!jstsRef) throw new Error('str8-path: call `await PathFinder.init()` before constructing a PathFinder.');
    this.jsts = jstsRef;
    this.gf = new this.jsts.geom.GeometryFactory();
    this.polygon = polygon;

    this.rings = PathFinder.#polygonToRings(polygon);
    this.skel = buildFromPolygon(this.rings);
    if (!this.skel) throw new Error('str8-path: failed to build a straight skeleton for the polygon.');

    this.graph = buildSkeletonGraph(this.skel);
    this.geo = makeGeo(this.jsts, this.rings);
    this.maxClearance = Math.max(1e-9, ...this.graph.nodes.map((n) => n.t));
    this._sampleStep = (this.geo.span || 1) / (options.boundarySamples || 60);
  }

  /**
   * Find a central path from `source` to `sink` (any jsts geometries),
   * boundary-to-boundary.
   *
   * @param {object} source  jsts Geometry (Point / LineString / Polygon / Multi*).
   * @param {object} sink    jsts Geometry.
   * @param {object} [options]
   * @param {number} [options.centrality=0.5] 0 = shortest/taut, 1 = hug the centre.
   * @param {boolean} [options.smooth=true]   round the path.
   * @returns {{line:object,length:number,clearance:{min:number,mean:number},points:{x:number,y:number}[]}|null}
   */
  findPath(source, sink, options = {}) {
    const centrality = options.centrality == null ? 0.5 : Math.max(0, Math.min(1, options.centrality));
    const smooth = options.smooth !== false;
    const alpha = centrality * 16;

    const srcPts = this.#samplePoints(source);
    const dstPts = this.#samplePoints(sink);
    if (!srcPts.length || !dstPts.length) return null;
    const srcGoal = PathFinder.#mean(srcPts);
    const dstGoal = PathFinder.#mean(dstPts);

    // Fresh weighted graph (edge weight depends on alpha) + temp nodes.
    const { nodes, edges } = this.graph;
    const work = nodes.map((n) => ({ ...n }));
    const adj = work.map(() => []);
    const link = (i, j, w) => { adj[i].push({ to: j, w }); adj[j].push({ to: i, w }); };
    const edgeW = (len, c) => len * (1 + alpha * (1 - c / this.maxClearance));
    for (const e of edges) link(e.a, e.b, edgeW(e.len, (work[e.a].t + work[e.b].t) / 2));

    const baseN = work.length;
    const faceContaining = (P) => {
      for (const face of this.skel.faces) {
        const ring = face.map((i) => [work[i].x, work[i].y]);
        if (pointInRing(ring, P.x, P.y)) return face;
      }
      return null;
    };
    // Attach a boundary point; return its node id (face-node, goal-weighted).
    const attach = (P0, goal) => {
      const P = this.geo.clampInside(P0);
      const face = faceContaining(P);
      if (face) {
        let best = null;
        for (const idx of face) {
          if (work[idx].t <= EPS_TIME) continue;
          const d = dist2d(P.x, P.y, work[idx].x, work[idx].y);
          const score = d + dist2d(work[idx].x, work[idx].y, goal.x, goal.y);
          if (best && score >= best.score) continue;
          if (!this.geo.segmentInside(P, work[idx])) continue;
          best = { idx, d, score };
        }
        if (best) {
          const pid = work.length; work.push({ x: P.x, y: P.y, t: 0 }); adj.push([]);
          link(pid, best.idx, best.d);
          return pid;
        }
      }
      // fallback: nearest skeleton edge projection
      let be = null;
      for (const e of edges) {
        const pr = projectPointToSegment(P.x, P.y, work[e.a], work[e.b]);
        if (!be || pr.dist < be.pr.dist) be = { pr, e };
      }
      if (!be) return null;
      const projId = work.length;
      work.push({ x: be.pr.x, y: be.pr.y, t: work[be.e.a].t + (work[be.e.b].t - work[be.e.a].t) * be.pr.t });
      adj.push([]);
      const pid = work.length; work.push({ x: P.x, y: P.y, t: 0 }); adj.push([]);
      link(pid, projId, dist2d(P.x, P.y, be.pr.x, be.pr.y));
      for (const end of [be.e.a, be.e.b]) link(projId, end, edgeW(dist2d(be.pr.x, be.pr.y, work[end].x, work[end].y), (work[projId].t + work[end].t) / 2));
      return pid;
    };

    // Virtual super-source over the source samples, super-sink over the sink.
    const S = work.length; work.push({ x: srcGoal.x, y: srcGoal.y, t: 0 }); adj.push([]);
    for (const p of srcPts) { const pid = attach(p, dstGoal); if (pid != null) link(S, pid, 0); }
    const T = work.length; work.push({ x: dstGoal.x, y: dstGoal.y, t: 0 }); adj.push([]);
    for (const p of dstPts) { const pid = attach(p, srcGoal); if (pid != null) link(pid, T, 0); }

    const idxPath = dijkstra(adj, S, T);
    if (!idxPath) return null;
    let pts = idxPath.slice(1, -1).map((i) => ({ x: work[i].x, y: work[i].y, t: work[i].t }));
    if (pts.length < 2) return null;

    pts = stringPull(pts, this.geo, { minClearance: centrality * 0.4 * this.maxClearance });
    if (smooth) pts = smoothPath(pts, this.geo, {});

    const stats = pathStats(pts);
    const line = this.gf.createLineString(pts.map((p) => new this.jsts.geom.Coordinate(p.x, p.y)));
    return {
      line,
      length: stats.length,
      clearance: { min: stats.minClearance, mean: stats.meanClearance },
      points: pts.map((p) => ({ x: p.x, y: p.y })),
    };
  }

  /** The computed straight skeleton ({ vertices, faces }), for inspection. */
  get skeleton() { return this.skel; }

  // --- helpers --------------------------------------------------------------

  static #polygonToRings(polygon) {
    const coords = (ring) => ring.getCoordinates().map((c) => [c.x, c.y]);
    const rings = [coords(polygon.getExteriorRing())];
    const nh = polygon.getNumInteriorRing();
    for (let i = 0; i < nh; i++) rings.push(coords(polygon.getInteriorRingN(i)));
    return rings;
  }

  static #mean(pts) {
    let x = 0, y = 0;
    for (const p of pts) { x += p.x; y += p.y; }
    return { x: x / pts.length, y: y / pts.length };
  }

  // Reduce any jsts geometry to a set of (densified) boundary sample points.
  #samplePoints(geom) {
    const step = this._sampleStep;
    const densify = (cs) => {
      const out = [];
      for (let i = 0; i < cs.length - 1; i++) {
        const a = cs[i], b = cs[i + 1];
        const L = Math.hypot(b.x - a.x, b.y - a.y);
        const n = Math.max(1, Math.ceil(L / step));
        for (let k = 0; k < n; k++) { const u = k / n; out.push({ x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u }); }
      }
      const last = cs[cs.length - 1];
      if (last) out.push({ x: last.x, y: last.y });
      return out;
    };
    const type = geom.getGeometryType();
    if (type === 'Point') { const c = geom.getCoordinate(); return [{ x: c.x, y: c.y }]; }
    if (type === 'Polygon') return densify(geom.getExteriorRing().getCoordinates());
    if (type === 'LineString' || type === 'LinearRing') return densify(geom.getCoordinates());
    if (type.startsWith('Multi') || type === 'GeometryCollection') {
      const out = [];
      for (let i = 0; i < geom.getNumGeometries(); i++) out.push(...this.#samplePoints(geom.getGeometryN(i)));
      return out;
    }
    return densify(geom.getCoordinates());
  }
}
