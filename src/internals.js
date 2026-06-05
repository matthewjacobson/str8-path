// Geometry-backend-agnostic path algorithm. Everything that needs the container
// polygon goes through a `geo` object (see geo.js): contains, clearanceAt,
// segmentInside, clampInside. Ported from the str8 pathfinding sketch.

const EPS_TIME = 1e-6;
export const dist2d = (ax, ay, bx, by) => Math.hypot(ax - bx, ay - by);
const lerp = (a, b, t) => a + (b - a) * t;

/** Skeleton edge graph from str8's { vertices:[x,y,time,...], faces:[[i..]] }. */
export function buildSkeletonGraph(skel) {
  const v = skel.vertices;
  const n = v.length / 3;
  const nodes = new Array(n);
  for (let i = 0; i < n; i++) nodes[i] = { x: v[i * 3], y: v[i * 3 + 1], t: v[i * 3 + 2] };
  const seen = new Set();
  const edges = [];
  for (const face of skel.faces) {
    for (let k = 0; k < face.length; k++) {
      const a = face[k];
      const b = face[(k + 1) % face.length];
      if (nodes[a].t <= EPS_TIME && nodes[b].t <= EPS_TIME) continue; // polygon boundary edge
      const key = a < b ? a * n + b : b * n + a;
      if (seen.has(key)) continue;
      seen.add(key);
      edges.push({ a, b, len: dist2d(nodes[a].x, nodes[a].y, nodes[b].x, nodes[b].y) });
    }
  }
  return { nodes, edges };
}

export function projectPointToSegment(px, py, a, b) {
  const vx = b.x - a.x, vy = b.y - a.y;
  const L2 = vx * vx + vy * vy || 1e-12;
  let t = ((px - a.x) * vx + (py - a.y) * vy) / L2;
  t = Math.max(0, Math.min(1, t));
  const x = a.x + t * vx, y = a.y + t * vy;
  return { x, y, t, dist: dist2d(px, py, x, y) };
}

/** Even-odd point-in-ring (ring = array of [x,y]); for skeleton-face lookup. */
export function pointInRing(ring, x, y) {
  let inside = false;
  for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
    const xi = ring[i][0], yi = ring[i][1], xj = ring[j][0], yj = ring[j][1];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

export function dijkstra(adj, start, goal) {
  const N = adj.length;
  const dist = new Array(N).fill(Infinity);
  const prev = new Array(N).fill(-1);
  const done = new Array(N).fill(false);
  dist[start] = 0;
  for (;;) {
    let u = -1, best = Infinity;
    for (let i = 0; i < N; i++) if (!done[i] && dist[i] < best) { best = dist[i]; u = i; }
    if (u === -1 || u === goal) break;
    done[u] = true;
    for (const { to, w } of adj[u]) if (dist[u] + w < dist[to]) { dist[to] = dist[u] + w; prev[to] = u; }
  }
  if (dist[goal] === Infinity) return null;
  const path = [];
  for (let u = goal; u !== -1; u = prev[u]) path.push(u);
  return path.reverse();
}

// --- refinement -------------------------------------------------------------

function shortcutOK(geo, p, q, minClearance) {
  if (!geo.segmentInside(p, q)) return false;
  if (minClearance <= 0) return true;
  const len = dist2d(p.x, p.y, q.x, q.y);
  const steps = Math.max(8, Math.ceil(len / (minClearance * 0.5)));
  for (let s = 0; s <= steps; s++) {
    const u = s / steps;
    if (geo.clearanceAt(p.x + (q.x - p.x) * u, p.y + (q.y - p.y) * u) < minClearance) return false;
  }
  return true;
}

/** Clearance-bounded string-pull: 0 = taut/direct, larger = fat/central. */
export function stringPull(path, geo, { minClearance = 0 } = {}) {
  if (!path || path.length <= 2) return path;
  const out = [path[0]];
  let i = 0;
  while (i < path.length - 1) {
    let j = path.length - 1;
    for (; j > i + 1; j--) if (shortcutOK(geo, path[i], path[j], minClearance)) break;
    out.push(path[j]);
    i = j;
  }
  return out.map((p) => ({ x: p.x, y: p.y, t: geo.clearanceAt(p.x, p.y) }));
}

/** Wall-aware corner rounding (never bulges outside). */
export function smoothPath(path, geo, { iterations = 2, minClearance } = {}) {
  if (!path || path.length < 3) return path;
  if (minClearance == null) {
    const maxT = Math.max(1e-9, ...path.map((p) => p.t || 0));
    minClearance = 0.05 * maxT;
  }
  const ok = (p) => geo.clearanceAt(p.x, p.y) >= minClearance;
  let pts = path.map((p) => ({ x: p.x, y: p.y }));
  for (let it = 0; it < iterations; it++) {
    if (pts.length < 3) break;
    const out = [pts[0]];
    for (let i = 1; i < pts.length - 1; i++) {
      const a = pts[i - 1], v = pts[i], b = pts[i + 1];
      const q = { x: v.x * 0.75 + a.x * 0.25, y: v.y * 0.75 + a.y * 0.25 };
      const r = { x: v.x * 0.75 + b.x * 0.25, y: v.y * 0.75 + b.y * 0.25 };
      const mid = { x: (q.x + r.x) / 2, y: (q.y + r.y) / 2 };
      const last = out[out.length - 1];
      if (ok(q) && ok(r) && ok(mid) && geo.segmentInside(last, q) && geo.segmentInside(q, r)) out.push(q, r);
      else out.push(v);
    }
    out.push(pts[pts.length - 1]);
    pts = out;
  }
  return pts.map((p) => ({ x: p.x, y: p.y, t: geo.clearanceAt(p.x, p.y) }));
}

export function pathStats(path) {
  let length = 0;
  for (let i = 1; i < path.length; i++) length += dist2d(path[i - 1].x, path[i - 1].y, path[i].x, path[i].y);
  const mid = path.slice(1, -1).map((p) => p.t);
  return {
    length,
    minClearance: mid.length ? Math.min(...mid) : 0,
    meanClearance: mid.length ? mid.reduce((a, b) => a + b, 0) / mid.length : 0,
  };
}

export { EPS_TIME, lerp };
