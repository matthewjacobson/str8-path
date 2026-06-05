// JSTS-backed geometry backend for the container polygon.
//
// Container predicates (contains / covers) use a fully-wired JSTS polygon;
// clearance and nearest-boundary queries use an STRtree index we build over the
// boundary edges (the browser/npm JSTS bundle ships STRtree but not
// IndexedFacetDistance, so we index the facets ourselves).

let _jsts = null;

/**
 * Load a fully-wired JSTS. The published bundle is UMD: importing it sets a
 * global in browsers / Node-ESM, and exposes the namespace as the module's
 * default under CJS-style bundling — we accept whichever is present.
 */
export async function loadJsts() {
  if (_jsts) return _jsts;
  const mod = await import('jsts/dist/jsts.min.js');
  _jsts = (typeof globalThis !== 'undefined' && globalThis.jsts) || mod.default || mod;
  if (!_jsts || !_jsts.geom || !_jsts.geom.GeometryFactory) {
    throw new Error('str8-path: could not load a usable jsts build.');
  }
  return _jsts;
}

function ptSeg(px, py, ax, ay, bx, by) {
  const vx = bx - ax, vy = by - ay;
  const L2 = vx * vx + vy * vy || 1e-12;
  let t = ((px - ax) * vx + (py - ay) * vy) / L2;
  t = Math.max(0, Math.min(1, t));
  const x = ax + t * vx, y = ay + t * vy;
  return { d: Math.hypot(px - x, py - y), x, y };
}

/**
 * Build the geometry backend from polygon rings ([ [ [x,y], ... ], ...holes ]).
 * @param jsts  a loaded jsts namespace
 * @param rings outer ring first, then holes
 */
export function makeGeo(jsts, rings) {
  const gf = new jsts.geom.GeometryFactory();
  const C = (x, y) => new jsts.geom.Coordinate(x, y);
  const close = (pts) => {
    const a = pts.slice();
    const f = a[0], l = a[a.length - 1];
    if (f[0] !== l[0] || f[1] !== l[1]) a.push(f);
    return a;
  };
  const linRing = (pts) => gf.createLinearRing(close(pts).map(([x, y]) => C(x, y)));
  const polygon = gf.createPolygon(linRing(rings[0]), rings.slice(1).map((r) => linRing(r)));

  // Boundary edges + STRtree index.
  const edges = [];
  for (const r of rings) for (let i = 0; i < r.length; i++) {
    const a = r[i], b = r[(i + 1) % r.length];
    edges.push([a[0], a[1], b[0], b[1]]);
  }
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const r of rings) for (const [x, y] of r) {
    if (x < minX) minX = x; if (y < minY) minY = y;
    if (x > maxX) maxX = x; if (y > maxY) maxY = y;
  }
  const span = Math.max(maxX - minX, maxY - minY) || 1;
  const outer = rings[0];
  const centroid = {
    x: outer.reduce((s, p) => s + p[0], 0) / outer.length,
    y: outer.reduce((s, p) => s + p[1], 0) / outer.length,
  };

  const tree = new jsts.index.strtree.STRtree();
  for (const e of edges) {
    const env = new jsts.geom.Envelope(C(e[0], e[1]));
    env.expandToInclude(C(e[2], e[3]));
    tree.insert(env, e);
  }
  // Nearest boundary edge to a point, via expanding STRtree window.
  const nearest = (x, y) => {
    let r = span / 16;
    for (let it = 0; it < 24; it++) {
      const env = new jsts.geom.Envelope(x - r, x + r, y - r, y + r);
      let items = tree.query(env);
      if (items && items.toArray) items = items.toArray();
      let best = null;
      for (const e of items) {
        const pr = ptSeg(x, y, e[0], e[1], e[2], e[3]);
        if (!best || pr.d < best.d) best = pr;
      }
      if (best && (best.d <= r || items.length >= edges.length)) return best;
      r *= 2;
    }
    return { d: Infinity, x, y };
  };

  const pt = (x, y) => gf.createPoint(C(x, y));

  return {
    rings, polygon, edges, bounds: { minX, minY, maxX, maxY }, span, centroid,
    contains: (x, y) => polygon.contains(pt(x, y)),
    clearanceAt: (x, y) => nearest(x, y).d,
    nearestBoundary: (x, y) => { const n = nearest(x, y); return { x: n.x, y: n.y }; },
    segmentInside(p, q) {
      if (Math.abs(p.x - q.x) < 1e-9 && Math.abs(p.y - q.y) < 1e-9) return polygon.contains(pt(p.x, p.y));
      return polygon.covers(gf.createLineString([C(p.x, p.y), C(q.x, q.y)]));
    },
    clampInside(P) {
      if (polygon.contains(pt(P.x, P.y))) return { x: P.x, y: P.y };
      const n = nearest(P.x, P.y);
      // Nudge a hair inward so it's strictly interior.
      return { x: n.x + (centroid.x - n.x) * 1e-3, y: n.y + (centroid.y - n.y) * 1e-3 };
    },
  };
}
