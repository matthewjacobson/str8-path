import { test } from 'node:test';
import assert from 'node:assert/strict';

import { PathFinder } from '../src/index.js';
import { loadJsts } from '../src/geo.js';

await PathFinder.init();
const jsts = await loadJsts();
const gf = new jsts.geom.GeometryFactory();
const C = (x, y) => new jsts.geom.Coordinate(x, y);
const ring = (pts) => gf.createLinearRing(pts.map(([x, y]) => C(x, y)));
const poly = (shell, holes = []) => gf.createPolygon(ring(shell), holes.map(ring));
const point = (x, y) => gf.createPoint(C(x, y));
const square = (cx, cy, h) => poly([[cx - h, cy - h], [cx + h, cy - h], [cx + h, cy + h], [cx - h, cy + h], [cx - h, cy - h]]);

const RECT = poly([[0, 0], [400, 0], [400, 300], [0, 300], [0, 0]]);
const L = poly([[0, 0], [300, 0], [300, 120], [120, 120], [120, 300], [0, 300], [0, 0]]);

test('constructor precomputes a skeleton', () => {
  const pf = new PathFinder(L);
  assert.ok(pf.skeleton.faces.length >= 4);
});

test('point-to-point returns a jsts LineString and rich result', () => {
  const pf = new PathFinder(RECT);
  const r = pf.findPath(point(40, 40), point(360, 260), { centrality: 0.5 });
  assert.ok(r, 'expected a path');
  assert.equal(r.line.getGeometryType(), 'LineString');
  assert.ok(r.length > 0);
  assert.ok(r.points.length >= 2);
  assert.ok(typeof r.clearance.mean === 'number');
});

test('centrality dial: direct is taut, central hugs the middle (open container)', () => {
  const pf = new PathFinder(RECT);
  const direct = pf.findPath(point(40, 40), point(360, 260), { centrality: 0, smooth: false });
  const central = pf.findPath(point(40, 40), point(360, 260), { centrality: 1, smooth: false });
  // Direct ≈ straight diagonal; central bows out and keeps more clearance.
  const straight = Math.hypot(320, 220);
  assert.ok(Math.abs(direct.length - straight) < 1, `direct should be ~straight (${straight.toFixed(0)}), got ${direct.length.toFixed(0)}`);
  assert.ok(central.clearance.mean > direct.clearance.mean + 10, 'central should keep more clearance');
});

test('polygon-to-polygon connects boundary to boundary on facing edges', () => {
  const pf = new PathFinder(L);
  const r = pf.findPath(square(260, 60, 20), square(60, 260, 20), { centrality: 0.5 });
  assert.ok(r);
  // First point on region A's boundary (its left edge x≈240), last on region B's top edge (y≈240).
  assert.ok(Math.abs(r.points[0].x - 240) < 5, `A endpoint x=${r.points[0].x}`);
  const last = r.points[r.points.length - 1];
  assert.ok(Math.abs(last.y - 240) < 5, `B endpoint y=${last.y}`);
});

test('routes around a hole', () => {
  const holed = poly([[0, 0], [200, 0], [200, 200], [0, 200], [0, 0]], [[[80, 80], [120, 80], [120, 120], [80, 120], [80, 80]]]);
  const pf = new PathFinder(holed);
  const r = pf.findPath(point(20, 100), point(180, 100), { centrality: 0.8 });
  assert.ok(r);
  // The straight line (length 160) would cross the hole; the path must be longer.
  assert.ok(r.length > 160, `expected detour > 160, got ${r.length.toFixed(0)}`);
});

test('accepts a LineString as a source', () => {
  const pf = new PathFinder(RECT);
  const lineSrc = gf.createLineString([C(30, 30), C(30, 270)]);
  const r = pf.findPath(lineSrc, point(370, 150), { centrality: 0.4 });
  assert.ok(r);
  assert.equal(r.line.getGeometryType(), 'LineString');
});
