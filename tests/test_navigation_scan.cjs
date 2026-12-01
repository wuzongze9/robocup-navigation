"use strict";
const test = require("node:test"), assert = require("node:assert/strict");
const { ScanLayer, previewPoints, nudge, projectPoint } = require("../robot_ws/src/robocup_navigation/web/scan.js");

const frame = (extra = {}) => ({
  epoch: "e1", map_id: "map-a", mode: "navigation", scan_frame: "laser",
  age: 0.05, stationary: true, map_tf_ok: true, base_tf_ok: true,
  map_points: [[1, 2]], base_points: [[0.5, 0]], reason: "", ...extra,
});
const context = (layer, now, extra = {}) => ({
  generation: layer.generation, now, startedAt: now, mapId: "map-a", mode: "navigation", ...extra,
});

test("draft rotation of 90 degrees matches the robot frame", () => {
  const points = previewPoints([[1, 0], [0, 1]], { x: 2, y: 3, yaw: Math.PI / 2 });
  assert.ok(Math.abs(points[0].x - 2) < 1e-9);
  assert.ok(Math.abs(points[0].y - 4) < 1e-9);
  assert.ok(Math.abs(points[1].x - 1) < 1e-9);
  assert.ok(Math.abs(points[1].y - 3) < 1e-9);
});

test("laser points are projected once, never through map origin or resolution", () => {
  const view = { center: { x: 0, y: 0 }, scale: 10, rotation: 0, pan: { x: 0, y: 0 }, width: 200, height: 100 };
  const screen = projectPoint({ x: 2, y: -1 }, view);
  assert.equal(screen.x, 120);
  assert.equal(screen.y, 60);
  // A map origin offset or 0.05 m/cell resolution would change this result.
  const shifted = projectPoint({ x: 2.05, y: -1 }, view);
  assert.equal(shifted.x, 120.5);
});

test("the overlay stays aligned after zoom, pan and rotation", () => {
  const view = { center: { x: 2, y: 3 }, scale: 25, rotation: Math.PI / 6, pan: { x: 7, y: -4 }, width: 320, height: 200 };
  const a = { x: 1, y: 1 }, b = { x: 4, y: 5 };
  const world = Math.hypot(b.x - a.x, b.y - a.y);
  const pa = projectPoint(a, view), pb = projectPoint(b, view);
  assert.ok(Math.abs(Math.hypot(pb.x - pa.x, pb.y - pa.y) - view.scale * world) < 1e-6);
  const rotated = { ...view, rotation: view.rotation + Math.PI / 2 };
  const qa = projectPoint(a, rotated), qb = projectPoint(b, rotated);
  assert.ok(Math.abs(Math.hypot(qb.x - qa.x, qb.y - qa.y) - view.scale * world) < 1e-6);
});

test("an expired frame disappears instead of lingering", () => {
  const layer = new ScanLayer({ maxAge: 1000 });
  const now = 1000;
  assert.equal(layer.accept(frame(), context(layer, now)), true);
  assert.equal(layer.active(now + 500), true);
  assert.equal(layer.expire(now + 500), false);
  assert.equal(layer.expire(now + 2000), true);
  assert.equal(layer.active(now + 2000), false);
  assert.equal(layer.count, 0);
});

test("a late response from an older epoch is never drawn", () => {
  const layer = new ScanLayer();
  const now = 1000;
  assert.equal(layer.accept(frame(), context(layer, now)), true);
  layer.invalidate("已重新提交初始位姿", { requireNewEpoch: true });
  assert.equal(layer.accept(frame(), context(layer, now + 10)), false);
  assert.equal(layer.active(now + 20), false);
  assert.equal(layer.accept(frame({ epoch: "e2" }), context(layer, now + 20)), true);
});

test("a response for another map or mode is refused", () => {
  const layer = new ScanLayer();
  const now = 1000;
  assert.equal(layer.accept(frame({ map_id: "map-b" }), context(layer, now)), false);
  assert.equal(layer.accept(frame({ mode: "mapping" }), context(layer, now)), false);
  assert.equal(layer.accept(frame(), context(layer, now, { mapId: "map-b" })), false);
});

test("a response that arrives already stale is dropped", () => {
  const layer = new ScanLayer({ maxAge: 1000 });
  const now = 2000;
  assert.equal(layer.accept(frame({ age: 1.5 }), context(layer, now)), false);
  assert.equal(layer.active(now), false);
  // A slow request counts too: five seconds of round trip cannot be fresh.
  assert.equal(layer.accept(frame({ age: 0 }), context(layer, now, { startedAt: now - 5000 })), false);
});

test("malformed point data is refused instead of drawn", () => {
  const layer = new ScanLayer();
  const now = 1000;
  assert.equal(layer.accept(frame({ map_points: [[1, "2"]] }), context(layer, now)), false);
  assert.equal(layer.accept(frame({ map_points: [[1, 2, 3]] }), context(layer, now)), false);
  assert.equal(layer.accept(frame({ base_points: null }), context(layer, now)), false);
  assert.equal(layer.accept(frame({ map_points: new Array(721).fill([1, 2]) }), context(layer, now)), false);
});

test("a request started before an invalidation cannot land afterwards", () => {
  const layer = new ScanLayer();
  const now = 1000;
  const staleContext = context(layer, now);
  layer.invalidate("模式切换");
  assert.equal(layer.accept(frame(), staleContext), false);
});

test("nudging the draft moves it 5 cm and never mutates the original", () => {
  const draft = { x: 1, y: 2, yaw: 0.3, kind: "initial" };
  const moved = nudge(draft, "x", 0.05);
  assert.equal(moved.x, 1.05);
  assert.equal(moved.y, 2);
  assert.equal(moved.yaw, 0.3);
  assert.equal(draft.x, 1);
  assert.throws(() => nudge(draft, "z", 0.05));
  assert.throws(() => nudge({ x: NaN, y: 0 }, "x", 0.05));
});

test("previewing and nudging publish nothing and touch no network", () => {
  const base = [[1, 0]];
  const before = JSON.stringify(base);
  const original = globalThis.fetch;
  let calls = 0;
  globalThis.fetch = () => { calls += 1; throw new Error("no network in preview"); };
  try {
    previewPoints(base, { x: 0, y: 0, yaw: 1.2 });
    nudge({ x: 0, y: 0, yaw: 1.2 }, "y", -0.05);
  } finally {
    globalThis.fetch = original;
  }
  assert.equal(calls, 0);
  assert.equal(JSON.stringify(base), before);
});
