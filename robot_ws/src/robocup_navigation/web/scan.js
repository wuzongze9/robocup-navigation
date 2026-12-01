"use strict";
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.RoboCupScan = api;
})(typeof globalThis !== "undefined" ? globalThis : this, () => {
  const DEFAULT_MAX_AGE = 1000;
  const MAX_POINTS = 720;
  const finite = (value) => typeof value === "number" && Number.isFinite(value);

  function cleanPoints(points) {
    if (!Array.isArray(points)) return null;
    const result = [];
    for (const point of points) {
      if (!Array.isArray(point) || point.length !== 2) return null;
      if (typeof point[0] !== "number" || typeof point[1] !== "number") return null;
      const x = point[0], y = point[1];
      if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
      result.push([x, y]);
      if (result.length > MAX_POINTS) return null;
    }
    return result;
  }

  // Orange preview: the operator's draft pose applied to the laser as seen
  // from base_footprint.  Nothing here publishes a pose or a velocity.
  function previewPoints(basePoints, draft) {
    if (!Array.isArray(basePoints) || !draft || !finite(draft.x) || !finite(draft.y)) return [];
    const yaw = finite(draft.yaw) ? draft.yaw : 0;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const result = [];
    for (const point of basePoints) {
      if (!Array.isArray(point) || point.length !== 2) continue;
      const bx = Number(point[0]), by = Number(point[1]);
      if (!Number.isFinite(bx) || !Number.isFinite(by)) continue;
      result.push({ x: draft.x + c * bx - s * by, y: draft.y + s * bx + c * by });
    }
    return result;
  }

  // Fine adjustment of an initial-pose draft: 5 cm per press by default.
  function nudge(point, axis, delta) {
    if (!point || !finite(point.x) || !finite(point.y)) throw new Error("草稿坐标无效");
    if (axis !== "x" && axis !== "y") throw new Error("未知微调轴");
    if (!finite(delta)) throw new Error("微调量无效");
    return { ...point, [axis]: point[axis] + delta };
  }

  // World -> screen for an already-map-frame point.  The view transform is
  // applied exactly once; map origin, resolution and rotation must never be
  // applied again to laser points.
  function projectPoint(point, view) {
    const dx = point.x - view.center.x, dy = point.y - view.center.y;
    const c = Math.cos(view.rotation), s = Math.sin(view.rotation);
    return { x: view.width / 2 + view.pan.x + view.scale * (c * dx - s * dy),
             y: view.height / 2 + view.pan.y - view.scale * (s * dx + c * dy) };
  }

  class ScanLayer {
    constructor(options = {}) {
      const maxAge = options && Number.isFinite(options.maxAge) && options.maxAge > 0 ? options.maxAge : DEFAULT_MAX_AGE;
      this.maxAge = maxAge;
      this.generation = 0;
      this.epoch = null;      // epoch of the displayed frame
      this.staleEpoch = null; // epoch that must no longer be drawn
      this.data = null;
      this.reason = "尚未收到激光数据";
      this.receivedAt = 0;
      this.expiresAt = 0;
      this.count = 0;
    }

    // Drop what is on screen and refuse anything older than this moment.
    invalidate(reason, options = {}) {
      if (options.requireNewEpoch && this.epoch) this.staleEpoch = this.epoch;
      this.generation += 1;
      this.data = null;
      this.expiresAt = 0;
      this.epoch = null;
      this.count = 0;
      this.reason = typeof reason === "string" && reason ? reason : "激光已清除，等待新数据";
      return this.generation;
    }

    // Adopt the server's current epoch; a change invalidates the layer.
    noteEpoch(epoch) {
      if (typeof epoch !== "string" || !epoch) return false;
      if (this.epoch && epoch !== this.epoch) {
        this.invalidate("定位或地图已更新，等待新激光", { requireNewEpoch: true });
        return true;
      }
      if (!this.epoch && this.staleEpoch && epoch !== this.staleEpoch) {
        this.staleEpoch = null;
        this.reason = "等待新激光";
      }
      return false;
    }

    // Accept one response only when it still belongs to the current context.
    accept(response, context = {}) {
      const now = Number(context.now);
      if (context.generation !== undefined && context.generation !== this.generation) return false;
      if (!response || typeof response !== "object") return false;
      if (response.mode !== context.mode) return false;
      if ((response.map_id || null) !== (context.mapId || null)) return false;
      if (this.staleEpoch !== null && response.epoch === this.staleEpoch) {
        this.reason = "已丢弃上一轮定位的激光";
        return false;
      }
      const mapPoints = cleanPoints(response.map_points);
      const basePoints = cleanPoints(response.base_points);
      if (mapPoints === null || basePoints === null) {
        this.data = null;
        this.reason = "激光点数据无效";
        return false;
      }
      const reported = Number(response.age);
      const elapsed = Number.isFinite(now) && Number.isFinite(context.startedAt) ? Math.max(0, now - context.startedAt) : 0;
      const age = Math.max(0, Number.isFinite(reported) ? reported * 1000 : this.maxAge, elapsed);
      if (age >= this.maxAge) {
        this.data = null;
        this.expiresAt = 0;
        this.reason = "激光数据已过期，等待新数据";
        return false;
      }
      this.data = {
        mapPoints, basePoints, ageMs: age,
        frame: typeof response.scan_frame === "string" ? response.scan_frame : "",
        stationary: response.stationary === true,
        mapTfOk: response.map_tf_ok === true,
        baseTfOk: response.base_tf_ok === true,
        demo: response.demo_only === true,
      };
      this.epoch = typeof response.epoch === "string" ? response.epoch : null;
      this.staleEpoch = null;
      this.count = mapPoints.length;
      this.reason = typeof response.reason === "string" ? response.reason : "";
      this.receivedAt = Number.isFinite(now) ? now : 0;
      this.expiresAt = this.receivedAt + (this.maxAge - age);
      return true;
    }

    fail(message) {
      this.data = null;
      this.expiresAt = 0;
      this.count = 0;
      this.reason = typeof message === "string" && message ? message : "激光请求失败";
    }

    active(now = 0) {
      return Boolean(this.data && now < this.expiresAt);
    }

    expire(now = 0) {
      if (this.data && now >= this.expiresAt) {
        this.data = null;
        this.expiresAt = 0;
        this.count = 0;
        this.reason = "激光数据已过期，等待新数据";
        return true;
      }
      return false;
    }
  }

  return { ScanLayer, previewPoints, nudge, projectPoint, DEFAULT_MAX_AGE, MAX_POINTS };
});
