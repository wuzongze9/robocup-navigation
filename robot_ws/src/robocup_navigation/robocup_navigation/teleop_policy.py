"""Shared manual speed policy; navigation limits remain independent."""
import math

MANUAL_LIMITS = {"x": 0.40, "y": 0.10, "yaw": 0.80}
MANUAL_DEFAULTS = {"linear": 0.20, "angular": 0.50}
NAV_LIMITS = {"x": 0.15, "y": 0.10, "yaw": 0.40}
AXES = ("x", "y", "yaw")
GUARD_STATUS_MAX_AGE = 0.50


def guard_mode_limits(settings):
    nav = dict(zip(AXES, (settings["max_linear_x"], settings["max_linear_y"], settings["max_angular_z"])))
    manual = dict(zip(AXES, (settings["manual_max_linear_x"], settings["manual_max_linear_y"], settings["manual_max_angular_z"])))
    return {"nav": nav, "manual": {axis: min(manual[axis], MANUAL_LIMITS[axis]) for axis in AXES}}


def manual_speed_profile(health, demo=False, mapping=False):
    result = {"hard_limits": dict(MANUAL_LIMITS), "defaults": dict(MANUAL_DEFAULTS),
              "available": False, "limits": None, "legacy_guard": False,
              "reason": "等待速度守护就绪"}
    if demo:
        return dict(result, available=True, limits=dict(MANUAL_LIMITS), reason="离线演示速度范围")
    age = health.get("guard_age")
    if (not health.get("connected") or not health.get("guard_ready") or isinstance(age, bool)
            or not isinstance(age, (int, float)) or not math.isfinite(age) or not 0 <= age <= GUARD_STATUS_MAX_AGE):
        return result
    guard = health.get("guard") or {}
    if not isinstance(guard, dict):
        return dict(result, reason="守护状态格式无效")
    modes = guard.get("mode_limits")
    if modes is None:
        old = guard.get("limits") or {}
        if not isinstance(old, dict):
            return dict(result, reason="守护速度上限格式无效")
        raw = dict(zip(AXES, (old.get("max_linear_x"), old.get("max_linear_y"), old.get("max_angular_z"))))
        result["legacy_guard"] = True
    else:
        raw = modes.get("manual") if isinstance(modes, dict) else None
    if not isinstance(raw, dict):
        return dict(result, reason="守护未报告有效的手动速度上限")
    limits = {}
    for axis in AXES:
        value = raw.get(axis)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            return dict(result, reason="守护报告的手动速度上限无效")
        limits[axis] = min(value, MANUAL_LIMITS[axis])
    if mapping:
        limits = {axis: min(limits[axis], cap) for axis,cap in zip(AXES,(0.25,0.10,0.35))}
        result['defaults'] = {'linear': 0.20, 'angular': 0.30}
    return dict(result, available=True, limits=limits,
                reason="当前为旧版守护上限，更新底盘后可使用更高档位" if result["legacy_guard"] else "当前手动速度上限已就绪")
