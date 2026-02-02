# dsf/missions/goto_point.py
import math
from dsf.core.convert import wrap_angle, clamp


DEFAULT_GOTO_PARAMS_ROVER = dict(
    goal_radius=0.12,
    hold_time=1.0,

    turn_only_angle=math.radians(25),
    align_angle=math.radians(6),

    v_max=0.65,
    v_min=0.1,
    slow_v=0.15,
    slow_dist=0.25,

    w_max=1.2,

    kp_yaw=1.8,
    kp_dist=1.2,

    stop_v=0.03,
    stop_w=0.10,
)

def goto_point_step(telemetry, goal: tuple[float, float, float], state: dict, params: dict = DEFAULT_GOTO_PARAMS_ROVER):
    if "mode" not in state:
        state["mode"] = "TURN"     # TURN | DRIVE | DONE
        state["hold"] = 0.0
        state["last_t"] = None

    snap = telemetry.get_latest()
    t = float(snap.get("timestamp", 0.0))

    if state["last_t"] is None:
        state["last_t"] = t
        return False, 0.0, 0.0

    dt = max(0.0, min(0.2, t - state["last_t"]))
    state["last_t"] = t
    if dt <= 0.0:
        return False, 0.0, 0.0

    x = float(snap.get("x", 0.0))
    y = float(snap.get("y", 0.0))
    z = float(snap.get("z", 0.0))
    yaw = float(snap.get("yaw", 0.0))

    gx, gy, gz = goal
    dx, dy, dz = gx - x, gy - y, gz - z
    dist = math.hypot(dx, dy, dz) # euclidean distance to goal
    target_yaw = math.atan2(dy, dx) # angle to goal
    yaw_err = wrap_angle(target_yaw - yaw) # yaw error to goal

    moving = (
        abs(snap.get("odom_vx", 0.0)) > params["stop_v"]
        or abs(snap.get("imu_wz", 0.0)) > params["stop_w"]
    )

    # goal reached (robust): in radius + not moving for hold_time
    if dist < params["goal_radius"] and not moving:
        state["hold"] += dt
    else:
        state["hold"] = 0.0

    if state["hold"] >= params["hold_time"]:
        state["mode"] = "DONE"
        return True, 0.0, 0.0

    # TURN
    if state["mode"] == "TURN":
        v = 0.0
        w = clamp(params["kp_yaw"] * yaw_err, -params["w_max"], params["w_max"])
        if abs(yaw_err) < params["align_angle"]:
            state["mode"] = "DRIVE"
            w = 0.0
        return False, v, w

    # DRIVE
    if abs(yaw_err) > params["turn_only_angle"]:
        state["mode"] = "TURN"
        return False, 0.0, clamp(params["kp_yaw"] * yaw_err, -params["w_max"], params["w_max"])

    v_cmd = clamp(params["kp_dist"] * dist, 0.0, params["v_max"])
    if dist > params["goal_radius"]:
        v_cmd = max(params["v_min"], v_cmd)
    else:
        v_cmd = 0.0

    yaw_scale = clamp(1.0 - abs(yaw_err) / params["turn_only_angle"], 0.0, 1.0)
    v = v_cmd * yaw_scale
    w = clamp(params["kp_yaw"] * yaw_err, -params["w_max"], params["w_max"])

    if dist < params["slow_dist"]:
        v = min(v, params["slow_v"])

    return False, v, w
