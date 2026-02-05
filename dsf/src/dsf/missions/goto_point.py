# dsf/missions/goto_point.py
import math
import time
from dsf.core.convert import wrap_angle, clamp


DEFAULT_GOTO_PARAMS_ROVER = dict(
    # ----------------------------
    # Goal / done criteria (robust)
    # ----------------------------
    goal_radius_enter=0.18,   # [m] enter goal-zone (was 0.12)
    goal_radius_exit=0.25,    # [m] leave goal-zone hysteresis
    hold_time=0.8,            # [s] how long we must "settle" in goal-zone

    # Motion detection thresholds (noise-tolerant)
    stop_v=0.05,              # [m/s] moving if odom_vx_lp > stop_v (general)
    stop_v_goal=0.06,         # [m/s] moving near goal-zone (slightly higher tolerance)
    stop_w=0.12,              # [rad/s] for IMU wz if enabled
    use_imu_for_moving=False, # set True if IMU wz is clean/filtered

    # ----------------------------
    # Mode switching (hysteresis)
    # ----------------------------
    turn_only_angle=math.radians(25),  # [rad] if yaw_err larger -> turn in place
    align_angle=math.radians(8),       # [rad] when smaller -> switch TURN->DRIVE

    # ----------------------------
    # Linear speed
    # ----------------------------
    v_max=0.65,
    v_min=0.10,
    slow_v=0.15,
    slow_dist=0.30,           # [m] start slowing a bit earlier

    # ----------------------------
    # Angular speed
    # ----------------------------
    w_max=1.2,

    # Gains
    kp_yaw=1.5,
    kp_dist=1.1,

    # ----------------------------
    # Command smoothing (slew rate limits)
    # ----------------------------
    dv_max=0.60,              # m/s^2
    dw_max=2.50,              # rad/s^2

    # ----------------------------
    # Target yaw lock near goal (safer)
    # ----------------------------
    yaw_lock_dist=0.25,               # [m] only lock very near
    yaw_lock_align=math.radians(15),  # [rad] only lock when reasonably aligned

    # ----------------------------
    # Final approach tuning (very effective)
    # ----------------------------
    final_dist=0.35,                   # [m] activate final approach parameters
    turn_only_angle_final=math.radians(18),
    align_angle_final=math.radians(6),
    w_max_final=0.85,
    slow_v_final=0.10,

    # ----------------------------
    # Filtering / robustness
    # ----------------------------
    odom_vx_lpf_alpha=0.25,   # [0..1] low-pass for moving detection
)


def _slew(prev: float, target: float, rate: float, dt: float) -> float:
    """Limit change per time: |x - prev| <= rate * dt"""
    if dt <= 0.0:
        return prev
    max_step = rate * dt
    if target > prev + max_step:
        return prev + max_step
    if target < prev - max_step:
        return prev - max_step
    return target


def goto_point_step(
    telemetry,
    goal: tuple[float, float],
    state: dict,
    params: dict = DEFAULT_GOTO_PARAMS_ROVER,
):
    """
    2D go-to-point (robust):
    - goal = (gx, gy)
    - outputs (done, v, w)
    """

    # ----------------------------
    # init state
    # ----------------------------
    if "mode" not in state:
        state["mode"] = "TURN"            # TURN | DRIVE | DONE
        state["hold"] = 0.0
        state["last_t"] = None
        state["v_last"] = 0.0
        state["w_last"] = 0.0
        state["target_yaw_lock"] = None
        state["in_goal_zone"] = False
        state["odom_vx_lp"] = 0.0

    # ----------------------------
    # time / dt
    # ----------------------------
    snap = telemetry.get_latest()
    t = float(snap.get("timestamp", 0.0))
    if t <= 0.0:
        # fallback if telemetry timestamp is missing/zero
        t = time.monotonic()

    if state["last_t"] is None:
        state["last_t"] = t
        return False, 0.0, 0.0

    dt_raw = t - state["last_t"]
    dt = max(0.0, min(0.2, dt_raw))  # clamp dt for robustness
    state["last_t"] = t

    if dt <= 0.0:
        # keep last commands stable
        return False, state["v_last"], state["w_last"]

    # ----------------------------
    # pose
    # ----------------------------
    x = float(snap.get("x", 0.0))
    y = float(snap.get("y", 0.0))
    yaw = float(snap.get("yaw", 0.0))

    gx, gy = float(goal[0]), float(goal[1])
    dx, dy = gx - x, gy - y
    dist = math.hypot(dx, dy)

    # ----------------------------
    # final-approach parameter overrides
    # ----------------------------
    final = dist < params["final_dist"]
    turn_only_angle = params["turn_only_angle_final"] if final else params["turn_only_angle"]
    align_angle = params["align_angle_final"] if final else params["align_angle"]
    w_max = params["w_max_final"] if final else params["w_max"]
    slow_v = params["slow_v_final"] if final else params["slow_v"]

    # ----------------------------
    # target yaw + safer yaw lock
    # ----------------------------
    target_yaw_now = math.atan2(dy, dx)
    yaw_err_now = wrap_angle(target_yaw_now - yaw)

    if dist < params["yaw_lock_dist"] and abs(yaw_err_now) < params["yaw_lock_align"]:
        if state["target_yaw_lock"] is None:
            state["target_yaw_lock"] = target_yaw_now
        target_yaw = state["target_yaw_lock"]
    else:
        state["target_yaw_lock"] = None
        target_yaw = target_yaw_now

    yaw_err = wrap_angle(target_yaw - yaw)

    # ----------------------------
    # moving detection (LPF) for hold-time robustness
    # ----------------------------
    odom_vx = abs(float(snap.get("odom_vx", 0.0)))
    alpha = float(params.get("odom_vx_lpf_alpha", 0.25))
    alpha = clamp(alpha, 0.0, 1.0)
    state["odom_vx_lp"] = (1.0 - alpha) * state["odom_vx_lp"] + alpha * odom_vx
    odom_vx_lp = state["odom_vx_lp"]

    imu_wz = abs(float(snap.get("imu_wz", 0.0)))
    if params.get("use_imu_for_moving", False):
        moving = (odom_vx_lp > params["stop_v"]) or (imu_wz > params["stop_w"])
    else:
        moving = (odom_vx_lp > params["stop_v"])

    # ----------------------------
    # goal-zone hysteresis
    # ----------------------------
    if not state["in_goal_zone"]:
        state["in_goal_zone"] = dist < params["goal_radius_enter"]
    else:
        state["in_goal_zone"] = dist < params["goal_radius_exit"]

    # near-goal "moving" threshold can be slightly more tolerant
    moving_goal = (odom_vx_lp > params["stop_v_goal"]) if state["in_goal_zone"] else moving

    # ----------------------------
    # goal reached: in goal-zone + settle for hold_time
    # ----------------------------
    if state["in_goal_zone"] and (not moving_goal):
        state["hold"] += dt
    else:
        state["hold"] = 0.0

    if state["hold"] >= params["hold_time"]:
        state["mode"] = "DONE"
        state["v_last"] = 0.0
        state["w_last"] = 0.0
        return True, 0.0, 0.0

    # ----------------------------
    # controller
    # ----------------------------
    if state["mode"] == "TURN":
        v_tgt = 0.0
        w_tgt = clamp(params["kp_yaw"] * yaw_err, -w_max, w_max)

        # switch to DRIVE once aligned
        if abs(yaw_err) < align_angle:
            state["mode"] = "DRIVE"
            w_tgt = 0.0

    else:  # DRIVE
        # if yaw error large -> turn in place
        if abs(yaw_err) > turn_only_angle:
            state["mode"] = "TURN"
            v_tgt = 0.0
            w_tgt = clamp(params["kp_yaw"] * yaw_err, -w_max, w_max)
        else:
            # distance-based speed command
            v_cmd = clamp(params["kp_dist"] * dist, 0.0, params["v_max"])
            if dist > params["goal_radius_enter"]:
                v_cmd = max(params["v_min"], v_cmd)
            else:
                v_cmd = 0.0

            # scale v down when yaw error grows
            yaw_scale = clamp(1.0 - abs(yaw_err) / turn_only_angle, 0.0, 1.0)
            v_tgt = v_cmd * yaw_scale
            w_tgt = clamp(params["kp_yaw"] * yaw_err, -w_max, w_max)

            # slow near goal
            if dist < params["slow_dist"]:
                v_tgt = min(v_tgt, slow_v)

    # ----------------------------
    # smoothing (slew rate)
    # ----------------------------
    v = _slew(state["v_last"], v_tgt, params["dv_max"], dt)
    w = _slew(state["w_last"], w_tgt, params["dw_max"], dt)

    state["v_last"] = v
    state["w_last"] = w

    return False, v, w
