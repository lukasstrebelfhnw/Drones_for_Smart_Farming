import math
import time
from dataclasses import dataclass, field
from dsf.core.convert import clamp
from dsf.missions.goto_point import goto_point_step, DEFAULT_GOTO_PARAMS_ROVER


@dataclass
class RehkitzParams:
    # Feld / Fahrgassen
    lane_spacing: float = 2.0       # [m] Abstand der Fahrgassen
    # Rehkitz-Umfahrung
    avoid_radius: float = 2.0       # [m] Trigger-Radius
    avoid_margin: float = 0.03      # [m] zusätzlicher Abstand (enger)
    avoid_hysteresis: float = 0.5   # [m] Abstand zum Freigeben
    # Lidar-Objekte
    lidar_forward_deg: float = 30.0 # [deg] Öffnungswinkel nach vorn
    lidar_detect_dist: float = 2.0  # [m] Hindernis-Schwelle
    lidar_side_offset: float = 1.2  # [m] seitlicher Ausweichpunkt
    lidar_min_points: int = 3       # min. Punkte im Kegel
    enable_lidar_avoid: bool = True
    enable_rehkitz_avoid: bool = True
    pose_lpf_alpha: float = 0.0     # [0..1] extra smoothing (0 = off)
    min_waypoint_dist: float = 0.25 # [m] decimate close waypoints
    min_goal_time: float = 0.4      # [s] minimum time per goal before switching

    goto_params: dict = field(default_factory=lambda: DEFAULT_GOTO_PARAMS_ROVER)


def _vec(a, b):
    return (b[0] - a[0], b[1] - a[1])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _norm(v):
    return math.hypot(v[0], v[1])


def _unit(v):
    n = _norm(v)
    if n <= 1e-9:
        return (0.0, 0.0)
    return (v[0] / n, v[1] / n)


def _perp(v):
    return (-v[1], v[0])


def _segment_intersect(a, b, c, d, eps=1e-9):
    # Proper segment intersection (including collinear overlap)
    ab = _vec(a, b)
    cd = _vec(c, d)

    def _on_segment(p, q, r):
        return (
            min(p[0], r[0]) - eps <= q[0] <= max(p[0], r[0]) + eps and
            min(p[1], r[1]) - eps <= q[1] <= max(p[1], r[1]) + eps
        )

    o1 = _cross(_vec(a, b), _vec(a, c))
    o2 = _cross(_vec(a, b), _vec(a, d))
    o3 = _cross(_vec(c, d), _vec(c, a))
    o4 = _cross(_vec(c, d), _vec(c, b))

    # General case
    if (o1 * o2 < -eps) and (o3 * o4 < -eps):
        return True

    # Collinear cases
    if abs(o1) <= eps and _on_segment(a, c, b):
        return True
    if abs(o2) <= eps and _on_segment(a, d, b):
        return True
    if abs(o3) <= eps and _on_segment(c, a, d):
        return True
    if abs(o4) <= eps and _on_segment(c, b, d):
        return True

    return False


def _point_in_poly(p, poly):
    # Convex polygon (clockwise): use winding sign
    prev = None
    for i in range(len(poly)):
        a = poly[i]
        b = poly[(i + 1) % len(poly)]
        s = _cross(_vec(a, b), _vec(a, p))
        if prev is None:
            prev = s
        else:
            if s * prev < -1e-9:
                return False
    return True


def _closest_point_on_segment(p, a, b):
    ap = _vec(a, p)
    ab = _vec(a, b)
    ab2 = _dot(ab, ab)
    if ab2 <= 1e-9:
        return a, 0.0
    t = _dot(ap, ab) / ab2
    t = clamp(t, 0.0, 1.0)
    return (a[0] + ab[0] * t, a[1] + ab[1] * t), t


def _closest_point_on_poly(p, poly):
    best = None
    best_edge = 0
    for i in range(len(poly)):
        a = poly[i]
        b = poly[(i + 1) % len(poly)]
        q, _ = _closest_point_on_segment(p, a, b)
        d = _norm(_vec(p, q))
        if best is None or d < best[0]:
            best = (d, q)
            best_edge = i
    return best[1], best_edge


def _segment_hits_poly_interior(a, b, poly):
    # If either point is inside -> intersects interior
    if _point_in_poly(a, poly) or _point_in_poly(b, poly):
        return True
    # If segment crosses any edge (not just touching at endpoint), it enters
    for i in range(len(poly)):
        c = poly[i]
        d = poly[(i + 1) % len(poly)]
        if _segment_intersect(a, b, c, d):
            return True
    return False


def _visible_corner(p, poly):
    best = None
    best_i = 0
    for i, c in enumerate(poly):
        if not _segment_hits_poly_interior(p, c, poly):
            d = _norm(_vec(p, c))
            if best is None or d < best:
                best = d
                best_i = i
    return None if best is None else best_i


def _boundary_path(corner_idx, edge_idx, poly):
    # Walk clockwise from corner_idx to the start of edge_idx
    path = []
    i = corner_idx
    while i != edge_idx:
        path.append(poly[i])
        i = (i + 1) % len(poly)
    path.append(poly[edge_idx])
    return path


def build_entry_path(start, poly):
    entry_pt, entry_edge = _closest_point_on_poly(start, poly)
    if not _segment_hits_poly_interior(start, entry_pt, poly):
        return [entry_pt], entry_pt

    corner_idx = _visible_corner(start, poly)
    if corner_idx is None:
        return [entry_pt], entry_pt

    path = _boundary_path(corner_idx, entry_edge, poly)
    path.append(entry_pt)
    return path, entry_pt


def build_exit_path(end, poly):
    exit_pt, exit_edge = _closest_point_on_poly(end, poly)
    if not _segment_hits_poly_interior(exit_pt, end, poly):
        return [exit_pt], exit_pt

    corner_idx = _visible_corner(end, poly)
    if corner_idx is None:
        return [exit_pt], exit_pt

    # Walk clockwise along boundary from exit point to visible corner
    path = [exit_pt]
    i = (exit_edge + 1) % len(poly)
    while True:
        path.append(poly[i])
        if i == corner_idx:
            break
        i = (i + 1) % len(poly)
    return path, exit_pt


def build_lanes(poly, lane_spacing):
    # Assume rectangle/parallelogram: p0->p1 is u, p0->p3 is v
    p0, p1, p2, p3 = poly
    u = _vec(p0, p1)
    v = _vec(p0, p3)
    lu = _norm(u)
    lv = _norm(v)
    if lu <= 1e-6 or lv <= 1e-6:
        return []

    u_hat = _unit(u)
    v_hat = _unit(v)

    n_lanes = int(math.floor(lv / lane_spacing)) + 1
    lanes = []
    for i in range(n_lanes):
        s = min(i * lane_spacing, lv)
        a = (p0[0] + v_hat[0] * s, p0[1] + v_hat[1] * s)
        b = (a[0] + u_hat[0] * lu, a[1] + u_hat[1] * lu)
        lanes.append((a, b))

    # Boustrophedon ordering
    waypoints = []
    for i, (a, b) in enumerate(lanes):
        if i % 2 == 0:
            waypoints.append(a)
            waypoints.append(b)
        else:
            waypoints.append(b)
            waypoints.append(a)
    return waypoints


def _project_point_along_dir(p, d, dist):
    return (p[0] + d[0] * dist, p[1] + d[1] * dist)


def _dist_point_to_segment(p, a, b):
    q, t = _closest_point_on_segment(p, a, b)
    return _norm(_vec(p, q)), q, t


def _plan_rehkitz_avoid(waypoints, rehkitz, params: RehkitzParams, field):
    if not waypoints or len(waypoints) < 2 or not rehkitz:
        return waypoints

    out = [waypoints[0]]
    offset = params.avoid_radius + params.avoid_margin
    for i in range(1, len(waypoints)):
        a = out[-1]
        b = waypoints[i]
        inserted = False
        for r in rehkitz:
            d, c, _ = _dist_point_to_segment(r, a, b)
            if d < params.avoid_radius:
                dir_v = _unit(_vec(a, b))
                if _norm(dir_v) <= 1e-6:
                    break
                perp = _perp(dir_v)

                def _detour(perp_v):
                    p1 = (
                        c[0] - dir_v[0] * offset + perp_v[0] * offset,
                        c[1] - dir_v[1] * offset + perp_v[1] * offset,
                    )
                    p2 = (
                        c[0] + dir_v[0] * offset + perp_v[0] * offset,
                        c[1] + dir_v[1] * offset + perp_v[1] * offset,
                    )
                    return p1, p2

                p1, p2 = _detour(perp)
                if not (_point_in_poly(p1, field) and _point_in_poly(p2, field)):
                    p1, p2 = _detour((-perp[0], -perp[1]))

                if _point_in_poly(p1, field) and _point_in_poly(p2, field):
                    out.append(p1)
                    out.append(p2)
                    out.append(b)
                    inserted = True
                else:
                    out.append(b)
                    inserted = True
                break

        if not inserted:
            out.append(b)
    return out


def _decimate_waypoints(waypoints, min_dist):
    if not waypoints:
        return waypoints
    out = [waypoints[0]]
    for p in waypoints[1:]:
        if _norm(_vec(out[-1], p)) >= min_dist:
            out.append(p)
    return out


def _lidar_obstacle_ahead(scan, yaw, params: RehkitzParams):
    if not scan or not scan.get("ranges"):
        return False
    ranges = scan["ranges"]
    angle_min = scan["angle_min"]
    angle_inc = scan["angle_increment"]
    rmin = scan["range_min"]
    rmax = scan["range_max"]

    half = math.radians(params.lidar_forward_deg) / 2.0
    count = 0
    for i, r in enumerate(ranges):
        if r is None:
            continue
        if r <= rmin or r >= rmax:
            continue
        angle = angle_min + i * angle_inc
        # forward cone in robot frame: |angle| <= half
        if abs(angle) <= half and r <= params.lidar_detect_dist:
            count += 1
            if count >= params.lidar_min_points:
                return True
    return False


class RehkitzRescueMission:
    def __init__(self, telemetry, start, end, field_corners, rehkitz_positions, params: RehkitzParams | None = None):
        self.telemetry = telemetry
        self.params = params or RehkitzParams()
        # Ensure we use the same goto params (hold-time/radius) as goto_point defaults
        self.params.goto_params = DEFAULT_GOTO_PARAMS_ROVER
        self.start = (float(start[0]), float(start[1]))
        self.end = (float(end[0]), float(end[1]))
        self.field = field_corners  # clockwise list of 4
        self.rehkitz = list(rehkitz_positions or [])

        self.base_waypoints: list[tuple[float, float]] = []

        self.temp_waypoints: list[tuple[float, float]] = []

        self.idx = 0
        self.goto_state = {}
        self.active_avoid = None  # "reh" | "lidar"
        self.last_avoid_t = 0.0
        self.lidar_clear_count = 0

        self._rebuild_plan()
        self._goal_start_t = None

    def add_rehkitz(self, x, y):
        self.rehkitz.append((float(x), float(y)))
        self._rebuild_plan()

    def remove_rehkitz(self, index: int):
        if index < 0 or index >= len(self.rehkitz):
            return
        self.rehkitz.pop(index)
        self._rebuild_plan()

    def _rebuild_plan(self):
        # Waypoints: compute once; only rebuild when rehkitz list changes
        entry_path, entry_pt = build_entry_path(self.start, self.field)
        exit_path, _ = build_exit_path(self.end, self.field)

        lane_wps = build_lanes(self.field, self.params.lane_spacing)
        if lane_wps and entry_pt:
            # rotate by lane-pair boundary to keep boustrophedon continuity
            idx_min = min(range(len(lane_wps)), key=lambda i: _norm(_vec(entry_pt, lane_wps[i])))
            idx_pair = idx_min - (idx_min % 2)
            lane_wps = lane_wps[idx_pair:] + lane_wps[:idx_pair]

        base = []
        base.extend(entry_path)
        base.extend(lane_wps)
        base.extend(exit_path)
        base.append(self.end)

        if self.params.enable_rehkitz_avoid and self.rehkitz:
            base = _plan_rehkitz_avoid(base, self.rehkitz, self.params, self.field)

        base = _decimate_waypoints(base, self.params.min_waypoint_dist)

        self.base_waypoints = base
        # Keep current index in range
        if self.idx >= len(self.base_waypoints):
            self.idx = max(0, len(self.base_waypoints) - 1)

    def get_state(self):
        return {
            "start": self.start,
            "end": self.end,
            "field_corners": list(self.field),
            "rehkitz_positions": list(self.rehkitz),
            "planned_waypoints": list(self.base_waypoints),
            "current_waypoints": (list(self.temp_waypoints) + list(self.base_waypoints[self.idx:])),
            "current_index": self.idx,
            "active_avoid": self.active_avoid,
            "params": {
                "lane_spacing": self.params.lane_spacing,
                "avoid_radius": self.params.avoid_radius,
                "avoid_margin": self.params.avoid_margin,
                "avoid_hysteresis": self.params.avoid_hysteresis,
                "lidar_forward_deg": self.params.lidar_forward_deg,
                "lidar_detect_dist": self.params.lidar_detect_dist,
                "lidar_side_offset": self.params.lidar_side_offset,
                "lidar_min_points": self.params.lidar_min_points,
                "enable_lidar_avoid": self.params.enable_lidar_avoid,
                "enable_rehkitz_avoid": self.params.enable_rehkitz_avoid,
                "pose_lpf_alpha": self.params.pose_lpf_alpha,
            },
        }

    def _insert_avoid_point(self, pt, avoid_type):
        self.temp_waypoints = [pt]
        self.active_avoid = avoid_type
        self.goto_state.clear()
        self.last_avoid_t = time.monotonic()

    def tick(self):
        if self.idx >= len(self.base_waypoints) and not self.temp_waypoints:
            return True, 0.0, 0.0

        snap = self.telemetry.get_latest()
        pos = (float(snap.get("x", 0.0)), float(snap.get("y", 0.0)))
        yaw = float(snap.get("yaw", 0.0))
        now = time.monotonic()

        # Lidar obstacle avoidance
        if self.params.enable_lidar_avoid:
            scan = self.telemetry.get_lidar_scan() if hasattr(self.telemetry, "get_lidar_scan") else None
            lidar_hit = _lidar_obstacle_ahead(scan, yaw, self.params)
            if self.active_avoid == "lidar":
                if not lidar_hit:
                    self.lidar_clear_count += 1
                    if self.lidar_clear_count >= 5:
                        self.active_avoid = None
                        self.lidar_clear_count = 0
                else:
                    self.lidar_clear_count = 0

            if self.active_avoid is None and (now - self.last_avoid_t) > 1.5 and lidar_hit:
                # side-step perpendicular to heading
                dir_fwd = (math.cos(yaw), math.sin(yaw))
                side = _perp(dir_fwd)
                cand_a = _project_point_along_dir(pos, side, self.params.lidar_side_offset)
                cand_b = _project_point_along_dir(pos, side, -self.params.lidar_side_offset)
                if _point_in_poly(cand_a, self.field):
                    self._insert_avoid_point(cand_a, "lidar")
                elif _point_in_poly(cand_b, self.field):
                    self._insert_avoid_point(cand_b, "lidar")

        # Rehkitz avoidance is planned in _rebuild_plan (no dynamic replan here)

        # Current goal
        goal = self.temp_waypoints[0] if self.temp_waypoints else self.base_waypoints[self.idx]
        if self._goal_start_t is None:
            self._goal_start_t = time.monotonic()

        # Skip goals that are effectively behind the next goal direction
        if self.idx + 1 < len(self.base_waypoints):
            next_goal = self.base_waypoints[self.idx + 1]
            v_goal = _unit(_vec(pos, goal))
            v_next = _unit(_vec(pos, next_goal))
            if _dot(v_goal, v_next) < -0.3 and _norm(_vec(pos, goal)) < self.params.min_waypoint_dist:
                self.idx += 1
                self.goto_state.clear()
                self._goal_start_t = time.monotonic()
                goal = self.base_waypoints[self.idx]

        done, v, w = goto_point_step(
            telemetry=self.telemetry,
            goal=goal,
            state=self.goto_state,
            params=self.params.goto_params,
        )

        if done and (time.monotonic() - self._goal_start_t) >= self.params.min_goal_time:
            if self.temp_waypoints:
                self.temp_waypoints.pop(0)
            else:
                self.idx += 1
            self.goto_state.clear()
            self._goal_start_t = None
            # Reset avoid only when clear conditions are met
            if self.active_avoid == "reh":
                clear = True
                for r in self.rehkitz:
                    if _norm(_vec(pos, r)) <= (self.params.avoid_radius + self.params.avoid_hysteresis):
                        clear = False
                        break
                if clear:
                    self.active_avoid = None
        elif done:
            # wait for min_goal_time to avoid rapid goal switching
            self.goto_state.clear()
        return False, v, w
