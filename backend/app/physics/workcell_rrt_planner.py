"""RoboForge Studio Pro v30.0 — 6-DOF Goal-Biased RRT* Motion Planner with 3D Obstacle Avoidance.

Provides exact analytical 6-DOF FK capsule chain matching `arm_workcell_sim._analytical_fk_tcp`,
exact 3D segment-to-AABB and segment-to-vertical-cylinder distance queries, collision checking
against workcell obstacles/floor/conveyor, deterministic Goal-Biased RRT* planning with smart
lifted/yaw-detour seed bridges, and greedy path shortcutting.
"""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

# Conservative joint limits slightly inside the MuJoCo hinge ranges
_JNT_LO = np.array([-3.10, -2.30, -2.55, -3.10, -2.35, -3.10], dtype=np.float64)
_JNT_HI = np.array([3.10, 2.30, 2.55, 3.10, 2.35, 3.10], dtype=np.float64)

_CYLINDER_KINDS = frozenset({"cylinder", "pillar"})
_GOLDEN_INV = (math.sqrt(5.0) - 1.0) * 0.5


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _ry(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _fk_arm_chain(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
) -> list[np.ndarray]:
    """Exact analytical 6-DOF FK returning `[p_ped, p_sh, p_el, p_w1, p_w2, p_tcp]`.

    Matches `arm_workcell_sim._analytical_fk_tcp` 1-to-1.
    """
    bx, by, bz, yaw = base_pose
    pedestal_h = float(dims["pedestal_h"])
    base_h = float(dims["base_h"])
    L1 = float(dims["L1"])
    L2 = float(dims["L2"])
    l3a = float(dims["l3a"])
    l3b = float(dims["l3b"])
    ee_off = float(dims["ee_offset"])

    p = np.array([bx, by, bz], dtype=np.float64)
    R = _rz(yaw)
    p = p + R @ np.array([0.0, 0.0, pedestal_h])
    p_ped = p.copy()

    R = R @ _rz(float(q[0]))
    p = p + R @ np.array([0.0, 0.0, base_h])
    p_sh = p.copy()

    R = R @ _ry(float(q[1]))
    p = p + R @ np.array([0.0, 0.0, L1])
    p_el = p.copy()

    R = R @ _ry(float(q[2]))
    p = p + R @ np.array([0.0, 0.0, L2])
    p_w1 = p.copy()

    R = R @ _rz(float(q[3]))
    p = p + R @ np.array([0.0, 0.0, l3a])
    p_w2 = p.copy()

    R = R @ _ry(float(q[4]))
    p = p + R @ np.array([0.0, 0.0, l3b])
    R = R @ _rz(float(q[5]))
    p = p + R @ np.array([0.0, 0.0, ee_off])
    p_tcp = p.copy()

    return [p_ped, p_sh, p_el, p_w1, p_w2, p_tcp]


def _point_to_aabb_dist_sq(p: np.ndarray, box_min: np.ndarray, box_max: np.ndarray) -> float:
    dx = 0.0
    if p[0] < box_min[0]:
        dx = float(box_min[0] - p[0])
    elif p[0] > box_max[0]:
        dx = float(p[0] - box_max[0])

    dy = 0.0
    if p[1] < box_min[1]:
        dy = float(box_min[1] - p[1])
    elif p[1] > box_max[1]:
        dy = float(p[1] - box_max[1])

    dz = 0.0
    if p[2] < box_min[2]:
        dz = float(box_min[2] - p[2])
    elif p[2] > box_max[2]:
        dz = float(p[2] - box_max[2])

    return dx * dx + dy * dy + dz * dz


def segment_to_aabb_distance(
    seg_a: np.ndarray,
    seg_b: np.ndarray,
    box_min: np.ndarray,
    box_max: np.ndarray,
) -> float:
    """Exact Euclidean distance between 3D line segment `[seg_a, seg_b]` and AABB `[box_min, box_max]`."""
    d = seg_b - seg_a
    # Collect all piecewise-quadratic breakpoints in [0, 1]
    breaks = [0.0, 1.0]
    for axis in range(3):
        da = float(d[axis])
        if abs(da) > 1e-12:
            t1 = float(box_min[axis] - seg_a[axis]) / da
            t2 = float(box_max[axis] - seg_a[axis]) / da
            if 0.0 < t1 < 1.0:
                breaks.append(t1)
            if 0.0 < t2 < 1.0:
                breaks.append(t2)
    breaks.sort()

    best_sq = min(
        _point_to_aabb_dist_sq(seg_a, box_min, box_max),
        _point_to_aabb_dist_sq(seg_b, box_min, box_max),
    )
    if best_sq <= 1e-18:
        return 0.0

    # On each sub-interval (t_lo, t_hi), distance squared is a single convex quadratic A*t^2 + B*t + C
    for idx in range(len(breaks) - 1):
        t_lo = breaks[idx]
        t_hi = breaks[idx + 1]
        if t_hi - t_lo <= 1e-12:
            continue
        t_mid = 0.5 * (t_lo + t_hi)
        p_mid = seg_a + t_mid * d

        quad_a = 0.0
        quad_b = 0.0
        for axis in range(3):
            pm = float(p_mid[axis])
            da = float(d[axis])
            if pm < box_min[axis]:
                off = float(seg_a[axis] - box_min[axis])
                quad_a += da * da
                quad_b += 2.0 * off * da
            elif pm > box_max[axis]:
                off = float(seg_a[axis] - box_max[axis])
                quad_a += da * da
                quad_b += 2.0 * off * da

        if quad_a <= 1e-15:
            d_sq = _point_to_aabb_dist_sq(p_mid, box_min, box_max)
        else:
            t_star = max(t_lo, min(t_hi, -quad_b / (2.0 * quad_a)))
            d_sq = _point_to_aabb_dist_sq(seg_a + t_star * d, box_min, box_max)
        if d_sq < best_sq:
            best_sq = d_sq
            if best_sq <= 1e-18:
                return 0.0

    return math.sqrt(max(0.0, best_sq))


def _point_to_cylinder_dist(
    p: np.ndarray,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    half_h: float,
) -> float:
    dr = max(0.0, math.hypot(float(p[0]) - cx, float(p[1]) - cy) - radius)
    dz = max(0.0, abs(float(p[2]) - cz) - half_h)
    return math.hypot(dr, dz)


def segment_to_cylinder_distance(
    seg_a: np.ndarray,
    seg_b: np.ndarray,
    center: np.ndarray,
    radius: float,
    height: float,
) -> float:
    """Exact Euclidean distance between 3D line segment `[seg_a, seg_b]` and a vertical cylinder."""
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
    r = max(1e-4, float(radius))
    half_h = max(1e-4, 0.5 * float(height))
    d = seg_b - seg_a

    # Evaluate convex objective g(t) = dist(seg_a + t*d, cylinder) via golden-section search + critical points
    lo = 0.0
    hi = 1.0
    c1 = hi - _GOLDEN_INV * (hi - lo)
    c2 = lo + _GOLDEN_INV * (hi - lo)
    f1 = _point_to_cylinder_dist(seg_a + c1 * d, cx, cy, cz, r, half_h)
    f2 = _point_to_cylinder_dist(seg_a + c2 * d, cx, cy, cz, r, half_h)

    for _ in range(22):
        if f1 < f2:
            hi = c2
            c2 = c1
            f2 = f1
            c1 = hi - _GOLDEN_INV * (hi - lo)
            f1 = _point_to_cylinder_dist(seg_a + c1 * d, cx, cy, cz, r, half_h)
        else:
            lo = c1
            c1 = c2
            f1 = f2
            c2 = lo + _GOLDEN_INV * (hi - lo)
            f2 = _point_to_cylinder_dist(seg_a + c2 * d, cx, cy, cz, r, half_h)

    best = min(
        f1,
        f2,
        _point_to_cylinder_dist(seg_a, cx, cy, cz, r, half_h),
        _point_to_cylinder_dist(seg_b, cx, cy, cz, r, half_h),
    )

    # Check exact XY closest point to cylinder axis as well
    dxy_sq = float(d[0] * d[0] + d[1] * d[1])
    if dxy_sq > 1e-12:
        t_xy = -((float(seg_a[0]) - cx) * float(d[0]) + (float(seg_a[1]) - cy) * float(d[1])) / dxy_sq
        if 0.0 < t_xy < 1.0:
            best = min(best, _point_to_cylinder_dist(seg_a + t_xy * d, cx, cy, cz, r, half_h))

    return max(0.0, best)


def _link_radii(dims: dict[str, float]) -> tuple[float, float, float, float]:
    scale = float(dims.get("scale", 1.0))
    r_upper = 0.036 * scale
    r_fore = 0.028 * scale
    r_wrist = 0.022 * scale
    r_ee = r_wrist * 0.95
    return r_upper, r_fore, r_wrist, r_ee


def _prepare_obstacles(obstacles: list[dict[str, Any]] | None) -> list[dict[str, Any]]:
    """Pre-parse obstacle dicts into fast NumPy geometric records."""
    parsed: list[dict[str, Any]] = []
    for obs in obstacles or []:
        kind = str(obs.get("kind", "box")).strip().lower()
        pos = obs.get("pos", (0.0, 0.0, 0.0))
        size = obs.get("size", (0.1, 0.1, 0.1))
        center = np.array([float(pos[0]), float(pos[1]), float(pos[2])], dtype=np.float64)
        sx = max(0.02, float(size[0]))
        sy = max(0.02, float(size[1]))
        sz = max(0.02, float(size[2]))
        if kind in _CYLINDER_KINDS:
            parsed.append(
                {
                    "is_cyl": True,
                    "center": center,
                    "radius": 0.5 * sx,
                    "height": sz,
                }
            )
        else:
            half = np.array([0.5 * sx, 0.5 * sy, 0.5 * sz], dtype=np.float64)
            parsed.append(
                {
                    "is_cyl": False,
                    "box_min": center - half,
                    "box_max": center + half,
                }
            )
    return parsed


def _prepare_conveyor_aabb(conveyor: dict[str, Any] | None) -> tuple[np.ndarray, np.ndarray] | None:
    if not conveyor:
        return None
    cx = float(conveyor.get("x", 0.0))
    cy = float(conveyor.get("y", conveyor.get("y_offset_m", 0.35)))
    if "z" in conveyor and "hx" in conveyor and "hy" in conveyor and "hz" in conveyor:
        cz = float(conveyor["z"])
        hx = float(conveyor["hx"])
        hy = float(conveyor["hy"])
        hz = float(conveyor["hz"])
    else:
        conv_h = float(conveyor.get("height_m", 0.42))
        hz = 0.02
        cz = conv_h - hz
        hx = 1.2
        hy = 0.5 * float(conveyor.get("width_m", 0.36))
    center = np.array([cx, cy, cz], dtype=np.float64)
    half = np.array([hx, hy, hz], dtype=np.float64)
    return center - half, center + half


def _arm_obstacle_clearance_m(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    parsed_obstacles: list[dict[str, Any]],
) -> float:
    """Compute exact minimum surface clearance (m) between arm link capsules and all obstacles."""
    if not parsed_obstacles:
        return 10.0
    pts = _fk_arm_chain(q, base_pose, dims)
    r_upper, r_fore, r_wrist, r_ee = _link_radii(dims)
    capsules = (
        (pts[1], pts[2], r_upper),
        (pts[2], pts[3], r_fore),
        (pts[3], pts[4], r_wrist),
        (pts[4], pts[5], r_ee),
    )
    min_clr = 10.0
    for seg_a, seg_b, rad in capsules:
        for obs in parsed_obstacles:
            if obs["is_cyl"]:
                d = segment_to_cylinder_distance(seg_a, seg_b, obs["center"], obs["radius"], obs["height"])
            else:
                d = segment_to_aabb_distance(seg_a, seg_b, obs["box_min"], obs["box_max"])
            clr = d - rad
            if clr < min_clr:
                min_clr = clr
    return min_clr


def _is_state_free_parsed(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    parsed_obstacles: list[dict[str, Any]],
    safety_margin_m: float,
    conv_aabb: tuple[np.ndarray, np.ndarray] | None,
) -> bool:
    if np.any(q < _JNT_LO) or np.any(q > _JNT_HI):
        return False

    pts = _fk_arm_chain(q, base_pose, dims)
    r_upper, r_fore, r_wrist, r_ee = _link_radii(dims)
    capsules = (
        (pts[1], pts[2], r_upper),
        (pts[2], pts[3], r_fore),
        (pts[3], pts[4], r_wrist),
        (pts[4], pts[5], r_ee),
    )

    # 1. Floor clearance (z >= 0.03 m)
    for seg_a, seg_b, rad in capsules:
        if min(float(seg_a[2]), float(seg_b[2])) - rad < 0.03:
            return False

    # 2. Obstacle clearance (with safety_margin_m)
    for seg_a, seg_b, rad in capsules:
        thresh = rad + safety_margin_m
        for obs in parsed_obstacles:
            if obs["is_cyl"]:
                d = segment_to_cylinder_distance(seg_a, seg_b, obs["center"], obs["radius"], obs["height"])
            else:
                d = segment_to_aabb_distance(seg_a, seg_b, obs["box_min"], obs["box_max"])
            if d < thresh:
                return False

    # 3. Conveyor clearance (stop distal check at physical EE sphere center so pick/place grasp stays valid)
    if conv_aabb is not None:
        c_min, c_max = conv_aabb
        l3b = float(dims["l3b"])
        ee_off = float(dims["ee_offset"])
        frac_ee = (l3b + 0.018) / max(l3b + ee_off, 1e-6)
        p_ee_center = pts[4] + frac_ee * (pts[5] - pts[4])
        conv_capsules = (
            (pts[1], pts[2], r_upper),
            (pts[2], pts[3], r_fore),
            (pts[3], pts[4], r_wrist),
            (pts[4], p_ee_center, r_ee),
        )
        for seg_a, seg_b, rad in conv_capsules:
            if segment_to_aabb_distance(seg_a, seg_b, c_min, c_max) < rad + 0.005:
                return False

    return True


def is_arm_state_collision_free(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    obstacles: list[dict[str, Any]] | None,
    safety_margin_m: float = 0.045,
    conveyor: dict[str, Any] | None = None,
) -> bool:
    """Check whether arm joint configuration `q` is collision-free against obstacles, floor, and conveyor."""
    parsed_obs = _prepare_obstacles(obstacles)
    conv_aabb = _prepare_conveyor_aabb(conveyor)
    return _is_state_free_parsed(q, base_pose, dims, parsed_obs, safety_margin_m, conv_aabb)


def _is_segment_free(
    q_a: np.ndarray,
    q_b: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    parsed_obstacles: list[dict[str, Any]],
    safety_margin_m: float,
    conv_aabb: tuple[np.ndarray, np.ndarray] | None,
    n_samples: int = 16,
) -> bool:
    # Check midpoint first for fast rejection of blocked edges
    q_mid = 0.5 * (q_a + q_b)
    if not _is_state_free_parsed(q_mid, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb):
        return False
    for k in range(1, n_samples):
        if k * 2 == n_samples:
            continue
        alpha = k / float(n_samples)
        q_s = (1.0 - alpha) * q_a + alpha * q_b
        if not _is_state_free_parsed(q_s, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb):
            return False
    return True


def _try_smart_bridge(
    q_a: np.ndarray,
    q_b: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    parsed_obstacles: list[dict[str, Any]],
    safety_margin_m: float,
    conv_aabb: tuple[np.ndarray, np.ndarray] | None,
) -> list[np.ndarray] | None:
    """Try deterministic high-elbow lift and yaw-detour 1- and 2-waypoint bridges before full RRT*."""
    q_mid = 0.5 * (q_a + q_b)
    candidates_1: list[np.ndarray] = []

    # High-elbow lifted candidates (reduce j1 pitch & fold/unfold j2 to arc cleanly over obstacles)
    for dq1, dq2 in (
        (-0.55, 0.35),
        (-0.85, 0.50),
        (-1.15, 0.55),
        (-0.45, -0.45),
        (-0.75, -0.35),
        (-1.05, -0.25),
        (-0.35, 0.65),
    ):
        cand = q_mid.copy()
        cand[1] = float(np.clip(q_mid[1] + dq1, _JNT_LO[1], _JNT_HI[1]))
        cand[2] = float(np.clip(q_mid[2] + dq2, _JNT_LO[2], _JNT_HI[2]))
        cand[4] = float(np.clip(math.pi - (cand[1] + cand[2]), _JNT_LO[4], _JNT_HI[4]))
        candidates_1.append(cand)

    # Yaw-detour + lift candidates (swing around pillar/fence laterally)
    for dq0 in (0.55, -0.55, 0.95, -0.95, 1.35, -1.35):
        for dq1 in (-0.30, -0.70, 0.0):
            cand = q_mid.copy()
            cand[0] = float(np.clip(q_mid[0] + dq0, _JNT_LO[0], _JNT_HI[0]))
            cand[1] = float(np.clip(q_mid[1] + dq1, _JNT_LO[1], _JNT_HI[1]))
            cand[4] = float(np.clip(math.pi - (cand[1] + cand[2]), _JNT_LO[4], _JNT_HI[4]))
            candidates_1.append(cand)

    best_path: list[np.ndarray] | None = None
    best_cost = float("inf")
    for cand in candidates_1:
        if not _is_state_free_parsed(cand, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb):
            continue
        if _is_segment_free(q_a, cand, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb) and _is_segment_free(
            cand, q_b, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb
        ):
            cost = float(np.linalg.norm(cand - q_a) + np.linalg.norm(q_b - cand))
            if cost < best_cost:
                best_cost = cost
                best_path = [q_a, cand, q_b]

    if best_path is not None:
        return best_path

    # 2-waypoint high-arch bridge (lift at q_a -> lift at q_b)
    for dq1, dq2 in ((-0.70, 0.40), (-1.00, 0.50), (-0.55, -0.35), (-0.90, -0.25)):
        v1 = q_a.copy()
        v2 = q_b.copy()
        v1[1] = float(np.clip(q_a[1] + dq1, _JNT_LO[1], _JNT_HI[1]))
        v1[2] = float(np.clip(q_a[2] + dq2, _JNT_LO[2], _JNT_HI[2]))
        v1[4] = float(np.clip(math.pi - (v1[1] + v1[2]), _JNT_LO[4], _JNT_HI[4]))
        v2[1] = float(np.clip(q_b[1] + dq1, _JNT_LO[1], _JNT_HI[1]))
        v2[2] = float(np.clip(q_b[2] + dq2, _JNT_LO[2], _JNT_HI[2]))
        v2[4] = float(np.clip(math.pi - (v2[1] + v2[2]), _JNT_LO[4], _JNT_HI[4]))
        if (
            _is_state_free_parsed(v1, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb)
            and _is_state_free_parsed(v2, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb)
            and _is_segment_free(q_a, v1, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb)
            and _is_segment_free(v1, v2, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb)
            and _is_segment_free(v2, q_b, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb)
        ):
            return [q_a, v1, v2, q_b]

    return None


def _shortcut_path(
    path: list[np.ndarray],
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    parsed_obstacles: list[dict[str, Any]],
    safety_margin_m: float,
    conv_aabb: tuple[np.ndarray, np.ndarray] | None,
    rng: np.random.Generator,
    iterations: int = 35,
) -> list[np.ndarray]:
    """Apply greedy path shortcutting to remove redundant RRT* waypoints."""
    if len(path) <= 2:
        return path
    pts = [p.copy() for p in path]
    for _ in range(iterations):
        n = len(pts)
        if n <= 2:
            break
        i = int(rng.integers(0, n - 2))
        j = int(rng.integers(i + 2, n))
        if _is_segment_free(pts[i], pts[j], base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb):
            pts = pts[: i + 1] + pts[j:]
    return pts


def _rrt_star_segment(
    q_start: np.ndarray,
    q_goal: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    parsed_obstacles: list[dict[str, Any]],
    safety_margin_m: float,
    conv_aabb: tuple[np.ndarray, np.ndarray] | None,
    rng: np.random.Generator,
    *,
    max_iter: int = 700,
    goal_bias: float = 0.24,
    step_rad: float = 0.36,
    rewire_radius: float = 0.80,
) -> list[np.ndarray] | None:
    """Goal-Biased RRT* in 6-DOF joint space with informed/lifted sampling."""
    nodes: list[np.ndarray] = [q_start.copy()]
    parents: list[int] = [-1]
    costs: list[float] = [0.0]

    q_mid = 0.5 * (q_start + q_goal)
    best_goal_idx = -1
    best_goal_cost = float("inf")
    iters_after_found = 0

    for _it in range(max_iter):
        u = float(rng.random())
        if u < goal_bias:
            q_rand = q_goal.copy()
        elif u < goal_bias + 0.26:
            # Guided lifted/yaw-detour sample around segment midpoint
            q_rand = q_mid + rng.normal(0.0, [0.95, 0.75, 0.70, 0.25, 0.65, 0.20])
            q_rand[1] -= float(rng.uniform(0.15, 0.75))
            q_rand = np.clip(q_rand, _JNT_LO, _JNT_HI)
        else:
            q_rand = rng.uniform(_JNT_LO, _JNT_HI)

        nodes_arr = np.asarray(nodes, dtype=np.float64)
        dists = np.linalg.norm(nodes_arr - q_rand[None, :], axis=1)
        nearest_idx = int(np.argmin(dists))
        nearest_dist = float(dists[nearest_idx])
        if nearest_dist < 1e-6:
            continue

        if nearest_dist > step_rad:
            q_new = nodes[nearest_idx] + (step_rad / nearest_dist) * (q_rand - nodes[nearest_idx])
        else:
            q_new = q_rand.copy()

        if not _is_state_free_parsed(q_new, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb):
            continue
        if not _is_segment_free(
            nodes[nearest_idx], q_new, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, n_samples=12
        ):
            continue

        # RRT* parent selection within rewire_radius
        new_dists = np.linalg.norm(nodes_arr - q_new[None, :], axis=1)
        near_indices = np.nonzero(new_dists <= rewire_radius)[0]

        best_parent = nearest_idx
        best_cost = costs[nearest_idx] + float(new_dists[nearest_idx])
        for ni in near_indices:
            ni_int = int(ni)
            cand_cost = costs[ni_int] + float(new_dists[ni_int])
            if cand_cost < best_cost and _is_segment_free(
                nodes[ni_int], q_new, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, n_samples=12
            ):
                best_parent = ni_int
                best_cost = cand_cost

        new_idx = len(nodes)
        nodes.append(q_new)
        parents.append(best_parent)
        costs.append(best_cost)

        # RRT* rewiring
        for ni in near_indices:
            ni_int = int(ni)
            if ni_int == best_parent:
                continue
            cand_cost = best_cost + float(new_dists[ni_int])
            if cand_cost < costs[ni_int] and _is_segment_free(
                q_new, nodes[ni_int], base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, n_samples=12
            ):
                parents[ni_int] = new_idx
                costs[ni_int] = cand_cost

        # Attempt direct connection to goal
        dist_to_goal = float(np.linalg.norm(q_goal - q_new))
        if dist_to_goal <= rewire_radius and _is_segment_free(
            q_new, q_goal, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, n_samples=16
        ):
            total_cost = best_cost + dist_to_goal
            if total_cost < best_goal_cost:
                best_goal_cost = total_cost
                best_goal_idx = new_idx

        if best_goal_idx >= 0:
            iters_after_found += 1
            if iters_after_found >= 45:
                break

    if best_goal_idx < 0:
        return None

    # Backtrack path
    rev_path: list[np.ndarray] = [q_goal.copy()]
    cur = best_goal_idx
    while cur >= 0:
        rev_path.append(nodes[cur].copy())
        cur = parents[cur]
    rev_path.reverse()
    return _shortcut_path(rev_path, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, rng, iterations=35)


def sample_tcp_path(
    waypoints_q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    n_points: int = 48,
) -> list[list[float]]:
    """Sample `n_points` 3D TCP world coordinates along a cyclic joint-space waypoint sequence."""
    n_seg = int(waypoints_q.shape[0])
    if n_seg == 0:
        return []
    pts_out: list[list[float]] = []
    for k in range(n_points):
        p = k / float(n_points)
        seg_f = p * n_seg
        seg_idx = int(seg_f) % n_seg
        u = seg_f - math.floor(seg_f)
        q_a = waypoints_q[seg_idx]
        q_b = waypoints_q[(seg_idx + 1) % n_seg]
        q_cur = (1.0 - u) * q_a + u * q_b
        tcp = _fk_arm_chain(q_cur, base_pose, dims)[-1]
        pts_out.append([round(float(tcp[0]), 4), round(float(tcp[1]), 4), round(float(tcp[2]), 4)])
    return pts_out


def evaluate_cycle_obstacle_clearance_mm(
    waypoints_q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    obstacles: list[dict[str, Any]] | None,
    samples_per_segment: int = 16,
) -> float:
    """Return minimum surface clearance (mm) between arm capsules and obstacles over a cyclic path."""
    parsed_obs = _prepare_obstacles(obstacles)
    if not parsed_obs or waypoints_q.shape[0] == 0:
        return 999.0
    n_seg = int(waypoints_q.shape[0])
    min_clr_m = 10.0
    for seg_idx in range(n_seg):
        q_a = waypoints_q[seg_idx]
        q_b = waypoints_q[(seg_idx + 1) % n_seg]
        for s in range(samples_per_segment):
            alpha = s / float(samples_per_segment)
            q_cur = (1.0 - alpha) * q_a + alpha * q_b
            clr = _arm_obstacle_clearance_m(q_cur, base_pose, dims, parsed_obs)
            if clr < min_clr_m:
                min_clr_m = clr
    return max(0.0, min_clr_m * 1000.0)


def plan_arm_cycle_rrt_star(
    waypoints_q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    obstacles: list[dict[str, Any]] | None,
    conveyor: dict[str, Any] | None = None,
    seed: int = 42,
    safety_margin_m: float = 0.045,
) -> dict[str, Any]:
    """Plan a collision-free cyclic 6-DOF joint trajectory around 3D obstacles using Goal-Biased RRT*."""
    t0 = time.perf_counter()
    wps = np.asarray(waypoints_q, dtype=np.float64)
    n_seg = int(wps.shape[0])
    parsed_obs = _prepare_obstacles(obstacles)
    conv_aabb = _prepare_conveyor_aabb(conveyor)

    if not parsed_obs or n_seg < 2:
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return {
            "waypoints_q": wps.copy(),
            "segments_replanned": 0,
            "all_segments_collision_free": True,
            "rrt_elapsed_ms": round(elapsed_ms, 2),
            "min_obstacle_clearance_mm": 999.0,
            "planned_tcp_path": sample_tcp_path(wps, base_pose, dims, n_points=48),
        }

    # Drop colliding intermediate transit waypoints (e.g. lift/retract if an obstacle sits directly on them)
    # while always preserving the primary task endpoints (pick=0, place=2) so RRT* can route cleanly around it.
    if n_seg >= 4:
        filtered_wps: list[np.ndarray] = []
        for idx in range(n_seg):
            if idx in (0, 2) or _is_state_free_parsed(
                wps[idx], base_pose, dims, parsed_obs, max(0.015, safety_margin_m * 0.5), conv_aabb
            ):
                filtered_wps.append(wps[idx])
        if len(filtered_wps) >= 2:
            wps = np.asarray(filtered_wps, dtype=np.float64)
            n_seg = int(wps.shape[0])

    planned_nodes: list[np.ndarray] = []
    segments_replanned = 0
    all_free = True

    for seg_idx in range(n_seg):
        q_a = wps[seg_idx]
        q_b = wps[(seg_idx + 1) % n_seg]

        if _is_segment_free(q_a, q_b, base_pose, dims, parsed_obs, safety_margin_m, conv_aabb, n_samples=16):
            planned_nodes.append(q_a.copy())
            continue

        # Segment is blocked: try smart bridge first, then Goal-Biased RRT*
        rng = np.random.default_rng(int(seed) + seg_idx * 97)
        seg_path: list[np.ndarray] | None = None

        for margin in (safety_margin_m, max(0.022, safety_margin_m * 0.55)):
            seg_path = _try_smart_bridge(q_a, q_b, base_pose, dims, parsed_obs, margin, conv_aabb)
            if seg_path is None:
                seg_path = _rrt_star_segment(
                    q_a,
                    q_b,
                    base_pose,
                    dims,
                    parsed_obs,
                    margin,
                    conv_aabb,
                    rng,
                    max_iter=700,
                    goal_bias=0.24,
                    step_rad=0.36,
                    rewire_radius=0.80,
                )
            if seg_path is not None:
                break

        if seg_path is not None:
            segments_replanned += 1
            # Append all points except the final q_b (which is the start of the next segment)
            for node in seg_path[:-1]:
                planned_nodes.append(node.copy())
        else:
            all_free = False
            planned_nodes.append(q_a.copy())

    # Guarantee at least 4 waypoints for smooth periodic trajectory timing
    while len(planned_nodes) < 4 and len(planned_nodes) >= 2:
        q_last = planned_nodes[-1]
        q_first = planned_nodes[0]
        planned_nodes.append(0.5 * (q_last + q_first))

    planned_wps = np.asarray(planned_nodes, dtype=np.float64)
    min_clr_mm = evaluate_cycle_obstacle_clearance_mm(planned_wps, base_pose, dims, obstacles, samples_per_segment=16)
    tcp_path = sample_tcp_path(planned_wps, base_pose, dims, n_points=48)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    return {
        "waypoints_q": planned_wps,
        "segments_replanned": int(segments_replanned),
        "all_segments_collision_free": bool(all_free),
        "rrt_elapsed_ms": round(elapsed_ms, 2),
        "min_obstacle_clearance_mm": round(min_clr_mm, 1),
        "planned_tcp_path": tcp_path,
    }
