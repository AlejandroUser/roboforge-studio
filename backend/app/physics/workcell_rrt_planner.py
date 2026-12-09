"""RoboForge Studio Pro v32.0 — 6-DOF Goal-Biased RRT* Motion Planner with 3D Obstacle Avoidance.

Provides exact analytical 6-DOF FK capsule chain matching `arm_workcell_sim._analytical_fk_tcp`,
O(1) closed-form analytical 3D segment-to-AABB and segment-to-vertical-cylinder distance queries,
adaptive endpoint safety margins, singularity/joint-limit cost penalties, MJCF-parity distal
capsule geometry, deterministic Goal-Biased RRT* planning, and cost-aware greedy shortcutting.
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
_SINGULARITY_ELBOW_RAD = 0.25
_JOINT_LIMIT_WARN_RAD = 0.175  # ~10 deg
_ADAPTIVE_ENDPOINT_BAND = 0.15


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _ry(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _fk_arm_chain_tuples(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
) -> tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]:
    """Zero-allocation scalar 6-DOF FK returning `(p_ped, p_sh, p_el, p_w1, p_w2, p_tcp)`."""
    bx, by, bz, yaw = base_pose
    pedestal_h = float(dims["pedestal_h"])
    base_h = float(dims["base_h"])
    L1 = float(dims["L1"])
    L2 = float(dims["L2"])
    l3a = float(dims["l3a"])
    l3b = float(dims["l3b"])
    ee_off = float(dims["ee_offset"])

    # R starts as Rz(yaw + q0)
    ang0 = yaw + float(q[0])
    c0, s0 = math.cos(ang0), math.sin(ang0)
    # R0 = [[c0, -s0, 0], [s0, c0, 0], [0, 0, 1]]
    p_ped = (bx, by, bz + pedestal_h)
    sh_z = bz + pedestal_h + base_h
    p_sh = (bx, by, sh_z)

    # After Ry(q1): z-axis of link 1 is [c0*s1, s0*s1, c1]
    q1 = float(q[1])
    c1, s1 = math.cos(q1), math.sin(q1)
    el_x = bx + c0 * s1 * L1
    el_y = by + s0 * s1 * L1
    el_z = sh_z + c1 * L1
    p_el = (el_x, el_y, el_z)

    # After Ry(q2): R = Rz(ang0) @ Ry(q1 + q2)
    q12 = q1 + float(q[2])
    c12, s12 = math.cos(q12), math.sin(q12)
    # z-axis is [c0*s12, s0*s12, c12]
    w1_x = el_x + c0 * s12 * L2
    w1_y = el_y + s0 * s12 * L2
    w1_z = el_z + c12 * L2
    p_w1 = (w1_x, w1_y, w1_z)

    # After Rz(q3): z-axis is unchanged!
    w2_x = w1_x + c0 * s12 * l3a
    w2_y = w1_y + s0 * s12 * l3a
    w2_z = w1_z + c12 * l3a
    p_w2 = (w2_x, w2_y, w2_z)

    # Build 3x3 after Rz(ang0) @ Ry(q12) @ Rz(q3) -> need x-axis and z-axis for Ry(q4)
    # Before Rz(q3): x_a = [c0*c12, s0*c12, -s12], y_a = [-s0, c0, 0], z_a = [c0*s12, s0*s12, c12]
    c3, s3 = math.cos(float(q[3])), math.sin(float(q[3]))
    # After Rz(q3): x_b = c3*x_a + s3*y_a, z_b = z_a
    xb0 = c3 * c0 * c12 - s3 * s0
    xb1 = c3 * s0 * c12 + s3 * c0
    xb2 = -c3 * s12
    zb0 = c0 * s12
    zb1 = s0 * s12
    zb2 = c12

    # After Ry(q4): z_ee = s4 * x_b + c4 * z_b (and Rz(q5) preserves z_ee!)
    c4, s4 = math.cos(float(q[4])), math.sin(float(q[4]))
    ze0 = s4 * xb0 + c4 * zb0
    ze1 = s4 * xb1 + c4 * zb1
    ze2 = s4 * xb2 + c4 * zb2
    d_distal = l3b + ee_off
    p_tcp = (w2_x + ze0 * d_distal, w2_y + ze1 * d_distal, w2_z + ze2 * d_distal)

    return p_ped, p_sh, p_el, p_w1, p_w2, p_tcp


def _fk_arm_chain(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
) -> list[np.ndarray]:
    """Exact analytical 6-DOF FK returning `[p_ped, p_sh, p_el, p_w1, p_w2, p_tcp]`.

    Matches `arm_workcell_sim._analytical_fk_tcp` 1-to-1.
    """
    pts = _fk_arm_chain_tuples(q, base_pose, dims)
    return [np.array(p, dtype=np.float64) for p in pts]


def _point_to_aabb_dist_sq_xyz(
    px: float,
    py: float,
    pz: float,
    bmin_x: float,
    bmin_y: float,
    bmin_z: float,
    bmax_x: float,
    bmax_y: float,
    bmax_z: float,
) -> float:
    dx = bmin_x - px if px < bmin_x else (px - bmax_x if px > bmax_x else 0.0)
    dy = bmin_y - py if py < bmin_y else (py - bmax_y if py > bmax_y else 0.0)
    dz = bmin_z - pz if pz < bmin_z else (pz - bmax_z if pz > bmax_z else 0.0)
    return dx * dx + dy * dy + dz * dz


def segment_to_aabb_distance(
    seg_a: np.ndarray | tuple[float, float, float],
    seg_b: np.ndarray | tuple[float, float, float],
    box_min: np.ndarray | tuple[float, float, float],
    box_max: np.ndarray | tuple[float, float, float],
) -> float:
    """Exact Euclidean distance between 3D line segment `[seg_a, seg_b]` and AABB `[box_min, box_max]`."""
    ax, ay, az = float(seg_a[0]), float(seg_a[1]), float(seg_a[2])
    dx = float(seg_b[0]) - ax
    dy = float(seg_b[1]) - ay
    dz = float(seg_b[2]) - az
    bmin_x, bmin_y, bmin_z = float(box_min[0]), float(box_min[1]), float(box_min[2])
    bmax_x, bmax_y, bmax_z = float(box_max[0]), float(box_max[1]), float(box_max[2])

    best_sq = min(
        _point_to_aabb_dist_sq_xyz(ax, ay, az, bmin_x, bmin_y, bmin_z, bmax_x, bmax_y, bmax_z),
        _point_to_aabb_dist_sq_xyz(ax + dx, ay + dy, az + dz, bmin_x, bmin_y, bmin_z, bmax_x, bmax_y, bmax_z),
    )
    if best_sq <= 1e-18:
        return 0.0

    # Collect all piecewise-quadratic breakpoints in (0, 1)
    breaks = [0.0, 1.0]
    if abs(dx) > 1e-12:
        t1 = (bmin_x - ax) / dx
        t2 = (bmax_x - ax) / dx
        if 0.0 < t1 < 1.0:
            breaks.append(t1)
        if 0.0 < t2 < 1.0:
            breaks.append(t2)
    if abs(dy) > 1e-12:
        t1 = (bmin_y - ay) / dy
        t2 = (bmax_y - ay) / dy
        if 0.0 < t1 < 1.0:
            breaks.append(t1)
        if 0.0 < t2 < 1.0:
            breaks.append(t2)
    if abs(dz) > 1e-12:
        t1 = (bmin_z - az) / dz
        t2 = (bmax_z - az) / dz
        if 0.0 < t1 < 1.0:
            breaks.append(t1)
        if 0.0 < t2 < 1.0:
            breaks.append(t2)
    breaks.sort()

    for idx in range(len(breaks) - 1):
        t_lo = breaks[idx]
        t_hi = breaks[idx + 1]
        if t_hi - t_lo <= 1e-12:
            continue
        t_mid = 0.5 * (t_lo + t_hi)
        pmx = ax + t_mid * dx
        pmy = ay + t_mid * dy
        pmz = az + t_mid * dz

        quad_a = 0.0
        quad_b = 0.0
        if pmx < bmin_x:
            quad_a += dx * dx
            quad_b += 2.0 * (ax - bmin_x) * dx
        elif pmx > bmax_x:
            quad_a += dx * dx
            quad_b += 2.0 * (ax - bmax_x) * dx
        if pmy < bmin_y:
            quad_a += dy * dy
            quad_b += 2.0 * (ay - bmin_y) * dy
        elif pmy > bmax_y:
            quad_a += dy * dy
            quad_b += 2.0 * (ay - bmax_y) * dy
        if pmz < bmin_z:
            quad_a += dz * dz
            quad_b += 2.0 * (az - bmin_z) * dz
        elif pmz > bmax_z:
            quad_a += dz * dz
            quad_b += 2.0 * (az - bmax_z) * dz

        if quad_a <= 1e-15:
            d_sq = _point_to_aabb_dist_sq_xyz(pmx, pmy, pmz, bmin_x, bmin_y, bmin_z, bmax_x, bmax_y, bmax_z)
        else:
            t_star = max(t_lo, min(t_hi, -quad_b / (2.0 * quad_a)))
            d_sq = _point_to_aabb_dist_sq_xyz(
                ax + t_star * dx, ay + t_star * dy, az + t_star * dz, bmin_x, bmin_y, bmin_z, bmax_x, bmax_y, bmax_z
            )
        if d_sq < best_sq:
            best_sq = d_sq
            if best_sq <= 1e-18:
                return 0.0

    return math.sqrt(max(0.0, best_sq))


def _point_to_cylinder_dist_xyz(
    px: float,
    py: float,
    pz: float,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    half_h: float,
) -> float:
    dr = max(0.0, math.hypot(px - cx, py - cy) - radius)
    dz = max(0.0, abs(pz - cz) - half_h)
    return math.hypot(dr, dz)


def _rim_newton_candidate(
    ax: float,
    ay: float,
    az: float,
    dx: float,
    dy: float,
    dz: float,
    cx: float,
    cy: float,
    z_cap: float,
    r: float,
    dxy_sq: float,
    t_xy: float,
    rho_min_sq: float,
) -> float | None:
    """Solve exact 1D convex stationary point on circular cylinder cap rim in O(1) (scalar Newton steps)."""
    d3_sq = dxy_sq + dz * dz
    if d3_sq <= 1e-12:
        return None
    t = max(0.0, min(1.0, (dxy_sq * t_xy + dz * (z_cap - az)) / d3_sq))
    rx0 = ax + t * dx - cx
    ry0 = ay + t * dy - cy
    if rx0 * rx0 + ry0 * ry0 <= r * r and rho_min_sq < r * r:
        # Initial 3D point to cap center landed inside the cylinder disk; start just outside the rim
        # on the side where z(t) moves closer to z_cap.
        dt_r = math.sqrt((r * r - rho_min_sq) / dxy_sq)
        t_cand_a = max(0.0, min(1.0, t_xy - dt_r - 1e-4))
        t_cand_b = max(0.0, min(1.0, t_xy + dt_r + 1e-4))
        t = t_cand_a if abs(az + t_cand_a * dz - z_cap) < abs(az + t_cand_b * dz - z_cap) else t_cand_b

    for _ in range(5):
        rx = ax + t * dx - cx
        ry = ay + t * dy - cy
        rho = math.hypot(rx, ry)
        if rho <= r + 1e-12:
            break
        inv_rho = 1.0 / rho
        g1 = dxy_sq * (t - t_xy) * (1.0 - r * inv_rho) + dz * (az + t * dz - z_cap)
        g2 = dxy_sq * (1.0 - r * rho_min_sq * inv_rho * inv_rho * inv_rho) + dz * dz
        if g2 <= 1e-12:
            break
        t_next = max(0.0, min(1.0, t - g1 / g2))
        if abs(t_next - t) < 1e-10:
            t = t_next
            break
        t = t_next
    return t


def segment_to_cylinder_distance(
    seg_a: np.ndarray,
    seg_b: np.ndarray,
    center: np.ndarray,
    radius: float,
    height: float,
) -> float:
    """Exact O(1) closed-form Euclidean distance between 3D segment `[seg_a, seg_b]` and vertical cylinder."""
    ax, ay, az = float(seg_a[0]), float(seg_a[1]), float(seg_a[2])
    dx = float(seg_b[0]) - ax
    dy = float(seg_b[1]) - ay
    dz = float(seg_b[2]) - az
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
    r = max(1e-4, float(radius))
    half_h = max(1e-4, 0.5 * float(height))
    z_lo = cz - half_h
    z_hi = cz + half_h

    # Evaluate endpoints first (t = 0.0 and t = 1.0)
    best = min(
        _point_to_cylinder_dist_xyz(ax, ay, az, cx, cy, cz, r, half_h),
        _point_to_cylinder_dist_xyz(ax + dx, ay + dy, az + dz, cx, cy, cz, r, half_h),
    )
    if best <= 1e-12:
        return 0.0

    # Candidate 1: exact XY closest approach to cylinder axis & radial-cylinder intersections rho(t) = r
    dxy_sq = dx * dx + dy * dy
    t_xy = 0.0
    rho_min_sq = (ax - cx) * (ax - cx) + (ay - cy) * (ay - cy)
    if dxy_sq > 1e-12:
        t_xy = -((ax - cx) * dx + (ay - cy) * dy) / dxy_sq
        rx_min = ax + t_xy * dx - cx
        ry_min = ay + t_xy * dy - cy
        rho_min_sq = rx_min * rx_min + ry_min * ry_min
        if 0.0 < t_xy < 1.0:
            d_xy = _point_to_cylinder_dist_xyz(ax + t_xy * dx, ay + t_xy * dy, az + t_xy * dz, cx, cy, cz, r, half_h)
            if d_xy < best:
                best = d_xy
                if best <= 1e-12:
                    return 0.0
        # Exact closed-form intersections with cylinder wall rho(t) == r
        if rho_min_sq < r * r:
            dt_r = math.sqrt((r * r - rho_min_sq) / dxy_sq)
            for t_r in (t_xy - dt_r, t_xy + dt_r):
                if 0.0 < t_r < 1.0:
                    d_r = _point_to_cylinder_dist_xyz(ax + t_r * dx, ay + t_r * dy, az + t_r * dz, cx, cy, cz, r, half_h)
                    if d_r < best:
                        best = d_r
                        if best <= 1e-12:
                            return 0.0

    # Candidates 2 & 3: exact Z-cap slab intersections t_z_lo and t_z_hi
    if abs(dz) > 1e-12:
        t_z_lo = (z_lo - az) / dz
        if 0.0 < t_z_lo < 1.0:
            d_lo = _point_to_cylinder_dist_xyz(ax + t_z_lo * dx, ay + t_z_lo * dy, z_lo, cx, cy, cz, r, half_h)
            if d_lo < best:
                best = d_lo
                if best <= 1e-12:
                    return 0.0

        t_z_hi = (z_hi - az) / dz
        if 0.0 < t_z_hi < 1.0:
            d_hi = _point_to_cylinder_dist_xyz(ax + t_z_hi * dx, ay + t_z_hi * dy, z_hi, cx, cy, cz, r, half_h)
            if d_hi < best:
                best = d_hi
                if best <= 1e-12:
                    return 0.0

        # Candidates 4 & 5: exact O(1) rim-exterior stationary points when segment slants past a cap rim
        if dxy_sq > 1e-12:
            if az < z_lo or (az + dz) < z_lo:
                t_rim_lo = _rim_newton_candidate(ax, ay, az, dx, dy, dz, cx, cy, z_lo, r, dxy_sq, t_xy, rho_min_sq)
                if t_rim_lo is not None and 0.0 < t_rim_lo < 1.0:
                    d_rlo = _point_to_cylinder_dist_xyz(
                        ax + t_rim_lo * dx, ay + t_rim_lo * dy, az + t_rim_lo * dz, cx, cy, cz, r, half_h
                    )
                    if d_rlo < best:
                        best = d_rlo
            if az > z_hi or (az + dz) > z_hi:
                t_rim_hi = _rim_newton_candidate(ax, ay, az, dx, dy, dz, cx, cy, z_hi, r, dxy_sq, t_xy, rho_min_sq)
                if t_rim_hi is not None and 0.0 < t_rim_hi < 1.0:
                    d_rhi = _point_to_cylinder_dist_xyz(
                        ax + t_rim_hi * dx, ay + t_rim_hi * dy, az + t_rim_hi * dz, cx, cy, cz, r, half_h
                    )
                    if d_rhi < best:
                        best = d_rhi

    return max(0.0, best)


def _arm_capsules(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
) -> tuple[tuple[tuple[float, float, float], tuple[float, float, float], float], ...]:
    """Return zero-allocation MJCF-parity link capsules ending distal capsule at physical EE sphere center."""
    _, p_sh, p_el, p_w1, p_w2, p_tcp = _fk_arm_chain_tuples(q, base_pose, dims)
    r_upper, r_fore, r_wrist, r_ee = _link_radii(dims)
    l3b = float(dims["l3b"])
    ee_off = float(dims["ee_offset"])
    # Distal capsule ends at p_w2 + rot_ee @ [0, 0, l3b + min(ee_off, 0.018)] matching MJCF ee_geom
    frac_ee = (l3b + min(ee_off, 0.018)) / max(l3b + ee_off, 1e-6)
    p_ee_geom = (
        p_w2[0] + frac_ee * (p_tcp[0] - p_w2[0]),
        p_w2[1] + frac_ee * (p_tcp[1] - p_w2[1]),
        p_w2[2] + frac_ee * (p_tcp[2] - p_w2[2]),
    )
    return (
        (p_sh, p_el, r_upper),
        (p_el, p_w1, r_fore),
        (p_w1, p_w2, r_wrist),
        (p_w2, p_ee_geom, r_ee),
    )


def _config_singularity_limit_penalty(q: np.ndarray) -> float:
    """Smooth penalty for elbow singularity (|q[2]| < 0.25 rad) and joint-limit proximity (< 10 deg)."""
    pen = 0.0
    elbow_abs = abs(float(q[2]))
    if elbow_abs < _SINGULARITY_ELBOW_RAD:
        ratio = (_SINGULARITY_ELBOW_RAD - elbow_abs) / _SINGULARITY_ELBOW_RAD
        pen += 2.5 * ratio * ratio

    margins = np.minimum(q - _JNT_LO, _JNT_HI - q)
    for m_val in margins:
        mv = float(m_val)
        if mv < _JOINT_LIMIT_WARN_RAD:
            ratio = (_JOINT_LIMIT_WARN_RAD - mv) / _JOINT_LIMIT_WARN_RAD
            pen += 1.5 * ratio * ratio
    return pen


def _edge_cost(q_a: np.ndarray, q_b: np.ndarray) -> float:
    """RRT* edge cost combining joint-space Euclidean length with singularity/limit avoidance."""
    dist = float(np.linalg.norm(q_b - q_a))
    q_mid = 0.5 * (q_a + q_b)
    pen = 0.5 * (_config_singularity_limit_penalty(q_mid) + _config_singularity_limit_penalty(q_b))
    return dist + pen * (0.25 + dist)


def _adaptive_endpoint_margin(safety_margin_m: float, endpoint_clr: float | None) -> float:
    """Shrink safety margin smoothly near tight start/goal endpoints so short strokes remain feasible."""
    if endpoint_clr is None:
        return safety_margin_m
    return min(safety_margin_m, max(0.004, 0.70 * endpoint_clr))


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
    capsules = _arm_capsules(q, base_pose, dims)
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
    for j in range(6):
        qj = float(q[j])
        if qj < float(_JNT_LO[j]) or qj > float(_JNT_HI[j]):
            return False

    capsules = _arm_capsules(q, base_pose, dims)

    # 1. Floor clearance (z >= 0.03 m)
    for seg_a, seg_b, rad in capsules:
        if (seg_a[2] if seg_a[2] < seg_b[2] else seg_b[2]) - rad < 0.03:
            return False

    # 2. Obstacle clearance (with scalar AABB broad-phase rejection + exact O(1) narrow-phase)
    for seg_a, seg_b, rad in capsules:
        thresh = rad + safety_margin_m
        s_min_x = (seg_a[0] if seg_a[0] < seg_b[0] else seg_b[0]) - thresh
        s_max_x = (seg_a[0] if seg_a[0] > seg_b[0] else seg_b[0]) + thresh
        s_min_y = (seg_a[1] if seg_a[1] < seg_b[1] else seg_b[1]) - thresh
        s_max_y = (seg_a[1] if seg_a[1] > seg_b[1] else seg_b[1]) + thresh
        s_min_z = (seg_a[2] if seg_a[2] < seg_b[2] else seg_b[2]) - thresh
        s_max_z = (seg_a[2] if seg_a[2] > seg_b[2] else seg_b[2]) + thresh
        for obs in parsed_obstacles:
            if obs["is_cyl"]:
                c = obs["center"]
                r_obs = obs["radius"]
                hh_obs = 0.5 * obs["height"]
                if (
                    s_max_z < c[2] - hh_obs
                    or s_min_z > c[2] + hh_obs
                    or s_max_x < c[0] - r_obs
                    or s_min_x > c[0] + r_obs
                    or s_max_y < c[1] - r_obs
                    or s_min_y > c[1] + r_obs
                ):
                    continue
                d = segment_to_cylinder_distance(seg_a, seg_b, c, r_obs, obs["height"])
            else:
                bmin = obs["box_min"]
                bmax = obs["box_max"]
                if (
                    s_max_z < bmin[2]
                    or s_min_z > bmax[2]
                    or s_max_x < bmin[0]
                    or s_min_x > bmax[0]
                    or s_max_y < bmin[1]
                    or s_min_y > bmax[1]
                ):
                    continue
                d = segment_to_aabb_distance(seg_a, seg_b, bmin, bmax)
            if d < thresh:
                return False

    # 3. Conveyor clearance (with Z broad-phase rejection; capsules already end at physical EE sphere center)
    if conv_aabb is not None:
        c_min, c_max = conv_aabb
        c_max_z = float(c_max[2])
        c_min_z = float(c_min[2])
        for seg_a, seg_b, rad in capsules:
            c_thresh = rad + 0.005
            z_lo_s = seg_a[2] if seg_a[2] < seg_b[2] else seg_b[2]
            z_hi_s = seg_a[2] if seg_a[2] > seg_b[2] else seg_b[2]
            if z_lo_s - c_thresh > c_max_z or z_hi_s + c_thresh < c_min_z:
                continue
            if segment_to_aabb_distance(seg_a, seg_b, c_min, c_max) < c_thresh:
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
    endpoint_clr_a: float | None = None,
    endpoint_clr_b: float | None = None,
) -> bool:
    # Check midpoint first for fast rejection of blocked edges
    q_mid = 0.5 * (q_a + q_b)
    if not _is_state_free_parsed(q_mid, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb):
        return False
    margin_a = _adaptive_endpoint_margin(safety_margin_m, endpoint_clr_a)
    margin_b = _adaptive_endpoint_margin(safety_margin_m, endpoint_clr_b)
    for k in range(1, n_samples):
        if k * 2 == n_samples:
            continue
        alpha = k / float(n_samples)
        if alpha <= _ADAPTIVE_ENDPOINT_BAND:
            eff_margin = margin_a
        elif alpha >= 1.0 - _ADAPTIVE_ENDPOINT_BAND:
            eff_margin = margin_b
        else:
            eff_margin = safety_margin_m
        q_s = (1.0 - alpha) * q_a + alpha * q_b
        if not _is_state_free_parsed(q_s, base_pose, dims, parsed_obstacles, eff_margin, conv_aabb):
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
    endpoint_clr_a: float | None = None,
    endpoint_clr_b: float | None = None,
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
        if _is_segment_free(
            q_a, cand, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, endpoint_clr_a=endpoint_clr_a
        ) and _is_segment_free(
            cand, q_b, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, endpoint_clr_b=endpoint_clr_b
        ):
            cost = _edge_cost(q_a, cand) + _edge_cost(cand, q_b)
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
            and _is_segment_free(
                q_a, v1, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, endpoint_clr_a=endpoint_clr_a
            )
            and _is_segment_free(v1, v2, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb)
            and _is_segment_free(
                v2, q_b, base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, endpoint_clr_b=endpoint_clr_b
            )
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
    endpoint_clr_a: float | None = None,
    endpoint_clr_b: float | None = None,
) -> list[np.ndarray]:
    """Apply cost-aware greedy path shortcutting to remove redundant RRT* waypoints."""
    if len(path) <= 2:
        return path
    pts = [p.copy() for p in path]
    for _ in range(iterations):
        n = len(pts)
        if n <= 2:
            break
        i = int(rng.integers(0, n - 2))
        j = int(rng.integers(i + 2, n))
        direct_cost = _edge_cost(pts[i], pts[j])
        current_cost = sum(_edge_cost(pts[k], pts[k + 1]) for k in range(i, j))
        if direct_cost > current_cost:
            continue
        clr_a = endpoint_clr_a if i == 0 else None
        clr_b = endpoint_clr_b if j == n - 1 else None
        if _is_segment_free(
            pts[i],
            pts[j],
            base_pose,
            dims,
            parsed_obstacles,
            safety_margin_m,
            conv_aabb,
            endpoint_clr_a=clr_a,
            endpoint_clr_b=clr_b,
        ):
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
    endpoint_clr_a: float | None = None,
    endpoint_clr_b: float | None = None,
) -> list[np.ndarray] | None:
    """Goal-Biased RRT* in 6-DOF joint space with informed/lifted sampling and singularity cost."""
    nodes: list[np.ndarray] = [q_start.copy()]
    parents: list[int] = [-1]
    costs: list[float] = [0.0]

    q_mid = 0.5 * (q_start + q_goal)
    best_goal_idx = -1
    best_goal_cost = float("inf")
    iters_after_found = 0
    margin_a = _adaptive_endpoint_margin(safety_margin_m, endpoint_clr_a)
    margin_b = _adaptive_endpoint_margin(safety_margin_m, endpoint_clr_b)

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

        node_margin = safety_margin_m
        if float(np.linalg.norm(q_new - q_start)) < step_rad * 1.1:
            node_margin = min(node_margin, margin_a)
        if float(np.linalg.norm(q_new - q_goal)) < step_rad * 1.1:
            node_margin = min(node_margin, margin_b)

        if not _is_state_free_parsed(q_new, base_pose, dims, parsed_obstacles, node_margin, conv_aabb):
            continue
        clr_a_edge = endpoint_clr_a if nearest_idx == 0 else None
        if not _is_segment_free(
            nodes[nearest_idx],
            q_new,
            base_pose,
            dims,
            parsed_obstacles,
            safety_margin_m,
            conv_aabb,
            n_samples=12,
            endpoint_clr_a=clr_a_edge,
        ):
            continue

        # RRT* parent selection within rewire_radius (with singularity & joint-limit cost)
        new_dists = np.linalg.norm(nodes_arr - q_new[None, :], axis=1)
        near_indices = np.nonzero(new_dists <= rewire_radius)[0]

        best_parent = nearest_idx
        best_cost = costs[nearest_idx] + _edge_cost(nodes[nearest_idx], q_new)
        for ni in near_indices:
            ni_int = int(ni)
            cand_cost = costs[ni_int] + _edge_cost(nodes[ni_int], q_new)
            clr_ni = endpoint_clr_a if ni_int == 0 else None
            if cand_cost < best_cost and _is_segment_free(
                nodes[ni_int],
                q_new,
                base_pose,
                dims,
                parsed_obstacles,
                safety_margin_m,
                conv_aabb,
                n_samples=12,
                endpoint_clr_a=clr_ni,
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
            if ni_int == best_parent or ni_int == 0:
                continue
            cand_cost = best_cost + _edge_cost(q_new, nodes[ni_int])
            if cand_cost < costs[ni_int] and _is_segment_free(
                q_new, nodes[ni_int], base_pose, dims, parsed_obstacles, safety_margin_m, conv_aabb, n_samples=12
            ):
                parents[ni_int] = new_idx
                costs[ni_int] = cand_cost

        # Attempt direct connection to goal
        dist_to_goal = float(np.linalg.norm(q_goal - q_new))
        if dist_to_goal <= rewire_radius and _is_segment_free(
            q_new,
            q_goal,
            base_pose,
            dims,
            parsed_obstacles,
            safety_margin_m,
            conv_aabb,
            n_samples=16,
            endpoint_clr_b=endpoint_clr_b,
        ):
            total_cost = best_cost + _edge_cost(q_new, q_goal)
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
    return _shortcut_path(
        rev_path,
        base_pose,
        dims,
        parsed_obstacles,
        safety_margin_m,
        conv_aabb,
        rng,
        iterations=35,
        endpoint_clr_a=endpoint_clr_a,
        endpoint_clr_b=endpoint_clr_b,
    )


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
        clr_a = _arm_obstacle_clearance_m(q_a, base_pose, dims, parsed_obs)
        clr_b = _arm_obstacle_clearance_m(q_b, base_pose, dims, parsed_obs)

        if _is_segment_free(
            q_a,
            q_b,
            base_pose,
            dims,
            parsed_obs,
            safety_margin_m,
            conv_aabb,
            n_samples=16,
            endpoint_clr_a=clr_a,
            endpoint_clr_b=clr_b,
        ):
            planned_nodes.append(q_a.copy())
            continue

        # Segment is blocked: try smart bridge first, then Goal-Biased RRT*
        rng = np.random.default_rng(int(seed) + seg_idx * 97)
        seg_path: list[np.ndarray] | None = None
        tight_margin = max(0.008, min(safety_margin_m * 0.35, 0.70 * min(clr_a, clr_b)))
        margin_schedule = (safety_margin_m, max(0.022, safety_margin_m * 0.55), tight_margin)

        for margin in margin_schedule:
            seg_path = _try_smart_bridge(
                q_a,
                q_b,
                base_pose,
                dims,
                parsed_obs,
                margin,
                conv_aabb,
                endpoint_clr_a=clr_a,
                endpoint_clr_b=clr_b,
            )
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
                    endpoint_clr_a=clr_a,
                    endpoint_clr_b=clr_b,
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
