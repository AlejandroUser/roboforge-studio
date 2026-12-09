"""RoboForge Studio Pro v32.0 — 7-DOF Redundant Cobot (Franka FR3-Class) Null-Space Kinematics & Frontier DFM Gates.

Provides:
  1. Exact analytical 7-DOF forward kinematics & translational Jacobian for a Franka FR3-class
     redundant manipulator (7 revolute joints with shoulder-roll redundancy `q[2]`).
  2. Damped-pseudoinverse + null-space projection step (`solve_7dof_nullspace_step`) maximizing
     Yoshikawa manipulability `w(q)` and elbow obstacle clearance while maintaining `< 0.5 mm`
     TCP tracking accuracy.
  3. Empirical Frontier DFM Material & Process Gates (`evaluate_frontier_material_gate`) covering:
     - F1: High-load linear actuators (e.g., 8 kN humanoid leg actuators)
     - F2: Cross-spoke / harmonic torque sensor flexures (fatigue & hysteresis)
     - F3: Dexterous tendon-driven anthropomorphic hand links & tendon channels
"""

from __future__ import annotations

import math
from typing import Any, Literal

import numpy as np

# Franka FR3-class 7-DOF joint limits [rad]
FR3_JNT_LO = np.array([-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159], dtype=np.float64)
FR3_JNT_HI = np.array([2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159], dtype=np.float64)
FR3_JNT_MID = 0.5 * (FR3_JNT_LO + FR3_JNT_HI)
FR3_JNT_SPAN = FR3_JNT_HI - FR3_JNT_LO

# Franka FR3-class nominal link geometry [m]
_FR3_D1 = 0.333
_FR3_D3 = 0.316
_FR3_A4 = 0.0825
_FR3_D5 = 0.384
_FR3_A5 = -0.0825
_FR3_D_EE = 0.107

_POLYMER_MATERIALS = frozenset(
    {
        "pla",
        "petg",
        "abs",
        "asa",
        "tpu",
        "nylon",
        "pa12",
        "pa12_cf",
        "pa6_cf",
        "petg_cf",
        "pla_cf",
        "pc",
        "peek",
        "ultem",
        "resin",
        "tough_resin",
    }
)
_LINEAR_ACTUATOR_METALS = frozenset(
    {
        "al_7075_t6",
        "7075_t6",
        "al7075",
        "ti_6al_4v",
        "ti6al4v",
        "steel_4140",
        "4140",
        "steel_4340",
        "4340",
        "17_4_ph",
        "17_4ph",
        "maraging_300",
    }
)
_FLEXURE_APPROVED_METALS = frozenset(
    {
        "17_4_ph",
        "17_4ph",
        "17_4_ph_h900",
        "ti_6al_4v",
        "ti6al4v",
        "maraging_300",
        "steel_4340",
        "4340",
        "spring_steel",
        "vascomax_c300",
    }
)
_FLEXURE_REJECTED_ALLOYS = frozenset({"al_7075_t6", "7075_t6", "al7075", "al_6061_t6", "6061_t6", "al6061"})


def _rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def fk_7dof_chain(q: np.ndarray) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Compute exact 7-DOF Franka FR3-class FK joint origins and world joint axes.

    Returns `(points, axes)` where:
      - `points` = `[p_j0, p_j1, p_j2, p_j3, p_j4, p_j5, p_j6, p_tcp]` (8 world 3D vectors)
      - `axes` = `[z_0, ..., z_6]` (7 unit world rotation axes for the analytical Jacobian)
    """
    q_arr = np.asarray(q, dtype=np.float64)
    if q_arr.shape != (7,):
        raise ValueError(f"Expected 7-DOF joint vector, got shape {q_arr.shape}")

    p = np.zeros(3, dtype=np.float64)
    R = np.eye(3, dtype=np.float64)
    points: list[np.ndarray] = []
    axes: list[np.ndarray] = []

    # Joint 0 (base yaw Z)
    points.append(p.copy())
    axes.append(R[:, 2].copy())
    R = R @ _rot_z(float(q_arr[0]))
    p = p + R @ np.array([0.0, 0.0, _FR3_D1])

    # Joint 1 (shoulder pitch Y)
    points.append(p.copy())
    axes.append(R[:, 1].copy())
    R = R @ _rot_y(float(q_arr[1]))
    p = p + R @ np.array([0.0, 0.0, _FR3_D3 * 0.5])

    # Joint 2 (upper-arm roll Z — kinematic redundancy DOF)
    points.append(p.copy())
    axes.append(R[:, 2].copy())
    R = R @ _rot_z(float(q_arr[2]))
    p = p + R @ np.array([_FR3_A4, 0.0, _FR3_D3 * 0.5])

    # Joint 3 (elbow pitch Y)
    points.append(p.copy())
    axes.append(R[:, 1].copy())
    R = R @ _rot_y(float(q_arr[3]))
    p = p + R @ np.array([_FR3_A5, 0.0, _FR3_D5 * 0.5])

    # Joint 4 (forearm roll Z)
    points.append(p.copy())
    axes.append(R[:, 2].copy())
    R = R @ _rot_z(float(q_arr[4]))
    p = p + R @ np.array([0.0, 0.0, _FR3_D5 * 0.5])

    # Joint 5 (wrist pitch Y)
    points.append(p.copy())
    axes.append(R[:, 1].copy())
    R = R @ _rot_y(float(q_arr[5]))
    p = p + R @ np.array([0.0, 0.0, _FR3_D_EE * 0.5])

    # Joint 6 (flange roll Z)
    points.append(p.copy())
    axes.append(R[:, 2].copy())
    R = R @ _rot_z(float(q_arr[6]))
    p = p + R @ np.array([0.0, 0.0, _FR3_D_EE * 0.5])

    # TCP
    points.append(p.copy())
    return points, axes


def fk_7dof_tcp(q: np.ndarray) -> np.ndarray:
    """Return 3D world TCP position for a 7-DOF joint configuration `q`."""
    points, _ = fk_7dof_chain(q)
    return points[-1]


def compute_7dof_jacobian(q: np.ndarray) -> tuple[np.ndarray, list[np.ndarray]]:
    """Compute exact 3x7 translational TCP Jacobian and FK point chain."""
    points, axes = fk_7dof_chain(q)
    p_tcp = points[-1]
    J = np.zeros((3, 7), dtype=np.float64)
    for j in range(7):
        J[:, j] = np.cross(axes[j], p_tcp - points[j])
    return J, points


def yoshikawa_manipulability(J: np.ndarray) -> float:
    """Compute Yoshikawa translational manipulability index `w(q) = sqrt(max(0, det(J J^T)))`."""
    det_val = float(np.linalg.det(J @ J.T))
    return math.sqrt(max(0.0, det_val))


def _nullspace_objective(
    q: np.ndarray,
    obstacle_xyz: np.ndarray | None,
    obstacle_r: float,
    safety_margin_m: float,
    w_manip_gain: float,
    w_obs_gain: float,
    w_limit_gain: float,
) -> float:
    """Secondary objective `h(q)` to MAXIMIZE in the null space of the 3-DOF TCP task."""
    J, points = compute_7dof_jacobian(q)
    w_q = yoshikawa_manipulability(J)
    score = w_manip_gain * w_q

    # Joint-limit centering term
    norm_dev = (q - FR3_JNT_MID) / np.maximum(FR3_JNT_SPAN, 1e-6)
    score -= w_limit_gain * float(np.sum(norm_dev * norm_dev))

    # Elbow & upper-arm obstacle clearance potential
    if obstacle_xyz is not None:
        p_elbow = points[3]
        p_fore_mid = 0.5 * (points[3] + points[4])
        influence = max(0.02, float(obstacle_r) + float(safety_margin_m))
        for p_chk in (p_elbow, p_fore_mid):
            dist = float(np.linalg.norm(p_chk - obstacle_xyz))
            if dist < influence:
                pen = (influence - dist) / influence
                score -= w_obs_gain * pen * pen
            else:
                # Mild clearance bonus up to 2x influence
                score += 0.15 * w_obs_gain * min(dist - influence, influence)
    return score


def solve_7dof_nullspace_step(
    q: np.ndarray,
    tcp_target_xyz: np.ndarray | tuple[float, float, float],
    obstacle_xyz: np.ndarray | tuple[float, float, float] | None = None,
    obstacle_r: float = 0.06,
    *,
    damping: float = 0.02,
    k_tcp: float = 1.0,
    k_null: float = 0.18,
    max_step_rad: float = 0.14,
    safety_margin_m: float = 0.16,
    w_manip_gain: float = 2.0,
    w_obs_gain: float = 4.5,
    w_limit_gain: float = 0.25,
    tcp_tol_m: float = 0.0004,
) -> dict[str, Any]:
    """Execute one 7-DOF damped-pseudoinverse + null-space projection step.

    Computes:
      `dq = k_tcp * J^+ (p_target - p_tcp) + k_null * (I - J^+ J) grad_h(q)`
    followed by nonlinear TCP projection polish so TCP tracking error stays `< 0.5 mm`
    while maximizing Yoshikawa manipulability `w(q)` and elbow obstacle clearance.
    """
    q_cur = np.clip(np.asarray(q, dtype=np.float64), FR3_JNT_LO, FR3_JNT_HI)
    target = np.asarray(tcp_target_xyz, dtype=np.float64)
    obs = np.asarray(obstacle_xyz, dtype=np.float64) if obstacle_xyz is not None else None

    J, points = compute_7dof_jacobian(q_cur)
    p_tcp = points[-1]
    e_tcp = target - p_tcp

    jjt = J @ J.T + (damping * damping) * np.eye(3, dtype=np.float64)
    j_pinv = J.T @ np.linalg.solve(jjt, np.eye(3, dtype=np.float64))
    null_proj = np.eye(7, dtype=np.float64) - j_pinv @ J

    # Central-difference gradient of secondary objective h(q)
    eps = 1e-4
    grad_h = np.zeros(7, dtype=np.float64)
    for j in range(7):
        q_p = q_cur.copy()
        q_m = q_cur.copy()
        q_p[j] = min(FR3_JNT_HI[j], q_p[j] + eps)
        q_m[j] = max(FR3_JNT_LO[j], q_m[j] - eps)
        denom = max(float(q_p[j] - q_m[j]), 1e-8)
        hp = _nullspace_objective(q_p, obs, obstacle_r, safety_margin_m, w_manip_gain, w_obs_gain, w_limit_gain)
        hm = _nullspace_objective(q_m, obs, obstacle_r, safety_margin_m, w_manip_gain, w_obs_gain, w_limit_gain)
        grad_h[j] = (hp - hm) / denom

    dq_primary = k_tcp * (j_pinv @ e_tcp)
    dq_null_raw = null_proj @ grad_h
    null_norm = float(np.linalg.norm(dq_null_raw))
    dq_null = (k_null / max(1.0, null_norm)) * dq_null_raw

    dq = dq_primary + dq_null
    step_norm = float(np.linalg.norm(dq))
    if step_norm > max_step_rad and step_norm > 1e-9:
        dq = dq * (max_step_rad / step_norm)

    q_next = np.clip(q_cur + dq, FR3_JNT_LO, FR3_JNT_HI)

    # Nonlinear TCP manifold polish (removes 2nd-order curvature drift from finite null-space step)
    for _ in range(4):
        J_n, pts_n = compute_7dof_jacobian(q_next)
        err_n = target - pts_n[-1]
        if float(np.linalg.norm(err_n)) <= tcp_tol_m:
            break
        jjt_n = J_n @ J_n.T + (1e-4) * np.eye(3, dtype=np.float64)
        dq_corr = J_n.T @ np.linalg.solve(jjt_n, err_n)
        q_next = np.clip(q_next + dq_corr, FR3_JNT_LO, FR3_JNT_HI)

    J_final, pts_final = compute_7dof_jacobian(q_next)
    p_tcp_final = pts_final[-1]
    p_elbow_final = pts_final[3]
    tcp_err_mm = float(np.linalg.norm(target - p_tcp_final)) * 1000.0
    w_final = yoshikawa_manipulability(J_final)
    elbow_clr_mm = (
        (float(np.linalg.norm(p_elbow_final - obs)) - float(obstacle_r)) * 1000.0 if obs is not None else 999.0
    )

    return {
        "q_next": q_next,
        "tcp_xyz": p_tcp_final,
        "elbow_xyz": p_elbow_final,
        "tcp_error_mm": round(tcp_err_mm, 4),
        "manipulability": round(w_final, 5),
        "elbow_clearance_mm": round(elbow_clr_mm, 2),
        "nullspace_norm": round(null_norm, 5),
    }


def _norm_token(val: str) -> str:
    return str(val or "").strip().lower().replace("-", "_").replace(" ", "_")


def evaluate_frontier_material_gate(
    subsystem: Literal["linear_actuator", "torque_flexure", "tendon_hand"],
    material_id: str,
    peak_force_n: float = 0.0,
    min_wall_mm: float = 2.0,
    min_channel_mm: float = 2.5,
    process: str = "fdm",
) -> dict[str, Any]:
    """Evaluate empirical Frontier DFM Material & Process Gates (F1 / F2 / F3).

    Returns:
      `{"passed": bool, "warnings": list[str], "recommended_material": str, "recommended_process": str}`
    """
    mat = _norm_token(material_id)
    proc = _norm_token(process)
    warnings: list[str] = []
    passed = True

    if subsystem == "linear_actuator":
        recommended_material = "Al 7075-T6 / Ti-6Al-4V (4140 CrMo for ball-screw housing)"
        recommended_process = "cnc_5axis"
        is_polymer = mat in _POLYMER_MATERIALS or "pa12" in mat or "pla" in mat or "petg" in mat or "cf" in mat
        is_high_load = float(peak_force_n) >= 2000.0
        if is_high_load and (is_polymer or mat not in _LINEAR_ACTUATOR_METALS):
            passed = False
            warnings.append(
                f"F1 REJECT: '{material_id}' cannot sustain {peak_force_n:.0f} N peak axial load "
                "(composite/polymer creep & interlaminar shear failure). Use Al 7075-T6, Ti-6Al-4V, or 4140 steel."
            )
        if is_high_load and proc.startswith("fdm"):
            passed = False
            warnings.append(
                f"F1 REJECT: Process '{process}' is unsuitable for >= 2 kN structural linear actuators; "
                "use 5-axis CNC machining or DMLS with post-machining."
            )
        if float(min_wall_mm) < 2.5 and is_high_load:
            passed = False
            warnings.append(
                f"F1 REJECT: Wall thickness {min_wall_mm:.2f} mm < 2.5 mm minimum for high-load actuator housing."
            )
        return {
            "passed": passed,
            "warnings": warnings,
            "recommended_material": recommended_material,
            "recommended_process": recommended_process,
        }

    if subsystem == "torque_flexure":
        recommended_material = "17-4PH H900 Stainless Steel (or Ti-6Al-4V Grade 5)"
        recommended_process = "wire_edm_cnc"
        is_polymer = mat in _POLYMER_MATERIALS or "pa12" in mat or "cf" in mat or "pla" in mat
        is_rejected_al = mat in _FLEXURE_REJECTED_ALLOYS or "7075" in mat or "6061" in mat
        if is_polymer:
            passed = False
            warnings.append(
                f"F2 REJECT: '{material_id}' exhibits viscoelastic creep, hysteresis, and delamination "
                "on torque-sensing flexures. Use 17-4PH H900 or Ti-6Al-4V."
            )
        elif is_rejected_al or mat not in _FLEXURE_APPROVED_METALS:
            passed = False
            warnings.append(
                f"F2 REJECT: '{material_id}' lacks a true infinite-life fatigue endurance limit for "
                "cyclic torque flexures (7075-T6 / 6061-T6 are notch-fatigue prone). Use 17-4PH H900 or Ti-6Al-4V."
            )
        if proc.startswith("fdm") or proc.startswith("sla"):
            passed = False
            warnings.append(
                f"F2 REJECT: Additive process '{process}' cannot achieve strain-gauge flexure repeatability; "
                "use Wire-EDM + precision CNC."
            )
        return {
            "passed": passed,
            "warnings": warnings,
            "recommended_material": recommended_material,
            "recommended_process": recommended_process,
        }

    if subsystem == "tendon_hand":
        recommended_material = "PA12 (SLS/MJF) or Al 7075-T6 micro-machined"
        recommended_process = "sls_mjf"
        is_fdm = proc.startswith("fdm")
        if is_fdm and float(min_wall_mm) < 1.7:
            passed = False
            warnings.append(
                f"F3 REJECT: Wall thickness {min_wall_mm:.2f} mm < 1.7 mm minimum for FDM 0.4 mm nozzle "
                "(requires >= 4 perimeters for finger phalanx stiffness). Switch to SLS/MJF or thicken walls."
            )
        if is_fdm and float(min_channel_mm) < 2.0:
            passed = False
            warnings.append(
                f"F3 REJECT: Tendon routing channel {min_channel_mm:.2f} mm < 2.0 mm minimum for FDM 0.4 mm nozzle "
                "(overhang sag & seam blobs jam PTFE/Dyneema tendons). Switch to SLS/MJF or enlarge channel >= 2.0 mm."
            )
        if not is_fdm and (float(min_wall_mm) < 0.8 or float(min_channel_mm) < 1.0):
            passed = False
            warnings.append(
                f"F3 REJECT: Micro-geometry (wall={min_wall_mm:.2f} mm, channel={min_channel_mm:.2f} mm) "
                "below SLS/MJF powder evacuation limits (wall >= 0.8 mm, channel >= 1.0 mm)."
            )
        return {
            "passed": passed,
            "warnings": warnings,
            "recommended_material": recommended_material,
            "recommended_process": recommended_process,
        }

    raise ValueError(f"Unknown frontier subsystem: {subsystem!r}")
