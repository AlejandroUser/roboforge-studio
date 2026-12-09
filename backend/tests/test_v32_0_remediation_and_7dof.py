"""RoboForge Studio Pro v32.0 — Verification Suite for Fase 1A Remediation & Fase 2 7-DOF / Frontier DFM Gates."""

from __future__ import annotations

import math

import mujoco
import numpy as np

from backend.app.main import app
from backend.app.physics.arm_workcell_domains import get_workcell_domain
from backend.app.physics.arm_workcell_optimizer import optimize_workcell
from backend.app.physics.arm_workcell_sim import (
    _build_station_ik_waypoints,
    _compute_base_poses,
    build_workcell_mjcf,
    run_workcell_mujoco_sim,
)
from backend.app.physics.cobot_7dof_nullspace import (
    evaluate_frontier_material_gate,
    fk_7dof_chain,
    solve_7dof_nullspace_step,
)
from backend.app.physics.workcell_rrt_planner import (
    _arm_obstacle_clearance_m,
    _prepare_obstacles,
    segment_to_cylinder_distance,
)


def _golden_section_ref_cyl_dist(
    seg_a: np.ndarray,
    seg_b: np.ndarray,
    center: np.ndarray,
    radius: float,
    height: float,
) -> float:
    """Reference 60-iteration golden-section solver for exact numerical parity verification."""
    golden_inv = (math.sqrt(5.0) - 1.0) * 0.5
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
    r = max(1e-4, float(radius))
    hh = max(1e-4, 0.5 * float(height))
    d = seg_b - seg_a

    def _f(t: float) -> float:
        p = seg_a + t * d
        dr = max(0.0, math.hypot(float(p[0]) - cx, float(p[1]) - cy) - r)
        dz = max(0.0, abs(float(p[2]) - cz) - hh)
        return math.hypot(dr, dz)

    lo, hi = 0.0, 1.0
    c1 = hi - golden_inv * (hi - lo)
    c2 = lo + golden_inv * (hi - lo)
    f1, f2 = _f(c1), _f(c2)
    for _ in range(60):
        if f1 < f2:
            hi, c2, f2 = c2, c1, f1
            c1 = hi - golden_inv * (hi - lo)
            f1 = _f(c1)
        else:
            lo, c1, f1 = c1, c2, f2
            c2 = lo + golden_inv * (hi - lo)
            f2 = _f(c2)
    return min(f1, f2, _f(0.0), _f(1.0))


def _blocking_pillar_for_domain(domain_id: str, diameter_m: float = 0.065, height_m: float = 0.16) -> dict:
    dom = get_workcell_domain(domain_id)
    conv_y = float(dom["conveyor"]["y_offset_m"])
    conv_h = float(dom["conveyor"]["height_m"])
    wp_hz = float(dom["workpiece_size_m"][2]) * 0.5
    z_pick = conv_h + wp_hz + 0.010
    return {
        "id": f"blocking_pillar_{domain_id}",
        "kind": "pillar",
        "label": "Blocking Carry Pillar",
        "pos": (0.0, conv_y, round(z_pick + height_m * 0.5 + 0.005, 4)),
        "size": (diameter_m, diameter_m, height_m),
        "color": "#ef4444",
    }


def test_o1_cylinder_distance_and_3arm_rrt_speed() -> None:
    """Test 1: O(1) segment_to_cylinder_distance matches golden-section (< 1e-4 m) and 3-arm RRT* runs < 450 ms."""
    rng = np.random.default_rng(2026)
    max_err = 0.0
    for _ in range(50):
        seg_a = rng.uniform(-1.0, 1.0, size=3)
        seg_b = rng.uniform(-1.0, 1.0, size=3)
        center = rng.uniform(-0.5, 0.5, size=3)
        radius = float(rng.uniform(0.02, 0.35))
        height = float(rng.uniform(0.05, 0.80))
        d_fast = segment_to_cylinder_distance(seg_a, seg_b, center, radius, height)
        d_ref = _golden_section_ref_cyl_dist(seg_a, seg_b, center, radius, height)
        err = abs(d_fast - d_ref)
        if err > max_err:
            max_err = err
    assert max_err < 1e-4, f"O(1) cylinder distance max error {max_err:.6f} m >= 1e-4 m"

    pillar = _blocking_pillar_for_domain("pick_and_place", diameter_m=0.065, height_m=0.16)
    res = run_workcell_mujoco_sim(
        domain_id="pick_and_place",
        n_arms=3,
        mode="chain_sequential",
        obstacles=[pillar],
        planner="rrt_star",
        record_frames=False,
        dist_check_stride=5,
    )
    pm = res["planner_metrics"]
    assert res["collision_events"] == 0
    assert pm["all_segments_collision_free"] is True
    assert pm["segments_replanned"] >= 1
    assert pm["rrt_elapsed_ms"] < 450.0, f"3-arm RRT* took {pm['rrt_elapsed_ms']} ms (>= 450 ms)"


def test_plant_pharma_ur5e_rrt_star_iso15066() -> None:
    """Test 2: plant_pharma_ur5e with slender d=32 mm blocking pillar achieves 0 collisions AND iso15066_ok."""
    pillar = _blocking_pillar_for_domain("plant_pharma_ur5e", diameter_m=0.032, height_m=0.14)
    res = run_workcell_mujoco_sim(
        domain_id="plant_pharma_ur5e",
        n_arms=1,
        mode="solo",
        obstacles=[pillar],
        planner="rrt_star",
        record_frames=False,
        dist_check_stride=5,
    )
    pm = res["planner_metrics"]
    assert res["collision_events"] == 0
    assert pm["all_segments_collision_free"] is True
    assert res["iso15066_required"] is True
    assert res["iso15066_ok"] is True
    assert res["peak_tcp_speed_ms"] <= 0.25


def test_optimize_workcell_with_obstacles_and_rrt_star() -> None:
    """Test 3: optimize_workcell accepts obstacles + planner='rrt_star' cleanly with 0 TypeError."""
    pillar = _blocking_pillar_for_domain("pick_and_place", diameter_m=0.065, height_m=0.16)
    opt = optimize_workcell(
        domain_id="pick_and_place",
        n_arms=1,
        mode="solo",
        obstacles=[pillar],
        planner="rrt_star",
    )
    assert "after" in opt
    assert opt["after"]["planner"] == "rrt_star"
    assert opt["after"]["collision_events"] == 0


def test_cobot_7dof_nullspace_and_frontier_material_gates() -> None:
    """Test 4: 7-DOF null-space avoids elbow obstacle with w(q) > 0.05 & < 0.5 mm TCP drift + F1/F2/F3 gates."""
    q = np.array([0.10, -0.55, 0.05, -1.20, 0.08, 1.65, 0.15], dtype=np.float64)
    pts0, _ = fk_7dof_chain(q)
    tcp_target = pts0[-1].copy()
    elbow0 = pts0[3].copy()

    # Place spherical obstacle right next to initial elbow position (+45 mm in Y)
    obstacle_xyz = elbow0 + np.array([0.0, 0.045, 0.0], dtype=np.float64)
    obstacle_r = 0.04
    init_clr_mm = (float(np.linalg.norm(elbow0 - obstacle_xyz)) - obstacle_r) * 1000.0

    q_cur = q.copy()
    last_res: dict = {}
    for _ in range(18):
        last_res = solve_7dof_nullspace_step(
            q_cur,
            tcp_target,
            obstacle_xyz=obstacle_xyz,
            obstacle_r=obstacle_r,
        )
        q_cur = last_res["q_next"]
        assert last_res["tcp_error_mm"] < 0.5
        assert last_res["manipulability"] > 0.05

    assert last_res["elbow_clearance_mm"] > init_clr_mm + 20.0
    assert last_res["manipulability"] > 0.05
    assert last_res["tcp_error_mm"] < 0.5

    # F1: Reject PA12-CF on 8 kN linear actuator; accept Al 7075-T6 CNC
    f1_bad = evaluate_frontier_material_gate("linear_actuator", "PA12-CF", peak_force_n=8000.0, process="fdm")
    assert f1_bad["passed"] is False
    assert len(f1_bad["warnings"]) >= 1
    f1_ok = evaluate_frontier_material_gate(
        "linear_actuator", "Al 7075-T6", peak_force_n=8000.0, min_wall_mm=4.0, process="cnc_5axis"
    )
    assert f1_ok["passed"] is True

    # F2: Reject 7075-T6 and PA12-CF on torque flexures; accept 17-4PH Wire-EDM
    f2_al = evaluate_frontier_material_gate("torque_flexure", "7075-T6", process="cnc")
    assert f2_al["passed"] is False
    f2_cf = evaluate_frontier_material_gate("torque_flexure", "PA12-CF", process="fdm")
    assert f2_cf["passed"] is False
    f2_ok = evaluate_frontier_material_gate("torque_flexure", "17-4PH", process="wire_edm_cnc")
    assert f2_ok["passed"] is True

    # F3: Reject FDM 0.4 mm on < 1.7 mm walls and < 2.0 mm tendon channels; accept SLS/MJF
    f3_wall = evaluate_frontier_material_gate(
        "tendon_hand", "PA12", min_wall_mm=1.2, min_channel_mm=2.4, process="fdm"
    )
    assert f3_wall["passed"] is False
    f3_chan = evaluate_frontier_material_gate(
        "tendon_hand", "PA12", min_wall_mm=2.0, min_channel_mm=1.5, process="fdm"
    )
    assert f3_chan["passed"] is False
    f3_ok = evaluate_frontier_material_gate(
        "tendon_hand", "PA12", min_wall_mm=1.2, min_channel_mm=1.5, process="sls_mjf"
    )
    assert f3_ok["passed"] is True


def test_distal_capsule_mjcf_parity_and_version() -> None:
    """Verify KUKA/FANUC distal capsule parity (< 3 mm vs MuJoCo mj_geomDistance) and API version 32.0.0."""
    assert app.version == "32.0.0"

    for dom_id in ("plant_pallet_kuka_kr210", "plant_biw_fanuc_r2000"):
        dom = get_workcell_domain(dom_id)
        bp = _compute_base_poses(1, float(dom["default_spacing_m"]))
        # Box placed directly underneath pick TCP so distal capsule vs MJCF ee_geom is directly tested
        conv_y = float(dom["conveyor"]["y_offset_m"])
        conv_h = float(dom["conveyor"]["height_m"])
        obs = [
            {
                "id": "under_tcp_box",
                "kind": "box",
                "pos": (0.0, conv_y, round(conv_h - 0.05, 4)),
                "size": (1.20, 0.50, 0.08),
            }
        ]
        cfg = {
            "domain_id": dom_id,
            "n_arms": 1,
            "base_poses": bp,
            "L1": dom["L1"],
            "L2": dom["L2"],
            "L3": dom["L3"],
            "payload_kg": dom["payload_kg"],
            "rated_joint_torque_nm": dom["rated_joint_torque_nm"],
            "max_joint_torques_nm": dom.get("max_joint_torques_nm"),
            "gravity": dom["gravity"],
            "underwater_drag": dom["underwater_drag"],
            "conveyor": dom["conveyor"],
            "station_pads": dom["station_pads"],
            "workpiece_size_m": dom["workpiece_size_m"],
        }
        xml, info = build_workcell_mjcf(cfg, obstacles=obs)
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        wps, _ = _build_station_ik_waypoints(
            dom_id, "solo", bp, info["dims"], info["conveyor_meta"], dom["workpiece_size_m"]
        )
        q = wps[0][0]
        for j in range(6):
            data.qpos[j] = q[j]
        mujoco.mj_forward(model, data)

        ogid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obstacle_0")
        gnames = [
            "arm_0_upper_geom",
            "arm_0_forearm_geom",
            "arm_0_wrist_roll_geom",
            "arm_0_wrist_pitch_geom",
            "arm_0_ee_geom",
        ]
        ft = np.zeros(6)
        mj_d_mm = (
            min(
                float(mujoco.mj_geomDistance(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, gn), ogid, 5.0, ft))
                for gn in gnames
            )
            * 1000.0
        )
        rrt_d_mm = _arm_obstacle_clearance_m(q, bp[0], info["dims"], _prepare_obstacles(obs)) * 1000.0
        assert abs(rrt_d_mm - mj_d_mm) < 3.0, (
            f"{dom_id} distal capsule parity error: rrt={rrt_d_mm:.2f} mm vs mjcf={mj_d_mm:.2f} mm"
        )
