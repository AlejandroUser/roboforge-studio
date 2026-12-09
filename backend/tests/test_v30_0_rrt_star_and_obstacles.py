"""RoboForge Studio Pro v30.0 — Verification Suite for 6-DOF RRT* Planner, MuJoCo 4.0.1 Obstacles & MoveIt 2 Export."""

from __future__ import annotations

import io
import math
import zipfile

import numpy as np
from fastapi.testclient import TestClient

from backend.app.main import app
from backend.app.physics.arm_workcell_domains import get_workcell_domain
from backend.app.physics.arm_workcell_sim import (
    _analytical_fk_tcp,
    _compute_arm_dimensions,
    run_workcell_mujoco_sim,
)
from backend.app.physics.workcell_rrt_planner import (
    _fk_arm_chain,
    segment_to_aabb_distance,
    segment_to_cylinder_distance,
)


def _blocking_pillar_for_pick_and_place() -> dict:
    """Create a vertical pillar positioned directly in arm 0's carry arc over the conveyor."""
    dom = get_workcell_domain("pick_and_place")
    conv_y = float(dom["conveyor"]["y_offset_m"])
    conv_h = float(dom["conveyor"]["height_m"])
    wp_hz = float(dom["workpiece_size_m"][2]) * 0.5
    z_pick = conv_h + wp_hz + 0.010
    return {
        "id": "carry_pillar_01",
        "kind": "pillar",
        "label": "Blocking Carry Pillar",
        "pos": (0.0, conv_y, round(z_pick + 0.085, 4)),
        "size": (0.065, 0.065, 0.16),
        "color": "#ef4444",
    }


def test_fk_chain_and_distance_primitives() -> None:
    """Verify 6-DOF FK chain matches _analytical_fk_tcp 1-to-1 and 3D segment distances are exact."""
    dims = _compute_arm_dimensions(0.34, 0.30, 0.12)
    base_pose = (0.15, -0.05, 0.0, 0.25)
    q = np.array([0.42, 0.65, 1.15, -0.30, 1.34, 0.50], dtype=np.float64)

    chain = _fk_arm_chain(q, base_pose, dims)
    tcp_ref = _analytical_fk_tcp(q, base_pose, dims)
    assert len(chain) == 6
    assert float(np.linalg.norm(chain[-1] - tcp_ref)) < 1e-12

    # Exact segment-to-AABB distance
    d_box_hit = segment_to_aabb_distance(
        np.array([-0.5, 0.0, 0.0]),
        np.array([0.5, 0.0, 0.0]),
        np.array([-0.1, -0.1, -0.1]),
        np.array([0.1, 0.1, 0.1]),
    )
    assert math.isclose(d_box_hit, 0.0, abs_tol=1e-9)

    d_box_sep = segment_to_aabb_distance(
        np.array([0.0, 0.35, 0.0]),
        np.array([0.0, 0.35, 1.0]),
        np.array([-0.1, -0.1, 0.2]),
        np.array([0.1, 0.1, 0.8]),
    )
    assert math.isclose(d_box_sep, 0.25, abs_tol=1e-6)

    # Exact segment-to-cylinder distance
    d_cyl_sep = segment_to_cylinder_distance(
        np.array([0.30, -0.5, 0.5]),
        np.array([0.30, 0.5, 0.5]),
        np.array([0.0, 0.0, 0.5]),
        radius=0.10,
        height=0.60,
    )
    assert math.isclose(d_cyl_sep, 0.20, abs_tol=1e-5)


def test_direct_vs_rrt_star_mujoco_contrast() -> None:
    """Test 1: Direct trajectory hits the blocking pillar in MuJoCo 4.0.1 while RRT* clears it with 0 collisions."""
    pillar = _blocking_pillar_for_pick_and_place()

    direct = run_workcell_mujoco_sim(
        domain_id="pick_and_place",
        n_arms=1,
        mode="solo",
        obstacles=[pillar],
        planner="direct",
        record_frames=False,
        dist_check_stride=5,
    )
    rrt = run_workcell_mujoco_sim(
        domain_id="pick_and_place",
        n_arms=1,
        mode="solo",
        obstacles=[pillar],
        planner="rrt_star",
        record_frames=False,
        dist_check_stride=5,
    )

    assert direct["planner"] == "direct"
    assert direct["collision_events"] > 0 or math.isclose(direct["min_env_clearance_mm"], 0.0, abs_tol=1e-6)
    assert len(direct["planned_tcp_paths"]) == 1
    assert len(direct["planned_tcp_paths"][0]) >= 40

    assert rrt["planner"] == "rrt_star"
    assert rrt["collision_events"] == 0
    assert rrt["min_env_clearance_mm"] > 10.0
    pm = rrt["planner_metrics"]
    assert pm["segments_replanned"] >= 1
    assert pm["all_segments_collision_free"] is True
    assert pm["rrt_elapsed_ms"] >= 0.0
    assert len(rrt["planned_tcp_paths"]) == 1
    assert len(rrt["planned_tcp_paths"][0]) >= 40


def test_rrt_star_with_ruckig_scurve() -> None:
    """Test 2: RRT* planner combined with Ruckig S-curve trajectory profile executes collision-free."""
    pillar = _blocking_pillar_for_pick_and_place()

    res = run_workcell_mujoco_sim(
        domain_id="pick_and_place",
        n_arms=1,
        mode="solo",
        trajectory_profile="ruckig_scurve",
        obstacles=[pillar],
        planner="rrt_star",
        record_frames=False,
        dist_check_stride=5,
    )

    assert res["planner"] == "rrt_star"
    assert res["trajectory_profile"] == "ruckig_scurve"
    assert res["collision_events"] == 0
    assert res["min_env_clearance_mm"] > 10.0
    assert res["planner_metrics"]["all_segments_collision_free"] is True


def test_ros2_moveit_obstacle_export() -> None:
    """Test 3: POST /api/workcell/export-ros2 includes obstacles in MoveIt 2 YAML and MuJoCo MJCF inside ZIP."""
    pillar = _blocking_pillar_for_pick_and_place()
    fence = {
        "id": "safety_fence_north",
        "kind": "safety_fence",
        "label": "North Safety Fence",
        "pos": (0.0, 0.85, 0.55),
        "size": (1.40, 0.05, 1.10),
        "color": "#f59e0b",
    }

    client = TestClient(app)
    resp = client.post(
        "/api/workcell/export-ros2",
        json={
            "domain_id": "pick_and_place",
            "n_arms": 1,
            "mode": "solo",
            "planner": "rrt_star",
            "obstacles": [pillar, fence],
        },
    )
    assert resp.status_code == 200
    assert resp.headers["content-type"] == "application/zip"

    with zipfile.ZipFile(io.BytesIO(resp.content), "r") as zf:
        names = zf.namelist()
        moveit_key = next(n for n in names if n.endswith("config/moveit_collision_scene.yaml"))
        mjcf_key = next(n for n in names if n.endswith("mujoco/workcell.xml"))

        moveit_yaml = zf.read(moveit_key).decode("utf-8")
        mjcf_xml = zf.read(mjcf_key).decode("utf-8")

    assert "carry_pillar_01" in moveit_yaml
    assert "type: CYLINDER" in moveit_yaml
    assert "safety_fence_north" in moveit_yaml
    assert "type: BOX" in moveit_yaml

    assert 'name="obstacle_0"' in mjcf_xml
    assert 'type="cylinder"' in mjcf_xml
    assert 'name="obstacle_1"' in mjcf_xml
    assert 'type="box"' in mjcf_xml
