"""RoboForge Studio Pro v26.0 — Industrial Plant Replication, RMS Thermal/Manipulability & Multi-Arm ROS 2 Export."""

from __future__ import annotations

import ast
import io
import xml.etree.ElementTree as ET
import zipfile

from fastapi.testclient import TestClient

from backend.app.main import app
from backend.app.physics.arm_workcell_domains import WORKCELL_DOMAINS
from backend.app.physics.arm_workcell_sim import run_workcell_mujoco_sim


def test_v26_rms_thermal_manipulability_and_multi_workpiece():
    """Verify RMS thermal duty, Yoshikawa manipulability, joint limit margin, and multi-workpiece/grasp frames."""
    res = run_workcell_mujoco_sim(
        domain_id="pick_and_place",
        n_arms=3,
        mode="chain_sequential",
    )

    assert res["max_thermal_duty_pct"] > 0.0
    assert res["thermal_safe"] is True
    assert res["min_manipulability"] > 0.0
    assert res["min_joint_limit_margin_deg"] > 0.0

    frames = res["frames"]
    assert len(frames) >= 20
    assert len(frames[0]["workpieces"]) == 3
    assert len(frames[0]["grasp_states"]) == 3

    per_arm = res["per_arm_metrics"]
    assert len(per_arm) == 3
    assert len(per_arm[0]["rms_joint_torques_nm"]) == 6
    assert len(per_arm[0]["peak_joint_torques_nm"]) == 6


def test_v26_four_oem_industrial_plants_replication():
    """Verify all 4 OEM industrial plant presets replicate collision-free, thermally safe, singularity-free, and ISO-compliant."""
    oem_plant_ids = [
        "plant_biw_fanuc_r2000",
        "plant_smt_abb_irb1200",
        "plant_pallet_kuka_kr210",
        "plant_pharma_ur5e",
    ]

    for plant_id in oem_plant_ids:
        domain = WORKCELL_DOMAINS[plant_id]
        n_arms = int(domain["default_n_arms"])
        res = run_workcell_mujoco_sim(
            domain_id=plant_id,
            n_arms=n_arms,
            mode="chain_sequential",
        )

        assert res["collision_events"] == 0, f"{plant_id}: unexpected collisions ({res['collision_events']})"
        assert res["thermal_safe"] is True, f"{plant_id}: thermal overload ({res['max_thermal_duty_pct']}%)"
        assert res["max_thermal_duty_pct"] <= 100.0
        assert res["singularity_warning"] is False, f"{plant_id}: singularity warning (w={res['min_manipulability']})"

        if plant_id == "plant_pharma_ur5e":
            assert res["iso15066_ok"] is True
            assert res["peak_tcp_speed_m_s"] <= 0.25
            assert res["peak_kinetic_energy_j"] <= 0.49


def test_v26_workcell_ros2_multi_arm_export_zip():
    """Verify POST /api/workcell/export-ros2 returns a valid colcon-ready multi-arm ROS 2 ZIP for plant_pharma_ur5e."""
    client = TestClient(app)
    resp = client.post(
        "/api/workcell/export-ros2",
        json={
            "domain_id": "plant_pharma_ur5e",
            "n_arms": 3,
            "mode": "chain_sequential",
        },
    )
    assert resp.status_code == 200

    required_files = [
        "package.xml",
        "CMakeLists.txt",
        "urdf/workcell_arm.urdf",
        "urdf/workcell_scene.urdf.xacro",
        "launch/workcell_bringup.launch.py",
        "config/moveit_collision_scene.yaml",
        "mujoco/workcell.xml",
        "meshes/arm_visual.glb",
    ]

    with zipfile.ZipFile(io.BytesIO(resp.content)) as zf:
        names = zf.namelist()
        rel_map: dict[str, str] = {}
        for full_name in names:
            rel_name = full_name.split("/", 1)[1] if "/" in full_name else full_name
            rel_map[rel_name] = full_name

        for req_file in required_files:
            assert req_file in rel_map, f"Missing {req_file} in ROS 2 ZIP; entries={names}"

        # Valid XML parsing of package.xml & urdf/workcell_arm.urdf
        pkg_xml = zf.read(rel_map["package.xml"]).decode("utf-8")
        pkg_root = ET.fromstring(pkg_xml)
        assert pkg_root.tag == "package"

        urdf_xml = zf.read(rel_map["urdf/workcell_arm.urdf"]).decode("utf-8")
        urdf_root = ET.fromstring(urdf_xml)
        assert urdf_root.tag == "robot"

        # Valid Python AST parsing of launch/workcell_bringup.launch.py
        launch_py = zf.read(rel_map["launch/workcell_bringup.launch.py"]).decode("utf-8")
        tree = ast.parse(launch_py)
        assert tree is not None
