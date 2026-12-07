"""RoboForge Studio Pro v26.1 — P0/P1 Fleet Digital Twins, Watertightness, Structural SF & ROS 2 Gates."""

from __future__ import annotations

import io
import json
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import trimesh
from fastapi.testclient import TestClient

from backend.app.cad.arm_assembly import build_and_export_arm_assembly, export_arm_mujoco
from backend.app.families import get_family_plugin
from backend.app.main import app
from backend.app.physics.arm_kinematics import evaluate_arm_assembly
from backend.app.schemas import ArmAssemblyRequest, ProjectGenerateRequest

DATA_DIR = Path(__file__).resolve().parents[1] / "app" / "data"


def _load_mats_printers() -> tuple[dict[str, Any], dict[str, Any]]:
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    printers_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    printers = {p["id"]: p for p in printers_raw} if isinstance(printers_raw, list) else printers_raw
    return mats, printers


def _urdf_link_mass_kg(urdf_path: Path, link_name: str) -> float:
    root = ET.fromstring(urdf_path.read_text(encoding="utf-8"))
    for link in root.findall("./link"):
        if link.attrib.get("name") == link_name:
            m = link.find("./inertial/mass")
            assert m is not None, f"Missing inertial/mass on link {link_name}"
            return float(m.attrib["value"])
    raise AssertionError(f"Link {link_name!r} not found in {urdf_path}")


def _urdf_total_mass_kg(urdf_path: Path) -> float:
    root = ET.fromstring(urdf_path.read_text(encoding="utf-8"))
    return sum(float(m.attrib["value"]) for m in root.findall(".//inertial/mass"))


def _urdf_joint_names(urdf_path: Path) -> set[str]:
    root = ET.fromstring(urdf_path.read_text(encoding="utf-8"))
    return {j.attrib["name"] for j in root.findall("./joint")}


def _assert_mujoco_steps_finite(mjcf_path: Path, n_steps: int = 200) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)
    for _ in range(n_steps):
        mujoco.mj_step(model, data)
    assert np.all(np.isfinite(data.qpos)), f"Non-finite qpos in {mjcf_path}"
    assert np.all(np.isfinite(data.qvel)), f"Non-finite qvel in {mjcf_path}"
    return model, data


def test_v26_1_propeller_and_gimbal_urdf_mjcf_and_sf(tmp_path: Path) -> None:
    """Verify propeller, fpv_drone, and camera_gimbal SF, URDF masses/joints, and 200-step MuJoCo stability."""
    mats, printers = _load_mats_printers()

    # 1. Propeller (fpv_5043_tri)
    prop_dir = tmp_path / "propeller"
    prop_plugin = get_family_plugin("propeller")
    assert prop_plugin is not None
    prop_res = prop_plugin.generate(
        ProjectGenerateRequest(preset_id="fpv_5043_tri", material_id="petg_cf", printer_id="bambu_x1c", params={}),
        mats["petg_cf"],
        printers["bambu_x1c"],
        prop_dir,
        "v261prop00000001",
    )
    assert float(prop_res.metrics["root_safety_factor"]) >= 1.25
    prop_urdf = prop_dir / "robot_model.urdf"
    prop_mjcf = prop_dir / "robot_model.mjcf.xml"
    assert prop_urdf.exists() and prop_mjcf.exists()

    prop_base_mass_kg = _urdf_link_mass_kg(prop_urdf, "base_link")
    prop_total_mass_kg = _urdf_total_mass_kg(prop_urdf)
    assert 0.003 <= prop_base_mass_kg <= 0.006, f"Unexpected propeller base_link URDF mass: {prop_base_mass_kg} kg"
    assert abs(prop_total_mass_kg - float(prop_res.metrics["total_prop_mass_g"]) / 1000.0) <= 0.001
    assert "prop_spin_joint" in _urdf_joint_names(prop_urdf)
    _assert_mujoco_steps_finite(prop_mjcf, n_steps=200)

    # 2. FPV Drone (cinewhoop_3in)
    fpv_dir = tmp_path / "fpv_drone"
    fpv_plugin = get_family_plugin("fpv_drone")
    assert fpv_plugin is not None
    fpv_res = fpv_plugin.generate(
        ProjectGenerateRequest(preset_id="cinewhoop_3in", material_id="petg_cf", printer_id="bambu_x1c", params={}),
        mats["petg_cf"],
        printers["bambu_x1c"],
        fpv_dir,
        "v261fpv000000002",
    )
    assert float(fpv_res.metrics["prop_root_sf"]) >= 1.25

    # 3. Camera Gimbal (gimbal_2axis_mars5)
    gimbal_dir = tmp_path / "camera_gimbal"
    gimbal_plugin = get_family_plugin("camera_gimbal")
    assert gimbal_plugin is not None
    gimbal_plugin.generate(
        ProjectGenerateRequest(preset_id="gimbal_2axis_mars5", material_id="petg_cf", printer_id="bambu_x1c", params={}),
        mats["petg_cf"],
        printers["bambu_x1c"],
        gimbal_dir,
        "v261gmb000000003",
    )
    gimbal_urdf = gimbal_dir / "robot_model.urdf"
    gimbal_mjcf = gimbal_dir / "robot_model.mjcf.xml"
    assert gimbal_urdf.exists() and gimbal_mjcf.exists()

    gimbal_mass_kg = _urdf_total_mass_kg(gimbal_urdf)
    assert 0.085 <= gimbal_mass_kg <= 0.125, f"Unexpected gimbal URDF mass: {gimbal_mass_kg} kg"
    gimbal_joints = _urdf_joint_names(gimbal_urdf)
    assert "gimbal_pitch_joint" in gimbal_joints
    assert "gimbal_roll_joint" in gimbal_joints
    _assert_mujoco_steps_finite(gimbal_mjcf, n_steps=200)


def test_v26_1_brazo_completo_6dof_dfm_and_ros2(tmp_path: Path) -> None:
    """Verify default 6-DOF arm MuJoCo 4.0 (nq=6, nu=6), ROS 2 pkg completeness, watertight STL, and DFM pass."""
    mats, _ = _load_mats_printers()
    req = ArmAssemblyRequest()
    assert req.dof == 6
    mat = mats[req.material_id]

    cad_res = build_and_export_arm_assembly(
        req=req,
        material=mat,
        out_dir=tmp_path,
        design_hash="v261arm000000004",
    )
    kin_res = evaluate_arm_assembly(
        req=req,
        segment_volumes_mm3=cad_res["segment_volumes_mm3"],
        material=mat,
    )
    mujoco_path = tmp_path / "arm_mujoco.xml"
    export_arm_mujoco(req, kin_res["joints"], mujoco_path)
    assert mujoco_path.exists()

    model, _ = _assert_mujoco_steps_finite(mujoco_path, n_steps=200)
    assert model.nq == 6
    assert model.nu == 6

    ros2_root = tmp_path / "ros2_pkg"
    expected_ros2_files = [
        "package.xml",
        "CMakeLists.txt",
        "urdf/arm_assembly.urdf",
        "meshes/arm_assembly.stl",
        "launch/display.launch.py",
    ]
    for rel in expected_ros2_files:
        p = ros2_root / rel
        assert p.exists() and p.stat().st_size > 0, f"Missing ROS 2 file: {p}"

    stl_mesh = trimesh.load(str(tmp_path / "arm_assembly.stl"), force="mesh")
    assert stl_mesh.is_watertight is True

    dfm_audit = cad_res["dfm_audit"]
    dfm_status = dfm_audit.status if hasattr(dfm_audit, "status") else dfm_audit["status"]
    assert dfm_status == "pass"


def test_v26_1_vtol_and_usv_watertight_and_real_dimensions(tmp_path: Path) -> None:
    """Verify VTOL Tilt-Rotor & USV Catamaran watertightness, real printed mass/TWR, and 900 mm hull scale."""
    mats, printers = _load_mats_printers()

    # 1. VTOL Tilt-Rotor
    vtol_dir = tmp_path / "vtol"
    vtol_plugin = get_family_plugin("vtol_tiltrotor")
    assert vtol_plugin is not None
    vtol_res = vtol_plugin.generate(
        ProjectGenerateRequest(preset_id="vtol_scout_1100", material_id="pa12_cf", printer_id="bambu_x1c", params={}),
        mats["pa12_cf"],
        printers["bambu_x1c"],
        vtol_dir,
        "v261vtol00000005",
    )
    vtol_mesh = trimesh.load(str(vtol_dir / "arm_assembly.stl"), force="mesh")
    assert vtol_mesh.is_watertight is True
    assert float(vtol_res.metrics["airframe_mass_g"]) < 1150.0
    assert float(vtol_res.metrics["hover_twr_at_alt"]) >= 1.40

    # 2. USV Catamaran
    usv_dir = tmp_path / "usv"
    usv_plugin = get_family_plugin("usv_catamaran")
    assert usv_plugin is not None
    usv_res = usv_plugin.generate(
        ProjectGenerateRequest(preset_id="usv_survey_1m", material_id="pa12_cf", printer_id="bambu_x1c", params={}),
        mats["pa12_cf"],
        printers["bambu_x1c"],
        usv_dir,
        "v261usv000000006",
    )
    usv_mesh = trimesh.load(str(usv_dir / "arm_assembly.stl"), force="mesh")
    assert usv_mesh.is_watertight is True
    assert float(usv_mesh.extents[0]) >= 880.0, f"Expected >= 880 mm USV X extent, got {usv_mesh.extents[0]:.1f} mm"
    assert float(usv_res.metrics["reserve_buoyancy_pct"]) >= 30.0


def test_v26_1_workcell_ros2_xacro_inertial_and_no_static_glb() -> None:
    """Verify multi-arm ROS 2 xacro includes >=7 <inertial> blocks and avoids static arm_visual.glb references."""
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

    with zipfile.ZipFile(io.BytesIO(resp.content)) as zf:
        rel_map = {
            (name.split("/", 1)[1] if "/" in name else name): name
            for name in zf.namelist()
        }
        assert "meshes/arm_visual.glb" in rel_map
        assert "urdf/workcell_scene.urdf.xacro" in rel_map
        assert "urdf/workcell_arm.urdf" in rel_map

        xacro_text = zf.read(rel_map["urdf/workcell_scene.urdf.xacro"]).decode("utf-8")
        urdf_text = zf.read(rel_map["urdf/workcell_arm.urdf"]).decode("utf-8")

        assert xacro_text.count("<inertial>") >= 7
        assert "arm_visual.glb" not in xacro_text
        assert "arm_visual.glb" not in urdf_text
