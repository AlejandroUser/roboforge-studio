"""RoboForge Studio Pro v23.0 — Universal URDF/MJCF Digital Twin, OrcaSlicer Estimate & 10-Family Suite."""

from __future__ import annotations

import json
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
from fastapi.testclient import TestClient

from backend.app.families import FAMILY_REGISTRY, get_family_plugin
from backend.app.main import app
from backend.app.schemas import ProjectGenerateRequest

DATA_DIR = Path(__file__).resolve().parents[1] / "app" / "data"


def _load_mats_printers():
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    printers_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    printers = {p["id"]: p for p in printers_raw} if isinstance(printers_raw, list) else printers_raw
    return mats, printers


def test_v23_ten_families_registered():
    """Confirm all 10 certified robotics project families are registered."""
    assert len(FAMILY_REGISTRY) == 10
    assert "actuator_qdd" in FAMILY_REGISTRY
    assert "robotic_gripper" in FAMILY_REGISTRY


def test_v23_new_families_pass_dfm_and_export_simulatable_urdf_mjcf(tmp_path: Path):
    """actuator_qdd & robotic_gripper pass 6/6 DFM and export valid URDF + MuJoCo 4.0 simulatable MJCF."""
    mats, printers = _load_mats_printers()
    cases = [
        ("actuator_qdd", "qdd_heavy_12to1", "v23qdd0000000001"),
        ("robotic_gripper", "gripper_parallel_iso", "v23grp0000000001"),
    ]
    for fid, pid, h in cases:
        fam = get_family_plugin(fid)
        assert fam is not None
        out = tmp_path / fid
        out.mkdir(parents=True, exist_ok=True)
        res = fam.generate(
            ProjectGenerateRequest(preset_id=pid, material_id="pa12_cf", printer_id="bambu_x1c", params={}),
            mats["pa12_cf"],
            printers["bambu_x1c"],
            out,
            h,
        )
        assert res.dfm_audit.status == "pass"
        assert float(res.metrics["design_quality_score"]) == 100.0
        assert "urdf" in res.files and "mjcf" in res.files

        # Validate URDF XML
        urdf_xml = (out / "robot_model.urdf").read_text(encoding="utf-8")
        root = ET.fromstring(urdf_xml)
        assert root.tag == "robot"
        assert len(root.findall("joint")) >= 1

        # Validate MJCF by actually compiling & stepping it in MuJoCo 4.0!
        mjcf_xml = (out / "robot_model.mjcf.xml").read_text(encoding="utf-8")
        model = mujoco.MjModel.from_xml_string(mjcf_xml)
        data = mujoco.MjData(model)
        for _ in range(10):
            mujoco.mj_step(model, data)
        assert model.njnt >= 2  # freejoint + actuated joint(s)

        # Confirm both files are bundled inside master ZIP
        with zipfile.ZipFile(out / "project_manufacturing_pack.zip") as zf:
            names = zf.namelist()
            assert "robot_model.urdf" in names
            assert "robot_model.mjcf.xml" in names


def test_v23_api_generate_new_family_and_slicer_estimate():
    """Generate robotic_gripper via API and run POST /api/projects/slicer-estimate/run."""
    client = TestClient(app)
    r = client.post(
        "/api/projects/robotic_gripper/generate",
        json={"preset_id": "gripper_parallel_iso", "material_id": "pa12_cf", "printer_id": "bambu_x1c", "params": {}},
    )
    assert r.status_code == 200
    d = r.json()
    assert d["dfm_audit"]["status"] == "pass"
    assert "urdf" in d["files"] and "mjcf" in d["files"]

    s = client.post("/api/projects/slicer-estimate/run", json={"design_hash": d["design_hash"], "material_id": "pa12_cf"})
    assert s.status_code == 200
    sd = s.json()
    assert sd["est_filament_g"] > 10.0
    assert sd["est_print_time_min"] >= 12
    assert sd["est_filament_cost_usd"] > 0.0
