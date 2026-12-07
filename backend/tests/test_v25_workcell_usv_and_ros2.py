"""RoboForge Studio Pro v25.0 — Multi-Arm Workcell (Solo & Chain), USV Catamaran (#11), ROS 2 Pkg & Aeroelastic VLM->CalculiX."""

from __future__ import annotations

import json
import zipfile
from pathlib import Path

from fastapi.testclient import TestClient

from backend.app.families import FAMILY_REGISTRY, get_family_plugin
from backend.app.main import app
from backend.app.physics.calculix_fea import run_vtol_aeroelastic_vlm_calculix
from backend.app.schemas import ProjectGenerateRequest

DATA_DIR = Path(__file__).resolve().parents[1] / "app" / "data"


def _load_mats_printers():
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    printers_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    printers = {p["id"]: p for p in printers_raw} if isinstance(printers_raw, list) else printers_raw
    return mats, printers


def test_v25_eleven_families_and_usv_catamaran_ros2_zip(tmp_path: Path):
    """Confirm 11 families registered, USV Catamaran passes 6/6 DFM (100/100) and ZIP bundles full ROS 2 pkg."""
    assert len(FAMILY_REGISTRY) == 11
    assert "usv_catamaran" in FAMILY_REGISTRY

    mats, printers = _load_mats_printers()
    fam = get_family_plugin("usv_catamaran")
    assert fam is not None
    res = fam.generate(
        ProjectGenerateRequest(preset_id="usv_survey_1m", material_id="pa12_cf", printer_id="bambu_x1c", params={}),
        mats["pa12_cf"],
        printers["bambu_x1c"],
        tmp_path,
        "v25usv0000000001",
    )
    assert res.dfm_audit.status == "pass"
    assert float(res.metrics["design_quality_score"]) == 100.0
    assert float(res.metrics["metacentric_height_gm_mm"]) > 80.0

    with zipfile.ZipFile(tmp_path / "project_manufacturing_pack.zip") as zf:
        names = zf.namelist()
        assert "ros2_pkg/package.xml" in names
        assert "ros2_pkg/CMakeLists.txt" in names
        assert "ros2_pkg/launch/display.launch.py" in names


def test_v25_workcell_api_solo_chain_and_optimizer():
    """Verify GET /api/workcell/domains, POST /simulate (Solo & 3-Arm Chain) and POST /optimize in MuJoCo 4.0."""
    client = TestClient(app)

    r_dom = client.get("/api/workcell/domains")
    assert r_dom.status_code == 200
    assert len(r_dom.json()["domains"]) == 6

    # Solo medical cobot (ISO/TS 15066)
    r_solo = client.post("/api/workcell/simulate", json={"domain_id": "lab_medical", "n_arms": 1, "mode": "solo"})
    assert r_solo.status_code == 200
    ds = r_solo.json()
    assert ds["collision_events"] == 0
    assert ds["iso15066_ok"] is True
    assert len(ds["frames"]) >= 20

    # 3-Arm Chain Optimizer (Pick-and-Place)
    r_opt = client.post("/api/workcell/optimize", json={"domain_id": "pick_and_place", "n_arms": 3, "mode": "chain_sequential"})
    assert r_opt.status_code == 200
    do = r_opt.json()
    assert do["after"]["collision_events"] == 0
    assert do["after"]["parts_per_hour"] >= do["before"]["parts_per_hour"]
    assert do["after"]["min_interarm_dist_mm"] >= 40.0
    assert len(do["after"]["frames"]) >= 20


def test_v25_aeroelastic_vlm_to_calculix_coupling(tmp_path: Path):
    """Verify real 3D AeroSandbox VLM -> CalculiX 2.22 aeroelastic +4G static + *BUCKLE coupling."""
    res = run_vtol_aeroelastic_vlm_calculix(
        material_id="pa12_cf", load_factor_g=4.0, out_dir=tmp_path, design_hash="v25aero000000002"
    )
    assert res["success"] is True
    assert res["vlm_cl"] > 0.5
    assert res["vlm_total_lift_n"] > 40.0
    assert res["sf_z"] >= 2.0
    assert res["buckle_lambda_cr"] is not None and res["buckle_lambda_cr"] > 1.0
    assert (tmp_path / "calculix_vtol_aeroelastic_heatmap.glb").exists()
