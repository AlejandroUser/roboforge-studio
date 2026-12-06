"""RoboForge Studio Pro v22.0 — CalculiX 3D Von Mises GLB Heatmap, Hollow VTOL *BUCKLE & ENGINEERING_REPORT.md."""

from __future__ import annotations

import json
import zipfile
from pathlib import Path

from fastapi.testclient import TestClient

from backend.app.families import get_family_plugin
from backend.app.main import app
from backend.app.physics.calculix_fea import run_live_calculix_heatmap_case
from backend.app.schemas import ProjectGenerateRequest

DATA_DIR = Path(__file__).resolve().parents[1] / "app" / "data"


def _load_mats_printers():
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    printers_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    printers = {p["id"]: p for p in printers_raw} if isinstance(printers_raw, list) else printers_raw
    return mats, printers


def test_v22_engineering_report_md_bundled_in_project_zip(tmp_path: Path):
    """Every generated project must export ENGINEERING_REPORT.md and include it in project_manufacturing_pack.zip."""
    mats, printers = _load_mats_printers()
    fam = get_family_plugin("underwater_rov")
    assert fam is not None
    res = fam.generate(
        ProjectGenerateRequest(preset_id="rov_explorer_100m", material_id="pa12_cf", printer_id="bambu_x1c", params={}),
        mats["pa12_cf"],
        printers["bambu_x1c"],
        tmp_path,
        "v22rep0000000001",
    )
    assert "engineering_report_md" in res.files
    report_path = tmp_path / "ENGINEERING_REPORT.md"
    assert report_path.exists()
    txt = report_path.read_text(encoding="utf-8")
    assert "Memoria Técnica de Ingeniería" in txt
    assert "Goldfish DFM" in txt
    assert "Lista de Materiales (BOM)" in txt
    with zipfile.ZipFile(tmp_path / "project_manufacturing_pack.zip") as zf:
        assert "ENGINEERING_REPORT.md" in zf.namelist()


def test_v22_calculix_hollow_vtol_wing_static_buckle_and_glb_heatmap(tmp_path: Path):
    """CalculiX 2.22 must solve +4G static + *BUCKLE on the hollow NACA 4412 wing segment and export a GLB heatmap."""
    res = run_live_calculix_heatmap_case("vtol_hollow_wing", "pa12_cf", tmp_path, "v22wing000000002")
    assert res["success"] is True
    assert res["n_elements"] > 500
    assert res["peak_von_mises_mpa"] > 0.0
    assert res["sf_z"] >= 1.5
    assert res["buckle_lambda_cr"] is not None and res["buckle_lambda_cr"] > 1.0
    glb = tmp_path / "calculix_vtol_hollow_wing_heatmap.glb"
    assert glb.exists() and glb.stat().st_size > 2000


def test_v22_calculix_api_endpoint_and_cache():
    """POST /api/projects/calculix-fea/run returns a valid Von Mises GLB URL and serves cache_hit=True on repeat."""
    client = TestClient(app)
    r1 = client.post("/api/projects/calculix-fea/run", json={"case_id": "rov_hull_200m", "material_id": "pa12_cf"})
    assert r1.status_code == 200
    d1 = r1.json()
    assert d1["success"] is True
    assert d1["sf_z"] >= 1.0
    assert d1["sf_xy"] >= 2.0
    assert d1["buckle_lambda_cr"] is not None and d1["buckle_lambda_cr"] >= 4.0
    assert d1["glb_url"].endswith(".glb")

    # Confirm GLB is directly downloadable via /api/files/...
    g = client.get(d1["glb_url"])
    assert g.status_code == 200 and len(g.content) > 2000

    # Confirm repeat hit uses disk cache
    r2 = client.post("/api/projects/calculix-fea/run", json={"case_id": "rov_hull_200m", "material_id": "pa12_cf"})
    assert r2.status_code == 200
    assert r2.json().get("cache_hit") is True
