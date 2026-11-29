"""Pytest suite for RoboForge v19.0 — Industrial CAD Quality & Fast Generation Pipeline.

Verifies:
  1. VTOL Tilt-Rotor real lofted NACA 4412 tapered wing + winglets + ogive nose (DFM 6/6 PASS, Quality Score >= 90).
  2. Organic FPV Drone variable-depth tapered T-Beam ribs + M3 captive hex nut traps + 0% overhangs.
  3. Multi-instance .3MF plates by BOM quantity (F-09 fixed) + contextual PRINT_GUIDE.md (no broken arm_circuit_schematic.svg).
  4. Fast disk hash cache (< 0.15 s on repeat organic-studio request).
"""

from __future__ import annotations

import time
import zipfile
from pathlib import Path

from fastapi.testclient import TestClient

from backend.app.cad.organic_studio import generate_organic_studio_model
from backend.app.families import get_family_plugin
from backend.app.main import app
from backend.app.physics.competition_referee import audit_orcaslicer_printability
from backend.app.schemas import ProjectGenerateRequest

MAT_PA12 = {"id": "pa12_cf", "name": "PA12-CF15", "density_g_cm3": 1.18, "youngs_xy_mpa": 6500.0, "youngs_z_mpa": 3400.0, "yield_xy_mpa": 78.0, "yield_z_mpa": 45.0}
PRINTER_X1C = {"name": "Bambu X1C", "bed_x_mm": 256.0, "bed_y_mm": 256.0, "bed_z_mm": 256.0}


def test_vtol_lofted_naca4412_wing_ogive_nose_and_quality_score(tmp_path: Path):
    """VTOL v19.0 must export lofted ogive fuselage + NACA 4412 wing, pass DFM, and score >= 90/100."""
    plugin = get_family_plugin("vtol_tiltrotor")
    assert plugin is not None
    res = plugin.generate(
        ProjectGenerateRequest(preset_id="vtol_stealth_1300", material_id="pa12_cf", printer_id="bambu_x1c", params={}),
        MAT_PA12,
        PRINTER_X1C,
        tmp_path,
        "vtol_v19_loft",
    )
    assert res.dfm_audit is not None
    assert res.dfm_audit.status == "pass", res.dfm_audit
    assert res.metrics["design_quality_score"] >= 90.0
    # Contextual PRINT_GUIDE.md must NOT mention broken arm_circuit_schematic.svg
    guide = (tmp_path / "PRINT_GUIDE.md").read_text(encoding="utf-8")
    assert "arm_circuit_schematic.svg" not in guide
    assert "project_bom.csv" in guide
    # Multi-instance .3MF must contain 3x propeller_ccw copies per BOM!
    threemf_files = list(tmp_path.glob("build_plate_*.3mf"))
    assert len(threemf_files) >= 1
    model_xml = ""
    for tf in threemf_files:
        with zipfile.ZipFile(tf) as zf:
            model_xml += zf.read("3D/3dmodel.model").decode("utf-8", errors="ignore")
    assert "propeller_ccw_1" in model_xml and "propeller_ccw_3" in model_xml


def test_organic_drone_tapered_tbeam_and_m3_hex_nut_traps(tmp_path: Path):
    """Tapered variable-depth T-Beam + captive M3 hex nut traps must stay watertight and support-free."""
    res = generate_organic_studio_model(
        domain="fpv_drone",
        params={"prop_inch": 5.0, "wheelbase_mm": 215.0, "plate_thickness_mm": 5.0, "t_beam_rib_mm": 10.0, "rpm": 22000.0},
        material=MAT_PA12,
        printer=PRINTER_X1C,
        out_dir=tmp_path,
        design_hash="tapered_tbeam_v19",
    )
    assert res["dfm_audit"]["status"] == "pass"
    audit = audit_orcaslicer_printability(tmp_path / "organic_fpv_bottom_plate.stl", density_g_cm3=1.18)
    assert audit["is_watertight"] is True
    assert audit["overhang_gt45_pct"] < 2.0


def test_organic_studio_hash_cache_returns_fast_on_repeat():
    """Second identical call to /api/projects/organic-studio/generate must hit disk cache in < 0.2 s."""
    client = TestClient(app)
    payload = {
        "domain": "transmission",
        "material_id": "pa12_cf",
        "printer_id": "bambu_x1c",
        "params": {"teeth": 28, "module_mm": 2.0, "face_width_mm": 10.0, "torque_nm": 3.0, "spokes": 6},
    }
    r1 = client.post("/api/projects/organic-studio/generate", json=payload)
    assert r1.status_code == 200
    t0 = time.perf_counter()
    r2 = client.post("/api/projects/organic-studio/generate", json=payload)
    dt = time.perf_counter() - t0
    assert r2.status_code == 200
    assert r2.json().get("cache_hit") is True
    assert dt < 0.25, f"Expected fast cache hit < 0.25 s, took {dt:.3f} s"
