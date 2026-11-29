"""Pytest suite for RoboForge v16.5 — All Pending Features Verified End-to-End.

Covers:
  1. VTOL Tilt-Rotor DFM 5/5 PASS (2-piece <=256mm fuselage, separate TPU skids, NSGA-II prop_root_sf >= 3.5)
  2. Hybrid Carbon-Tube Ø8.22mm + M3 Heat-Set Insert Organic Drone + OrcaSlicer 2.5 Printability Audit
  3. All 3 new multiphysics families: Hexacopter/Coaxial X8, Quadruped QDD, Underwater ROV (8 total families!)
"""

from __future__ import annotations

from pathlib import Path

from backend.app.cad.organic_studio import generate_organic_studio_model
from backend.app.families import FAMILY_REGISTRY, get_family_plugin
from backend.app.physics.competition_referee import audit_orcaslicer_printability
from backend.app.schemas import ProjectGenerateRequest

MAT_PA12 = {"id": "pa12_cf", "name": "PA12-CF15", "density_g_cm3": 1.18, "e_mpa": 5200.0, "yield_z_mpa": 45.0, "yield_mpa": 45.0}
PRINTER_X1C = {"name": "Bambu X1C", "bed_x_mm": 256.0, "bed_y_mm": 256.0, "bed_z_mm": 256.0}


def test_vtol_tiltrotor_dfm_5_of_5_and_nsga2_high_fatigue(tmp_path: Path):
    """VTOL v16.5 must pass Goldfish DFM (2-piece fuselage fits 256mm bed) and achieve NSGA-II FS >= 3.5."""
    plugin = get_family_plugin("vtol_tiltrotor")
    assert plugin is not None
    req = ProjectGenerateRequest(preset_id="vtol_stealth_1300", material_id="pa12_cf", printer_id="bambu_x1c", params={})
    res = plugin.generate(req, MAT_PA12, PRINTER_X1C, tmp_path, "vtol_v165")
    assert res.metrics["prop_root_sf"] >= 3.5
    assert res.metrics["cruise_range_km"] >= 50.0
    assert res.dfm_audit is not None
    assert res.dfm_audit.status == "pass", f"Expected DFM pass, got: {res.dfm_audit}"


def test_hybrid_carbon_tube_drone_and_orcaslicer_printability_audit(tmp_path: Path):
    """Hybrid carbon-tube drone must generate cleanly and pass OrcaSlicer 2.5 printability & Tsai-Wu orientation audit."""
    res = generate_organic_studio_model(
        domain="fpv_drone",
        params={"prop_inch": 5.0, "wheelbase_mm": 215.0, "hybrid_carbon_tube": True, "rpm": 21000.0},
        material=MAT_PA12,
        printer=PRINTER_X1C,
        out_dir=tmp_path,
        design_hash="hybrid_cf_v165",
    )
    assert res["dfm_audit"]["status"] == "pass"
    assert res["metrics"]["mujoco_score_100"] == 100.0
    stl_path = tmp_path / "organic_fpv_bottom_plate.stl"
    audit = audit_orcaslicer_printability(stl_path, density_g_cm3=1.18)
    assert audit["is_watertight"] is True
    assert audit["filament_mass_g"] > 10.0
    assert audit["estimated_print_time_min"] > 10.0
    assert audit["tsai_wu_xy_aligned"] is True


def test_all_eight_families_registered_and_new_three_generate_cleanly(tmp_path: Path):
    """All 8 RoboForge project families must be registered, and Hexacopter X8, Quadruped QDD & ROV must pass."""
    assert len(FAMILY_REGISTRY) == 8
    for fid, pid, key_metric, min_val in (
        ("hexacopter_x8", "coaxial_x8_cinelifter", "twr_n1_redundancy", 1.2),
        ("quadruped_qdd", "qdd_mini_cheetah", "actuator_safety_factor", 1.0),
        ("underwater_rov", "rov_explorer_100m", "depth_safety_factor", 1.0),
    ):
        plugin = get_family_plugin(fid)
        assert plugin is not None
        out_d = tmp_path / fid
        res = plugin.generate(
            ProjectGenerateRequest(preset_id=pid, material_id="pa12_cf", printer_id="bambu_x1c", params={}),
            MAT_PA12,
            PRINTER_X1C,
            out_d,
            f"test_{fid}",
        )
        assert res.metrics[key_metric] >= min_val, f"{fid} {key_metric}={res.metrics[key_metric]} < {min_val}"
        assert any(out_d.glob("*.glb"))
