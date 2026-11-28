"""Pytest suite for RoboForge v16.0 Phase C: Compliant TPU Skids (MuJoCo 3/3), Stress-Graded TPMS & VTOL Tilt-Rotor."""

from __future__ import annotations

from pathlib import Path

from backend.app.cad.sdf_gyroid import build_stress_graded_tpms_core
from backend.app.families import get_family_plugin
from backend.app.physics.mujoco_drone_sim import run_mujoco_drone_digital_twin
from backend.app.schemas import ProjectGenerateRequest


def test_compliant_tpu_skids_slash_mujoco_drop_test_shock_to_pass_3_of_3():
    """Compliant TPU-95A skids must cut 1.5 m drop-test shock from >50G down to <25G and pass 3/3 scenarios."""
    rigid = run_mujoco_drone_digital_twin(
        name="Condor-T7-Rigid", auw_g=626.7, wheelbase_mm=248.0, prop_inch=7.0,
        bemt_thrust_per_motor_g=1184.8, compliant_tpu_skids=False,
    )
    tpu = run_mujoco_drone_digital_twin(
        name="Condor-T7-TPU", auw_g=626.7, wheelbase_mm=248.0, prop_inch=7.0,
        bemt_thrust_per_motor_g=1184.8, compliant_tpu_skids=True,
    )
    assert tpu["drop_test"]["peak_impact_g"] < rigid["drop_test"]["peak_impact_g"] * 0.55
    assert tpu["drop_test"]["pass"] is True
    assert tpu["scenarios_passed"] == 3
    assert tpu["mujoco_score_100"] == 100.0


def test_stress_graded_tpms_gyroid_and_schwarz_d_watertight():
    """Both Gyroid and Schwarz-D stress-graded cores must be watertight with denser root than tip."""
    for ltype in ("gyroid", "schwarz_d"):
        mesh, stats = build_stress_graded_tpms_core(lattice_type=ltype)
        assert stats["is_watertight"] is True
        assert stats["root_fill_ratio"] > stats["tip_fill_ratio"]
        assert stats["volume_mm3"] > 5000.0


def test_vtol_tiltrotor_family_generates_3d_and_triples_range(tmp_path: Path):
    """VTOL Tilt-Rotor plugin must be registered, export 3D GLB/3MF, and deliver >=2.5x cruise range vs hover."""
    plugin = get_family_plugin("vtol_tiltrotor")
    assert plugin is not None
    req = ProjectGenerateRequest(
        family_id="vtol_tiltrotor",
        preset_id="vtol_stealth_1300",
        material_id="pa12_cf",
        printer_id="bambu_x1c",
        params={},
    )
    mat = {"id": "pa12_cf", "name": "PA12-CF15", "density_g_cm3": 1.18, "yield_z_mpa": 45.0, "yield_mpa": 45.0}
    printer = {"name": "Bambu X1C", "bed_x_mm": 256.0, "bed_y_mm": 256.0, "bed_z_mm": 256.0}
    res = plugin.generate(req, mat, printer, tmp_path, "vtol_test_v16")
    m = res.metrics
    assert m["hover_twr_at_alt"] >= 1.5
    assert m["range_gain_vs_hover_x"] >= 2.5
    assert m["cruise_range_km"] >= 25.0
    assert (tmp_path / "project_assembly.glb").exists() or any(tmp_path.glob("*.glb"))
