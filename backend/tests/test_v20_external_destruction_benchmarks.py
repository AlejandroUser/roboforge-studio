"""RoboForge Studio Pro v20.0 — External Destruction Benchmarks & Engineering Fix Verification."""

from __future__ import annotations

import json
from pathlib import Path

from backend.app.families import get_family_plugin as get_family
from backend.app.physics.calculix_fea import find_calculix_binary
from backend.app.physics.external_aero_benchmark import run_uiuc_neuralfoil_propeller_audit
from backend.app.schemas import ProjectGenerateRequest

DATA_DIR = Path(__file__).resolve().parents[1] / "app" / "data"


def _load_mats_printers():
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    printers_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    printers = {p["id"]: p for p in printers_raw} if isinstance(printers_raw, list) else printers_raw
    return mats, printers


def test_v20_propeller_bemt_calibrated_against_uiuc_and_neuralfoil():
    """v20.0 BEMT fixes (trapezoid integration, swirl a', Re-scaled polars) slash UIUC & NeuralFoil CP/eta MAE."""
    audit = run_uiuc_neuralfoil_propeller_audit()
    uiuc = audit["summary"]
    # Before v20.0: UIUC CP MAE 47.89%, eta MAE 24.00%; NeuralFoil same-geometry CP MAE 40.27%!
    assert uiuc["uiuc_cp_mae_pct"] < 24.0, f"UIUC CP MAE still too high: {uiuc['uiuc_cp_mae_pct']}"
    assert uiuc["uiuc_eta_mae_pct"] < 12.0, f"UIUC eta MAE still too high: {uiuc['uiuc_eta_mae_pct']}"
    assert uiuc["nf_bemt_cp_mae_pct"] < 16.0, f"NeuralFoil CP MAE still too high: {uiuc['nf_bemt_cp_mae_pct']}"


def test_v20_repaired_rov_passes_thermal_collapse_surge_and_dfm(tmp_path: Path):
    """ROV v20.0: Al6061 heatsink fixes 117C LiPo runaway, CalculiX collapse depth honest, >=30% 2.5kt reserve."""
    mats, printers = _load_mats_printers()
    fam = get_family("underwater_rov")
    req = ProjectGenerateRequest(
        preset_id="rov_explorer_100m",
        material_id="pa12_cf",
        printer_id="bambu_x1c",
        params={},
    )
    res = fam.generate(req, mats["pa12_cf"], printers["bambu_x1c"], tmp_path, "v20rov0000000001")
    assert res.dfm_audit.status == "pass"
    m = res.metrics
    assert float(m["sealed_lipo_temp_45m_c"]) < 55.0
    assert 200.0 <= float(m["collapse_depth_m"]) <= 450.0
    assert float(m["surge_reserve_25kt_pct"]) >= 30.0
    assert 0.0 < float(m["net_buoyancy_g"]) <= 120.0


def test_v20_repaired_quadruped_vtol_rover_fpv_all_pass_goldfish_dfm(tmp_path: Path):
    """All 4 upgraded v20.0 families pass 6/6 Goldfish DFM after modular torso, 6WD, T-beam & V-tail fixes."""
    mats, printers = _load_mats_printers()
    cases = [
        ("quadruped_qdd", "qdd_mini_cheetah", "v20qdd0000000001"),
        ("vtol_tiltrotor", "vtol_stealth_1300", "v20vtl0000000001"),
        ("rover_4wd", "urc_mars_6wd", "v20rov6wd0000001"),
        ("fpv_drone", "freestyle_5in", "v20fpv0000000001"),
    ]
    for fid, pid, h in cases:
        fam = get_family(fid)
        req = ProjectGenerateRequest(preset_id=pid, material_id="pa12_cf", printer_id="bambu_x1c", params={})
        out = tmp_path / fid
        out.mkdir(parents=True, exist_ok=True)
        res = fam.generate(req, mats["pa12_cf"], printers["bambu_x1c"], out, h)
        assert res.dfm_audit.status == "pass", f"{fid} DFM failed: {res.dfm_audit.summary}"
        if fid == "vtol_tiltrotor":
            assert float(res.metrics["v_maneuver_4g_ms"]) > 18.0
            assert float(res.metrics["wing_root_4g_moment_nm"]) > 5.0
        if fid == "quadruped_qdd":
            assert float(res.metrics["gear_ratio"]) >= 12.0
            assert float(res.metrics["qdd_joint_peak_nm"]) >= 28.0


def test_v20_calculix_binary_available():
    """Confirm CalculiX ccx.exe is discoverable for 3D FEA & buckling audits."""
    ccx = find_calculix_binary()
    assert ccx is not None and Path(ccx).exists()
