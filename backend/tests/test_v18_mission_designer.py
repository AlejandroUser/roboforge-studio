"""Pytest suite for RoboForge v18.0 Prompt-to-Robot Autonomous Mission Designer."""

from __future__ import annotations

from pathlib import Path

from backend.app.physics.mission_designer import parse_mission_prompt, solve_mission_prompt
from backend.app.routers.projects import load_materials, load_printers


def test_mission_parser_extracts_spanish_engineering_requirements():
    """Parser must extract payload, altitude, range, stealth, and domain offline."""
    p = parse_mission_prompt("Dron silencioso con 1.5 kg de carga a 3000 m durante 60 min en PETG")
    assert p["payload_g"] == 1500.0
    assert p["altitude_m"] == 3000.0
    assert p["endurance_min"] == 60.0
    assert p["quiet"] is True
    assert p["material_id"] == "petg_cf"


def test_mission_designer_selects_and_autocorrects_all_five_domains(tmp_path: Path):
    """Autonomous designer must route 5 distinct Spanish missions to the right families, auto-upgrade thermal material, and pass DFM."""
    mats = load_materials()
    printers = load_printers()

    cases = [
        ("Dron silencioso toroidal a 3000 m con 350g en PETG", "organic_fpv", "condor_t65", "pa12_cf"),
        ("Dron de carga pesada 2 kg con redundancia de motores", "hexacopter_x8", "coaxial_x8_cinelifter", "pa12_cf"),
        ("Aeronave VTOL silenciosa de 85 km y 90 minutos", "vtol_tiltrotor", "vtol_stealth_1300", "pa12_cf"),
        ("Robot cuadrúpedo terrestre con patas para 2.5 kg", "quadruped_qdd", "qdd_mini_cheetah", "pa12_cf"),
        ("ROV submarino para 100 metros de profundidad", "underwater_rov", "rov_explorer_100m", "pa12_cf"),
    ]
    for prompt, exp_fam, exp_preset, exp_mat in cases:
        res = solve_mission_prompt(prompt=prompt, materials=mats, printers=printers, export_root=tmp_path)
        assert res["selected_family"] == exp_fam, f"{prompt} -> {res['selected_family']}"
        assert res["selected_preset"] == exp_preset, f"{prompt} -> {res['selected_preset']}"
        assert res["material_id"] == exp_mat
        assert res["dfm_status"] == "pass", f"{prompt} DFM={res['dfm_status']}"
        assert len(res["design_hash"]) == 16 and all(c in "0123456789abcdef" for c in res["design_hash"])
        assert res["glb_url"].endswith(".glb")
