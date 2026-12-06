"""RoboForge Studio Pro v24.0 — Multi-Turn 10-Family Prompt-to-Robot, SIMP->CalculiX Loop & CLI."""

from __future__ import annotations

import json
from pathlib import Path

from fastapi.testclient import TestClient

from backend.cli import main as cli_main
from backend.app.main import app


def test_v24_multiturn_prompt_to_robot_across_new_families():
    """Turn 1 designs robotic_gripper; Turn 2 refines it to flexible TPU + PETG-CF via previous_design."""
    client = TestClient(app)

    # Turn 1: New family robotic_gripper
    r1 = client.post(
        "/api/projects/mission-designer/solve",
        json={"prompt": "Garra robótica paralela con brida ISO 50 mm en PA12-CF"},
    )
    assert r1.status_code == 200
    d1 = r1.json()
    assert d1["selected_family"] == "robotic_gripper"
    assert d1["selected_preset"] == "gripper_parallel_iso"
    assert d1["dfm_status"] == "pass"

    # Turn 2: Conversational multi-turn refinement on the active gripper design
    r2 = client.post(
        "/api/projects/mission-designer/solve",
        json={"prompt": "hazla flexible monobloque y cambia a PETG-CF", "previous_design": d1},
    )
    assert r2.status_code == 200
    d2 = r2.json()
    assert d2["selected_family"] == "robotic_gripper"
    assert d2["selected_preset"] == "gripper_compliant_tpu"
    assert d2["material_id"] == "petg_cf"
    assert d2["dfm_status"] == "pass"


def test_v24_simp_3d_to_calculix_closed_loop_api():
    """POST /api/projects/simp-calculix/verify runs SIMP 3D + CalculiX 2.22 FEA and exports heatmap GLB."""
    client = TestClient(app)
    r = client.post(
        "/api/projects/simp-calculix/verify",
        json={"length_mm": 170.0, "payload_kg": 2.0, "volume_fraction": 0.38, "target_sf_z": 1.5, "material_id": "pa12_cf"},
    )
    assert r.status_code == 200
    d = r.json()
    assert d["converged"] is True
    assert d["sf_xy"] >= 1.5
    assert d["n_elements"] > 200
    assert d["heatmap_glb_url"].endswith(".glb")
    g = client.get(d["heatmap_glb_url"])
    assert g.status_code == 200 and len(g.content) > 2000


def test_v24_roboforge_cli_list_and_generate(tmp_path: Path, capsys):
    """Official CLI `list-families` and `generate actuator_qdd` return exit code 0 and valid JSON."""
    rc1 = cli_main(["list-families"])
    assert rc1 == 0
    out1 = json.loads(capsys.readouterr().out)
    assert out1["count"] == 10

    rc2 = cli_main(["generate", "actuator_qdd", "--preset", "qdd_planetary_9to1", "--out", str(tmp_path)])
    assert rc2 == 0
    out2 = json.loads(capsys.readouterr().out)
    assert out2["dfm_status"] == "pass"
    assert out2["design_quality_score"] == 100.0
    assert "urdf" in out2["files"] and "mjcf" in out2["files"] and "engineering_report_md" in out2["files"]
