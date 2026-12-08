"""RoboForge Studio Pro v26.1 — P0 Security, Validation, Prompt-to-Robot Golden Matrix & Version Contract Gates."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from backend.app.main import app
from backend.app.physics.mission_designer import parse_mission_prompt, solve_mission_prompt

REPO_ROOT = Path(__file__).resolve().parents[2]
DATA_DIR = Path(__file__).resolve().parents[1] / "app" / "data"


def _load_mats_printers() -> tuple[dict[str, Any], dict[str, Any]]:
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    printers_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    printers = {p["id"]: p for p in printers_raw} if isinstance(printers_raw, list) else printers_raw
    return mats, printers


def _assert_all_finite(obj: Any, path: str = "$") -> None:
    if isinstance(obj, float):
        assert math.isfinite(obj), f"Non-finite float at {path}: {obj}"
    elif isinstance(obj, dict):
        for k, v in obj.items():
            _assert_all_finite(v, f"{path}.{k}")
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            _assert_all_finite(v, f"{path}[{i}]")


def test_v26_1_workcell_security_and_validation_gates() -> None:
    """Verify path-traversal rejection, strict enum validation, and finite JSON on workcell endpoints."""
    client = TestClient(app)

    # Path traversal & unknown domain_id must be rejected with HTTP 400
    r_trav = client.get("/api/workcell/arm-mesh", params={"domain_id": "../../etc/passwd"})
    assert r_trav.status_code == 400

    r_missing = client.get("/api/workcell/arm-mesh", params={"domain_id": "nonexistent"})
    assert r_missing.status_code == 400

    # Invalid Literal enums must fail Pydantic validation with HTTP 422
    r_bad_mode = client.post(
        "/api/workcell/simulate",
        json={"domain_id": "pick_and_place", "n_arms": 1, "mode": "bad_mode"},
    )
    assert r_bad_mode.status_code == 422

    r_bad_style = client.post(
        "/api/workcell/simulate",
        json={"domain_id": "pick_and_place", "n_arms": 1, "mode": "solo", "link_style": "bad_style"},
    )
    assert r_bad_style.status_code == 422

    # Valid pick_and_place simulations (n_arms=1 and n_arms=3) return HTTP 200 with zero NaN/Inf
    for n_arms, mode in ((1, "solo"), (3, "chain_sequential")):
        resp = client.post(
            "/api/workcell/simulate",
            json={"domain_id": "pick_and_place", "n_arms": n_arms, "mode": mode},
        )
        assert resp.status_code == 200
        raw_text = resp.text
        assert "NaN" not in raw_text
        assert "Infinity" not in raw_text
        assert "-Infinity" not in raw_text
        payload = resp.json()
        _assert_all_finite(payload)
        assert len(payload["frames"]) >= 20


@pytest.mark.parametrize(
    ("prompt", "expected_flags", "expected_family"),
    [
        (
            "Autonomous USV catamaran for river bathymetry survey with solar deck",
            {"is_usv": True, "is_rov": False},
            "usv_catamaran",
        ),
        (
            "Barco autónomo catamarán para batimetría en lago con panel solar",
            {"is_usv": True, "is_rov": False},
            "usv_catamaran",
        ),
        (
            "Design a 3-arm multi-arm workcell assembly line with FANUC cobots",
            {"is_workcell": True, "is_arm_6dof": False},
            "workcell",
        ),
        (
            "Célula robótica industrial de 3 brazos en cadena para línea de ensamblaje",
            {"is_workcell": True, "is_arm_6dof": False},
            "workcell",
        ),
        (
            "Design a 6-DOF robotic arm with 2.5 kg payload for desktop pick and place",
            {"is_arm_6dof": True, "is_workcell": False},
            "arm_6dof",
        ),
        (
            "Brazo robótico 6-DOF de 2.5 kg de carga útil impreso en PA12-CF",
            {"is_arm_6dof": True, "is_workcell": False},
            "arm_6dof",
        ),
        (
            "Design a quiet 3-blade BEMT propeller for high efficiency at 14000 RPM",
            {"is_propeller": True},
            "propeller",
        ),
        (
            "4WD Mars rover with improved suspension and rocker-bogie wheels",
            {"is_rover": True, "is_rov": False},
            "rover_4wd",
        ),
        (
            "Underwater ROV rated for 50 m ocean depth inspection",
            {"is_rov": True, "is_usv": False},
            "underwater_rov",
        ),
        (
            "Long range VTOL tilt-rotor aircraft for 45 km mapping mission at 2000 m",
            {"is_vtol": True, "is_usv": False},
            "vtol_tiltrotor",
        ),
        (
            "Agile quadruped robot dog with QDD legs for rough terrain",
            {"is_quadruped": True, "is_actuator": False},
            "quadruped_qdd",
        ),
        (
            "Planetary QDD actuator gearbox with high torque output",
            {"is_actuator": True, "is_quadruped": False},
            "actuator_qdd",
        ),
        (
            "Compliant robotic gripper for fragile laboratory vials",
            {"is_gripper": True, "is_arm_6dof": False},
            "robotic_gripper",
        ),
    ],
)
def test_v26_1_prompt_to_robot_golden_matrix(
    prompt: str,
    expected_flags: dict[str, bool],
    expected_family: str,
    tmp_path: Path,
) -> None:
    """Verify deterministic EN/ES mission parsing and end-to-end architecture routing across 10 domains."""
    parsed = parse_mission_prompt(prompt)
    for flag_name, flag_val in expected_flags.items():
        assert parsed[flag_name] is flag_val, (
            f"Prompt {prompt!r}: expected {flag_name}={flag_val}, got {parsed[flag_name]}"
        )

    # Extra guard on 2.5 kg arm_6dof payload extraction
    if expected_family == "arm_6dof":
        assert parsed["payload_g"] == pytest.approx(2500.0)

    mats, printers = _load_mats_printers()
    solved = solve_mission_prompt(
        prompt=prompt,
        materials=mats,
        printers=printers,
        export_root=tmp_path,
        printer_id="bambu_x1c",
    )
    assert solved["selected_family"] == expected_family, (
        f"Prompt {prompt!r}: expected selected_family={expected_family!r}, got {solved['selected_family']!r}"
    )
    if expected_family == "arm_6dof":
        assert solved["selected_family"] != "hexacopter_x8"


def test_v26_1_version_sync_contract() -> None:
    """Verify backend FastAPI app.version and frontend branding stay synchronized."""
    parts = app.version.split(".")
    assert len(parts) >= 2 and int(parts[0]) >= 26
    major_minor = f"{parts[0]}.{parts[1]}"

    index_html = (REPO_ROOT / "frontend-react" / "index.html").read_text(encoding="utf-8")
    assert f"v{major_minor}" in index_html

    app_tsx = (REPO_ROOT / "frontend-react" / "src" / "App.tsx").read_text(encoding="utf-8")
    assert f"PRO v{major_minor}" in app_tsx
