"""RoboForge Studio Pro v26.2 — Hypothesis Property-Based Physics, API Fuzzing & CalculiX 2.22 Fleet FEA Gate.

Covers:
  1. Hypothesis property-based invariants for 2-Node LPTN Thermal ODE (20 examples).
  2. Hypothesis property-based invariants for Featherstone CRBA mass matrix SPD & symmetry (20 examples).
  3. FastAPI boundary fuzzing on `/api/projects/mission-designer/solve` and `/api/workcell/simulate` (12 examples each).
  4. API contract gate for `/api/hardware/close-port`.
  5. CalculiX 2.22 Batch Fleet FEA Gate across structural fleet cases (< 45 s).
"""

from __future__ import annotations

import math
from functools import lru_cache
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from hypothesis import given, settings
from hypothesis import strategies as st

from backend.app.cad.digital_twin_export import _build_workcell_arm_urdf_xml
from backend.app.main import app
from backend.app.physics.actuator_thermal_ode import (
    DEFAULT_AMBIENT_C,
    simulate_arm_thermal_600s,
)
from backend.app.physics.arm_workcell_domains import get_workcell_domain
from backend.app.physics.arm_workcell_sim import _compute_arm_dimensions
from backend.app.physics.calculix_fea import (
    find_calculix_binary,
    run_live_calculix_heatmap_case,
)
from backend.app.physics.cross_solver_audit import (
    URDFModel,
    featherstone_crba,
    parse_urdf_model,
)

CLIENT = TestClient(app)


@lru_cache(maxsize=1)
def _get_workcell_urdf_model() -> URDFModel:
    domain = get_workcell_domain("plant_pharma_ur5e")
    L1 = float(domain["L1"])
    L2 = float(domain["L2"])
    L3 = float(domain["L3"])
    dims = _compute_arm_dimensions(L1, L2, L3)
    urdf_xml = _build_workcell_arm_urdf_xml(
        pkg_name="roboforge_hypothesis_crba",
        pedestal_h=dims["pedestal_h"],
        base_h=dims["base_h"],
        L1=L1,
        L2=L2,
        l3a=dims["l3a"],
        l3b=dims["l3b"],
        ee_offset=dims["ee_offset"],
        payload_kg=float(domain["payload_kg"]),
        rated_torque_nm=float(domain["rated_joint_torque_nm"]),
    )
    return parse_urdf_model(urdf_xml)


# ---------------------------------------------------------------------------
# 1. Hypothesis Property-Based Physics Invariants
# ---------------------------------------------------------------------------


@settings(max_examples=20, deadline=None)
@given(
    tau_peak=st.floats(min_value=10.0, max_value=500.0, allow_nan=False, allow_infinity=False),
    duty=st.floats(min_value=0.05, max_value=0.85, allow_nan=False, allow_infinity=False),
)
def test_v26_2_hypothesis_thermal_ode_invariants(tau_peak: float, duty: float) -> None:
    """Thermal ODE invariant: T_w(600s) >= T_h(600s) >= 25°C, finite, and monotone in duty."""
    tau_limits = np.full(6, tau_peak, dtype=np.float64)
    res_lo = simulate_arm_thermal_600s(tau_limits * duty, tau_limits)

    tw_lo = float(res_lo["winding_temp_600s_c"])
    th_lo = float(res_lo["housing_temp_600s_c"])
    assert math.isfinite(tw_lo) and math.isfinite(th_lo)
    assert tw_lo >= th_lo >= DEFAULT_AMBIENT_C

    duty_hi = duty + 0.10
    res_hi = simulate_arm_thermal_600s(tau_limits * duty_hi, tau_limits)
    tw_hi = float(res_hi["winding_temp_600s_c"])
    th_hi = float(res_hi["housing_temp_600s_c"])
    assert math.isfinite(tw_hi) and math.isfinite(th_hi)
    assert tw_hi >= th_hi >= DEFAULT_AMBIENT_C
    assert tw_hi > tw_lo, f"Expected monotone T_w: duty {duty:.3f}->{duty_hi:.3f} gave {tw_lo}->{tw_hi}"
    assert th_hi >= th_lo, f"Expected monotone T_h: duty {duty:.3f}->{duty_hi:.3f} gave {th_lo}->{th_hi}"


@settings(max_examples=20, deadline=None)
@given(
    q_fracs=st.lists(
        st.floats(min_value=0.0, max_value=1.0, allow_nan=False, allow_infinity=False),
        min_size=6,
        max_size=6,
    )
)
def test_v26_2_hypothesis_featherstone_crba_spd_and_symmetry(q_fracs: list[float]) -> None:
    """Featherstone CRBA invariant: M(q) is symmetric (||M - M^T||_inf < 1e-10) and strictly SPD."""
    model = _get_workcell_urdf_model()
    assert model.nq == 6

    q = np.array(
        [
            j.lower + frac * (j.upper - j.lower)
            for j, frac in zip(model.movable_joints, q_fracs)
        ],
        dtype=np.float64,
    )
    M = featherstone_crba(model, q)
    assert M.shape == (6, 6)
    assert np.all(np.isfinite(M))

    sym_err = float(np.max(np.abs(M - M.T)))
    assert sym_err < 1e-10, f"Mass matrix asymmetry too high: {sym_err}"

    eigs = np.linalg.eigvalsh(0.5 * (M + M.T))
    assert float(np.min(eigs)) > 0.0, f"Mass matrix not strictly positive-definite: min_eig={np.min(eigs)}"


# ---------------------------------------------------------------------------
# 2. FastAPI Boundary Fuzzing (Never >= 500)
# ---------------------------------------------------------------------------


@settings(max_examples=12, deadline=None)
@given(
    prompt=st.text(
        alphabet=st.characters(blacklist_categories=("Cs",)),
        min_size=0,
        max_size=120,
    )
)
def test_v26_2_hypothesis_fuzz_mission_designer_endpoint(prompt: str) -> None:
    """Fuzz `/api/projects/mission-designer/solve` with random Unicode/ASCII prompts; never HTTP 5xx."""
    resp = CLIENT.post(
        "/api/projects/mission-designer/solve",
        json={"prompt": prompt},
    )
    assert resp.status_code < 500, f"Server error {resp.status_code} for prompt={prompt!r}: {resp.text}"
    assert resp.status_code in {200, 400, 422}


@settings(max_examples=12, deadline=None)
@given(
    n_arms=st.one_of(st.integers(min_value=-3, max_value=0), st.just(1), st.integers(min_value=5, max_value=12)),
    payload_kg=st.one_of(
        st.none(),
        st.floats(min_value=-20.0, max_value=500.0, allow_nan=False, allow_infinity=False),
    ),
    speed_scale=st.floats(min_value=-2.0, max_value=6.0, allow_nan=False, allow_infinity=False),
    trajectory_profile=st.sampled_from(["min_jerk", "ruckig_scurve", "invalid_profile", "", "cubic"]),
)
def test_v26_2_hypothesis_fuzz_workcell_simulate_endpoint(
    n_arms: int,
    payload_kg: float | None,
    speed_scale: float,
    trajectory_profile: str,
) -> None:
    """Fuzz `/api/workcell/simulate` with valid/invalid boundaries; status must be 200, 400, or 422."""
    payload = {
        "domain_id": "plant_pharma_ur5e",
        "n_arms": n_arms,
        "mode": "solo",
        "payload_kg": payload_kg,
        "speed_scale": speed_scale,
        "trajectory_profile": trajectory_profile,
    }
    resp = CLIENT.post("/api/workcell/simulate", json=payload)
    assert resp.status_code < 500, f"Server error {resp.status_code} for payload={payload}: {resp.text}"
    assert resp.status_code in {200, 400, 422}


# ---------------------------------------------------------------------------
# 3. API Contract Check: /api/hardware/close-port
# ---------------------------------------------------------------------------


def test_v26_2_hardware_close_port_contract() -> None:
    """Verify `/api/hardware/close-port` handles valid and invalid payloads cleanly without 500."""
    for port_name in ("VIRTUAL_SIM", "COM99_NONEXISTENT"):
        resp = CLIENT.post("/api/hardware/close-port", json={"port": port_name})
        assert resp.status_code == 200
        body = resp.json()
        assert body["ok"] is True
        assert body["port"] == port_name
        assert isinstance(body["closed"], bool)

    # Empty port fails Pydantic min_length=1 with HTTP 422
    resp_empty = CLIENT.post("/api/hardware/close-port", json={"port": ""})
    assert resp_empty.status_code == 422


# ---------------------------------------------------------------------------
# 4. CalculiX 2.22 Batch Fleet FEA Gate
# ---------------------------------------------------------------------------


def test_v26_2_calculix_batch_fleet_fea_gate(tmp_path: Path) -> None:
    """Run deterministic CalculiX 2.22 3D tetrahedral FEA across structural fleet cases (< 45 s)."""
    try:
        ccx_bin = find_calculix_binary()
    except FileNotFoundError:
        pytest.skip("CalculiX binary (ccx / ccx.exe) not installed on this host.")

    assert ccx_bin.is_file()

    fleet_cases = [
        ("fpv_tbeam_5in", "pa12_cf"),
        ("rov_hull_200m", "pa12_cf"),
    ]
    for case_id, material_id in fleet_cases:
        out_dir = tmp_path / case_id
        res = run_live_calculix_heatmap_case(
            case_id=case_id,
            material_id=material_id,
            out_dir=out_dir,
            design_hash=f"v262_gate_{case_id}",
        )
        assert res["success"] is True, f"CalculiX failed for {case_id}: {res}"
        assert int(res["n_elements"]) > 0
        assert float(res["peak_von_mises_mpa"]) > 0.0
        assert float(res["sf_xy"]) >= 1.2, f"Insufficient safety factor for {case_id}: {res['sf_xy']}"
