"""RoboForge Studio Pro v26.2 — P2 Deep Physics & Cross-Solver Verification Suite.

Covers:
  1. 2-Node LPTN Actuator Thermal ODE monotonicity, IEC 60085 transitions & thermal runaway.
  2. Stribeck + Coulomb + viscous friction continuity at v=0 & gearbox dissipation in MuJoCo.
  3. Ruckig C2 S-Curve vs Min-Jerk trajectory profiles on `plant_pharma_ur5e` & API 422 gate.
  4. Featherstone RNEA/CRBA/FK vs MuJoCo 4.0.1 cross-solver audit (Workcell + Brazo Completo).
  5. MuJoCo Menagerie / OEM UR5e reference benchmark.
"""

from __future__ import annotations

import math

import numpy as np
from fastapi.testclient import TestClient

from backend.app.main import app
from backend.app.physics.actuator_thermal_ode import (
    DEFAULT_AMBIENT_C,
    DEFAULT_DURATION_S,
    LIMIT_CLASS_F_C,
    LIMIT_CLASS_H_C,
    simulate_arm_thermal_600s,
)
from backend.app.physics.arm_workcell_sim import (
    _stribeck_friction_torque,
    run_workcell_mujoco_sim,
)
from backend.app.physics.cross_solver_audit import (
    run_brazo_completo_cross_solver_audit,
    run_menagerie_ur5e_benchmark,
    run_workcell_cross_solver_audit,
)


def test_v26_2_lptn_thermal_ode_monotonicity_iec60085_and_runaway() -> None:
    """Verify 2-node LPTN thermal monotonicity, IEC 60085 transitions, and analytical runaway."""
    tau_limits = np.array([150.0, 150.0, 150.0, 28.0, 28.0, 28.0], dtype=np.float64)

    # 1. Monotonicity across increasing RMS load fractions
    load_fractions = [0.25, 0.50, 0.65, 0.85, 1.05]
    tw_values: list[float] = []
    th_values: list[float] = []
    results = {}

    for frac in load_fractions:
        res = simulate_arm_thermal_600s(tau_limits * frac, tau_limits)
        results[frac] = res
        tw = float(res["winding_temp_600s_c"])
        th = float(res["housing_temp_600s_c"])
        assert math.isfinite(tw) and math.isfinite(th)
        assert tw >= th >= DEFAULT_AMBIENT_C
        tw_values.append(tw)
        th_values.append(th)

    for i in range(1, len(load_fractions)):
        assert tw_values[i] > tw_values[i - 1], (
            f"Expected strict winding temp increase from {load_fractions[i - 1]} to {load_fractions[i]}: "
            f"{tw_values[i - 1]} -> {tw_values[i]}"
        )
        assert th_values[i] > th_values[i - 1], (
            f"Expected strict housing temp increase from {load_fractions[i - 1]} to {load_fractions[i]}: "
            f"{th_values[i - 1]} -> {th_values[i]}"
        )

    # 2. IEC 60085 status transitions: OK at 50-65% -> WARNING/DERATING/FAULT at 105%+ overload
    assert results[0.50]["thermal_status"] == "OK"
    assert results[0.65]["thermal_status"] == "OK"
    assert results[0.65]["thermal_runaway"] is False
    assert results[0.65]["thermal_steady_state_c"] is not None

    overload_res = results[1.05]
    assert overload_res["thermal_status"] in {"WARNING", "DERATING", "FAULT"}
    assert overload_res["time_to_130c_s"] is not None
    assert 0.0 < float(overload_res["time_to_130c_s"]) < DEFAULT_DURATION_S

    # 3. Extreme overload (150%): analytical thermal runaway & steady-state divergence
    runaway_res = simulate_arm_thermal_600s(tau_limits * 1.50, tau_limits)
    assert runaway_res["thermal_runaway"] is True
    assert runaway_res["thermal_steady_state_c"] is None
    assert runaway_res["thermal_status"] == "FAULT"
    assert runaway_res["time_to_130c_s"] is not None
    assert 0.0 < float(runaway_res["time_to_130c_s"]) < DEFAULT_DURATION_S


def test_v26_2_stribeck_friction_continuity_and_workcell_dissipation() -> None:
    """Verify Stribeck friction continuity at v=0 and positive thermal/friction dissipation in MuJoCo."""
    tau_limits = np.array([150.0, 150.0, 150.0, 28.0, 28.0, 28.0], dtype=np.float64)

    # Exact zero at zero velocity
    tau_zero = _stribeck_friction_torque(np.zeros(6, dtype=np.float64), tau_limits)
    assert np.allclose(tau_zero, 0.0, atol=1e-15)

    # Continuity & odd symmetry around v = 0
    eps = np.full(6, 1e-6, dtype=np.float64)
    tau_pos = _stribeck_friction_torque(eps, tau_limits)
    tau_neg = _stribeck_friction_torque(-eps, tau_limits)
    assert np.allclose(tau_pos, -tau_neg, atol=1e-12)
    assert np.all(np.abs(tau_pos) < 1e-2)

    # End-to-end workcell simulation dissipation check
    sim_res = run_workcell_mujoco_sim(
        domain_id="plant_pharma_ur5e",
        n_arms=1,
        mode="solo",
    )
    assert float(sim_res["friction_energy_wh_cycle"]) > 0.0
    assert len(sim_res["per_arm_metrics"]) == 1
    for arm in sim_res["per_arm_metrics"]:
        assert float(arm["friction_energy_wh"]) > 0.0
        assert float(arm["winding_temp_600s_c"]) > DEFAULT_AMBIENT_C


def test_v26_2_ruckig_scurve_vs_min_jerk_and_api_validation() -> None:
    """Verify min_jerk and ruckig_scurve profiles on plant_pharma_ur5e and HTTP 422 on invalid profile."""
    client = TestClient(app)

    for profile in ("min_jerk", "ruckig_scurve"):
        resp = client.post(
            "/api/workcell/simulate",
            json={
                "domain_id": "plant_pharma_ur5e",
                "n_arms": 1,
                "mode": "solo",
                "trajectory_profile": profile,
            },
        )
        assert resp.status_code == 200, f"Profile {profile} failed: {resp.text}"
        data = resp.json()
        assert data["trajectory_profile"] == profile
        assert int(data["collision_events"]) == 0
        assert data["iso15066_ok"] is True
        assert float(data["max_tracking_error_mm"]) < 5.0

        thermal = data.get("thermal_600s")
        assert isinstance(thermal, dict)
        assert float(thermal["ambient_c"]) == DEFAULT_AMBIENT_C
        assert float(thermal["duration_s"]) == DEFAULT_DURATION_S
        assert float(thermal["limit_class_f_c"]) == LIMIT_CLASS_F_C
        assert float(thermal["limit_class_h_c"]) == LIMIT_CLASS_H_C
        assert isinstance(thermal["per_arm"], list) and len(thermal["per_arm"]) == 1
        assert float(thermal["per_arm"][0]["winding_temp_600s_c"]) > DEFAULT_AMBIENT_C

    # Invalid trajectory_profile must return HTTP 422 via FastAPI Pydantic Literal validation
    bad_resp = client.post(
        "/api/workcell/simulate",
        json={
            "domain_id": "plant_pharma_ur5e",
            "n_arms": 1,
            "mode": "solo",
            "trajectory_profile": "invalid_quintic_profile",
        },
    )
    assert bad_resp.status_code == 422


def test_v26_2_cross_solver_featherstone_vs_mujoco() -> None:
    """Verify Featherstone FK/CRBA/RNEA matches MuJoCo 4.0.1 for Workcell and Brazo Completo."""
    wc_res = run_workcell_cross_solver_audit("plant_pharma_ur5e", n_samples=15, seed=42)
    assert wc_res["passed"] is True, f"Workcell cross-solver audit failed: {wc_res}"
    assert float(wc_res["max_fk_error_mm"]) < 0.1
    assert float(wc_res["max_crba_rel_err_pct"]) < 1.0
    assert float(wc_res["rel_rnea_err_pct"]) < 1.0
    assert float(wc_res["min_mass_matrix_eigenvalue"]) > 0.0

    bc_res = run_brazo_completo_cross_solver_audit(n_samples=10, seed=7)
    assert bc_res["passed"] is True, f"Brazo Completo cross-solver audit failed: {bc_res}"
    assert float(bc_res["max_fk_error_mm"]) < 0.1
    assert float(bc_res["max_crba_rel_err_pct"]) < 3.0
    assert float(bc_res["rel_rnea_err_pct"]) < 3.0
    assert float(bc_res["min_mass_matrix_eigenvalue"]) > 0.0


def test_v26_2_mujoco_menagerie_ur5e_reference_benchmark() -> None:
    """Verify plant_pharma_ur5e matches Universal Robots UR5e / MuJoCo Menagerie reference specs."""
    res = run_menagerie_ur5e_benchmark()
    assert res["passed"] is True, f"Menagerie UR5e benchmark failed: {res}"
    for check_name, check_data in res["checks"].items():
        assert check_data["passed"] is True, f"Sub-check {check_name} failed: {check_data}"
