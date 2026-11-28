"""Pytest suite for RoboForge v15.0 Multiphysics (Tsai-Wu 3D, Palmgren-Miner, ECM/Thermal/VRS, Sobol Audit)."""

from __future__ import annotations

from backend.app.physics.competition_referee import run_sobol_worst_case_audit
from backend.app.physics.composite_failure import (
    compute_tsai_wu_3d,
    evaluate_miner_mission_fatigue,
)
from backend.app.physics.multiphysics_propulsion import simulate_coupled_drone_mission


def test_tsai_wu_captures_fdm_z_interlayer_weakness_and_hdt_softening():
    """Same tensile stress must have much lower safety factor along Z-interlayer than along X-raster,
    and PETG-CF must degrade sharply near its 78°C HDT compared to PA12-CF15 (HDT 152°C).
    """
    x_load = compute_tsai_wu_3d(sigma_1_mpa=35.0, material_id="pa12_cf", temp_c=25.0)
    z_load = compute_tsai_wu_3d(sigma_1_mpa=0.0, sigma_3_mpa=35.0, material_id="pa12_cf", temp_c=25.0)
    assert x_load["strength_ratio_sf"] > z_load["strength_ratio_sf"] * 1.6
    assert z_load["dominant_mode"] == "interlayer_z_delamination"

    petg_hot = compute_tsai_wu_3d(sigma_1_mpa=28.0, material_id="petg_cf", temp_c=72.0)
    pa12_hot = compute_tsai_wu_3d(sigma_1_mpa=28.0, material_id="pa12_cf", temp_c=72.0)
    assert pa12_hot["strength_ratio_sf"] > petg_hot["strength_ratio_sf"] * 1.5
    assert any("THERMAL_HDT_RISK" in w for w in petg_hot["warnings"])


def test_miner_cumulative_fatigue_monotonicity():
    """Palmgren-Miner cumulative damage must grow steeply with stress amplitude and imbalance."""
    low = evaluate_miner_mission_fatigue(nominal_hover_stress_mpa=6.0, rpm=20000.0, material_id="pa12_cf", temp_c=45.0)
    high = evaluate_miner_mission_fatigue(nominal_hover_stress_mpa=22.0, rpm=24000.0, material_id="petg_cf", temp_c=68.0, imbalance_pct=5.0)
    assert low["status"] == "pass"
    assert high["damage_100_flights"] > low["damage_100_flights"] + 1.0
    assert high["status"] == "fail"


def test_coupled_multiphysics_ecm_sag_thermal_and_vrs():
    """Coupled ECM + thermal + VRS simulation must reflect altitude density loss and voltage sag."""
    sea = simulate_coupled_drone_mission(
        auw_g=600.0, prop_inch=5.0, bemt_thrust_per_motor_g=900.0, bemt_power_per_motor_w=220.0,
        altitude_m=0.0, ambient_temp_c=25.0, wind_kmh=10.0, material_id="pa12_cf",
    )
    high_alt = simulate_coupled_drone_mission(
        auw_g=850.0, prop_inch=5.0, bemt_thrust_per_motor_g=900.0, bemt_power_per_motor_w=220.0,
        altitude_m=2800.0, ambient_temp_c=38.0, wind_kmh=45.0, material_id="pa12_cf",
    )
    assert sea["flight_time_min"] > high_alt["flight_time_min"]
    assert sea["ground_effect_boost_factor"] > 1.05
    assert sea["vrs_max_safe_descent_ms"] > 1.5
    assert high_alt["mount_peak_temp_c"] > sea["mount_peak_temp_c"]
    assert high_alt["battery_peak_sag_v"] > sea["battery_peak_sag_v"]


def test_sobol_128_corner_worst_case_finder_end_to_end():
    """128-corner Sobol audit must evaluate all 6 adversarial dimensions and return valid worst-case corner."""
    res = run_sobol_worst_case_audit(
        name="SobolTestDrone",
        auw_base_g=540.0,
        prop_inch=5.0,
        bemt_thrust_per_motor_g=900.0,
        bemt_power_per_motor_w=230.0,
        prop_root_sf=4.2,
        motor_rpm=22000.0,
        material_id="pa12_cf",
        n_corners=128,
    )
    assert res["n_corners_evaluated"] == 128
    assert 0.0 <= res["survival_rate_pct"] <= 100.0
    assert "altitude_m" in res["worst_case_corner"]
    assert "tsai_wu_sf" in res["worst_case_corner"]
    assert "miner_damage_100_flights" in res["worst_case_corner"]
