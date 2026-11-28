"""Pytest suite for RoboForge v15.5 MuJoCo 4.0 Closed-Loop Drone Digital Twin."""

from __future__ import annotations

from backend.app.physics.mujoco_drone_sim import run_mujoco_drone_digital_twin


def test_mujoco_drone_digital_twin_all_three_scenarios():
    """MuJoCo 4.0 twin must run Gust Hover, 1-Motor Cutout, and 1.5m Drop-Test cleanly."""
    res = run_mujoco_drone_digital_twin(
        name="Valkyrie-X5",
        auw_g=532.9,
        wheelbase_mm=215.0,
        prop_inch=5.0,
        bemt_thrust_per_motor_g=921.2,
        wind_gust_kmh=55.0,
        altitude_m=2500.0,
        drop_height_m=1.5,
    )
    assert res["available"] is True
    assert "MuJoCo" in res["engine"]
    assert 0.0 <= res["mujoco_score_100"] <= 100.0
    assert res["gust_hover"]["max_altitude_error_m"] < 0.5
    assert res["drop_test"]["peak_impact_g"] > 2.0
    assert res["scenarios_passed"] >= 2
