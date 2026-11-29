"""RoboForge v15.0 — Coupled Aero-Electrical-Thermal Multiphysics Drone Simulator.

Models real physical couplings missed by static single-point estimators:
  1. Battery 1-RC Thevenin Equivalent Circuit Model (ECM): dynamic voltage sag V(t) = OCV(SoC) - I*R0 - V_pol,
     real-time RPM derating under sag, and exact mission flight time to 3.5V/cell cutoff.
  2. Lumped-Parameter Motor Stator Thermal Network: copper I^2*R(T) + iron losses vs. rotor downwash
     convective cooling -> predicts peak stator & mount temperature against material HDT.
  3. Non-Linear Rotor Aerodynamics: Vortex Ring State (VRS) safe vertical descent limit,
     Cheeseman-Bennett Ground Effect (IGE/OGE), and airframe arm downwash blockage loss.
"""

from __future__ import annotations

import math
from typing import Any

from .composite_failure import get_orthotropic_material


def _lipo_ocv_per_cell(soc: float) -> float:
    """Realistic 6S LiPo Open-Circuit Voltage per cell vs. State-of-Charge (0.0 .. 1.0)."""
    s = max(0.0, min(1.0, soc))
    # Piecewise smooth curve: 4.20V @ 100%, 3.85V @ 50%, 3.70V @ 20%, 3.30V @ 0%
    if s >= 0.20:
        return 3.70 + 0.50 * ((s - 0.20) / 0.80) ** 0.85
    return 3.30 + 0.40 * (s / 0.20) ** 0.70


def simulate_coupled_drone_mission(
    *,
    auw_g: float,
    prop_inch: float = 5.0,
    bemt_thrust_per_motor_g: float = 850.0,
    bemt_power_per_motor_w: float = 210.0,
    motor_rpm_nom: float = 22000.0,
    arm_width_mm: float = 17.0,
    cells_s: int = 6,
    battery_mah: float = 1300.0,
    cell_ir_mohm: float = 12.0,
    altitude_m: float = 0.0,
    ambient_temp_c: float = 25.0,
    wind_kmh: float = 15.0,
    v_wind_ms: float | None = None,
    material_id: str = "pa12_cf",
    n_rotors: int = 4,
    cell_cutoff_v: float = 3.50,
) -> dict[str, Any]:
    """Run coupled time-stepped Aero-Electrical-Thermal mission simulation (2 s steps until cutoff)."""
    mat = get_orthotropic_material(material_id)
    radius_m = (prop_inch * 0.0254) / 2.0
    disk_area_one_m2 = math.pi * (radius_m ** 2)
    rho_alt = 1.225 * ((1.0 - 2.25577e-5 * max(0.0, altitude_m)) ** 4.25588)
    rho_ratio = rho_alt / 1.225

    # 1. Airframe arm blockage loss (downwash intercepted by arm beneath rotor)
    arm_w_m = arm_width_mm / 1000.0
    blockage_loss_frac = min(0.14, 0.85 * arm_w_m / max(math.pi * radius_m, 0.05))
    net_thrust_per_motor_n = (bemt_thrust_per_motor_g / 1000.0 * 9.80665) * rho_ratio * (1.0 - blockage_loss_frac)
    max_total_thrust_n = n_rotors * net_thrust_per_motor_n

    # 2. Required thrust to hold hover + counter parasitic & rotor H-force crosswind drag (v21.0)
    w_n = (auw_g / 1000.0) * 9.80665
    v_w = max(0.0, float(v_wind_ms)) if v_wind_ms is not None else (max(0.0, wind_kmh) / 3.6)
    frontal_area_m2 = 0.0175 * ((prop_inch / 5.0) ** 1.15)
    f_para_n = 0.5 * rho_alt * 1.05 * frontal_area_m2 * (v_w ** 2)
    # Rotor H-force (in-plane blade drag in edgewise crosswind ~ 0.65x parasitic drag + linear inflow term)
    v_tip_ms = max(25.0, 2.0 * math.pi * radius_m * (motor_rpm_nom / 60.0))
    mu_adv = min(0.45, v_w / v_tip_ms)
    f_h_force_n = 0.65 * f_para_n + 0.018 * w_n * (mu_adv / 0.08)
    f_wind_n = f_para_n + f_h_force_n
    req_thrust_n = math.hypot(w_n, f_wind_n)
    req_thrust_per_motor_n = req_thrust_n / max(n_rotors, 1)
    # Leishman forward-flight profile power factor (1 + 4.65 * mu^2) + propulsive drag power
    profile_power_mult = 1.0 + 4.65 * (mu_adv ** 2)
    p_propulsive_one_w = (f_wind_n * v_w) / max(n_rotors * 0.72, 1.0)

    # 3. Vortex Ring State (VRS) & Cheeseman-Bennett Ground Effect
    v_h = math.sqrt(max(req_thrust_per_motor_n, 0.1) / max(2.0 * rho_alt * disk_area_one_m2, 1e-6))
    # VRS onset occurs near vertical descent rate V_d in [0.55*v_h, 1.45*v_h]
    max_safe_descent_ms = round(0.50 * v_h, 2)
    # Ground effect thrust boost at z = 0.75 * R above ground
    z_ige = 0.75 * radius_m
    ige_factor = 1.0 / max(0.5, 1.0 - (radius_m / (4.0 * z_ige)) ** 2)

    # 4. Coupled Electrical (1-RC Thevenin ECM) + Thermal Stator ODE (dt = 2.0 s)
    dt = 2.0
    cap_as = (battery_mah / 1000.0) * 3600.0
    r0_pack = cells_s * (cell_ir_mohm / 1000.0)
    r1_pack = r0_pack * 0.45
    tau_pol = 18.0  # polarization time constant (s)

    # Motor stator thermal lumped parameters (2207 / 2806.5 class)
    r_winding_25 = 0.055 if prop_inch <= 5.5 else 0.075  # Ohms phase-to-phase equiv
    c_th_stator = 14.0 if prop_inch <= 5.5 else 22.0  # J/K
    t_stator = float(ambient_temp_c)
    t_mount = float(ambient_temp_c)

    soc = 1.0
    v_pol = 0.0
    elapsed_s = 0.0
    peak_stator_c = t_stator
    peak_mount_c = t_mount
    max_sag_v = 0.0
    min_cell_v = 4.20
    hover_throttle_init = min(1.5, req_thrust_n / max(max_total_thrust_n, 1e-6))

    # Nominal full-throttle voltage = 4.2V * cells_s
    v_nom_full = 4.20 * cells_s
    feasible_flight = hover_throttle_init < 0.92

    if feasible_flight:
        for _ in range(1800):  # up to 60 min max
            ocv_pack = cells_s * _lipo_ocv_per_cell(soc)
            # Required mechanical power scales as (T_req / T_max)^1.5 + forward-flight H-force & profile power
            throttle_frac = min(1.0, req_thrust_n / max(max_total_thrust_n, 1e-6))
            p_mech_one = bemt_power_per_motor_w * (throttle_frac ** 1.5) * profile_power_mult + p_propulsive_one_w
            # ESC + motor efficiency (~0.82 nominal, degraded slightly by copper heat)
            r_winding = r_winding_25 * (1.0 + 0.00393 * max(0.0, t_stator - 25.0))
            v_est = max(cells_s * 3.1, ocv_pack - v_pol)
            i_one_est = (p_mech_one / 0.84) / max(v_est, 1.0)
            p_copper_one = (i_one_est ** 2) * r_winding
            p_iron_one = 0.04 * p_mech_one
            p_elec_total = n_rotors * (p_mech_one + p_copper_one + p_iron_one) / 0.94 + 8.0  # +8W avionics

            # Solve pack current with R0 sag (2 fixed-point iterations)
            i_pack = p_elec_total / max(v_est, 1.0)
            for _it in range(2):
                v_term = max(cells_s * 2.8, ocv_pack - i_pack * r0_pack - v_pol)
                i_pack = p_elec_total / max(v_term, 1.0)

            v_term = ocv_pack - i_pack * r0_pack - v_pol
            v_cell = v_term / cells_s
            sag_v = max(0.0, ocv_pack - v_term)
            max_sag_v = max(max_sag_v, sag_v)
            min_cell_v = min(min_cell_v, v_cell)

            # Check voltage-limited thrust margin (available thrust drops as (v_term / v_nom_full)^2)
            avail_thrust_n = max_total_thrust_n * ((v_term / v_nom_full) ** 2)
            if v_cell <= cell_cutoff_v or soc <= 0.05 or avail_thrust_n < req_thrust_n * 1.05:
                break

            # Update polarization voltage & SoC
            v_pol += ((i_pack * r1_pack - v_pol) / tau_pol) * dt
            soc = max(0.0, soc - (i_pack * dt) / max(cap_as, 1.0))

            # Update stator & motor-mount thermal network
            v_flow = max(2.0, v_h + 0.5 * v_w)
            h_conv_w_k = (0.38 + 0.045 * v_flow) * (1.0 if prop_inch <= 5.5 else 1.25)
            q_gen_one = p_copper_one + p_iron_one
            q_cool_one = h_conv_w_k * (t_stator - ambient_temp_c)
            t_stator += ((q_gen_one - q_cool_one) / c_th_stator) * dt
            # Mount sees ~72% of stator rise via bell-to-arm conduction
            t_mount = ambient_temp_c + 0.72 * (t_stator - ambient_temp_c)
            peak_stator_c = max(peak_stator_c, t_stator)
            peak_mount_c = max(peak_mount_c, t_mount)
            elapsed_s += dt

    flight_time_min = round(elapsed_s / 60.0, 2)
    hdt_margin_c = round(mat.hdt_c - peak_mount_c, 1)

    warnings: list[str] = []
    if not feasible_flight:
        warnings.append(
            f"MULTIPHYSICS_NO_LIFT: empuje neto con bloqueo de brazo ({blockage_loss_frac*100:.1f}%) insuficiente a {altitude_m:.0f}m."
        )
    if hdt_margin_c < 15.0:
        warnings.append(
            f"MOTOR_MOUNT_THERMAL_SOFTENING: soporte alcanza {peak_mount_c:.1f}°C vs HDT {mat.hdt_c:.0f}°C ({mat.name}, margen {hdt_margin_c:.1f}°C)."
        )
    if max_sag_v > cells_s * 0.42:
        warnings.append(
            f"BATTERY_SAG_SEVERE: caída de voltaje pico {max_sag_v:.2f} V ({max_sag_v/cells_s:.2f} V/celda)."
        )
    if flight_time_min < 4.0:
        warnings.append(f"LOW_ENDURANCE: autonomía real acoplada {flight_time_min:.1f} min < 4.0 min.")

    status = "fail" if (not feasible_flight or hdt_margin_c < 5.0) else ("warn" if warnings else "pass")

    return {
        "flight_time_min": flight_time_min,
        "hover_throttle_net_pct": round(hover_throttle_init * 100.0, 1),
        "arm_blockage_loss_pct": round(blockage_loss_frac * 100.0, 2),
        "wind_drag_total_n": round(f_wind_n, 2),
        "rotor_h_force_n": round(f_h_force_n, 2),
        "vrs_induced_vel_ms": round(v_h, 2),
        "vrs_max_safe_descent_ms": max_safe_descent_ms,
        "ground_effect_boost_factor": round(ige_factor, 3),
        "battery_peak_sag_v": round(max_sag_v, 2),
        "battery_min_cell_v": round(min_cell_v, 2),
        "motor_peak_stator_c": round(peak_stator_c, 1),
        "mount_peak_temp_c": round(peak_mount_c, 1),
        "material_hdt_c": round(mat.hdt_c, 1),
        "hdt_margin_c": hdt_margin_c,
        "status": status,
        "warnings": warnings,
    }


__all__ = ["simulate_coupled_drone_mission"]
