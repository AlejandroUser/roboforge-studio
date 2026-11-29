"""Campaign A — External Aerodynamic Destruction Benchmark for RoboForge Studio Pro v20.0.

Independently audits RoboForge's internal aerodynamic solvers against:
1. Published UIUC Propeller Wind-Tunnel experimental data (Brandt & Selig, UIUC Vol. 1-4)
   AND a viscous Reynolds-aware NeuralFoil (0.3.3) BEMT reference solver across Re = 40k..150k.
2. Full 3D Vortex Lattice Method (AeroSandbox 4.2.10) + NeuralFoil viscous section polars
   + AIAA DBF load-factor (+4G / -2G) & 15 m/s crosswind gust analysis on the exact
   3D wing + winglets + V-tail geometry from `vtol_tiltrotor.py`.

This module is read-only with respect to RoboForge's physics models: it measures real
discrepancies and flags concrete engineering failures without hiding or softening errors.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import aerosandbox as asb
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import neuralfoil as nf
import numpy as np

from ..families.vtol_tiltrotor import VTOL_PRESETS
from .propeller_bemt import (
    AIR_DENSITY_KG_M3,
    AIRFOIL_LIBRARY,
    compute_blade_stations,
    solve_propeller_bemt,
)

KINEMATIC_VISCOSITY_AIR = 1.48e-5  # m^2/s at sea-level ISA


# =============================================================================
# PART 1: UIUC WIND-TUNNEL + NEURALFOIL VISCOUS PROPELLER AUDIT
# =============================================================================

@dataclass(frozen=True)
class UiucPropPoint:
    prop_name: str
    diameter_inch: float
    pitch_inch: float
    blade_count: int
    rpm: float
    advance_ratio_J: float
    ct_exp: float
    cp_exp: float
    eta_exp: float | None  # None for static (J=0)
    airfoil_id: str = "clark_y"


# Published UIUC Wind-Tunnel Propeller Database reference points
# Sources: Brandt & Selig (UIUC Vol. 1-3, apcsf_10x4.7, apce_7x4, apce_5x4.3)
#          and Deters / UIUC multirotor static database (5x4.3 3-blade FPV)
UIUC_REFERENCE_POINTS: list[UiucPropPoint] = [
    # APC 10x4.7 Slow Flyer (2-blade, low Re ~ 45k-75k)
    UiucPropPoint("APC 10x4.7 SF", 10.0, 4.7, 2, 4000.0, 0.00, 0.135, 0.055, None, "clark_y"),
    UiucPropPoint("APC 10x4.7 SF", 10.0, 4.7, 2, 4000.0, 0.20, 0.114, 0.053, 0.430, "clark_y"),
    UiucPropPoint("APC 10x4.7 SF", 10.0, 4.7, 2, 4000.0, 0.35, 0.080, 0.044, 0.636, "clark_y"),
    UiucPropPoint("APC 10x4.7 SF", 10.0, 4.7, 2, 4000.0, 0.50, 0.036, 0.028, 0.643, "clark_y"),
    # APC 7x3.5 / 7x4 Thin Electric (2-blade, Re ~ 45k-80k)
    UiucPropPoint("APC 7x3.5 E", 7.0, 3.5, 2, 7000.0, 0.00, 0.098, 0.040, None, "clark_y"),
    UiucPropPoint("APC 7x3.5 E", 7.0, 3.5, 2, 7000.0, 0.25, 0.074, 0.036, 0.514, "clark_y"),
    UiucPropPoint("APC 7x3.5 E", 7.0, 3.5, 2, 7000.0, 0.42, 0.038, 0.025, 0.638, "clark_y"),
    # APC 5x4.3 (2-blade, high P/D = 0.86, severe inboard stall at static, Re ~ 45k-90k)
    UiucPropPoint("APC 5x4.3 E", 5.0, 4.3, 2, 14000.0, 0.00, 0.118, 0.078, None, "naca4412"),
    UiucPropPoint("APC 5x4.3 E", 5.0, 4.3, 2, 14000.0, 0.40, 0.095, 0.068, 0.559, "naca4412"),
    UiucPropPoint("APC 5x4.3 E", 5.0, 4.3, 2, 14000.0, 0.65, 0.052, 0.048, 0.704, "naca4412"),
    # 5x4.3 3-blade FPV static (Deters / UIUC multirotor benchmark, 18000 RPM)
    UiucPropPoint("FPV 5x4.3x3", 5.0, 4.3, 3, 18000.0, 0.00, 0.148, 0.105, None, "naca4412"),
]


def _get_asb_airfoil(airfoil_id: str) -> asb.Airfoil:
    mapping = {
        "naca4412": "naca4412",
        "clark_y": "clarky",
        "eppler_e63": "e63",
    }
    name = mapping.get(airfoil_id, "naca4412")
    try:
        return asb.Airfoil(name)
    except Exception:
        return asb.Airfoil("naca4412")


def _neuralfoil_polar_360(
    airfoil: asb.Airfoil,
    alpha_deg: float,
    reynolds: float,
    aspect_ratio_blade: float = 6.5,
) -> tuple[float, float]:
    """Viscous NeuralFoil polar for |alpha| <= 22 deg, smoothly Viterna-blended to 360 deg."""
    re_clamped = float(np.clip(reynolds, 1.5e4, 2.0e6))
    a_wrap = ((alpha_deg + 180.0) % 360.0) - 180.0

    if -18.0 <= a_wrap <= 22.0:
        res = nf.get_aero_from_airfoil(
            airfoil=airfoil,
            alpha=float(a_wrap),
            Re=re_clamped,
            model_size="large",
        )
        cl = float(np.asarray(res["CL"]).item())
        cd = float(np.asarray(res["CD"]).item())
        return cl, max(cd, 0.005)

    # Viterna-Corrigan post-stall 360-degree extension anchored at NeuralFoil stall point
    sign = 1.0 if a_wrap >= 0.0 else -1.0
    a_abs = abs(a_wrap)
    a_ref = 20.0 if sign > 0 else -16.0
    res_ref = nf.get_aero_from_airfoil(
        airfoil=airfoil, alpha=a_ref, Re=re_clamped, model_size="large"
    )
    cl_s = abs(float(np.asarray(res_ref["CL"]).item()))
    cd_s = max(float(np.asarray(res_ref["CD"]).item()), 0.05)
    cd_max = 1.11 + 0.018 * aspect_ratio_blade

    rad = math.radians(min(a_abs, 179.0))
    rad_s = math.radians(abs(a_ref))
    sin_a = max(abs(math.sin(rad)), 1e-4)
    cos_a = math.cos(rad)
    sin_s = math.sin(rad_s)
    cos_s = max(math.cos(rad_s), 1e-4)

    a1 = cd_max / 2.0
    b1 = cd_max
    a2 = (cl_s - cd_max * sin_s * cos_s) * (sin_s / (cos_s ** 2))
    b2 = (cd_s - cd_max * (sin_s ** 2)) / cos_s

    if a_abs <= 90.0:
        cl = sign * (a1 * math.sin(2.0 * rad) + a2 * (cos_a ** 2) / sin_a)
        cd = max(cd_s, b1 * (sin_a ** 2) + b2 * cos_a)
    else:
        # Deep reverse flow (90..180 deg)
        cl = -sign * 0.9 * math.sin(2.0 * (math.pi - rad))
        cd = max(0.05, cd_max * (sin_a ** 2))
    return float(cl), float(cd)


def _roboforge_airfoil_polar(airfoil_id: str, alpha_deg: float) -> tuple[float, float]:
    """Exact replica of propeller_bemt.py lines 501-512 polar model."""
    spec = AIRFOIL_LIBRARY[airfoil_id]
    alpha = math.radians(alpha_deg)
    cl_lin = spec.cl0 + spec.cl_alpha * alpha
    if cl_lin > spec.cl_max:
        overshoot = cl_lin - spec.cl_max
        cl = max(0.45, spec.cl_max - 0.65 * overshoot)
        cd = spec.cd0 + spec.cd_k * (spec.cl_max ** 2) + 0.85 * (overshoot ** 1.5)
    elif cl_lin < -0.5:
        cl = -0.5
        cd = spec.cd0 + 0.25
    else:
        cl = cl_lin
        cd = spec.cd0 + spec.cd_k * (cl * cl)
    return float(cl), float(cd)


def _solve_neuralfoil_reference_bemt(
    diameter_inch: float,
    pitch_inch: float,
    blade_count: int,
    rpm: float,
    airfoil_id: str,
    v_axial_ms: float = 0.0,
    n_stations: int = 18,
) -> dict[str, Any]:
    """Independent viscous BEMT solver using NeuralFoil Re-dependent polars, swirl induction a',
    exact trigonometric inflow, Prandtl tip/hub loss on momentum equations, and trapezoidal integration.
    """
    af = _get_asb_airfoil(airfoil_id)
    stations = compute_blade_stations(
        diameter_inch=diameter_inch,
        pitch_inch=pitch_inch,
        blade_count=blade_count,
        airfoil_id=airfoil_id,
        n_stations=n_stations,
    )
    radius_m = (diameter_inch * 0.0254) / 2.0
    diam_m = diameter_inch * 0.0254
    n_rps = rpm / 60.0
    omega = n_rps * 2.0 * math.pi
    rho = AIR_DENSITY_KG_M3

    r_arr = np.array([st.r_mm / 1000.0 for st in stations], dtype=float)
    dT_dr = np.zeros(len(stations), dtype=float)
    dQ_dr = np.zeros(len(stations), dtype=float)
    re_list: list[float] = []
    stalled_stations = 0

    for i, st in enumerate(stations):
        r = st.r_mm / 1000.0
        r_hat = r / radius_m
        c = st.chord_mm / 1000.0
        beta = math.radians(st.twist_deg)
        sigma_r = (blade_count * c) / (2.0 * math.pi * r)

        # Solve axial (v_i) and tangential (v_t_ind) induced velocities via damped fixed-point
        v_i = max(1.0, 0.12 * omega * radius_m) if v_axial_ms < 0.5 else 0.25 * v_axial_ms
        a_prime = 0.02

        cl, cd, phi, alpha_deg, re_local = 0.0, 0.02, 0.2, 0.0, 5e4
        for _ in range(35):
            v_ax = v_axial_ms + v_i
            v_tan = max(omega * r * (1.0 - a_prime), 0.1)
            phi = math.atan2(v_ax, v_tan)
            sin_phi = max(math.sin(phi), 0.02)
            cos_phi = max(math.cos(phi), 0.02)
            w = math.hypot(v_ax, v_tan)
            re_local = (w * c) / KINEMATIC_VISCOSITY_AIR
            alpha_deg = math.degrees(beta - phi)

            cl, cd = _neuralfoil_polar_360(af, alpha_deg, re_local)

            f_tip = 0.5 * blade_count * (1.0 - r_hat) / max(r_hat * sin_phi, 1e-4)
            f_hub = 0.5 * blade_count * max(r_hat - 0.15, 0.01) / max(r_hat * sin_phi, 1e-4)
            F_tip = (2.0 / math.pi) * math.acos(min(1.0, max(0.0, math.exp(-min(f_tip, 25.0)))))
            F_hub = (2.0 / math.pi) * math.acos(min(1.0, max(0.0, math.exp(-min(f_hub, 25.0)))))
            F = max(0.10, F_tip * F_hub)

            cn = cl * cos_phi - cd * sin_phi
            ct_loc = cl * sin_phi + cd * cos_phi

            # Momentum balance for axial inflow (valid at static J=0 and climb J>0):
            # dT/dr = 4*pi*r*rho*(V + v_i)*v_i*F = 0.5*rho*W^2*B*c*cn
            # => v_i^2 + V*v_i - (B*c*W^2*cn)/(8*pi*r*F) = 0
            rhs_ax = (blade_count * c * (w * w) * max(cn, 0.0)) / (8.0 * math.pi * r * F)
            v_i_new = 0.5 * (-v_axial_ms + math.sqrt(v_axial_ms * v_axial_ms + 4.0 * max(rhs_ax, 0.0)))

            # Angular momentum balance for swirl induction a':
            # dQ/dr = 4*pi*r^3*rho*(V + v_i)*omega*a'*F = 0.5*rho*W^2*B*c*r*ct_loc
            denom_swirl = max(4.0 * math.pi * (r * r) * v_ax * omega * F, 1e-6)
            a_prime_new = (0.5 * (w * w) * blade_count * c * max(ct_loc, 0.0)) / denom_swirl
            a_prime_new = min(0.45, max(0.0, a_prime_new))

            v_i = 0.35 * v_i_new + 0.65 * v_i
            a_prime = 0.35 * a_prime_new + 0.65 * a_prime

        re_list.append(re_local)
        if alpha_deg > 13.0:
            stalled_stations += 1

        v_ax = v_axial_ms + v_i
        v_tan = max(omega * r * (1.0 - a_prime), 0.1)
        w = math.hypot(v_ax, v_tan)
        dL = 0.5 * rho * (w * w) * c * cl
        dD = 0.5 * rho * (w * w) * c * cd
        dT_dr[i] = max(0.0, blade_count * (dL * math.cos(phi) - dD * math.sin(phi)))
        dQ_dr[i] = max(0.0, blade_count * (dL * math.sin(phi) + dD * math.cos(phi)) * r)

    thrust_n = float(np.trapezoid(dT_dr, r_arr))
    torque_nm = float(np.trapezoid(dQ_dr, r_arr))
    power_w = max(0.01, torque_nm * omega)
    ct = thrust_n / (rho * (n_rps ** 2) * (diam_m ** 4))
    cp = power_w / (rho * (n_rps ** 3) * (diam_m ** 5))
    J = v_axial_ms / max(n_rps * diam_m, 1e-6)
    eta = (J * ct / cp) if (J > 1e-4 and cp > 1e-6) else None
    fm = math.sqrt(2.0 / math.pi) * (max(ct, 0.0) ** 1.5) / max(cp, 1e-6)

    return {
        "thrust_n": round(thrust_n, 4),
        "power_w": round(power_w, 2),
        "ct": round(ct, 4),
        "cp": round(cp, 4),
        "eta": round(eta, 4) if eta is not None else None,
        "fm": round(fm, 4),
        "re_min": round(min(re_list), 0),
        "re_max": round(max(re_list), 0),
        "stalled_stations": stalled_stations,
    }


def run_uiuc_neuralfoil_propeller_audit() -> dict[str, Any]:
    """Audit `propeller_bemt.py` against UIUC wind-tunnel data and NeuralFoil 0.3.3 viscous polars."""
    # 1. 2D Airfoil Polar Audit at Re = 40k, 80k, 150k across alpha = -6..+24 deg
    alphas_2d = np.linspace(-6.0, 24.0, 31)
    re_grid = [40_000, 80_000, 150_000]
    airfoil_audit: dict[str, Any] = {}

    for af_id in ["naca4412", "clark_y", "eppler_e63"]:
        af = _get_asb_airfoil(af_id)
        rf_cl = []
        rf_cd = []
        for a in alphas_2d:
            cl_r, cd_r = _roboforge_airfoil_polar(af_id, float(a))
            rf_cl.append(cl_r)
            rf_cd.append(cd_r)
        rf_cl_arr = np.array(rf_cl)
        rf_cd_arr = np.array(rf_cd)

        re_results: dict[str, Any] = {}
        for re_val in re_grid:
            nf_cl = []
            nf_cd = []
            for a in alphas_2d:
                cl_n, cd_n = _neuralfoil_polar_360(af, float(a), float(re_val))
                nf_cl.append(cl_n)
                nf_cd.append(cd_n)
            nf_cl_arr = np.array(nf_cl)
            nf_cd_arr = np.array(nf_cd)

            # Focus metrics: Cl_max, stall angle, Cd at alpha=0..6 deg, post-stall Cl error (alpha >= 14 deg)
            nf_cl_max = float(np.max(nf_cl_arr))
            nf_stall_deg = float(alphas_2d[int(np.argmax(nf_cl_arr))])
            rf_cl_max = float(np.max(rf_cl_arr))
            rf_stall_deg = float(alphas_2d[int(np.argmax(rf_cl_arr))])

            low_alpha_mask = (alphas_2d >= 0.0) & (alphas_2d <= 8.0)
            post_stall_mask = alphas_2d >= 15.0

            cd_ratio_cruise = float(np.mean(nf_cd_arr[low_alpha_mask]) / max(np.mean(rf_cd_arr[low_alpha_mask]), 1e-6))
            cl_max_overest_pct = ((rf_cl_max - nf_cl_max) / max(nf_cl_max, 1e-4)) * 100.0
            post_stall_cl_mae = float(np.mean(np.abs(rf_cl_arr[post_stall_mask] - nf_cl_arr[post_stall_mask])))
            post_stall_cd_mae = float(np.mean(np.abs(rf_cd_arr[post_stall_mask] - nf_cd_arr[post_stall_mask])))

            re_results[str(re_val)] = {
                "nf_cl_max": round(nf_cl_max, 3),
                "rf_cl_max": round(rf_cl_max, 3),
                "cl_max_overest_pct": round(cl_max_overest_pct, 2),
                "nf_stall_deg": round(nf_stall_deg, 1),
                "rf_stall_deg": round(rf_stall_deg, 1),
                "nf_cd_mean_0_8deg": round(float(np.mean(nf_cd_arr[low_alpha_mask])), 4),
                "rf_cd_mean_0_8deg": round(float(np.mean(rf_cd_arr[low_alpha_mask])), 4),
                "cd_underest_ratio_nf_over_rf": round(cd_ratio_cruise, 2),
                "post_stall_cl_mae": round(post_stall_cl_mae, 3),
                "post_stall_cd_mae": round(post_stall_cd_mae, 3),
                "nf_cl_curve": [round(x, 4) for x in nf_cl],
                "nf_cd_curve": [round(x, 4) for x in nf_cd],
            }

        airfoil_audit[af_id] = {
            "alphas_deg": [round(float(a), 1) for a in alphas_2d],
            "rf_cl_curve": [round(x, 4) for x in rf_cl],
            "rf_cd_curve": [round(x, 4) for x in rf_cd],
            "by_reynolds": re_results,
        }

    # 2. UIUC Wind-Tunnel + NeuralFoil Reference BEMT Comparison
    uiuc_rows: list[dict[str, Any]] = []
    ct_errs_uiuc: list[float] = []
    cp_errs_uiuc: list[float] = []
    eta_errs_uiuc: list[float] = []
    ct_errs_nf: list[float] = []
    cp_errs_nf: list[float] = []
    eta_errs_nf: list[float] = []

    failures: list[dict[str, Any]] = []

    for pt in UIUC_REFERENCE_POINTS:
        diam_m = pt.diameter_inch * 0.0254
        n_rps = pt.rpm / 60.0
        v_axial = pt.advance_ratio_J * n_rps * diam_m

        rf = solve_propeller_bemt(
            diameter_inch=pt.diameter_inch,
            pitch_inch=pt.pitch_inch,
            blade_count=pt.blade_count,
            rpm=pt.rpm,
            airfoil_id=pt.airfoil_id,
            v_axial_ms=v_axial,
        )
        rf_ct = rf.thrust_n / (AIR_DENSITY_KG_M3 * (n_rps ** 2) * (diam_m ** 4))
        rf_cp = rf.power_w / (AIR_DENSITY_KG_M3 * (n_rps ** 3) * (diam_m ** 5))
        rf_eta = (pt.advance_ratio_J * rf_ct / rf_cp) if (pt.advance_ratio_J > 1e-4 and rf_cp > 1e-6) else None
        rf_stalled = sum(1 for s in rf.stations if s.alpha_deg > 13.0)

        nf_ref = _solve_neuralfoil_reference_bemt(
            diameter_inch=pt.diameter_inch,
            pitch_inch=pt.pitch_inch,
            blade_count=pt.blade_count,
            rpm=pt.rpm,
            airfoil_id=pt.airfoil_id,
            v_axial_ms=v_axial,
        )

        ct_err_uiuc_pct = ((rf_ct - pt.ct_exp) / pt.ct_exp) * 100.0
        cp_err_uiuc_pct = ((rf_cp - pt.cp_exp) / pt.cp_exp) * 100.0
        eta_err_uiuc_pct = (
            ((rf_eta - pt.eta_exp) / pt.eta_exp) * 100.0
            if (rf_eta is not None and pt.eta_exp is not None)
            else None
        )

        ct_err_nf_pct = ((rf_ct - nf_ref["ct"]) / max(nf_ref["ct"], 1e-4)) * 100.0
        cp_err_nf_pct = ((rf_cp - nf_ref["cp"]) / max(nf_ref["cp"], 1e-4)) * 100.0
        eta_err_nf_pct = (
            ((rf_eta - nf_ref["eta"]) / max(nf_ref["eta"], 1e-4)) * 100.0
            if (rf_eta is not None and nf_ref["eta"] is not None)
            else None
        )

        ct_errs_uiuc.append(abs(ct_err_uiuc_pct))
        cp_errs_uiuc.append(abs(cp_err_uiuc_pct))
        if eta_err_uiuc_pct is not None:
            eta_errs_uiuc.append(abs(eta_err_uiuc_pct))

        ct_errs_nf.append(abs(ct_err_nf_pct))
        cp_errs_nf.append(abs(cp_err_nf_pct))
        if eta_err_nf_pct is not None:
            eta_errs_nf.append(abs(eta_err_nf_pct))

        row = {
            "prop_name": pt.prop_name,
            "J": pt.advance_ratio_J,
            "rpm": pt.rpm,
            "re_range": [nf_ref["re_min"], nf_ref["re_max"]],
            "uiuc_ct": pt.ct_exp,
            "uiuc_cp": pt.cp_exp,
            "uiuc_eta": pt.eta_exp,
            "rf_ct": round(rf_ct, 4),
            "rf_cp": round(rf_cp, 4),
            "rf_eta": round(rf_eta, 4) if rf_eta is not None else None,
            "rf_fm": round(rf.figure_of_merit, 4),
            "rf_stalled_stations": rf_stalled,
            "nf_bemt_ct": nf_ref["ct"],
            "nf_bemt_cp": nf_ref["cp"],
            "nf_bemt_eta": nf_ref["eta"],
            "nf_bemt_fm": nf_ref["fm"],
            "nf_stalled_stations": nf_ref["stalled_stations"],
            "ct_err_vs_uiuc_pct": round(ct_err_uiuc_pct, 2),
            "cp_err_vs_uiuc_pct": round(cp_err_uiuc_pct, 2),
            "eta_err_vs_uiuc_pct": round(eta_err_uiuc_pct, 2) if eta_err_uiuc_pct is not None else None,
            "ct_err_vs_nf_pct": round(ct_err_nf_pct, 2),
            "cp_err_vs_nf_pct": round(cp_err_nf_pct, 2),
            "eta_err_vs_nf_pct": round(eta_err_nf_pct, 2) if eta_err_nf_pct is not None else None,
        }
        uiuc_rows.append(row)

        if ct_err_uiuc_pct > 12.0 or ct_err_nf_pct > 12.0:
            failures.append({
                "severity": "CRITICAL",
                "case": f"{pt.prop_name} @ J={pt.advance_ratio_J:.2f}",
                "type": "THRUST_OVERESTIMATION",
                "detail": (
                    f"BEMT overestimates CT by {ct_err_uiuc_pct:+.1f}% vs UIUC "
                    f"and {ct_err_nf_pct:+.1f}% vs NeuralFoil BEMT (Re={nf_ref['re_min']:.0f}..{nf_ref['re_max']:.0f})."
                ),
            })
        if (eta_err_uiuc_pct is not None and eta_err_uiuc_pct > 12.0) or (
            eta_err_nf_pct is not None and eta_err_nf_pct > 12.0
        ):
            failures.append({
                "severity": "CRITICAL",
                "case": f"{pt.prop_name} @ J={pt.advance_ratio_J:.2f}",
                "type": "EFFICIENCY_OVERESTIMATION",
                "detail": (
                    f"BEMT overestimates eta by {eta_err_uiuc_pct or 0.0:+.1f}% vs UIUC "
                    f"and {eta_err_nf_pct or 0.0:+.1f}% vs NeuralFoil BEMT."
                ),
            })
        if nf_ref["stalled_stations"] >= 3 and rf_stalled == 0:
            failures.append({
                "severity": "HIGH",
                "case": f"{pt.prop_name} @ J={pt.advance_ratio_J:.2f}",
                "type": "MISSED_BLADE_STALL",
                "detail": (
                    f"NeuralFoil viscous BEMT detects {nf_ref['stalled_stations']} stalled blade stations, "
                    f"but RoboForge BEMT reports {rf_stalled} stalled stations due to un-capped linear inflow loop."
                ),
            })

    # Check 2D airfoil low-Re failures
    for af_id, af_data in airfoil_audit.items():
        re40 = af_data["by_reynolds"]["40000"]
        if re40["cl_max_overest_pct"] > 12.0 or re40["cd_underest_ratio_nf_over_rf"] > 1.5:
            failures.append({
                "severity": "CRITICAL",
                "case": f"Airfoil {af_id} @ Re=40,000",
                "type": "LOW_RE_POLAR_FAILURE",
                "detail": (
                    f"Hardcoded polar overestimates Cl_max by {re40['cl_max_overest_pct']:+.1f}% "
                    f"(RF={re40['rf_cl_max']} vs NF={re40['nf_cl_max']}) and underestimates profile drag Cd "
                    f"by {re40['cd_underest_ratio_nf_over_rf']:.2f}x (RF={re40['rf_cd_mean_0_8deg']} vs NF={re40['nf_cd_mean_0_8deg']})."
                ),
            })

    return {
        "summary": {
            "uiuc_ct_mae_pct": round(float(np.mean(ct_errs_uiuc)), 2),
            "uiuc_cp_mae_pct": round(float(np.mean(cp_errs_uiuc)), 2),
            "uiuc_eta_mae_pct": round(float(np.mean(eta_errs_uiuc)), 2),
            "nf_bemt_ct_mae_pct": round(float(np.mean(ct_errs_nf)), 2),
            "nf_bemt_cp_mae_pct": round(float(np.mean(cp_errs_nf)), 2),
            "nf_bemt_eta_mae_pct": round(float(np.mean(eta_errs_nf)), 2),
            "failure_count": len(failures),
            "passed": len(failures) == 0,
        },
        "uiuc_comparison": uiuc_rows,
        "airfoil_low_re_audit": airfoil_audit,
        "failures": failures,
    }


# =============================================================================
# PART 2: 3D AEROSANDBOX VLM + AIAA DBF VTOL AUDIT
# =============================================================================

def _build_vtol_asb_airplane(preset_cfg: dict[str, Any]) -> tuple[asb.Airplane, dict[str, float]]:
    """Build the EXACT 3D main wing + upturned winglets + V-tail from `vtol_tiltrotor.py`
    in AeroSandbox geometry axes (+X aft, +Y starboard, +Z up, meters).
    """
    wingspan_mm = float(preset_cfg["wingspan_mm"])
    chord_mm = float(preset_cfg["chord_mm"])
    fuse_l = float(preset_cfg["fuselage_len_mm"])
    fuse_h = 62.0
    wing_t = max(14.0, chord_mm * 0.12)
    wing_z = (fuse_h * 0.5 + wing_t * 0.5 + 4.0) / 1000.0

    half_span = (wingspan_mm * 0.5) / 1000.0
    c_root = chord_mm / 1000.0
    c_mid = (chord_mm * 0.85) / 1000.0
    c_tip = (chord_mm * 0.65) / 1000.0
    c_wlet = c_tip * 0.62
    sweep_tip = (chord_mm * 0.18) / 1000.0

    # In vtol_tiltrotor.py: x_cad_le = x_shift + 0.25 * c; x_asb = -x_cad / 1000.0
    def _x_le_asb(x_shift_mm: float, c_m: float) -> float:
        return -(x_shift_mm / 1000.0 + 0.25 * c_m)

    af_naca4412 = asb.Airfoil("naca4412")
    af_vtail = asb.Airfoil("naca0009")  # V-tail in CAD is a flat Box(90, span, 8) -> ~9% symmetric section

    main_wing = asb.Wing(
        name="Main Wing",
        symmetric=True,
        xsecs=[
            asb.WingXSec(
                xyz_le=[_x_le_asb(20.0, c_root), 0.0, wing_z],
                chord=c_root,
                twist=0.0,
                airfoil=af_naca4412,
            ),
            asb.WingXSec(
                xyz_le=[_x_le_asb(20.0 - sweep_tip * 1000.0 * 0.45, c_mid), half_span * 0.55, wing_z + 0.004],
                chord=c_mid,
                twist=0.0,
                airfoil=af_naca4412,
            ),
            asb.WingXSec(
                xyz_le=[_x_le_asb(20.0 - sweep_tip * 1000.0, c_tip), half_span, wing_z + 0.010],
                chord=c_tip,
                twist=0.0,
                airfoil=af_naca4412,
            ),
            asb.WingXSec(
                xyz_le=[_x_le_asb(20.0 - sweep_tip * 1000.0 - 14.0, c_wlet), half_span + 0.016, wing_z + 0.052],
                chord=c_wlet,
                twist=0.0,
                airfoil=af_naca4412,
            ),
        ],
    )

    # V-tail from vtol_tiltrotor.py lines 168-176:
    # tail_x = -fuse_l * 0.50; Box(90, nacelle_y * 0.95, 8) at y = ±nacelle_y*0.52, z = wing_z + 28mm, dihedral = 32 deg
    nacelle_y = (wingspan_mm * 0.26) / 1000.0
    tail_x_center_asb = (fuse_l * 0.50) / 1000.0
    c_tail = 0.090
    tail_x_le_asb = tail_x_center_asb - 0.5 * c_tail
    fin_len = nacelle_y * 0.95
    dihedral_rad = math.radians(32.0)

    # Place symmetric V-tail panels with exact span, chord, dihedral, and longitudinal position
    y_tail_root = max(0.015, nacelle_y * 0.52 - 0.5 * fin_len * math.cos(dihedral_rad))
    z_tail_root = (wing_z + 0.028) - 0.5 * fin_len * math.sin(dihedral_rad)
    y_tail_tip = y_tail_root + fin_len * math.cos(dihedral_rad)
    z_tail_tip = z_tail_root + fin_len * math.sin(dihedral_rad)

    vtail = asb.Wing(
        name="V-Tail",
        symmetric=True,
        xsecs=[
            asb.WingXSec(
                xyz_le=[tail_x_le_asb, y_tail_root, z_tail_root],
                chord=c_tail,
                twist=0.0,
                airfoil=af_vtail,
            ),
            asb.WingXSec(
                xyz_le=[tail_x_le_asb, y_tail_tip, z_tail_tip],
                chord=c_tail,
                twist=0.0,
                airfoil=af_vtail,
            ),
        ],
    )

    # Estimate mass-weighted CG from vtol_tiltrotor.py component layout (x_asb = -x_cad/1000)
    airframe_mass_g = max(240.0, (wingspan_mm / 1000.0) * (chord_mm / 1000.0) * 1450.0)
    batt_g = float(preset_cfg["battery_mah"]) * 0.145 * (int(preset_cfg["cells_s"]) / 6.0)
    payload_g = float(preset_cfg["payload_g"])
    nacelle_x_asb = -(chord_mm * 0.58 + 38.0) / 1000.0
    aft_motor_x_asb = -(-fuse_l * 0.50 + 25.0) / 1000.0

    # Mass centers:
    # - 2 front motors (104g) at nacelle_x_asb
    # - 1 aft motor (52g) at aft_motor_x_asb
    # - ESC (95g) at x_asb = 0.0
    # - Battery & payload centered in front fuselage bay (x_asb = -0.035 m)
    # - Airframe (wing + fuselage + booms/tail) centered near x_asb = +0.015 m
    total_mass_g = airframe_mass_g + 104.0 + 52.0 + 95.0 + batt_g + payload_g
    x_cg_est = (
        104.0 * nacelle_x_asb
        + 52.0 * aft_motor_x_asb
        + 95.0 * 0.0
        + (batt_g + payload_g) * (-0.035)
        + airframe_mass_g * 0.015
    ) / total_mass_g

    s_ref_real = float(main_wing.area(type="projected"))
    mac_real = float(main_wing.mean_aerodynamic_chord())
    b_real = float(main_wing.span())

    # Reference CG at 25% MAC of the main wing
    x_le_mac = _x_le_asb(20.0 - sweep_tip * 1000.0 * 0.42, mac_real)
    x_cg_25mac = x_le_mac + 0.25 * mac_real

    airplane = asb.Airplane(
        name=f"RoboForge VTOL ({wingspan_mm:.0f}mm)",
        xyz_ref=[x_cg_est, 0.0, wing_z],
        s_ref=s_ref_real,
        c_ref=mac_real,
        b_ref=b_real,
        wings=[main_wing, vtail],
    )

    geom_info = {
        "s_ref_real_m2": s_ref_real,
        "s_ref_analytical_rect_m2": (wingspan_mm / 1000.0) * (chord_mm / 1000.0),
        "mac_m": mac_real,
        "span_m": b_real,
        "ar_real": (b_real ** 2) / s_ref_real,
        "x_cg_est_m": x_cg_est,
        "x_cg_25mac_m": x_cg_25mac,
        "x_le_mac_m": x_le_mac,
        "auw_g": total_mass_g,
        "tail_arm_m": tail_x_center_asb - x_cg_est,
    }
    return airplane, geom_info


def _estimate_parasitic_cd0_vtol(
    preset_cfg: dict[str, Any],
    s_ref_real: float,
    re_wing: float,
) -> dict[str, float]:
    """Component buildup parasitic drag (Hoerner / Raymer) for the actual CAD geometry:
    - Main wing + winglets viscous profile drag from NeuralFoil at cruise Re
    - V-tail profile drag (flat Box(90, span, 8) -> blunt TE + square LE penalty!)
    - Lofted ogive fuselage (74x62x460mm)
    - 2x carbon booms (D=14mm, L=0.65*fuse_l)
    - 3x exposed cylindrical tilt-motor nacelles (D=32mm, H=28mm) + folded/stopped aft prop drag
    - 2x rectangular TPU landing skids (175x12x14mm)
    """
    wingspan_mm = float(preset_cfg["wingspan_mm"])
    chord_mm = float(preset_cfg["chord_mm"])
    fuse_l_m = float(preset_cfg["fuselage_len_mm"]) / 1000.0
    nacelle_y_m = (wingspan_mm * 0.26) / 1000.0

    # 1. Wing viscous profile drag at cruise alpha (~2-4 deg) via NeuralFoil
    af = asb.Airfoil("naca4412")
    res_nf = nf.get_aero_from_airfoil(airfoil=af, alpha=3.0, Re=re_wing, model_size="large")
    cd_wing_visc = float(np.asarray(res_nf["CD"]).item())

    # 2. V-tail drag (area = 2 * 0.090 * nacelle_y * 0.95; blunt rectangular Box(90, span, 8) Cd ~ 0.035)
    s_vtail = 2.0 * 0.090 * (nacelle_y_m * 0.95)
    cd0_vtail = 0.032 * (s_vtail / s_ref_real)

    # 3. Ogive fuselage (frontal area = pi * 0.037 * 0.031 = 0.00360 m^2, Cd_f ~ 0.14)
    a_fuse = math.pi * 0.037 * 0.031
    cd0_fuse = 0.14 * (a_fuse / s_ref_real)

    # 4. Twin booms (2x D=14mm cylinders, wetted + interference)
    a_booms_front = 2.0 * math.pi * (0.007 ** 2)
    s_booms_wet = 2.0 * math.pi * 0.014 * (fuse_l_m * 0.65)
    cd0_booms = (0.008 * s_booms_wet + 0.5 * a_booms_front) / s_ref_real

    # 5. 3x exposed motor nacelles (D=32mm, H=28mm -> frontal area ~ 0.000896 m^2 each, Cd ~ 0.85)
    #    + stopped aft lift propeller drag (7" 3-blade ~ 0.0012 m^2 flat-plate drag area)
    a_nacelles = 3.0 * (0.032 * 0.028)
    cd0_nacelles_and_aft_prop = (0.85 * a_nacelles + 0.0012) / s_ref_real

    # 6. 2x rectangular TPU landing skids (12x14mm frontal each, Cd ~ 1.15)
    a_skids = 2.0 * (0.012 * 0.014)
    cd0_skids = (1.15 * a_skids) / s_ref_real

    cd0_total = cd_wing_visc + cd0_vtail + cd0_fuse + cd0_booms + cd0_nacelles_and_aft_prop + cd0_skids
    return {
        "cd_wing_visc_nf": round(cd_wing_visc, 4),
        "cd0_vtail": round(cd0_vtail, 4),
        "cd0_fuse": round(cd0_fuse, 4),
        "cd0_booms": round(cd0_booms, 4),
        "cd0_nacelles_aft_prop": round(cd0_nacelles_and_aft_prop, 4),
        "cd0_skids": round(cd0_skids, 4),
        "cd0_total_real": round(cd0_total, 4),
    }


def _extract_main_wing_spanwise_cl(
    vlm: asb.VortexLatticeMethod,
    op_point: asb.OperatingPoint,
    half_span_m: float,
    alpha_deg: float,
) -> dict[str, Any]:
    """Extract spanwise lift coefficient Cl(y) along the right half of the main wing."""
    q_inf = op_point.dynamic_pressure()
    vc = vlm.vortex_centers
    fg = vlm.forces_geometry
    areas = vlm.areas

    # Main wing panels are the first wing in airplane.wings:
    # Filter starboard main-wing panels (0 < y <= half_span_m and x < 0.15 m, excluding V-tail aft)
    alpha_rad = math.radians(alpha_deg)
    # Lift force per panel in wind axes: L = -F_x * sin(alpha) + F_z * cos(alpha)
    panel_lift = -fg[:, 0] * math.sin(alpha_rad) + fg[:, 2] * math.cos(alpha_rad)

    # Exclude the 90-deg winglet junction corner panel (y > 0.96 * half_span) to inspect horizontal wing Cl(y)
    mask = (vc[:, 1] > 1e-4) & (vc[:, 1] <= half_span_m * 0.96) & (vc[:, 0] < 0.15)
    y_pts = vc[mask, 1]
    l_pts = panel_lift[mask]
    a_pts = areas[mask]

    # Group panels into clean spanwise strips (cluster y within 3 mm so all chordwise panels in a strip merge)
    order = np.argsort(y_pts)
    y_sorted = y_pts[order]
    l_sorted = l_pts[order]
    a_sorted = a_pts[order]

    y_norm: list[float] = []
    cl_strip: list[float] = []
    if len(y_sorted) > 0:
        strip_start = 0
        for idx in range(1, len(y_sorted) + 1):
            if idx == len(y_sorted) or (y_sorted[idx] - y_sorted[strip_start]) > 0.003:
                area_sum = float(np.sum(a_sorted[strip_start:idx]))
                if area_sum > 1e-7:
                    y_mean = float(np.mean(y_sorted[strip_start:idx]))
                    cl_local = float(np.sum(l_sorted[strip_start:idx])) / (q_inf * area_sum)
                    y_norm.append(y_mean / half_span_m)
                    cl_strip.append(cl_local)
                strip_start = idx

    y_arr = np.array(y_norm)
    cl_arr = np.array(cl_strip)
    root_cl = float(cl_arr[0]) if len(cl_arr) > 0 else 0.0
    outer_25_mask = y_arr >= 0.75
    outer_peak_cl = float(np.max(cl_arr[outer_25_mask])) if np.any(outer_25_mask) else 0.0
    peak_idx = int(np.argmax(cl_arr)) if len(cl_arr) > 0 else 0
    peak_y_frac = float(y_arr[peak_idx]) if len(y_arr) > 0 else 0.0
    peak_cl = float(cl_arr[peak_idx]) if len(cl_arr) > 0 else 0.0

    # Tip-stall risk: outer 25% span peaks higher than root (or peak Cl occurs outboard of 65% span)
    tip_stall_flag = bool(outer_peak_cl > root_cl * 1.005 or peak_y_frac > 0.65)
    return {
        "y_over_b2": [round(float(y), 3) for y in y_arr],
        "cl_y": [round(float(c), 4) for c in cl_arr],
        "root_cl": round(root_cl, 4),
        "outer_25pct_peak_cl": round(outer_peak_cl, 4),
        "peak_cl": round(peak_cl, 4),
        "peak_y_frac": round(peak_y_frac, 3),
        "tip_stall_detected": tip_stall_flag,
    }


def run_vtol_vlm_aiaa_dbf_audit() -> dict[str, Any]:
    """Audit `vtol_tiltrotor.py` presets (`vtol_scout_1100` & `vtol_stealth_1300`) with
    AeroSandbox 3D VLM, NeuralFoil viscous drag, static margin, tip-stall detection,
    AIAA DBF +4G/-2G load factors, and 15 m/s crosswind gust.
    """
    alphas = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0]
    preset_results: dict[str, Any] = {}
    all_failures: list[dict[str, Any]] = []

    for preset_id in ["vtol_scout_1100", "vtol_stealth_1300"]:
        preset = VTOL_PRESETS[preset_id]
        cfg = preset["defaults"]
        airplane, geom = _build_vtol_asb_airplane(cfg)

        # Replicate vtol_tiltrotor.py analytical cruise estimates (lines 234-251)
        alt_m = float(cfg["altitude_m"])
        rho_alt = 1.225 * ((1.0 - 2.25577e-5 * max(0.0, alt_m)) ** 4.25588)
        w_n = (geom["auw_g"] / 1000.0) * 9.80665
        s_analyt = geom["s_ref_analytical_rect_m2"]
        ar_analyt = ((float(cfg["wingspan_mm"]) / 1000.0) ** 2) / s_analyt
        cd0_analyt = 0.032
        e_analyt = 0.80
        cl_opt_analyt = math.sqrt(cd0_analyt * math.pi * e_analyt * ar_analyt)
        ld_max_analyt = cl_opt_analyt / (2.0 * cd0_analyt)
        v_stall_analyt = math.sqrt(2.0 * w_n / (rho_alt * s_analyt * 1.25))
        v_cruise_ms = max(v_stall_analyt * 1.35, math.sqrt(2.0 * w_n / (rho_alt * s_analyt * cl_opt_analyt)))

        # Cruise Reynolds number on MAC
        re_cruise = (v_cruise_ms * geom["mac_m"]) / KINEMATIC_VISCOSITY_AIR
        cd0_buildup = _estimate_parasitic_cd0_vtol(cfg, geom["s_ref_real_m2"], re_cruise)
        cd0_real = cd0_buildup["cd0_total_real"]

        # Sweep alpha = -4..14 deg in AeroSandbox VLM
        alpha_sweep: list[dict[str, Any]] = []
        cl_list: list[float] = []
        cd_total_list: list[float] = []
        cm_list: list[float] = []
        ld_list: list[float] = []
        spanwise_at_high_alpha: dict[str, Any] = {}

        atmo = asb.Atmosphere(altitude=alt_m)
        for a_deg in alphas:
            op = asb.OperatingPoint(atmosphere=atmo, velocity=v_cruise_ms, alpha=a_deg, beta=0.0)
            vlm = asb.VortexLatticeMethod(
                airplane=airplane,
                op_point=op,
                spanwise_resolution=12,
                chordwise_resolution=4,
            )
            res = vlm.run()
            cl_3d = float(res["CL"])
            cdi_3d = max(0.0, float(res["CD"]))
            cm_3d = float(res["Cm"])

            # Viscous airfoil drag increment vs alpha from NeuralFoil
            nf_a = nf.get_aero_from_airfoil(
                airfoil=asb.Airfoil("naca4412"), alpha=a_deg, Re=re_cruise, model_size="large"
            )
            cd_af_a = float(np.asarray(nf_a["CD"]).item())
            cd_parasitic_nonwing = cd0_real - cd0_buildup["cd_wing_visc_nf"]
            cd_total = cdi_3d + cd_af_a + cd_parasitic_nonwing
            ld_3d = cl_3d / max(cd_total, 1e-4)

            cl_list.append(cl_3d)
            cd_total_list.append(cd_total)
            cm_list.append(cm_3d)
            ld_list.append(ld_3d)

            alpha_sweep.append({
                "alpha_deg": a_deg,
                "CL": round(cl_3d, 4),
                "CDi_vlm": round(cdi_3d, 5),
                "CD_total": round(cd_total, 5),
                "Cm": round(cm_3d, 4),
                "L_over_D": round(ld_3d, 2),
            })

            if abs(a_deg - 10.0) < 0.1:
                spanwise_at_high_alpha = _extract_main_wing_spanwise_cl(
                    vlm, op, float(cfg["wingspan_mm"]) * 0.5 / 1000.0, a_deg
                )

        # Compute CL_alpha, Cm_alpha, Neutral Point, and Static Margin (linear region alpha = 0..6 deg)
        idx_0 = alphas.index(0.0)
        idx_6 = alphas.index(6.0)
        d_alpha_rad = math.radians(6.0 - 0.0)
        cl_alpha = (cl_list[idx_6] - cl_list[idx_0]) / d_alpha_rad
        cm_alpha = (cm_list[idx_6] - cm_list[idx_0]) / d_alpha_rad
        static_margin_est_cg = -cm_alpha / max(cl_alpha, 1e-4)  # fraction of MAC
        x_np_m = geom["x_cg_est_m"] + static_margin_est_cg * geom["mac_m"]
        static_margin_25mac = (x_np_m - geom["x_cg_25mac_m"]) / geom["mac_m"]

        ld_max_3d = float(max(ld_list))
        ld_best_alpha = alphas[int(np.argmax(ld_list))]
        ld_ratio_vs_analyt = ld_max_3d / max(ld_max_analyt, 1e-4)

        # NeuralFoil 2D Cl_max at cruise Re -> realistic 3D CL_max (~0.90 * Cl_max_2d for finite swept wing)
        nf_stall_check = [
            float(np.asarray(nf.get_aero_from_airfoil(asb.Airfoil("naca4412"), alpha=a, Re=re_cruise, model_size="large")["CL"]).item())
            for a in range(8, 20)
        ]
        cl_max_2d_nf = max(nf_stall_check)
        cl_max_3d_real = 0.90 * cl_max_2d_nf
        v_stall_real = math.sqrt(2.0 * w_n / (rho_alt * geom["s_ref_real_m2"] * cl_max_3d_real))

        # AIAA DBF +4G / -2G Load Factor Envelope at cruise speed
        q_cruise = 0.5 * rho_alt * (v_cruise_ms ** 2)
        cl_1g = w_n / (q_cruise * geom["s_ref_real_m2"])
        cl_4g = 4.0 * cl_1g
        cl_neg2g = -2.0 * cl_1g
        can_pull_4g_at_cruise = cl_4g <= cl_max_3d_real
        # Wing root bending moment at +4G (elliptic/trapezoidal centroid ~ 0.44 * half_span)
        m_root_4g_nm = (4.0 * w_n * 0.5) * (0.44 * (float(cfg["wingspan_mm"]) * 0.5 / 1000.0))

        # 15 m/s Crosswind Gust (sideslip beta = atan(15 / V_cruise))
        beta_gust_deg = math.degrees(math.atan2(15.0, v_cruise_ms))
        v_gust_total = math.hypot(v_cruise_ms, 15.0)
        op_gust = asb.OperatingPoint(atmosphere=atmo, velocity=v_gust_total, alpha=4.0, beta=beta_gust_deg)
        vlm_gust = asb.VortexLatticeMethod(
            airplane=airplane,
            op_point=op_gust,
            spanwise_resolution=10,
            chordwise_resolution=4,
            vortex_core_radius=1e-4,
        )
        res_gust = vlm_gust.run()
        # Directional stability Cn_beta (positive Cn_beta = weathercock stable) & roll Cl_beta (negative = dihedral stable)
        op_beta2 = asb.OperatingPoint(atmosphere=atmo, velocity=v_cruise_ms, alpha=4.0, beta=2.0)
        res_beta2 = asb.VortexLatticeMethod(
            airplane=airplane,
            op_point=op_beta2,
            spanwise_resolution=10,
            chordwise_resolution=4,
            vortex_core_radius=1e-4,
        ).run()
        cn_beta = float(res_beta2["Cn"]) / math.radians(2.0)
        cl_beta = float(res_beta2["Cl"]) / math.radians(2.0)

        # Evaluate failure conditions
        preset_failures: list[dict[str, Any]] = []
        if static_margin_est_cg < 0.05:
            preset_failures.append({
                "severity": "CRITICAL",
                "preset": preset_id,
                "type": "STATIC_MARGIN_FAILURE",
                "detail": (
                    f"Static margin at estimated CG is {static_margin_est_cg*100:.1f}% MAC (< 5% minimum; "
                    f"Cm_alpha={cm_alpha:+.3f}/rad, x_np={x_np_m*1000:.1f}mm, x_cg={geom['x_cg_est_m']*1000:.1f}mm)."
                ),
            })
        if static_margin_25mac < 0.05:
            preset_failures.append({
                "severity": "HIGH",
                "preset": preset_id,
                "type": "INSUFFICIENT_TAIL_VOLUME_AT_25MAC",
                "detail": (
                    f"Even with CG placed at 25% MAC, static margin is only {static_margin_25mac*100:.1f}% MAC "
                    f"(short V-tail moment arm l_t={geom['tail_arm_m']*1000:.0f}mm)."
                ),
            })
        if spanwise_at_high_alpha.get("tip_stall_detected", False):
            preset_failures.append({
                "severity": "HIGH",
                "preset": preset_id,
                "type": "TIP_STALL_DETECTED",
                "detail": (
                    f"Zero-washout tapered wing (taper=0.65) peaks outboard: outer 25% span Cl="
                    f"{spanwise_at_high_alpha['outer_25pct_peak_cl']:.3f} vs root Cl={spanwise_at_high_alpha['root_cl']:.3f} "
                    f"(peak at y/(b/2)={spanwise_at_high_alpha['peak_y_frac']:.2f})."
                ),
            })
        if ld_ratio_vs_analyt < 0.75:
            preset_failures.append({
                "severity": "CRITICAL",
                "preset": preset_id,
                "type": "LD_OVERESTIMATION",
                "detail": (
                    f"Real 3D L/D_max={ld_max_3d:.2f} is only {ld_ratio_vs_analyt*100:.1f}% of vtol_tiltrotor.py's "
                    f"analytical estimate ({ld_max_analyt:.2f}) due to underestimated parasitic CD0 ({cd0_real:.4f} vs 0.032) "
                    f"and rectangular wing-area bug (S_rect={s_analyt:.4f} vs S_real={geom['s_ref_real_m2']:.4f} m^2)."
                ),
            })
        if not can_pull_4g_at_cruise:
            preset_failures.append({
                "severity": "MEDIUM",
                "preset": preset_id,
                "type": "AIAA_DBF_4G_STALL_AT_CRUISE",
                "detail": (
                    f"At V_cruise={v_cruise_ms:.1f} m/s, +4G maneuver requires CL={cl_4g:.2f} > CL_max_3D={cl_max_3d_real:.2f} "
                    f"(aerodynamic stall before +4G unless V >= {v_stall_real*2.0:.1f} m/s)."
                ),
            })
        if cn_beta < 0.02:
            preset_failures.append({
                "severity": "HIGH",
                "preset": preset_id,
                "type": "LOW_DIRECTIONAL_STABILITY",
                "detail": (
                    f"Weak weathercock stability Cn_beta={cn_beta:+.4f}/rad under 15 m/s crosswind "
                    f"(beta={beta_gust_deg:.1f} deg, Cn={float(res_gust['Cn']):+.4f})."
                ),
            })

        all_failures.extend(preset_failures)
        preset_results[preset_id] = {
            "geometry": {k: round(v, 4) for k, v in geom.items()},
            "wing_area_overest_pct": round(((s_analyt - geom["s_ref_real_m2"]) / geom["s_ref_real_m2"]) * 100.0, 2),
            "cruise_conditions": {
                "altitude_m": alt_m,
                "rho_alt": round(rho_alt, 4),
                "v_cruise_ms": round(v_cruise_ms, 2),
                "v_stall_analytical_ms": round(v_stall_analyt, 2),
                "v_stall_real_ms": round(v_stall_real, 2),
                "re_cruise_mac": round(re_cruise, 0),
            },
            "drag_buildup": cd0_buildup,
            "performance_comparison": {
                "ld_max_analytical": round(ld_max_analyt, 2),
                "ld_max_3d_vlm_viscous": round(ld_max_3d, 2),
                "ld_best_alpha_deg": ld_best_alpha,
                "ld_ratio_real_over_analytical": round(ld_ratio_vs_analyt, 3),
                "ld_overest_pct": round(((ld_max_analyt - ld_max_3d) / max(ld_max_3d, 1e-4)) * 100.0, 2),
            },
            "stability": {
                "CL_alpha_per_rad": round(cl_alpha, 3),
                "Cm_alpha_per_rad": round(cm_alpha, 3),
                "x_np_mm": round(x_np_m * 1000.0, 1),
                "x_cg_est_mm": round(geom["x_cg_est_m"] * 1000.0, 1),
                "static_margin_est_cg_pct": round(static_margin_est_cg * 100.0, 2),
                "static_margin_25mac_pct": round(static_margin_25mac * 100.0, 2),
                "Cn_beta_per_rad": round(cn_beta, 4),
                "Cl_beta_per_rad": round(cl_beta, 4),
            },
            "spanwise_lift_alpha10": spanwise_at_high_alpha,
            "aiaa_dbf_envelope": {
                "cl_1g_cruise": round(cl_1g, 3),
                "cl_4g_required": round(cl_4g, 3),
                "cl_neg2g_required": round(cl_neg2g, 3),
                "cl_max_3d_real": round(cl_max_3d_real, 3),
                "can_pull_4g_at_cruise": can_pull_4g_at_cruise,
                "root_bending_moment_4g_nm": round(m_root_4g_nm, 2),
                "crosswind_15ms_beta_deg": round(beta_gust_deg, 1),
                "crosswind_roll_moment_nm": round(float(res_gust["l_b"]), 2),
                "crosswind_yaw_moment_nm": round(float(res_gust["n_b"]), 2),
            },
            "alpha_sweep": alpha_sweep,
            "failures": preset_failures,
        }

    return {
        "summary": {
            "presets_audited": list(preset_results.keys()),
            "failure_count": len(all_failures),
            "passed": len(all_failures) == 0,
        },
        "presets": preset_results,
        "failures": all_failures,
    }


def generate_diagnostic_chart(
    prop_audit: dict[str, Any],
    vtol_audit: dict[str, Any],
    output_png: Path,
) -> Path:
    """Generate a 2x2 diagnostic figure summarizing propeller and VTOL aerodynamic discrepancies."""
    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 2, figsize=(15, 10.5), dpi=150)
    fig.patch.set_facecolor("#0f172a")
    for ax in axes.flat:
        ax.set_facecolor("#1e293b")
        ax.grid(True, alpha=0.22, linestyle="--")

    # Panel 1: UIUC vs RoboForge BEMT vs NeuralFoil BEMT (CT & CP)
    ax1 = axes[0, 0]
    rows = prop_audit["uiuc_comparison"]
    labels = [f"{r['prop_name'].replace('APC ', '')}\nJ={r['J']:.2f}" for r in rows]
    x = np.arange(len(rows))
    w = 0.27
    ax1.bar(x - w, [r["uiuc_ct"] for r in rows], width=w, label="UIUC Wind-Tunnel CT", color="#38bdf8")
    ax1.bar(x, [r["nf_bemt_ct"] for r in rows], width=w, label="NeuralFoil Viscous BEMT CT", color="#22c55e")
    ax1.bar(x + w, [r["rf_ct"] for r in rows], width=w, label="RoboForge BEMT CT", color="#f43f5e")
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, fontsize=7, rotation=32, ha="right")
    ax1.set_ylabel("Thrust Coefficient $C_T$")
    ax1.set_title(
        f"Propeller $C_T$: UIUC vs NeuralFoil vs RoboForge\n"
        f"(MAE vs UIUC: {prop_audit['summary']['uiuc_ct_mae_pct']:.1f}% | vs NF: {prop_audit['summary']['nf_bemt_ct_mae_pct']:.1f}%)",
        fontsize=10,
        fontweight="bold",
    )
    ax1.legend(fontsize=8, loc="upper right")

    # Panel 2: NACA 4412 Low-Re Polar (RoboForge vs NeuralFoil at Re=40k, 80k, 150k)
    ax2 = axes[0, 1]
    af_4412 = prop_audit["airfoil_low_re_audit"]["naca4412"]
    alphas = af_4412["alphas_deg"]
    ax2.plot(alphas, af_4412["rf_cl_curve"], color="#f43f5e", lw=2.5, ls="--", label="RoboForge Hardcoded $C_l$")
    colors_re = {"40000": "#f59e0b", "80000": "#38bdf8", "150000": "#22c55e"}
    for re_str, col in colors_re.items():
        ax2.plot(
            alphas,
            af_4412["by_reynolds"][re_str]["nf_cl_curve"],
            color=col,
            lw=2.0,
            label=f"NeuralFoil Re={int(re_str)//1000}k",
        )
    ax2.set_xlabel("Angle of Attack $\\alpha$ (deg)")
    ax2.set_ylabel("Section Lift Coefficient $C_l$")
    ax2.set_title("NACA 4412 Low-Re Polar & Stall Audit\n(Hardcoded BEMT vs Viscous NeuralFoil)", fontsize=10, fontweight="bold")
    ax2.legend(fontsize=8, loc="lower right")

    # Panel 3: VTOL 3D L/D vs Alpha (Scout 1.1m & Stealth 1.3m vs Analytical Claims)
    ax3 = axes[1, 0]
    for pid, col, lbl in [
        ("vtol_scout_1100", "#38bdf8", "Scout 1.1m (VLM+NF)"),
        ("vtol_stealth_1300", "#a855f7", "Stealth 1.3m (VLM+NF)"),
    ]:
        pdata = vtol_audit["presets"][pid]
        sw = pdata["alpha_sweep"]
        ax3.plot([s["alpha_deg"] for s in sw], [s["L_over_D"] for s in sw], "-o", color=col, lw=2.0, ms=4, label=lbl)
        ld_an = pdata["performance_comparison"]["ld_max_analytical"]
        ax3.axhline(ld_an, color=col, ls=":", lw=1.6, alpha=0.85, label=f"{lbl.split()[0]} Analytical Claim ({ld_an:.1f})")
    ax3.set_xlabel("Angle of Attack $\\alpha$ (deg)")
    ax3.set_ylabel("3D Lift-to-Drag Ratio $L/D$")
    ax3.set_title("VTOL 3D VLM + Viscous $L/D$ vs Analytical Estimate", fontsize=10, fontweight="bold")
    ax3.legend(fontsize=7.5, loc="lower right")

    # Panel 4: VTOL Spanwise Lift Distribution Cl(y) at alpha=10 deg (Tip-Stall Check)
    ax4 = axes[1, 1]
    for pid, col, lbl in [
        ("vtol_scout_1100", "#38bdf8", "Scout 1.1m (taper=0.65, 0° washout)"),
        ("vtol_stealth_1300", "#a855f7", "Stealth 1.3m (taper=0.65, 0° washout)"),
    ]:
        sp = vtol_audit["presets"][pid]["spanwise_lift_alpha10"]
        ax4.plot(sp["y_over_b2"], sp["cl_y"], "-o", color=col, lw=2.0, ms=4, label=lbl)
    ax4.axvspan(0.75, 1.0, color="#f43f5e", alpha=0.15, label="Outer 25% Tip-Stall Zone")
    ax4.set_xlabel("Normalized Semi-Span $y / (b/2)$")
    ax4.set_ylabel("Local Section Lift Coefficient $C_l(y)$")
    ax4.set_title("Main Wing Spanwise Lift Distribution ($\\alpha = 10^\\circ$)\n(Tip-Stall Audit)", fontsize=10, fontweight="bold")
    ax4.legend(fontsize=7.5, loc="lower left")

    fig.suptitle(
        "RoboForge Studio Pro v20.0 — Campaign A Aerodynamic Destruction Audit\n"
        "Independent Verification: UIUC Wind-Tunnel + NeuralFoil 0.3.3 + AeroSandbox 4.2.10 3D VLM",
        fontsize=12.5,
        fontweight="bold",
        color="#f8fafc",
    )
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    output_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    return output_png


def run_full_aero_benchmark(output_dir: Path) -> dict[str, Any]:
    """Run both propeller and VTOL audits, save JSON + PNG diagnostics."""
    output_dir.mkdir(parents=True, exist_ok=True)
    prop_audit = run_uiuc_neuralfoil_propeller_audit()
    vtol_audit = run_vtol_vlm_aiaa_dbf_audit()

    report = {
        "campaign": "Campaign A — Aerodynamic Destruction Auditor (RoboForge v20.0)",
        "tools": {
            "neuralfoil": nf.__version__,
            "aerosandbox": asb.__version__,
        },
        "propeller_audit": prop_audit,
        "vtol_vlm_audit": vtol_audit,
        "total_failures": prop_audit["summary"]["failure_count"] + vtol_audit["summary"]["failure_count"],
    }

    json_path = output_dir / "aero_benchmark.json"
    json_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    png_path = output_dir / "aero_benchmark.png"
    generate_diagnostic_chart(prop_audit, vtol_audit, png_path)
    return report


if __name__ == "__main__":
    out = Path(r"C:\Users\user\.gemini\antigravity\brain\8bcf58f4-462f-42c7-8d77-7df6008bd9f1\v20_benchmarks")
    result = run_full_aero_benchmark(out)
    print(json.dumps({
        "propeller_summary": result["propeller_audit"]["summary"],
        "vtol_summary": result["vtol_vlm_audit"]["summary"],
        "total_failures": result["total_failures"],
    }, indent=2))
