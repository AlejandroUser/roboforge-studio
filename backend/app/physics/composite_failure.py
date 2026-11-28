"""RoboForge v15.0 — Anisotropic FDM-CF Composite Failure (Tsai-Wu 3D) & Palmgren-Miner Mission Fatigue.

Replaces isotropic Von Mises approximations for 3D-printed fiber-reinforced thermoplastics:
- Full 3D orthotropic Tsai-Wu phenomenological failure criterion with exact quadratic strength ratio (SR).
- Accounts for process-induced FDM interlayer (Z-axis) weakness, tension/compression asymmetry, and shear.
- Palmgren-Miner cumulative fatigue damage D = sum(n_i / N_fi) across multi-phase flight duty cycles
  with directional Basquin S-N curves and thermal softening derating.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class OrthotropicMaterial:
    id: str
    name: str
    # Elastic constants (MPa)
    e1_mpa: float  # Raster / fiber direction (X)
    e2_mpa: float  # Transverse in-plane (Y)
    e3_mpa: float  # Interlayer build direction (Z)
    # Strengths (MPa)
    xt_mpa: float  # X tension
    xc_mpa: float  # X compression (positive magnitude)
    yt_mpa: float  # Y tension
    yc_mpa: float  # Y compression (positive magnitude)
    zt_mpa: float  # Z interlayer tension (weakest axis in FDM!)
    zc_mpa: float  # Z compression (positive magnitude)
    s12_mpa: float  # In-plane shear
    s13_mpa: float  # Interlaminar shear XZ
    s23_mpa: float  # Interlaminar shear YZ
    # Thermal & fatigue
    hdt_c: float  # Heat Deflection Temperature (0.45 MPa)
    basquin_b_xy: float = -0.085  # S-N slope in-plane
    basquin_b_z: float = -0.110  # Steeper S-N degradation across FDM layers
    endurance_ratio: float = 0.44  # Se / S_ult at 10^6 cycles


ORTHOTROPIC_MATERIALS: dict[str, OrthotropicMaterial] = {
    "pa12_cf": OrthotropicMaterial(
        id="pa12_cf",
        name="PA12-CF15",
        e1_mpa=6200.0,
        e2_mpa=4400.0,
        e3_mpa=3100.0,
        xt_mpa=76.0,
        xc_mpa=88.0,
        yt_mpa=54.0,
        yc_mpa=66.0,
        zt_mpa=38.0,
        zc_mpa=62.0,
        s12_mpa=34.0,
        s13_mpa=28.0,
        s23_mpa=26.0,
        hdt_c=152.0,
        basquin_b_xy=-0.082,
        basquin_b_z=-0.105,
        endurance_ratio=0.46,
    ),
    "petg_cf": OrthotropicMaterial(
        id="petg_cf",
        name="PETG-CF",
        e1_mpa=5400.0,
        e2_mpa=3800.0,
        e3_mpa=2500.0,
        xt_mpa=62.0,
        xc_mpa=72.0,
        yt_mpa=45.0,
        yc_mpa=56.0,
        zt_mpa=30.0,
        zc_mpa=52.0,
        s12_mpa=28.0,
        s13_mpa=22.0,
        s23_mpa=21.0,
        hdt_c=78.0,
        basquin_b_xy=-0.088,
        basquin_b_z=-0.118,
        endurance_ratio=0.42,
    ),
    "pla_cf": OrthotropicMaterial(
        id="pla_cf",
        name="PLA-CF",
        e1_mpa=5800.0,
        e2_mpa=4100.0,
        e3_mpa=2400.0,
        xt_mpa=60.0,
        xc_mpa=78.0,
        yt_mpa=42.0,
        yc_mpa=58.0,
        zt_mpa=24.0,
        zc_mpa=50.0,
        s12_mpa=26.0,
        s13_mpa=19.0,
        s23_mpa=18.0,
        hdt_c=58.0,
        basquin_b_xy=-0.092,
        basquin_b_z=-0.125,
        endurance_ratio=0.38,
    ),
    "al_6061": OrthotropicMaterial(
        id="al_6061",
        name="Aluminum 6061-T6",
        e1_mpa=69000.0,
        e2_mpa=69000.0,
        e3_mpa=69000.0,
        xt_mpa=276.0,
        xc_mpa=276.0,
        yt_mpa=276.0,
        yc_mpa=276.0,
        zt_mpa=276.0,
        zc_mpa=276.0,
        s12_mpa=160.0,
        s13_mpa=160.0,
        s23_mpa=160.0,
        hdt_c=260.0,
        basquin_b_xy=-0.075,
        basquin_b_z=-0.075,
        endurance_ratio=0.35,
    ),
}


def get_orthotropic_material(material_id: str) -> OrthotropicMaterial:
    key = (material_id or "pa12_cf").strip().lower()
    if key in ORTHOTROPIC_MATERIALS:
        return ORTHOTROPIC_MATERIALS[key]
    if "petg" in key:
        return ORTHOTROPIC_MATERIALS["petg_cf"]
    if "pla" in key:
        return ORTHOTROPIC_MATERIALS["pla_cf"]
    if "al" in key:
        return ORTHOTROPIC_MATERIALS["al_6061"]
    return ORTHOTROPIC_MATERIALS["pa12_cf"]


def thermal_strength_factor(temp_c: float, hdt_c: float) -> float:
    """Smooth thermoplastic strength derating approaching Heat Deflection Temperature (HDT)."""
    if temp_c <= 25.0:
        return 1.0
    # Mild linear softening up to 0.70*HDT, then rapid drop near HDT
    ratio = (temp_c - 25.0) / max(hdt_c - 25.0, 15.0)
    if ratio <= 0.60:
        return max(0.55, 1.0 - 0.30 * ratio)
    # Steep glass-transition cliff above 60% of HDT span
    return max(0.22, 0.82 - 0.95 * (ratio - 0.60))


def compute_tsai_wu_3d(
    *,
    sigma_1_mpa: float,
    sigma_2_mpa: float = 0.0,
    sigma_3_mpa: float = 0.0,
    tau_12_mpa: float = 0.0,
    tau_13_mpa: float = 0.0,
    tau_23_mpa: float = 0.0,
    material_id: str = "pa12_cf",
    temp_c: float = 25.0,
) -> dict[str, Any]:
    """Evaluate 3D Tsai-Wu Failure Index (FI) and exact Strength Ratio (SR = safety factor).

    Axis convention for FDM 3D printing:
      - Axis 1 (X): Primary raster / carbon fiber path
      - Axis 2 (Y): Transverse in-plane path
      - Axis 3 (Z): Interlayer build axis (most vulnerable to delamination)
    """
    mat = get_orthotropic_material(material_id)
    tf = thermal_strength_factor(temp_c, mat.hdt_c)

    xt, xc = mat.xt_mpa * tf, mat.xc_mpa * tf
    yt, yc = mat.yt_mpa * tf, mat.yc_mpa * tf
    zt, zc = mat.zt_mpa * tf, mat.zc_mpa * tf
    s12, s13, s23 = mat.s12_mpa * tf, mat.s13_mpa * tf, mat.s23_mpa * tf

    # Tsai-Wu linear & quadratic strength tensors
    f1 = (1.0 / xt) - (1.0 / xc)
    f2 = (1.0 / yt) - (1.0 / yc)
    f3 = (1.0 / zt) - (1.0 / zc)

    f11 = 1.0 / (xt * xc)
    f22 = 1.0 / (yt * yc)
    f33 = 1.0 / (zt * zc)

    f44 = 1.0 / (s23 * s23)
    f55 = 1.0 / (s13 * s13)
    f66 = 1.0 / (s12 * s12)

    # Stability-bounded Tsai-Hahn interaction terms (-0.5 * sqrt(Fii * Fjj))
    f12 = -0.5 * math.sqrt(f11 * f22)
    f13 = -0.5 * math.sqrt(f11 * f33)
    f23 = -0.5 * math.sqrt(f22 * f33)

    s1, s2, s3 = float(sigma_1_mpa), float(sigma_2_mpa), float(sigma_3_mpa)
    t12, t13, t23 = float(tau_12_mpa), float(tau_13_mpa), float(tau_23_mpa)

    # Quadratic form A*SR^2 + B*SR - 1 = 0 where FI = A + B
    A = (
        f11 * s1 * s1
        + f22 * s2 * s2
        + f33 * s3 * s3
        + f44 * t23 * t23
        + f55 * t13 * t13
        + f66 * t12 * t12
        + 2.0 * (f12 * s1 * s2 + f13 * s1 * s3 + f23 * s2 * s3)
    )
    B = f1 * s1 + f2 * s2 + f3 * s3
    fi = max(0.0, A + B)

    if A <= 1e-12 and abs(B) <= 1e-12:
        sr = 25.0
    elif A <= 1e-12:
        sr = min(25.0, 1.0 / max(B, 1e-6)) if B > 0 else 25.0
    else:
        disc = max(0.0, B * B + 4.0 * A)
        sr = min(25.0, (-B + math.sqrt(disc)) / (2.0 * A))

    # Identify dominant failure mode by normalized component exposure
    mode_ratios = {
        "fiber_raster_x": abs(s1) / (xt if s1 >= 0 else xc),
        "transverse_y": abs(s2) / (yt if s2 >= 0 else yc),
        "interlayer_z_delamination": abs(s3) / (zt if s3 >= 0 else zc),
        "inplane_shear_xy": abs(t12) / s12,
        "interlaminar_shear_xz": abs(t13) / s13,
        "interlaminar_shear_yz": abs(t23) / s23,
    }
    dominant_mode = max(mode_ratios, key=mode_ratios.get)  # type: ignore[arg-type]

    status = "pass" if sr >= 1.25 else ("warn" if sr >= 1.0 else "fail")
    warnings: list[str] = []
    if sr < 1.0:
        warnings.append(
            f"TSAI_WU_FAILURE ({mat.name} @ {temp_c:.0f}°C): FI={fi:.2f} >= 1.0 (SR={sr:.2f}), modo dominante: {dominant_mode}."
        )
    elif sr < 1.25:
        warnings.append(
            f"TSAI_WU_MARGIN_LOW ({mat.name} @ {temp_c:.0f}°C): SR={sr:.2f} < 1.25, modo dominante: {dominant_mode}."
        )
    if temp_c >= 0.80 * mat.hdt_c:
        warnings.append(
            f"THERMAL_HDT_RISK: temperatura {temp_c:.1f}°C se acerca al HDT de {mat.name} ({mat.hdt_c:.0f}°C)."
        )

    return {
        "material": mat.name,
        "temp_c": round(temp_c, 1),
        "thermal_derating": round(tf, 3),
        "failure_index": round(fi, 4),
        "strength_ratio_sf": round(sr, 2),
        "dominant_mode": dominant_mode,
        "status": status,
        "warnings": warnings,
    }


def evaluate_miner_mission_fatigue(
    *,
    nominal_hover_stress_mpa: float,
    rpm: float = 22000.0,
    material_id: str = "pa12_cf",
    temp_c: float = 55.0,
    imbalance_pct: float = 3.0,
    flight_duration_min: float = 12.0,
    z_layer_stress_fraction: float = 0.25,
) -> dict[str, Any]:
    """Palmgren-Miner cumulative damage D = sum(n_i / N_fi) over a 4-phase drone flight mission.

    Duty cycle per flight:
      1. Hover / Takeoff (25% time, 1.0x nominal stress)
      2. Cruise / Wind Gusts (55% time, 1.22x nominal stress)
      3. High-G Maneuver / Punch-out (15% time, 1.85x nominal stress)
      4. Hard Landing / Imbalance Spikes (5% time, 2.20x nominal stress)
    """
    mat = get_orthotropic_material(material_id)
    tf = thermal_strength_factor(temp_c, mat.hdt_c)
    s_ult_eff = ((1.0 - z_layer_stress_fraction) * mat.xt_mpa + z_layer_stress_fraction * mat.zt_mpa) * tf
    b_eff = (1.0 - z_layer_stress_fraction) * mat.basquin_b_xy + z_layer_stress_fraction * mat.basquin_b_z

    # Endurance limit at N = 1e6 cycles; Basquin S(N) = S_ult * (N / 1e3)^b -> N_f = 1e3 * (S / S_ult)^(1/b)
    se_mpa = mat.endurance_ratio * s_ult_eff
    imbal_mult = 1.0 + 0.02 * max(0.0, imbalance_pct)
    total_cycles_per_flight = max(1000.0, (rpm / 60.0) * (flight_duration_min * 60.0))

    blocks = [
        ("hover_takeoff", 0.25, 1.00),
        ("cruise_gusts", 0.55, 1.22),
        ("maneuver_8g", 0.15, 1.85),
        ("landing_spikes", 0.05, 2.20),
    ]

    total_damage_per_flight = 0.0
    block_details: list[dict[str, Any]] = []
    for label, time_frac, load_mult in blocks:
        n_i = total_cycles_per_flight * time_frac
        s_amp = max(0.05, nominal_hover_stress_mpa * load_mult * imbal_mult)
        if s_amp <= se_mpa * 0.75:
            nf_i = 1e11  # Effectively infinite life well below endurance limit
        else:
            ratio = min(0.99, s_amp / max(s_ult_eff, 1.0))
            if s_amp >= s_ult_eff:
                nf_i = 1.0
            else:
                nf_i = max(1.0, 1e3 * (ratio ** (1.0 / b_eff)))
        d_i = n_i / nf_i
        total_damage_per_flight += d_i
        block_details.append(
            {
                "phase": label,
                "cycles_n": int(n_i),
                "stress_amp_mpa": round(s_amp, 2),
                "nf_cycles": round(nf_i, 1) if nf_i < 1e9 else 1e9,
                "damage_di": round(d_i, 6),
            }
        )

    # Evaluate cumulative damage over 100-flight target service life
    target_flights = 100
    damage_100_flights = total_damage_per_flight * target_flights
    est_life_flights = min(100000.0, 1.0 / max(total_damage_per_flight, 1e-9))
    status = "pass" if damage_100_flights < 0.70 else ("warn" if damage_100_flights < 1.0 else "fail")

    warnings: list[str] = []
    if damage_100_flights >= 1.0:
        warnings.append(
            f"MINER_FATIGUE_FAIL: daño acumulado D_100={damage_100_flights:.2f} >= 1.0 (vida estimada {est_life_flights:.0f} vuelos < 100)."
        )
    elif damage_100_flights >= 0.70:
        warnings.append(
            f"MINER_FATIGUE_WARN: daño acumulado D_100={damage_100_flights:.2f} cerca de 1.0 (vida {est_life_flights:.0f} vuelos)."
        )

    return {
        "material": mat.name,
        "temp_c": round(temp_c, 1),
        "endurance_limit_mpa": round(se_mpa, 2),
        "damage_per_flight": round(total_damage_per_flight, 6),
        "damage_100_flights": round(damage_100_flights, 4),
        "estimated_life_flights": round(est_life_flights, 1),
        "status": status,
        "blocks": block_details,
        "warnings": warnings,
    }


__all__ = [
    "ORTHOTROPIC_MATERIALS",
    "OrthotropicMaterial",
    "get_orthotropic_material",
    "thermal_strength_factor",
    "compute_tsai_wu_3d",
    "evaluate_miner_mission_fatigue",
]
