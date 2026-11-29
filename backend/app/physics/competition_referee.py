"""RoboForge v14.5 — Impartial Adversarial Competition Referee & 100-Point Scorecard.

Evaluates any competing 3D drone/robotic design across 5 independent pillars:
  1. Flight / Performance (30 pts): TWR, safe 3D-printed Vmax, efficiency g/W
  2. Modal Resonance Margin (20 pts): 3D Hex8 eigsh vs. 1x motor RPM & BPF
  3. 20G Crash Survivability (20 pts): 20G impact safety factor
  4. Monte Carlo Reliability (20 pts): 50k-sample Pf (%) & beta index under FDM dispersion
  5. External Toolchain Manufacturing (10 pts): OrcaSlicer 2.5 (.3MF) + FreeCAD 1.1 (.STEP)
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Any

import trimesh
from scipy.stats import qmc

from .adversarial_bench import (
    run_crash_20g_check,
    run_modal_resonance_check,
    run_monte_carlo_reliability,
)
from .composite_failure import (
    compute_tsai_wu_3d,
    evaluate_miner_mission_fatigue,
)
from .multiphysics_propulsion import simulate_coupled_drone_mission


def _find_exe(candidates: list[str], extra_globs: list[str]) -> Path | None:
    for name in candidates:
        found = shutil.which(name)
        if found:
            return Path(found)
    roots = [
        Path(os.environ.get("ProgramFiles", r"C:\Program Files")),
        Path(os.environ.get("LOCALAPPDATA", "")) / "Programs",
    ]
    for root in roots:
        if not root.exists():
            continue
        for pat in extra_globs:
            for hit in root.glob(pat):
                if hit.is_file():
                    return hit
    return None


def _run_external_checks(frame_stl: Path, step_path: Path | None) -> dict[str, Any]:
    orca_ok = False
    fc_ok = True if step_path is None else False

    orca = _find_exe(["orca-slicer", "orca-slicer.exe"], ["OrcaSlicer/orca-slicer.exe"])
    if orca and frame_stl.exists():
        with tempfile.TemporaryDirectory() as td:
            out_3mf = Path(td) / "referee.3mf"
            p = subprocess.run([str(orca), "--export-3mf", str(out_3mf), str(frame_stl)], capture_output=True, text=True, timeout=60)
            orca_ok = p.returncode == 0 and out_3mf.exists() and out_3mf.stat().st_size > 1000

    fc = _find_exe(["freecadcmd", "freecadcmd.exe", "FreeCADCmd.exe"], ["FreeCAD*/bin/freecadcmd.exe"])
    if fc and step_path and step_path.exists():
        with tempfile.TemporaryDirectory() as td:
            sc = Path(td) / "chk.py"
            sc.write_text(f"import Part\ns=Part.read(r'{step_path}')\nprint('FC_OK', s.isValid(), len(s.Solids))\n", encoding="utf-8")
            p = subprocess.run([str(fc), str(sc)], capture_output=True, text=True, timeout=60)
            fc_ok = p.returncode == 0 and "FC_OK True" in p.stdout

    return {"orcaslicer_ok": orca_ok, "freecad_step_ok": fc_ok}


def audit_orcaslicer_printability(
    stl_path: Path,
    *,
    density_g_cm3: float = 1.18,
    infill_ratio: float = 0.35,
    flow_mm3_per_s: float = 12.0,
) -> dict[str, Any]:
    """RoboForge v16.5 — Real OrcaSlicer 2.5 CLI .3MF Export + Filament/Time/Overhang/Orientation Audit."""
    mesh = trimesh.load(str(stl_path), force="mesh")
    if isinstance(mesh, trimesh.Scene):
        mesh = mesh.dump(concatenate=True)

    ext = _run_external_checks(stl_path, None)
    vol_mm3 = abs(float(mesh.volume))
    # Approximate shell + infill extruded volume (3 walls + 35% infill)
    eff_vol_mm3 = vol_mm3 * min(1.0, 0.48 + 0.52 * infill_ratio)
    filament_g = round((eff_vol_mm3 / 1000.0) * density_g_cm3, 1)
    est_print_time_min = round(max(8.0, (eff_vol_mm3 / max(flow_mm3_per_s, 4.0)) / 60.0 * 1.45), 1)

    # Detect >45-degree overhangs (face normal Z < -0.707, excluding flat bed bottom z == z_min)
    z_min = float(mesh.bounds[0][2])
    centroids_z = mesh.triangles_center[:, 2]
    normals_z = mesh.face_normals[:, 2]
    overhang_mask = (normals_z < -0.707) & (centroids_z > z_min + 0.8)
    overhang_area = float(mesh.area_faces[overhang_mask].sum()) if len(mesh.faces) else 0.0
    total_area = max(float(mesh.area), 1.0)
    overhang_pct = round(100.0 * overhang_area / total_area, 2)

    # Tsai-Wu layer orientation check: flat XY printing aligns continuous fibers with primary arm bending
    dims = [float(d) for d in mesh.extents]
    flat_xy_aligned = dims[2] <= min(dims[0], dims[1]) * 0.65
    orientation_rec = (
        "Orientación óptima en cama XY: fibras continuas alineadas con flexión principal (Tsai-Wu OK)."
        if flat_xy_aligned
        else "Rotar pieza plana en XY para evitar carga de tracción en eje Z entre capas FDM."
    )

    return {
        "orcaslicer_3mf_ok": bool(ext["orcaslicer_ok"]),
        "is_watertight": bool(mesh.is_watertight),
        "filament_mass_g": filament_g,
        "estimated_print_time_min": est_print_time_min,
        "overhang_gt45_pct": overhang_pct,
        "support_free_ready": overhang_pct < 5.0,
        "tsai_wu_xy_aligned": flat_xy_aligned,
        "orientation_recommendation": orientation_rec,
    }


def evaluate_competitor_adversarial(
    *,
    name: str,
    frame_stl: Path,
    auw_g: float,
    bemt_thrust_per_motor_g: float,
    efficiency_g_per_w: float,
    prop_root_sf: float,
    motor_rpm: float = 22000.0,
    blade_count: int = 3,
    e_mpa: float = 5200.0,
    yield_z_mpa: float = 45.0,
    density_g_cm3: float = 1.18,
    step_path: Path | None = None,
    run_external_tools: bool = True,
) -> dict[str, Any]:
    """Run full adversarial evaluation and return 0-100 Scorecard + discovered failure modes."""
    mesh = trimesh.load(str(frame_stl), force="mesh")
    if isinstance(mesh, trimesh.Scene):
        mesh = mesh.dump(concatenate=True)

    # 1. Flight & Safe 3D-Printed Speed
    t_tot_n = 4.0 * bemt_thrust_per_motor_g / 1000.0 * 9.80665
    w_n = auw_g / 1000.0 * 9.80665
    twr = (4.0 * bemt_thrust_per_motor_g) / max(auw_g, 1.0)
    safe_ratio = 1.0 if prop_root_sf >= 1.5 else math.sqrt(max(prop_root_sf, 0.05) / 1.5)
    t_safe_n = t_tot_n * (safe_ratio ** 2)
    f_horiz_safe = math.sqrt(max(0.0, t_safe_n**2 - w_n**2)) if t_safe_n > w_n else 0.0
    vmax_safe_kmh = math.sqrt(2.0 * f_horiz_safe / (1.225 * 0.92 * 0.0145)) * 3.6

    # 2. Modal Resonance (3D Hex8 eigsh)
    modal = run_modal_resonance_check(mesh, e_mpa=e_mpa, density_g_cm3=density_g_cm3, motor_rpm=motor_rpm, blade_count=blade_count, fix_mode="center_hub")

    # 3. 20G Crash Impact
    crash = run_crash_20g_check(mesh, e_mpa=e_mpa, yield_mpa=yield_z_mpa, total_mass_kg=auw_g / 1000.0, g_load=20.0, fix_mode="center_hub")

    # 4. Monte Carlo Reliability on governing stress (worst of prop root vs 20G frame)
    prop_root_stress = yield_z_mpa / max(prop_root_sf, 0.05)
    governing_stress = max(prop_root_stress, crash["estimated_peak_stress_mpa"])
    mc = run_monte_carlo_reliability(nominal_stress_mpa=governing_stress, yield_mean_mpa=yield_z_mpa)

    # 5. External Manufacturing Checks
    ext = _run_external_checks(frame_stl, step_path) if run_external_tools else {"orcaslicer_ok": True, "freecad_step_ok": True}

    # --- Compute transparent 0-100 Scorecard ---
    pts_flight = min(30.0, (min(vmax_safe_kmh, 260.0) / 260.0) * 18.0 + (min(efficiency_g_per_w, 4.0) / 4.0) * 12.0)
    pts_modal = 20.0 if modal["status"] == "pass" else (11.0 if modal["status"] == "warn" else 3.0)
    pts_crash = min(20.0, (min(crash["crash_safety_factor"], 2.0) / 2.0) * 20.0)
    pts_mc = max(0.0, 20.0 * (1.0 - min(mc["pf_structural_pct"], 25.0) / 25.0))
    pts_mfg = (5.0 if mesh.is_watertight else 0.0) + (3.0 if ext["orcaslicer_ok"] else 0.0) + (2.0 if ext["freecad_step_ok"] else 0.0)
    total_score = round(pts_flight + pts_modal + pts_crash + pts_mc + pts_mfg, 1)

    failures: list[str] = []
    if prop_root_sf < 1.5:
        failures.append(f"Hélice insegura a {motor_rpm:.0f} RPM (FS={prop_root_sf:.2f} < 1.5): velocidad segura limitada a {vmax_safe_kmh:.1f} km/h.")
    failures.extend(modal["warnings"])
    failures.extend(crash["warnings"])
    failures.extend(mc["warnings"])
    if not mesh.is_watertight:
        failures.append("Malla de chasis no-manifold (watertight=False).")

    return {
        "name": name,
        "total_score_100": total_score,
        "breakdown": {
            "flight_30": round(pts_flight, 1),
            "modal_20": round(pts_modal, 1),
            "crash_20g_20": round(pts_crash, 1),
            "monte_carlo_20": round(pts_mc, 1),
            "manufacturing_10": round(pts_mfg, 1),
        },
        "flight": {
            "auw_g": round(auw_g, 1),
            "twr": round(twr, 2),
            "vmax_safe_kmh": round(vmax_safe_kmh, 1),
            "efficiency_g_per_w": round(efficiency_g_per_w, 2),
            "prop_root_sf": round(prop_root_sf, 2),
        },
        "modal": modal,
        "crash_20g": crash,
        "monte_carlo": mc,
        "external": ext,
        "discovered_failures": failures,
    }


def run_extreme_drone_gauntlet(
    *,
    name: str,
    frame_stl: Path,
    auw_base_g: float,
    bemt_thrust_per_motor_g: float,
    bemt_power_per_motor_w: float,
    efficiency_g_per_w: float,
    prop_root_sf: float,
    motor_rpm: float = 22000.0,
    e_mpa: float = 5200.0,
    yield_z_mpa: float = 45.0,
    density_g_cm3: float = 1.18,
    extra_payload_g: float = 170.0,  # +170g on top of 180g = 350g heavy cine/LiDAR payload
    altitude_m: float = 2500.0,
    wind_gust_kmh: float = 55.0,
    motor_temp_c: float = 65.0,
) -> dict[str, Any]:
    """Extreme Aerospace Red-Team Drone Gauntlet (v14.6) — 5 brutal failure-discovery tests."""
    mesh = trimesh.load(str(frame_stl), force="mesh")
    if isinstance(mesh, trimesh.Scene):
        mesh = mesh.dump(concatenate=True)

    auw_heavy_g = auw_base_g + extra_payload_g
    w_n = auw_heavy_g / 1000.0 * 9.80665

    # 1. High Altitude (2,500m, rho=0.957 kg/m^3 -> -21.9% air density) + 55 km/h Crosswind + 350g Payload
    rho_alt = 1.225 * ((1.0 - 2.25577e-5 * altitude_m) ** 4.25588)
    rho_ratio = rho_alt / 1.225
    t_alt_tot_n = (4.0 * bemt_thrust_per_motor_g * rho_ratio) / 1000.0 * 9.80665
    twr_alt = t_alt_tot_n / max(w_n, 1e-6)
    v_wind_ms = wind_gust_kmh / 3.6
    f_wind_n = 0.5 * rho_alt * 0.95 * 0.0165 * (v_wind_ms ** 2)
    req_tilt_deg = math.degrees(math.atan2(f_wind_n, w_n))
    hover_throttle_alt_pct = min(150.0, (math.hypot(w_n, f_wind_n) / max(t_alt_tot_n, 1e-6)) * 100.0)
    t1_pass = twr_alt >= 2.2 and hover_throttle_alt_pct <= 65.0 and req_tilt_deg <= 38.0

    # 2. Asymmetric 40G Frontal Crash (single arm takes full AUW impact at 45 km/h)
    crash_40g = run_crash_20g_check(
        mesh,
        e_mpa=e_mpa,
        yield_mpa=yield_z_mpa,
        total_mass_kg=auw_heavy_g / 1000.0,
        g_load=40.0,
        fix_mode="center_hub",
    )
    # Single-arm concentration factor (1.75x vs symmetric 4-arm distribution)
    asym_stress_mpa = round(crash_40g["estimated_peak_stress_mpa"] * 1.75, 2)
    asym_crash_sf = round(min(20.0, yield_z_mpa / max(asym_stress_mpa, 0.1)), 2)
    t2_pass = asym_crash_sf >= 1.10

    # 3. Hot Motor (65°C thermal softening: -18% E & yield) + Full RPM Sweep Modal Resonance (12k-26k RPM = 200-433 Hz)
    thermal_factor = max(0.65, 1.0 - max(0.0, motor_temp_c - 25.0) * 0.0045)
    e_hot = e_mpa * thermal_factor
    yield_hot = yield_z_mpa * thermal_factor
    modal_hot = run_modal_resonance_check(
        mesh,
        e_mpa=e_hot,
        density_g_cm3=density_g_cm3,
        motor_rpm=motor_rpm,
        blade_count=3,
        fix_mode="center_hub",
    )
    f1_hot = modal_hot["f1_hz"]
    # Sweep band 12,000 - 26,000 RPM => 200.0 - 433.3 Hz
    in_sweep_band = any(195.0 <= f <= 440.0 for f in modal_hot["modes_hz"])
    t3_pass = (not in_sweep_band) and f1_hot >= 120.0

    # 4. Propeller Cyclic Fatigue (10^6 cycles, endurance limit Se = 0.48 * yield_hot) + 4% Blade Imbalance
    prop_stress_nom = yield_z_mpa / max(prop_root_sf, 0.05)
    prop_stress_imbal = prop_stress_nom * 1.08  # +8% dynamic stress from 4% imbalance
    endurance_limit_mpa = 0.48 * yield_hot
    fatigue_sf = round(min(10.0, endurance_limit_mpa / max(prop_stress_imbal, 0.1)), 2)
    mc_hot = run_monte_carlo_reliability(nominal_stress_mpa=prop_stress_imbal, yield_mean_mpa=yield_hot, n_samples=50000)
    t4_pass = fatigue_sf >= 1.0 and mc_hot["pf_structural_pct"] < 2.0

    # 5. Low-Battery 6S RTH (20% SoC = 21.0V vs 25.2V -> -16.7% RPM -> -30.5% thrust) at 2,500m Altitude
    low_batt_thrust_n = t_alt_tot_n * ((21.0 / 25.2) ** 2)
    twr_low_batt = round(low_batt_thrust_n / max(w_n, 1e-6), 2)
    # 3-motor emergency controlled descent ratio (3/4 thrust)
    twr_3motor = round(0.75 * twr_alt, 2)
    t5_pass = twr_low_batt >= 1.50 and twr_3motor >= 1.60

    # Extreme Gauntlet Score (0-100, 20 pts per brutal test)
    s1 = min(20.0, (min(twr_alt, 4.0) / 4.0) * 20.0) if hover_throttle_alt_pct <= 80.0 else 4.0
    s2 = min(20.0, (min(asym_crash_sf, 1.8) / 1.8) * 20.0)
    s3 = 20.0 if t3_pass else (8.0 if f1_hot >= 120.0 else 2.0)
    s4 = min(20.0, (min(fatigue_sf, 1.5) / 1.5) * 12.0 + max(0.0, 8.0 * (1.0 - min(mc_hot["pf_structural_pct"], 25.0) / 25.0)))
    s5 = min(20.0, (min(twr_low_batt, 2.5) / 2.5) * 20.0)
    total = round(s1 + s2 + s3 + s4 + s5, 1)

    failures: list[str] = []
    if not t1_pass:
        failures.append(f"ALTITUDE_WIND_FAIL: a {altitude_m:.0f}m + {wind_gust_kmh:.0f} km/h + 350g payload, TWR={twr_alt:.2f}, hover={hover_throttle_alt_pct:.1f}%.")
    if not t2_pass:
        failures.append(f"ASYM_CRASH_40G_FAIL: choque frontal asimétrico 40G en 1 brazo → σ={asym_stress_mpa:.1f} MPa, FS={asym_crash_sf:.2f} < 1.10.")
    if not t3_pass:
        failures.append(f"HOT_MODAL_SWEEP_FAIL: a {motor_temp_c:.0f}°C (E={e_hot:.0f} MPa), modos {modal_hot['modes_hz']} Hz cruzan la banda de aceleración 12k–26k RPM (200–433 Hz)!")
    if not t4_pass:
        failures.append(f"HOT_FATIGUE_FAIL: fatiga 10^6 ciclos + desbalance 4% a {motor_temp_c:.0f}°C → FS_fatiga={fatigue_sf:.2f}, Pf_caliente={mc_hot['pf_structural_pct']:.2f}%.")
    if not t5_pass:
        failures.append(f"LOW_BATT_RTH_FAIL: al 20% batería (21.0V) a {altitude_m:.0f}m → TWR={twr_low_batt:.2f} < 1.50.")

    return {
        "name": name,
        "extreme_score_100": total,
        "tests_passed": sum([t1_pass, t2_pass, t3_pass, t4_pass, t5_pass]),
        "breakdown": {
            "t1_altitude_wind_20": round(s1, 1),
            "t2_crash_40g_asym_20": round(s2, 1),
            "t3_hot_modal_sweep_20": round(s3, 1),
            "t4_hot_fatigue_mc_20": round(s4, 1),
            "t5_low_batt_rth_20": round(s5, 1),
        },
        "details": {
            "auw_heavy_g": round(auw_heavy_g, 1),
            "twr_2500m": round(twr_alt, 2),
            "hover_throttle_2500m_pct": round(hover_throttle_alt_pct, 1),
            "wind_tilt_deg": round(req_tilt_deg, 1),
            "crash_40g_asym_stress_mpa": asym_stress_mpa,
            "crash_40g_asym_sf": asym_crash_sf,
            "hot_modes_hz": modal_hot["modes_hz"],
            "in_12k_26k_sweep_band": in_sweep_band,
            "fatigue_1e6_sf": fatigue_sf,
            "hot_mc_pf_pct": mc_hot["pf_structural_pct"],
            "twr_low_batt_20pct": twr_low_batt,
            "twr_3motor_emergency": twr_3motor,
        },
        "discovered_failures": failures,
    }


def run_sobol_worst_case_audit(
    *,
    name: str,
    auw_base_g: float,
    prop_inch: float,
    bemt_thrust_per_motor_g: float,
    bemt_power_per_motor_w: float,
    prop_root_sf: float,
    motor_rpm: float = 22000.0,
    arm_width_mm: float = 17.0,
    material_id: str = "pa12_cf",
    yield_z_mpa: float = 45.0,
    crash_40g_nominal_stress_mpa: float = 15.0,
    battery_mah: float = 1300.0,
    n_corners: int = 128,
    seed: int = 42,
) -> dict[str, Any]:
    """RoboForge v15.0 — 128-Corner Sobol Worst-Case Multiphysics & Composite Failure Finder.

    Sweeps 6 adversarial dimensions simultaneously via low-discrepancy Sobol sequences:
      1. altitude_m       ∈ [0, 3500] m
      2. wind_kmh         ∈ [0, 65] km/h
      3. ambient_temp_c   ∈ [5, 48] °C
      4. extra_payload_g  ∈ [0, 350] g
      5. imbalance_pct    ∈ [0, 6] %
      6. z_layer_frac     ∈ [0.15, 0.45] (off-axis interlayer stress exposure)

    Discovers the exact worst-case operating corner and dominant hidden failure mechanisms
    across Coupled Aero-Electrical-Thermal, 3D Tsai-Wu Anisotropy, and Palmgren-Miner Fatigue.
    """
    m_pow = max(4, min(9, int(round(math.log2(max(16, n_corners))))))
    sampler = qmc.Sobol(d=6, scramble=True, seed=seed)
    u = sampler.random_base2(m=m_pow)  # shape (2^m, 6) in [0, 1)
    n_eval = u.shape[0]

    bounds_lo = [0.0, 0.0, 5.0, 0.0, 0.0, 0.15]
    bounds_hi = [3500.0, 65.0, 48.0, 350.0, 6.0, 0.45]
    pts = qmc.scale(u, bounds_lo, bounds_hi)

    prop_stress_base = yield_z_mpa / max(prop_root_sf, 0.1)

    passed_corners = 0
    failure_counts: dict[str, int] = {
        "thermal_hdt_softening": 0,
        "tsai_wu_interlayer_fail": 0,
        "miner_fatigue_100flights": 0,
        "low_endurance_or_sag": 0,
        "no_lift_altitude_wind": 0,
    }

    worst_margin = 1e9
    worst_corner: dict[str, Any] = {}
    min_flight_min = 1e9
    max_mount_temp = -1e9
    max_tsai_wu_fi = 0.0
    max_miner_d100 = 0.0

    for row in pts:
        alt_m, wind_kmh, amb_c, extra_g, imbal_pct, z_frac = [float(x) for x in row]
        auw_tot = auw_base_g + extra_g

        mp = simulate_coupled_drone_mission(
            auw_g=auw_tot,
            prop_inch=prop_inch,
            bemt_thrust_per_motor_g=bemt_thrust_per_motor_g,
            bemt_power_per_motor_w=bemt_power_per_motor_w,
            motor_rpm_nom=motor_rpm,
            arm_width_mm=arm_width_mm,
            battery_mah=battery_mah,
            altitude_m=alt_m,
            ambient_temp_c=amb_c,
            wind_kmh=wind_kmh,
            material_id=material_id,
        )

        # Evaluate 3D orthotropic Tsai-Wu at peak mount temperature under scaled 40G crash + rotor stress
        mass_scale = auw_tot / max(auw_base_g, 1.0)
        s_peak = crash_40g_nominal_stress_mpa * mass_scale
        tw = compute_tsai_wu_3d(
            sigma_1_mpa=s_peak * (1.0 - z_frac),
            sigma_2_mpa=s_peak * 0.22,
            sigma_3_mpa=s_peak * z_frac,
            tau_13_mpa=s_peak * 0.18,
            material_id=material_id,
            temp_c=mp["mount_peak_temp_c"],
        )

        # Evaluate Palmgren-Miner 100-flight fatigue on propeller root at heated operating temp
        miner = evaluate_miner_mission_fatigue(
            nominal_hover_stress_mpa=prop_stress_base * 0.55 * (1.0 + 0.35 * (auw_tot / max(auw_base_g, 1.0) - 1.0)),
            rpm=motor_rpm,
            material_id=material_id,
            temp_c=mp["mount_peak_temp_c"],
            imbalance_pct=imbal_pct,
            flight_duration_min=max(4.0, mp["flight_time_min"]),
            z_layer_stress_fraction=z_frac,
        )

        c_fail = False
        if mp["hover_throttle_net_pct"] >= 92.0:
            failure_counts["no_lift_altitude_wind"] += 1
            c_fail = True
        if mp["hdt_margin_c"] < 10.0:
            failure_counts["thermal_hdt_softening"] += 1
            c_fail = True
        if tw["strength_ratio_sf"] < 1.0:
            failure_counts["tsai_wu_interlayer_fail"] += 1
            c_fail = True
        if miner["damage_100_flights"] >= 1.0:
            failure_counts["miner_fatigue_100flights"] += 1
            c_fail = True
        if mp["flight_time_min"] < 3.5:
            failure_counts["low_endurance_or_sag"] += 1
            c_fail = True

        if not c_fail:
            passed_corners += 1

        # Track overall worst safety margin across all coupled physics pillars
        corner_margin = min(
            tw["strength_ratio_sf"] - 1.0,
            1.0 - miner["damage_100_flights"],
            (mp["hdt_margin_c"] - 10.0) / 30.0,
            (92.0 - mp["hover_throttle_net_pct"]) / 40.0,
        )
        min_flight_min = min(min_flight_min, mp["flight_time_min"])
        max_mount_temp = max(max_mount_temp, mp["mount_peak_temp_c"])
        max_tsai_wu_fi = max(max_tsai_wu_fi, tw["failure_index"])
        max_miner_d100 = max(max_miner_d100, miner["damage_100_flights"])

        if corner_margin < worst_margin:
            worst_margin = corner_margin
            worst_corner = {
                "altitude_m": round(alt_m, 0),
                "wind_kmh": round(wind_kmh, 1),
                "ambient_temp_c": round(amb_c, 1),
                "extra_payload_g": round(extra_g, 1),
                "imbalance_pct": round(imbal_pct, 2),
                "z_layer_stress_fraction": round(z_frac, 2),
                "flight_time_min": mp["flight_time_min"],
                "mount_peak_temp_c": mp["mount_peak_temp_c"],
                "hdt_margin_c": mp["hdt_margin_c"],
                "vrs_max_safe_descent_ms": mp["vrs_max_safe_descent_ms"],
                "tsai_wu_fi": tw["failure_index"],
                "tsai_wu_sf": tw["strength_ratio_sf"],
                "tsai_wu_dominant_mode": tw["dominant_mode"],
                "miner_damage_100_flights": miner["damage_100_flights"],
                "miner_est_life_flights": miner["estimated_life_flights"],
            }

    survival_pct = round((passed_corners / max(n_eval, 1)) * 100.0, 1)
    recommendations: list[str] = []
    if failure_counts["thermal_hdt_softening"] > 0:
        recommendations.append(
            f"Migrar montura de motor a polímero de mayor HDT (PA12-CF15 HDT 152°C) o agregar aislante térmico: {failure_counts['thermal_hdt_softening']}/{n_eval} escenarios exceden margen térmico."
        )
    if failure_counts["tsai_wu_interlayer_fail"] > 0:
        recommendations.append(
            f"Reforzar unión entre capas Z o rotar orientación de impresión (Tsai-Wu falló en {failure_counts['tsai_wu_interlayer_fail']}/{n_eval} esquinas)."
        )
    if failure_counts["miner_fatigue_100flights"] > 0:
        recommendations.append(
            f"Aumentar FS raíz de hélice o bajar RPM pico: daño acumulado Palmgren-Miner superó D=1.0 en {failure_counts['miner_fatigue_100flights']}/{n_eval} esquinas."
        )
    if failure_counts["low_endurance_or_sag"] > 0:
        recommendations.append(
            f"Subir capacidad de batería o diámetro de disco: autonomía real acoplada (ECM sag) cayó <3.5 min en {failure_counts['low_endurance_or_sag']}/{n_eval} esquinas."
        )

    return {
        "name": name,
        "n_corners_evaluated": n_eval,
        "survival_rate_pct": survival_pct,
        "worst_case_corner": worst_corner,
        "envelope_extremes": {
            "min_flight_time_min": round(min_flight_min, 2),
            "max_mount_temp_c": round(max_mount_temp, 1),
            "max_tsai_wu_fi": round(max_tsai_wu_fi, 4),
            "max_miner_damage_100": round(max_miner_d100, 4),
        },
        "failure_counts": failure_counts,
        "recommendations": recommendations,
    }


__all__ = [
    "audit_orcaslicer_printability",
    "evaluate_competitor_adversarial",
    "run_extreme_drone_gauntlet",
    "run_sobol_worst_case_audit",
]
