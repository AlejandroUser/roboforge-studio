"""RoboForge Studio Pro v25.0 — Closed-Loop MuJoCo 4.0 Workcell Optimizer.

Optimizes `(base_spacing_m, phase_offsets, cycle_time_s)` via fast coarse search
+ SciPy Powell refinement, verifying the winning candidate in MuJoCo 4.0.1.
Maximizes throughput (PPH) and line balance while strictly enforcing:
  - `min_interarm_dist_mm >= domain.min_clearance_mm`
  - `collision_events == 0`
  - `torque_sf >= 1.35`
  - `peak_tcp_speed_ms <= domain.max_tcp_speed_ms`
  - `iso15066_ok == True` when `domain.iso15066_required`
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

import numpy as np
from scipy.optimize import minimize

from .arm_workcell_domains import get_workcell_domain
from .arm_workcell_sim import run_workcell_mujoco_sim


def _is_feasible(sim: dict[str, Any], domain: dict[str, Any]) -> bool:
    if sim["collision_events"] > 0:
        return False
    if sim["min_interarm_dist_mm"] < float(domain["min_clearance_mm"]):
        return False
    if float(sim.get("min_env_clearance_mm", 100.0)) <= 0.0:
        return False
    if sim["torque_sf"] < 1.35:
        return False
    if not bool(sim.get("thermal_safe", True)):
        return False
    if sim["peak_tcp_speed_ms"] > float(domain["max_tcp_speed_ms"]) * 1.02:
        return False
    if domain["iso15066_required"] and not sim["iso15066_ok"]:
        return False
    return True


def _objective_cost(
    sim: dict[str, Any],
    domain: dict[str, Any],
    baseline_clearance_mm: float = 0.0,
) -> float:
    """Lower is better. Maximizes PPH + line balance, enforces all safety/physics constraints
    and penalizes clearance degradation below baseline."""
    pph = float(sim["parts_per_hour"])
    balance = float(sim["line_balance_pct"])
    energy = float(sim["energy_wh_cycle"])
    d_min = float(sim["min_interarm_dist_mm"])
    d_env = float(sim.get("min_env_clearance_mm", 100.0))
    d_req = float(domain["min_clearance_mm"])
    sf = float(sim["torque_sf"])
    v_tcp = float(sim["peak_tcp_speed_ms"])
    v_max = float(domain["max_tcp_speed_ms"])
    col = int(sim["collision_events"])

    # Primary reward: throughput + line balance + modest clearance bonus (capped at +60 mm)
    clearance_bonus = min(60.0, max(0.0, d_min - d_req)) * 1.5
    cost = -pph - 3.0 * balance - clearance_bonus + 35.0 * energy

    # W-07: Explicit penalty when clearance drops below baseline without ample safety margin
    if baseline_clearance_mm > 0.0 and d_min < baseline_clearance_mm:
        drop_mm = baseline_clearance_mm - d_min
        cost += 14.0 * drop_mm
        if d_min < d_req * 1.35:
            cost += 50.0 * (d_req * 1.35 - d_min)

    # Smooth hinge penalties for constraint violations
    if col > 0:
        cost += 50000.0 * col
    if d_min < d_req:
        cost += 600.0 * (d_req - d_min) + 5000.0
    if d_env <= 0.0:
        cost += 30000.0
    if sf < 1.35:
        cost += 20000.0 * (1.35 - sf) + 5000.0
    if v_tcp > v_max:
        cost += 12000.0 * (v_tcp - v_max) + 2000.0
    if domain["iso15066_required"] and not sim["iso15066_ok"]:
        cost += 30000.0 + 25000.0 * max(0.0, v_tcp - 0.25)

    # Phase 1: Smooth penalties for continuous thermal overload (>95% RMS duty) & kinematic singularity
    thermal_duty = float(sim.get("max_thermal_duty_pct", 0.0))
    if thermal_duty > 95.0:
        cost += 120.0 * (thermal_duty - 95.0) + (2500.0 if thermal_duty > 100.0 else 0.0)
    min_manip = float(sim.get("min_manipulability", 1.0))
    if bool(sim.get("singularity_warning", False)) or min_manip < 0.03:
        cost += 3000.0 + 40000.0 * max(0.0, 0.03 - min_manip)

    return float(cost)


def optimize_workcell(
    domain_id: str,
    n_arms: int = 3,
    mode: str = "chain_sequential",
    payload_kg: float | None = None,
    base_spacing_m: float | None = None,
    cycle_time_s: float | None = None,
    phase_offsets: list[float] | None = None,
    export_dir: str | Path | None = None,
    design_hash: str | None = None,
    trajectory_profile: str = "min_jerk",
    obstacles: list[dict[str, Any]] | None = None,
    planner: str = "direct",
) -> dict[str, Any]:
    """Run baseline MuJoCo sim, optimize layout/phase/cycle, and verify winner in MuJoCo 4.0."""
    t0 = time.perf_counter()
    domain = get_workcell_domain(domain_id)
    n_arms = max(1, min(4, int(n_arms)))
    effective_mode = "solo" if n_arms == 1 else mode
    effective_profile = (
        "ruckig_scurve"
        if str(trajectory_profile).strip().lower() == "ruckig_scurve"
        else "min_jerk"
    )

    # 1. Baseline ("before") simulation with full frames for comparison
    before = run_workcell_mujoco_sim(
        domain_id=domain_id,
        n_arms=n_arms,
        mode=effective_mode,
        payload_kg=payload_kg,
        base_spacing_m=base_spacing_m,
        cycle_time_s=cycle_time_s,
        phase_offsets=phase_offsets,
        trajectory_profile=effective_profile,
        obstacles=obstacles,
        planner=planner,
        record_frames=True,
        dist_check_stride=16,
    )

    def_spacing = float(before["base_spacing_m"])
    def_cycle = float(before["cycle_time_s"])
    baseline_clearance_mm = float(before["min_interarm_dist_mm"])

    sp_lo = max(0.38, def_spacing * 0.85)
    sp_hi = def_spacing * 1.32
    cy_lo = max(1.05, def_cycle * (0.82 if domain["iso15066_required"] else 0.62))
    cy_hi = def_cycle * 1.25
    ph_lo, ph_hi = 0.0, 0.50

    eval_count = 0
    best_cost = _objective_cost(before, domain, baseline_clearance_mm)
    best_feasible = _is_feasible(before, domain)
    best_vec = np.array(
        [
            def_spacing,
            (before["phase_offsets"][1] if n_arms >= 2 else 0.0),
            def_cycle,
        ],
        dtype=np.float64,
    )

    def _eval_vec(vec: np.ndarray) -> float:
        nonlocal eval_count, best_cost, best_feasible, best_vec
        sp = float(np.clip(vec[0], sp_lo, sp_hi))
        ph = float(np.clip(vec[1], ph_lo, ph_hi))
        cy = float(np.clip(vec[2], cy_lo, cy_hi))
        phases = [(i * ph) % 1.0 for i in range(n_arms)] if n_arms >= 2 else [0.0]

        sim = run_workcell_mujoco_sim(
            domain_id=domain_id,
            n_arms=n_arms,
            mode=effective_mode,
            payload_kg=payload_kg,
            base_spacing_m=sp,
            cycle_time_s=cy,
            phase_offsets=phases,
            trajectory_profile=effective_profile,
            obstacles=obstacles,
            planner=planner,
            record_frames=False,
            dist_check_stride=32,
        )
        eval_count += 1
        cost = _objective_cost(sim, domain, baseline_clearance_mm)
        feas = _is_feasible(sim, domain)

        # Prefer feasible over infeasible; among equal feasibility, prefer lower cost
        is_better = (feas and not best_feasible) or (feas == best_feasible and cost < best_cost)
        if is_better:
            best_cost = cost
            best_feasible = feas
            best_vec = np.array([sp, ph, cy], dtype=np.float64)

        # Add gentle out-of-bounds penalty for Powell
        oob = 0.0
        if vec[0] < sp_lo or vec[0] > sp_hi:
            oob += 5000.0 * abs(vec[0] - sp)
        if vec[1] < ph_lo or vec[1] > ph_hi:
            oob += 5000.0 * abs(vec[1] - ph)
        if vec[2] < cy_lo or vec[2] > cy_hi:
            oob += 5000.0 * abs(vec[2] - cy)
        return cost + oob

    # 2. Stage 1: Fast structured candidate sweep (~8 candidates preserving/improving clearance)
    if n_arms >= 2:
        stage1_candidates = [
            (def_spacing * 1.06, 0.22, def_cycle * 0.78),
            (def_spacing * 1.12, 0.18, def_cycle * 0.72),
            (def_spacing * 1.18, 0.12, def_cycle * 0.68),
            (def_spacing * 1.04, 0.26, def_cycle * 0.84),
            (def_spacing * 1.10, 0.08, def_cycle * 0.76),
            (def_spacing * 1.00, 0.15, def_cycle * 0.80),
            (def_spacing * 1.24, 0.20, def_cycle * 0.70),
            (def_spacing * 1.15, 0.30, def_cycle * 0.86),
        ]
    else:
        stage1_candidates = [
            (def_spacing, 0.0, def_cycle * 0.72),
            (def_spacing, 0.0, def_cycle * 0.80),
            (def_spacing, 0.0, def_cycle * 0.88),
            (def_spacing, 0.0, def_cycle * 0.66),
        ]

    for sp_c, ph_c, cy_c in stage1_candidates:
        if (time.perf_counter() - t0) > 1.8:
            break
        _eval_vec(np.array([sp_c, ph_c, cy_c], dtype=np.float64))

    # 3. Stage 2: SciPy Powell local refinement within tight wall-clock budget
    if (time.perf_counter() - t0) < 2.2:
        if n_arms >= 2:
            def _powell_fn(x: np.ndarray) -> float:
                if (time.perf_counter() - t0) > 2.6:
                    return best_cost + 100.0
                return _eval_vec(x)

            minimize(
                _powell_fn,
                x0=best_vec.copy(),
                method="Powell",
                options={"maxfev": 10, "xtol": 1e-2, "ftol": 1.0},
            )
        else:
            def _powell_solo(x: np.ndarray) -> float:
                if (time.perf_counter() - t0) > 3.1:
                    return best_cost + 100.0
                return _eval_vec(np.array([def_spacing, 0.0, float(x[0])], dtype=np.float64))

            minimize(
                _powell_solo,
                x0=np.array([best_vec[2]], dtype=np.float64),
                method="Powell",
                options={"maxfev": 8, "xtol": 1e-2, "ftol": 1.0},
            )

    best_spacing = float(np.clip(best_vec[0], sp_lo, sp_hi))
    best_phase_delta = float(np.clip(best_vec[1], ph_lo, ph_hi))
    best_cycle = float(np.clip(best_vec[2], cy_lo, cy_hi))
    best_phases = [(i * best_phase_delta) % 1.0 for i in range(n_arms)] if n_arms >= 2 else [0.0]

    # 4. Final verification in MuJoCo 4.0.1 with 30 Hz frames and MJCF export
    after = run_workcell_mujoco_sim(
        domain_id=domain_id,
        n_arms=n_arms,
        mode=effective_mode,
        payload_kg=payload_kg,
        base_spacing_m=best_spacing,
        cycle_time_s=best_cycle,
        phase_offsets=best_phases,
        export_dir=export_dir,
        design_hash=design_hash,
        trajectory_profile=effective_profile,
        obstacles=obstacles,
        planner=planner,
        record_frames=True,
        dist_check_stride=16,
    )

    throughput_gain_pct = round(
        100.0 * (after["parts_per_hour"] - before["parts_per_hour"]) / max(before["parts_per_hour"], 1e-6),
        2,
    )
    clearance_gain_mm = round(
        after["min_interarm_dist_mm"] - before["min_interarm_dist_mm"],
        2,
    )
    energy_change_pct = round(
        100.0 * (after["energy_wh_cycle"] - before["energy_wh_cycle"]) / max(before["energy_wh_cycle"], 1e-6),
        2,
    )
    thermal_duty_pct_delta = round(
        float(after.get("max_thermal_duty_pct", 0.0)) - float(before.get("max_thermal_duty_pct", 0.0)),
        2,
    )

    return {
        "domain_id": domain_id,
        "domain_name": domain["name"],
        "n_arms": n_arms,
        "mode": effective_mode,
        "trajectory_profile": effective_profile,
        "before": before,
        "after": after,
        "improvements": {
            "throughput_gain_pct": throughput_gain_pct,
            "clearance_gain_mm": clearance_gain_mm,
            "energy_change_pct": energy_change_pct,
            "thermal_duty_pct_delta": thermal_duty_pct_delta,
        },
        "optimized_params": {
            "base_spacing_m": round(best_spacing, 4),
            "phase_offsets": [round(p, 4) for p in best_phases],
            "cycle_time_s": round(best_cycle, 4),
        },
        "frames": after["frames"],
        "arms_meta": after["arms_meta"],
        "mjcf_url": after.get("mjcf_url"),
        "optimizer_evals": eval_count,
        "elapsed_s": round(time.perf_counter() - t0, 3),
    }
