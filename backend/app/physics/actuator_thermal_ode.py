"""RoboForge Studio Pro v26.2 — 2-Node LPTN Actuator Thermal ODE Solver.

Models coupled copper-winding (T_w) and motor-housing (T_h) temperatures over a
continuous 10-minute industrial shift (duration_s = 600.0 s) using SciPy's stiff
implicit Radau integrator (`scipy.integrate.solve_ivp(..., method="Radau")`):

    R_cu(T_w) = R_25 * (1 + alpha_cu * (T_w - 25.0)),   alpha_cu = 0.00393 / K
    P_cu(T_w) = I_rms^2 * R_cu(T_w) = (tau_rms / K_m)^2 * (1 + alpha_cu * (T_w - 25.0))
    dT_w / dt = (P_cu(T_w) + P_core - (T_w - T_h) / R_wh) / C_w
    dT_h / dt = ((T_w - T_h) / R_wh - (T_h - T_a) / R_ha) / C_h

Detects analytical thermal runaway when:
    I_rms^2 * R_25 * alpha_cu >= 1.0 / (R_wh + R_ha)
and classifies insulation thermal margins against IEC 60085 Class F (130 °C)
and Class H (155 °C) limits.
"""

from __future__ import annotations

import math
from typing import Any, Sequence

import numpy as np
from scipy.integrate import solve_ivp

ALPHA_CU = 0.00393  # Copper temperature coefficient of resistance [1/K] at 25 °C
DEFAULT_AMBIENT_C = 25.0
DEFAULT_DURATION_S = 600.0
LIMIT_WARNING_C = 110.0
LIMIT_CLASS_F_C = 130.0
LIMIT_CLASS_H_C = 155.0
TEMP_CAP_C = 600.0  # Numerical cap during extreme thermal runaway


def classify_thermal_status(temp_c: float, thermal_runaway: bool = False) -> str:
    """Classify winding temperature against IEC 60085 Class F (130 °C) / Class H (155 °C)."""
    if thermal_runaway or temp_c >= LIMIT_CLASS_H_C:
        return "FAULT"
    if temp_c >= LIMIT_CLASS_F_C:
        return "DERATING"
    if temp_c >= LIMIT_WARNING_C:
        return "WARNING"
    return "OK"


def calibrate_actuator_thermal_params(tau_peak_limit_nm: float) -> dict[str, float]:
    """Derive realistic 2-node LPTN thermal parameters from joint peak torque rating.

    Scales smoothly across cobot wrists (12-30 Nm), medium industrial joints
    (100-180 Nm), and heavy payload joints (200-500+ Nm) such that:
      - At 65% continuous rated torque, T_w(600s) settles safely in ~75..100 °C.
      - At 100..130% overload, T_w(600s) crosses Class F (130 °C) & Class H (155 °C).
    """
    tau_pk = max(float(tau_peak_limit_nm), 5.0)
    scale = tau_pk / 100.0  # Dimensionless size relative to a 100 Nm joint

    # Thermal resistances scale down with housing/stator surface area (~ scale^-0.55)
    r_scale = scale ** (-0.55)
    R_wh = 0.45 * r_scale  # Winding-to-housing thermal resistance [K/W]
    R_ha = 0.95 * r_scale  # Housing-to-ambient thermal resistance [K/W]
    R_tot = R_wh + R_ha

    # Thermal capacitances scale up with copper & housing mass (~ scale^0.65)
    # Yielding tau_w = R_wh * C_w ~ 55..85 s and tau_h = R_ha * C_h ~ 260..400 s
    c_scale = scale ** 0.65
    C_w = 150.0 * c_scale  # Winding thermal capacitance [J/K]
    C_h = 340.0 * c_scale  # Housing thermal capacitance [J/K]

    # Motor constant K_m = K_t / sqrt(R_25) [Nm / sqrt(W)] calibrated so that
    # at 65% continuous torque (tau_cont), cold copper loss * R_tot = 55 K
    # -> steady state ~ 95..102 °C, T_w(600s) ~ 86..96 °C.
    tau_cont = 0.65 * tau_pk
    K_m = tau_cont * math.sqrt(R_tot / 55.0)

    # Representative 3-phase phase-to-phase resistance & torque constant consistent with K_m
    R_25 = max(0.05, 0.85 * (scale ** (-0.45)))
    K_t = K_m * math.sqrt(R_25)

    return {
        "R_wh": R_wh,
        "R_ha": R_ha,
        "R_tot": R_tot,
        "C_w": C_w,
        "C_h": C_h,
        "K_m": K_m,
        "R_25": R_25,
        "K_t": K_t,
    }


def simulate_arm_thermal_600s(
    tau_rms_nm: Sequence[float] | np.ndarray,
    tau_peak_limits_nm: Sequence[float] | np.ndarray,
    omega_rms_rad_s: Sequence[float] | np.ndarray | None = None,
    *,
    duration_s: float = DEFAULT_DURATION_S,
    ambient_c: float = DEFAULT_AMBIENT_C,
    n_curve_points: int = 12,
) -> dict[str, Any]:
    """Integrate the coupled 2-node LPTN thermal ODE for all joints of an arm.

    Parameters
    ----------
    tau_rms_nm:
        Per-joint motor-side RMS torque [Nm] (length N, typically 6).
    tau_peak_limits_nm:
        Per-joint peak torque limit [Nm] (length N).
    omega_rms_rad_s:
        Optional per-joint RMS angular speed [rad/s] for core iron loss estimation.
    duration_s:
        Continuous shift duration [s] (default 600.0 s = 10 min).
    ambient_c:
        Ambient air temperature [°C] (default 25.0 °C).
    n_curve_points:
        Number of samples in `temp_curve_s` / `temp_curve_c` (default 12).
    """
    tau_rms = np.asarray(tau_rms_nm, dtype=np.float64).ravel()
    tau_lims = np.asarray(tau_peak_limits_nm, dtype=np.float64).ravel()
    n_j = int(len(tau_rms))
    if n_j == 0 or len(tau_lims) != n_j:
        raise ValueError("tau_rms_nm and tau_peak_limits_nm must be non-empty and have equal length.")

    if omega_rms_rad_s is not None:
        omega_rms = np.abs(np.asarray(omega_rms_rad_s, dtype=np.float64).ravel())
        if len(omega_rms) != n_j:
            raise ValueError("omega_rms_rad_s must match length of tau_rms_nm.")
    else:
        omega_rms = np.zeros(n_j, dtype=np.float64)

    dur = max(1.0, float(duration_s))
    T_a = float(ambient_c)
    n_pts = max(2, int(n_curve_points))
    t_eval = np.linspace(0.0, dur, n_pts, dtype=np.float64)

    R_wh = np.empty(n_j, dtype=np.float64)
    R_ha = np.empty(n_j, dtype=np.float64)
    R_tot = np.empty(n_j, dtype=np.float64)
    C_w = np.empty(n_j, dtype=np.float64)
    C_h = np.empty(n_j, dtype=np.float64)
    P_cu_25 = np.empty(n_j, dtype=np.float64)
    P_core = np.empty(n_j, dtype=np.float64)
    steady_state: list[float | None] = []
    runaway_flags: list[bool] = []

    for j in range(n_j):
        p = calibrate_actuator_thermal_params(float(tau_lims[j]))
        R_wh[j] = p["R_wh"]
        R_ha[j] = p["R_ha"]
        R_tot[j] = p["R_tot"]
        C_w[j] = p["C_w"]
        C_h[j] = p["C_h"]

        # P_cu_25 = I_rms^2 * R_25 = (tau_rms / K_m)^2
        i_rms = abs(float(tau_rms[j])) / p["K_t"]
        p_cu25 = (i_rms * i_rms) * p["R_25"]
        P_cu_25[j] = p_cu25

        # Core iron losses (hysteresis + eddy current) scaled by motor rated loss & RMS speed
        p_rated_loss = 55.0 / p["R_tot"]
        w = float(omega_rms[j])
        P_core[j] = p_rated_loss * (0.04 * w + 0.012 * w * w)

        # Analytical thermal runaway criterion: I_rms^2 * R_25 * alpha_cu >= 1 / (R_wh + R_ha)
        g_j = p_cu25 * ALPHA_CU
        inv_r_tot = 1.0 / p["R_tot"]
        if g_j >= inv_r_tot - 1e-12:
            runaway_flags.append(True)
            steady_state.append(None)
        else:
            runaway_flags.append(False)
            p_0 = p_cu25 * (1.0 + ALPHA_CU * (T_a - 25.0)) + P_core[j]
            delta_t_inf = (p["R_tot"] * p_0) / (1.0 - p["R_tot"] * g_j)
            t_inf = T_a + delta_t_inf
            steady_state.append(round(float(min(t_inf, 999.9)), 1))

    # Vectorized 2*N linear-in-state ODE: y = [T_w(0..N-1), T_h(0..N-1)]
    inv_R_wh = 1.0 / R_wh
    inv_R_ha = 1.0 / R_ha
    inv_C_w = 1.0 / C_w
    inv_C_h = 1.0 / C_h

    # Precompute constant Jacobian matrix J (2N x 2N) for ultra-fast Radau convergence
    J_mat = np.zeros((2 * n_j, 2 * n_j), dtype=np.float64)
    idx = np.arange(n_j)
    J_mat[idx, idx] = (P_cu_25 * ALPHA_CU - inv_R_wh) * inv_C_w
    J_mat[idx, n_j + idx] = inv_R_wh * inv_C_w
    J_mat[n_j + idx, idx] = inv_R_wh * inv_C_h
    J_mat[n_j + idx, n_j + idx] = -(inv_R_wh + inv_R_ha) * inv_C_h

    def _rhs(_t: float, y: np.ndarray) -> np.ndarray:
        T_w = y[:n_j]
        T_h = y[n_j:]
        P_cu = P_cu_25 * (1.0 + ALPHA_CU * (T_w - 25.0))
        q_wh = (T_w - T_h) * inv_R_wh
        q_ha = (T_h - T_a) * inv_R_ha
        dT_w = (P_cu + P_core - q_wh) * inv_C_w
        dT_h = (q_wh - q_ha) * inv_C_h
        return np.concatenate((dT_w, dT_h))

    def _jac(_t: float, _y: np.ndarray) -> np.ndarray:
        return J_mat

    # Non-terminal events for each joint crossing 130 °C (Class F) + terminal cap event
    events: list[Any] = []
    for j in range(n_j):
        def _make_ev(jj: int):
            def _ev(_t: float, y: np.ndarray) -> float:
                return float(y[jj] - LIMIT_CLASS_F_C)
            _ev.terminal = False
            _ev.direction = 1
            return _ev
        events.append(_make_ev(j))

    def _ev_cap(_t: float, y: np.ndarray) -> float:
        return float(TEMP_CAP_C - np.max(y[:n_j]))

    _ev_cap.terminal = True
    _ev_cap.direction = -1
    events.append(_ev_cap)

    y0 = np.full(2 * n_j, T_a, dtype=np.float64)
    sol = solve_ivp(
        _rhs,
        (0.0, dur),
        y0,
        method="Radau",
        t_eval=t_eval,
        jac=_jac,
        events=events,
        rtol=1e-5,
        atol=1e-4,
    )

    # Extract curves safely (pad with TEMP_CAP_C if terminal cap event fired early)
    n_got = sol.y.shape[1]
    if n_got < n_pts:
        pad = np.repeat(sol.y[:, -1:], n_pts - n_got, axis=1)
        y_curves = np.hstack((sol.y, pad))
    else:
        y_curves = sol.y

    T_w_curves = np.clip(y_curves[:n_j, :], -50.0, TEMP_CAP_C)
    T_h_curves = np.clip(y_curves[n_j:, :], -50.0, TEMP_CAP_C)

    per_joint: list[dict[str, Any]] = []
    time_to_130_list: list[float | None] = []

    for j in range(n_j):
        tw_end = float(T_w_curves[j, -1])
        th_end = float(T_h_curves[j, -1])
        t130_arr = sol.t_events[j] if (sol.t_events and j < len(sol.t_events)) else np.array([])
        t130 = round(float(t130_arr[0]), 1) if len(t130_arr) > 0 else None
        time_to_130_list.append(t130)

        status_j = classify_thermal_status(tw_end, thermal_runaway=runaway_flags[j])
        per_joint.append(
            {
                "joint_idx": j,
                "tau_rms_nm": round(float(tau_rms[j]), 2),
                "tau_peak_limit_nm": round(float(tau_lims[j]), 2),
                "winding_temp_600s_c": round(tw_end, 1),
                "housing_temp_600s_c": round(th_end, 1),
                "thermal_steady_state_c": steady_state[j],
                "thermal_runaway": bool(runaway_flags[j]),
                "thermal_status": status_j,
                "time_to_130c_s": t130,
                "copper_loss_25c_w": round(float(P_cu_25[j]), 2),
                "core_loss_w": round(float(P_core[j]), 2),
            }
        )

    hottest_idx = int(np.argmax(T_w_curves[:, -1]))
    worst_tw = float(T_w_curves[hottest_idx, -1])
    worst_th = float(T_h_curves[hottest_idx, -1])
    any_runaway = any(runaway_flags)
    worst_status = classify_thermal_status(worst_tw, thermal_runaway=any_runaway)

    valid_t130 = [t for t in time_to_130_list if t is not None]
    min_t130 = min(valid_t130) if valid_t130 else None

    return {
        "winding_temp_600s_c": round(worst_tw, 1),
        "housing_temp_600s_c": round(worst_th, 1),
        "thermal_steady_state_c": None if any_runaway else steady_state[hottest_idx],
        "thermal_runaway": bool(any_runaway),
        "thermal_status": worst_status,
        "time_to_130c_s": min_t130,
        "hottest_joint_idx": hottest_idx,
        "temp_curve_s": [round(float(tv), 1) for tv in t_eval],
        "temp_curve_c": [round(float(v), 1) for v in T_w_curves[hottest_idx, :]],
        "housing_curve_c": [round(float(v), 1) for v in T_h_curves[hottest_idx, :]],
        "per_joint": per_joint,
    }
