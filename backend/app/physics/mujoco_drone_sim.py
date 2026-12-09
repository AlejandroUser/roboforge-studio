"""RoboForge v15.5 — MuJoCo 4.0 Closed-Loop 6-DOF Drone Digital Twin.

Executes three real rigid-body + contact dynamics scenarios in MuJoCo:
  1. Turbulent Crosswind Hover (55 km/h gust wrench + PID altitude/attitude hold)
  2. Sudden 1-Motor Cutout (mid-flight rotor failure + emergency controlled descent)
  3. Physical Drop-Test (1.5 m hard landing onto MuJoCo contact plane -> real peak G-load)
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

try:
    import mujoco  # type: ignore
except ImportError:  # pragma: no cover
    mujoco = None


def _build_drone_mjcf(auw_kg: float, wheelbase_m: float, prop_inch: float, compliant_tpu_skids: bool = True) -> str:
    arm_half = (wheelbase_m / 2.0) / math.sqrt(2.0)
    # Realistic quadcopter diagonal inertia tensor (kg*m^2)
    ixx = max(1.2e-3, auw_kg * (wheelbase_m ** 2) * 0.068)
    iyy = ixx
    izz = max(2.2e-3, auw_kg * (wheelbase_m ** 2) * 0.125)
    body_r = 0.032 if prop_inch <= 5.5 else 0.042
    arm_r = 0.008
    # Compliant TPU-95A bow-flexure skids vs rigid PA12/carbon skids contact dynamics
    skid_contact = (
        'solref="0.034 0.92" solimp="0.72 0.92 0.022"'
        if compliant_tpu_skids
        else 'solref="0.008 0.85" solimp="0.90 0.95 0.001"'
    )
    return f"""
<mujoco model="roboforge_drone_twin">
  <option timestep="0.002" gravity="0 0 -9.80665" integrator="RK4"/>
  <worldbody>
    <geom name="ground" type="plane" size="20 20 0.1" rgba="0.2 0.25 0.3 1" {skid_contact} friction="0.9 0.02 0.01"/>
    <body name="drone" pos="0 0 2.0">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="{auw_kg:.4f}" diaginertia="{ixx:.6f} {iyy:.6f} {izz:.6f}"/>
      <geom name="hub" type="box" size="{body_r:.4f} {body_r*0.75:.4f} 0.016" rgba="0.18 0.22 0.28 1"/>
      <geom name="arm_fr" type="capsule" fromto="0 0 0 {arm_half:.4f} {arm_half:.4f} 0" size="{arm_r:.4f}"/>
      <geom name="arm_fl" type="capsule" fromto="0 0 0 {-arm_half:.4f} {arm_half:.4f} 0" size="{arm_r:.4f}"/>
      <geom name="arm_rl" type="capsule" fromto="0 0 0 {-arm_half:.4f} {-arm_half:.4f} 0" size="{arm_r:.4f}"/>
      <geom name="arm_rr" type="capsule" fromto="0 0 0 {arm_half:.4f} {-arm_half:.4f} 0" size="{arm_r:.4f}"/>
      <geom name="skid_l" type="sphere" pos="{arm_half:.4f} {arm_half:.4f} -0.024" size="0.014" {skid_contact}/>
      <geom name="skid_r" type="sphere" pos="{-arm_half:.4f} {arm_half:.4f} -0.024" size="0.014" {skid_contact}/>
      <geom name="skid_rl" type="sphere" pos="{-arm_half:.4f} {-arm_half:.4f} -0.024" size="0.014" {skid_contact}/>
      <geom name="skid_rr" type="sphere" pos="{arm_half:.4f} {-arm_half:.4f} -0.024" size="0.014" {skid_contact}/>
    </body>
  </worldbody>
</mujoco>
"""


def _quat_to_euler_xyz(q: np.ndarray) -> tuple[float, float, float]:
    """Convert MuJoCo quaternion [w, x, y, z] to (roll, pitch, yaw) radians."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def run_mujoco_drone_digital_twin(
    *,
    name: str,
    auw_g: float,
    wheelbase_mm: float = 215.0,
    prop_inch: float = 5.0,
    bemt_thrust_per_motor_g: float = 900.0,
    wind_gust_kmh: float = 55.0,
    altitude_m: float = 2500.0,
    drop_height_m: float = 1.5,
    compliant_tpu_skids: bool = True,
) -> dict[str, Any]:
    """Execute 3 closed-loop 6-DOF MuJoCo 4.0 scenarios: Gust Hover, Motor Cutout, and 1.5m Drop-Test."""
    if mujoco is None:
        return {"available": False, "error": "mujoco package not installed"}

    auw_kg = max(0.15, auw_g / 1000.0)
    wb_m = max(0.12, wheelbase_mm / 1000.0)
    arm_half = (wb_m / 2.0) / math.sqrt(2.0)

    # Air density derating at altitude
    rho_alt = 1.225 * ((1.0 - 2.25577e-5 * max(0.0, altitude_m)) ** 4.25588)
    t_max_one = (bemt_thrust_per_motor_g / 1000.0 * 9.80665) * (rho_alt / 1.225)
    k_yaw = 0.016 * (prop_inch / 5.0)  # N*m per N thrust

    xml = _build_drone_mjcf(auw_kg, wb_m, prop_inch, compliant_tpu_skids=compliant_tpu_skids)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    drone_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "drone")
    dt = model.opt.timestep

    # Rotor layout: 0=(+x,+y,CCW), 1=(-x,+y,CW), 2=(-x,-y,CCW), 3=(+x,-y,CW)
    rotor_xy = np.array(
        [[arm_half, arm_half], [-arm_half, arm_half], [-arm_half, -arm_half], [arm_half, -arm_half]],
        dtype=np.float64,
    )
    yaw_sign = np.array([1.0, -1.0, 1.0, -1.0], dtype=np.float64)

    def _apply_rotors(f_rotors: np.ndarray, wind_force_world: np.ndarray) -> None:
        R = _quat_to_rotmat(data.qpos[3:7])
        f_total_body = np.array([0.0, 0.0, float(np.sum(f_rotors))], dtype=np.float64)
        tau_roll = float(np.sum(rotor_xy[:, 1] * f_rotors))
        tau_pitch = float(-np.sum(rotor_xy[:, 0] * f_rotors))
        tau_yaw = float(np.sum(yaw_sign * k_yaw * f_rotors))
        tau_body = np.array([tau_roll, tau_pitch, tau_yaw], dtype=np.float64)

        f_world = R @ f_total_body + wind_force_world
        tau_world = R @ tau_body
        data.xfrc_applied[drone_bid, 0:3] = f_world
        data.xfrc_applied[drone_bid, 3:6] = tau_world

    # ------------------------------------------------------------------
    # Scenario 1: 55 km/h Crosswind Gust Hover at 2,500m altitude (3.5s)
    # ------------------------------------------------------------------
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, 2.0]
    z_target = 2.0
    v_gust_ms = wind_gust_kmh / 3.6
    f_gust_peak_n = 0.5 * rho_alt * 0.95 * 0.0165 * (v_gust_ms ** 2)
    max_z_err = 0.0
    max_tilt_deg = 0.0
    sat_steps = 0
    n_steps_s1 = int(3.5 / dt)

    for k in range(n_steps_s1):
        t = k * dt
        pos = data.qpos[0:3]
        vel = data.qvel[0:3]
        roll, pitch, yaw = _quat_to_euler_xyz(data.qpos[3:7])
        wx, wy, wz = float(data.qvel[3]), float(data.qvel[4]), float(data.qvel[5])

        # Wind gust hits X axis between t = 0.6s .. 2.8s with Dryden-like turbulence
        gust_env = (1.0 + 0.25 * math.sin(9.0 * t)) if 0.6 <= t <= 2.8 else 0.15
        v_rel_x = v_gust_ms * math.sqrt(max(0.0, gust_env)) - float(vel[0])
        f_wind_x = 0.5 * rho_alt * 0.95 * 0.0165 * v_rel_x * abs(v_rel_x)
        f_wind_y = -0.5 * rho_alt * 0.95 * 0.0165 * float(vel[1]) * abs(float(vel[1]))
        wind_vec = np.array([f_wind_x, f_wind_y, 0.0], dtype=np.float64)

        # Outer-loop position -> desired pitch/roll (capped at 32 deg)
        pitch_des = max(-0.55, min(0.55, -0.35 * float(pos[0]) - 0.42 * float(vel[0])))
        roll_des = max(-0.55, min(0.55, 0.35 * float(pos[1]) + 0.42 * float(vel[1])))

        # Altitude & attitude PD controller
        cos_tilt = max(0.45, math.cos(roll) * math.cos(pitch))
        f_z_cmd = (auw_kg * (9.80665 + 14.0 * (z_target - float(pos[2])) - 6.5 * float(vel[2]))) / cos_tilt
        tau_r_cmd = auw_kg * wb_m * (22.0 * (roll_des - roll) - 5.2 * wx)
        tau_p_cmd = auw_kg * wb_m * (22.0 * (pitch_des - pitch) - 5.2 * wy)
        tau_y_cmd = auw_kg * wb_m * (-2.0 * yaw - 0.8 * wz)

        f_base = f_z_cmd / 4.0
        dr = tau_r_cmd / (4.0 * arm_half)
        dp = tau_p_cmd / (4.0 * arm_half)
        dy = tau_y_cmd / (4.0 * max(k_yaw, 1e-4))
        raw_f = np.array(
            [
                f_base + dr - dp + dy,
                f_base + dr + dp - dy,
                f_base - dr + dp + dy,
                f_base - dr - dp - dy,
            ],
            dtype=np.float64,
        )
        if np.any(raw_f > t_max_one):
            sat_steps += 1
        f_rot = np.clip(raw_f, 0.0, t_max_one)
        _apply_rotors(f_rot, wind_vec)
        mujoco.mj_step(model, data)

        max_z_err = max(max_z_err, abs(float(data.qpos[2]) - z_target))
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))
        max_tilt_deg = max(max_tilt_deg, tilt_deg)

    sat_pct = round(100.0 * sat_steps / max(n_steps_s1, 1), 1)
    gust_pass = max_z_err < 0.35 and max_tilt_deg < 38.0 and sat_pct < 25.0

    # ------------------------------------------------------------------
    # Scenario 2: Sudden 1-Motor Cutout at t = 0.5s -> 3-Motor Emergency Descent
    # ------------------------------------------------------------------
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, 3.0]
    touchdown_vel_ms = 0.0
    max_yaw_rate_dps = 0.0
    n_steps_s2 = int(3.0 / dt)
    for k in range(n_steps_s2):
        t = k * dt
        pos = data.qpos[0:3]
        vel = data.qvel[0:3]
        max_yaw_rate_dps = max(max_yaw_rate_dps, abs(math.degrees(float(data.qvel[5]))))
        roll, pitch, _ = _quat_to_euler_xyz(data.qpos[3:7])
        wx, wy = float(data.qvel[3]), float(data.qvel[4])

        if t < 0.5:
            f_z_cmd = auw_kg * (9.80665 + 10.0 * (3.0 - float(pos[2])) - 5.0 * float(vel[2]))
            f_rot = np.clip(np.full(4, f_z_cmd / 4.0), 0.0, t_max_one)
        else:
            # Rotor 0 dead -> symmetric diagonal pair (1, 3) stabilizes roll/pitch & controls descent to -1.5 m/s
            v_des = -1.5
            f_z_cmd = auw_kg * (9.80665 + 4.5 * (v_des - float(vel[2])))
            tau_r_cmd = auw_kg * wb_m * (-18.0 * roll - 4.5 * wx)
            tau_p_cmd = auw_kg * wb_m * (-18.0 * pitch - 4.5 * wy)
            # Allocate on surviving symmetric pair (1, 3) + low trim on 2 to counter pitch/roll
            f13 = f_z_cmd / 2.2
            d_diag = (tau_r_cmd + tau_p_cmd) / (4.0 * arm_half)
            f_rot = np.clip(
                np.array([0.0, f13 + d_diag, 0.10 * f_z_cmd, f13 - d_diag], dtype=np.float64),
                0.0,
                t_max_one,
            )
        _apply_rotors(f_rot, np.zeros(3))
        mujoco.mj_step(model, data)
        if float(data.qpos[2]) <= 0.06 and t > 0.6:
            touchdown_vel_ms = abs(float(data.qvel[2]))
            break
    if math.isclose(touchdown_vel_ms, 0.0):
        touchdown_vel_ms = abs(float(data.qvel[2]))
    motor_fail_pass = touchdown_vel_ms <= 5.5

    # ------------------------------------------------------------------
    # Scenario 3: Physical 1.5 m Free-Fall Drop-Test onto MuJoCo Ground Plane
    # ------------------------------------------------------------------
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, drop_height_m]
    data.xfrc_applied[:] = 0.0
    peak_impact_g = 1.0
    n_steps_s3 = int(1.2 / dt)
    for _ in range(n_steps_s3):
        mujoco.mj_step(model, data)
        acc_z_g = abs(float(data.qacc[2]) + 9.80665) / 9.80665
        if float(data.qpos[2]) < 0.15:
            peak_impact_g = max(peak_impact_g, acc_z_g)
    drop_pass = peak_impact_g < 45.0  # Survivable within v14.7 40-45G T-Beam frame envelope

    # Composite MuJoCo Digital Twin Score (0-100)
    s_gust = 40.0 if gust_pass else max(10.0, 40.0 * (1.0 - min(max_z_err, 1.0)))
    s_mfail = 30.0 if motor_fail_pass else max(5.0, 30.0 * (5.5 / max(touchdown_vel_ms, 5.5)))
    s_drop = 30.0 if drop_pass else max(5.0, 30.0 * (45.0 / max(peak_impact_g, 45.0)))
    twin_score = round(s_gust + s_mfail + s_drop, 1)

    warnings: list[str] = []
    if not gust_pass:
        warnings.append(f"MUJOCO_GUST_INSTABILITY: error Z={max_z_err:.2f}m, tilt={max_tilt_deg:.1f}°, sat={sat_pct:.1f}%.")
    if not motor_fail_pass:
        warnings.append(f"MUJOCO_MOTOR_CUTOUT_CRASH: velocidad de impacto con 3 motores={touchdown_vel_ms:.2f} m/s > 5.5 m/s.")
    if not drop_pass:
        warnings.append(f"MUJOCO_DROP_TEST_SEVERE: impacto físico a {drop_height_m:.1f}m generó {peak_impact_g:.1f}G.")

    return {
        "available": True,
        "engine": f"MuJoCo {mujoco.__version__}",
        "name": name,
        "mujoco_score_100": twin_score,
        "scenarios_passed": sum([gust_pass, motor_fail_pass, drop_pass]),
        "gust_hover": {
            "pass": gust_pass,
            "wind_gust_kmh": wind_gust_kmh,
            "gust_force_n": round(f_gust_peak_n, 2),
            "max_altitude_error_m": round(max_z_err, 3),
            "max_tilt_deg": round(max_tilt_deg, 1),
            "actuator_saturation_pct": sat_pct,
        },
        "motor_cutout": {
            "pass": motor_fail_pass,
            "touchdown_vel_ms": round(touchdown_vel_ms, 2),
            "max_yaw_rate_dps": round(max_yaw_rate_dps, 1),
            "yaw_controlled": max_yaw_rate_dps <= 90.0,
        },
        "drop_test": {
            "pass": drop_pass,
            "drop_height_m": drop_height_m,
            "peak_impact_g": round(peak_impact_g, 1),
        },
        "warnings": warnings,
    }


__all__ = ["run_mujoco_drone_digital_twin"]
