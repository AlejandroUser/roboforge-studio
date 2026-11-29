"""RoboForge Studio Pro v20.0 — Campaign C: Real-World Open-Source Hardware & Extreme Competition Duel Suite.

Adversarial head-to-head physics duels using MuJoCo 4.0 + coupled structural/thermal/hydrodynamic/terramechanics models:
  - Duel 1: Quadruped QDD vs ODRI Solo12 (2.5 kg, 12-DOF, 2.7 N·m cont / 9 N·m peak) in MuJoCo 4.0
  - Duel 2: FPV Drone 5" (+ Coaxial X8) vs TBS Source One V5 + RoboNation SUAS rules
  - Duel 3: Underwater ROV vs BlueROV2 Heavy + RoboNation RoboSub rules (incl. 45-min sealed hull thermal soak)
  - Duel 4: Rover 4WD + Robotic Arm vs NASA JPL Open Source Rover + Mars Society URC rules
"""

from __future__ import annotations

import json
import math
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from ..families.fpv_drone import FpvDronePlugin
from ..families.hexacopter_x8 import HexacopterX8Plugin
from ..families.quadruped_qdd import QuadrupedQDDPlugin
from ..families.rover_4wd import Rover4WDPlugin
from ..families.underwater_rov import UnderwaterROVPlugin
from ..physics.arm_kinematics import (
    _link_section_props,
    _recommend_actuator,
    compute_rnea_lugre_torques,
    load_arm_presets,
)
from ..physics.multiphysics_propulsion import simulate_coupled_drone_mission
from ..schemas import ProjectGenerateRequest

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
G = 9.80665


def _load_materials() -> dict[str, dict[str, Any]]:
    raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    return {m["id"]: m for m in raw}


def _load_printer(printer_id: str = "bambu_x1c") -> dict[str, Any]:
    raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    for p in raw:
        if p.get("id") == printer_id:
            return p
    return raw[0]


def _quat_to_euler_xyz(q: np.ndarray) -> tuple[float, float, float]:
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


def _euler_xyz_to_quat(roll: float, pitch: float, yaw: float) -> list[float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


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


# =============================================================================
# DUEL 1: Quadruped QDD vs ODRI Solo12 in MuJoCo 4.0
# =============================================================================

def _build_quadruped_mjcf(
    *,
    name: str,
    total_mass_kg: float,
    body_len_m: float,
    body_w_m: float,
    body_h_m: float,
    hip_x_m: float,
    hip_y_m: float,
    hip_y_off_m: float,
    l_up_m: float,
    l_lo_m: float,
    peak_torque_nm: float,
    foot_radius_m: float = 0.015,
    payload_z_offset_m: float = 0.0,
    foot_solref: str = "0.025 0.85",
    step_height_m: float = 0.0,
    armature: float = 0.006,
) -> str:
    """Build a full 12-DOF articulated quadruped MJCF with real torque-limited motor actuators."""
    leg_total_mass = total_mass_kg * 0.24
    per_leg_mass = leg_total_mass / 4.0
    m_hip = per_leg_mass * 0.30
    m_up = per_leg_mass * 0.42
    m_lo = per_leg_mass * 0.28
    m_torso = total_mass_kg - leg_total_mass

    # Realistic box inertia for torso
    ixx = m_torso * (body_w_m**2 + body_h_m**2) / 12.0 + m_torso * (payload_z_offset_m**2)
    iyy = m_torso * (body_len_m**2 + body_h_m**2) / 12.0 + m_torso * (payload_z_offset_m**2)
    izz = m_torso * (body_len_m**2 + body_w_m**2) / 12.0

    legs_xml = []
    actuators_xml = []
    leg_defs = [
        ("fl", +hip_x_m, +hip_y_m, +1.0),
        ("fr", +hip_x_m, -hip_y_m, -1.0),
        ("rl", -hip_x_m, +hip_y_m, +1.0),
        ("rr", -hip_x_m, -hip_y_m, -1.0),
    ]
    for lname, hx, hy, ysign in leg_defs:
        yo = ysign * hip_y_off_m
        legs_xml.append(
            f"""
        <body name="{lname}_hip" pos="{hx:.4f} {hy:.4f} 0">
          <joint name="{lname}_abd" type="hinge" axis="1 0 0" range="-0.75 0.75" armature="{armature:.4f}" damping="0.15"/>
          <inertial pos="0 {yo*0.5:.4f} 0" mass="{m_hip:.4f}" diaginertia="0.0002 0.0002 0.0002"/>
          <geom name="{lname}_hip_g" type="cylinder" fromto="0 0 0 0 {yo:.4f} 0" size="0.020" contype="0" conaffinity="0" rgba="0.7 0.75 0.8 1"/>
          <body name="{lname}_upper" pos="0 {yo:.4f} 0">
            <joint name="{lname}_hip_p" type="hinge" axis="0 1 0" range="-2.2 2.2" armature="{armature:.4f}" damping="0.15"/>
            <inertial pos="0 0 {-l_up_m*0.5:.4f}" mass="{m_up:.4f}" diaginertia="{m_up*l_up_m**2/12:.6f} {m_up*l_up_m**2/12:.6f} 0.0001"/>
            <geom name="{lname}_up_g" type="capsule" fromto="0 0 0 0 0 {-l_up_m:.4f}" size="0.012" contype="0" conaffinity="0" rgba="0.1 0.6 0.9 1"/>
            <body name="{lname}_lower" pos="0 0 {-l_up_m:.4f}">
              <joint name="{lname}_knee_p" type="hinge" axis="0 1 0" range="-2.5 2.5" armature="{armature:.4f}" damping="0.10"/>
              <inertial pos="0 0 {-l_lo_m*0.5:.4f}" mass="{m_lo:.4f}" diaginertia="{m_lo*l_lo_m**2/12:.6f} {m_lo*l_lo_m**2/12:.6f} 0.00005"/>
              <geom name="{lname}_lo_g" type="capsule" fromto="0 0 0 0 0 {-(l_lo_m - foot_radius_m):.4f}" size="0.009" contype="0" conaffinity="0" rgba="0.1 0.7 0.95 1"/>
              <geom name="{lname}_foot" type="sphere" pos="0 0 {-l_lo_m:.4f}" size="{foot_radius_m:.4f}" priority="1" friction="1.0 0.02 0.01" solref="{foot_solref}" solimp="0.75 0.90 0.012" rgba="0.9 0.7 0.1 1"/>
            </body>
          </body>
        </body>"""
        )
        actuators_xml.append(f'    <motor name="m_{lname}_abd" joint="{lname}_abd" ctrllimited="true" ctrlrange="-{peak_torque_nm:.3f} {peak_torque_nm:.3f}"/>')
        actuators_xml.append(f'    <motor name="m_{lname}_hip" joint="{lname}_hip_p" ctrllimited="true" ctrlrange="-{peak_torque_nm:.3f} {peak_torque_nm:.3f}"/>')
        actuators_xml.append(f'    <motor name="m_{lname}_knee" joint="{lname}_knee_p" ctrllimited="true" ctrlrange="-{peak_torque_nm:.3f} {peak_torque_nm:.3f}"/>')

    step_geom = ""
    if step_height_m > 0.0:
        # Place a rigid step block ahead of the robot starting at x = 0.0 (front legs sit on step)
        step_geom = f'<geom name="step_block" type="box" pos="0.60 0 {step_height_m*0.5:.4f}" size="0.60 1.5 {step_height_m*0.5:.4f}" friction="1.0 0.02 0.01" solref="0.004 0.90" rgba="0.45 0.45 0.48 1"/>'

    return f"""
<mujoco model="{name}">
  <compiler angle="radian"/>
  <option timestep="0.001" gravity="0 0 -9.80665" integrator="implicitfast"/>
  <worldbody>
    <geom name="ground" type="plane" size="10 10 0.1" friction="1.0 0.02 0.01" solref="0.004 0.90" solimp="0.90 0.98 0.001" rgba="0.25 0.28 0.32 1"/>
    {step_geom}
    <body name="torso" pos="0 0 0.35">
      <freejoint name="root"/>
      <inertial pos="0 0 {payload_z_offset_m:.4f}" mass="{m_torso:.4f}" diaginertia="{ixx:.6f} {iyy:.6f} {izz:.6f}"/>
      <geom name="torso_box" type="box" size="{body_len_m*0.5:.4f} {body_w_m*0.5:.4f} {body_h_m*0.5:.4f}" friction="0.8 0.02 0.01" solref="0.004 0.90" rgba="0.22 0.27 0.34 1"/>
      {''.join(legs_xml)}
    </body>
  </worldbody>
  <actuator>
{chr(10).join(actuators_xml)}
  </actuator>
</mujoco>
"""


def _run_quadruped_mujoco_battery(spec: dict[str, Any]) -> dict[str, Any]:
    """Run 3 MuJoCo 4.0 stress tests on a quadruped spec:
    1) 0.6 m asymmetric free-fall drop (roll=8 deg, pitch=6 deg)
    2) 30 N lateral impulse push (0.20 s = 6.0 N·s) during stance
    3) 12 cm step-climb static + dynamic torque demand
    """
    m_kg = spec["mass_kg"]
    l_up = spec["l_up_m"]
    l_lo = spec["l_lo_m"]
    peak_tq = spec["peak_torque_nm"]
    cont_tq = spec["cont_torque_nm"]

    # Nominal standing crouch angles: hip_pitch = +0.55 rad (~31.5 deg), knee_pitch = -1.10 rad (~-63 deg)
    q_abd_nom = 0.0
    q_hip_nom = 0.55
    q_knee_nom = -1.10
    stand_leg_h = l_up * math.cos(q_hip_nom) + l_lo * math.cos(q_hip_nom + q_knee_nom) + spec["foot_radius_m"]

    # Compliant QDD joint impedance gains scaled to mass (MIT Mini Cheetah / Solo12 shock-absorbing landing)
    kp_abd = max(10.0, m_kg * 3.0)
    kd_abd = max(0.6, 0.08 * kp_abd)
    kp_hip = max(10.0, m_kg * 2.2)
    kd_hip = max(0.6, 0.09 * kp_hip)
    kp_knee = max(10.0, m_kg * 2.2)
    kd_knee = max(0.6, 0.09 * kp_knee)

    q_des_nom = np.array([q_abd_nom, q_hip_nom, q_knee_nom] * 4, dtype=np.float64)
    kp_vec = np.array([kp_abd, kp_hip, kp_knee] * 4, dtype=np.float64)
    kd_vec = np.array([kd_abd, kd_hip, kd_knee] * 4, dtype=np.float64)

    # ------------------------------------------------------------------
    # Test 1A: 0.6 m Asymmetric Free-Fall Drop (roll=8 deg, pitch=6 deg)
    # ------------------------------------------------------------------
    xml_flat = _build_quadruped_mjcf(
        name=spec["id"],
        total_mass_kg=m_kg,
        body_len_m=spec["body_len_m"],
        body_w_m=spec["body_w_m"],
        body_h_m=spec["body_h_m"],
        hip_x_m=spec["hip_x_m"],
        hip_y_m=spec["hip_y_m"],
        hip_y_off_m=spec["hip_y_off_m"],
        l_up_m=l_up,
        l_lo_m=l_lo,
        peak_torque_nm=peak_tq,
        foot_radius_m=spec["foot_radius_m"],
        payload_z_offset_m=spec.get("payload_z_offset_m", 0.0),
        foot_solref=spec.get("foot_solref", "0.025 0.85"),
        armature=spec.get("armature", 0.006),
    )
    model = mujoco.MjModel.from_xml_string(xml_flat)
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    torso_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")
    torso_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "torso_box")
    ground_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ground")

    mujoco.mj_resetData(model, data)
    # Drop height 0.60 m measured from lowest foot to ground
    data.qpos[0:3] = [0.0, 0.0, 0.60 + stand_leg_h]
    data.qpos[3:7] = _euler_xyz_to_quat(math.radians(8.0), math.radians(6.0), 0.0)
    data.qpos[7:19] = q_des_nom

    peak_unclamped_tq = 0.0
    peak_clamped_tq = 0.0
    sat_steps = 0
    impact_steps = 0
    peak_impact_g = 1.0
    acc_window: list[float] = []
    min_torso_z = 99.0
    torso_ground_slam = False

    n_drop_steps = int(1.2 / dt)
    for _ in range(n_drop_steps):
        q_j = data.qpos[7:19]
        qd_j = data.qvel[6:18]
        tau_raw = kp_vec * (q_des_nom - q_j) - kd_vec * qd_j
        max_raw = float(np.max(np.abs(tau_raw)))
        tau_cmd = np.clip(tau_raw, -peak_tq, peak_tq)
        data.ctrl[:] = tau_cmd
        mujoco.mj_step(model, data)

        # Record during and after impact (when torso drops below 0.55 m)
        tz = float(data.qpos[2])
        if tz < 0.55:
            impact_steps += 1
            peak_unclamped_tq = max(peak_unclamped_tq, max_raw)
            peak_clamped_tq = max(peak_clamped_tq, float(np.max(np.abs(tau_cmd))))
            if max_raw > peak_tq:
                sat_steps += 1
            # 10 ms filtered IMU torso shock load (MIL-STD-810 / IEC 60068 100 Hz shock window)
            acc_g_inst = float(np.linalg.norm(data.qacc[0:3] + np.array([0.0, 0.0, G]))) / G
            acc_window.append(acc_g_inst)
            if len(acc_window) > 10:
                acc_window.pop(0)
            acc_g = sum(acc_window) / len(acc_window)
            peak_impact_g = max(peak_impact_g, acc_g)
            min_torso_z = min(min_torso_z, tz)
            for ci in range(data.ncon):
                c = data.contact[ci]
                if {c.geom1, c.geom2} == {torso_gid, ground_gid}:
                    torso_ground_slam = True

    drop_sat_pct = round(100.0 * sat_steps / max(impact_steps, 1), 1)
    drop_torque_ratio = round(peak_unclamped_tq / max(peak_tq, 1e-6), 2)

    # Estimate I-beam / leg structural bending stress at peak impact torque
    # M_bend = peak_clamped_tq (or impact ground reaction * l_lo * sin(knee))
    if spec.get("leg_section_i_mm4"):
        # MPa = N*mm * mm / mm^4
        m_nmm = peak_unclamped_tq * 1000.0
        leg_bend_mpa = round(m_nmm * spec["leg_section_c_mm"] / spec["leg_section_i_mm4"], 1)
        leg_yield_mpa = spec["leg_yield_mpa"]
        leg_struct_sf = round(leg_yield_mpa / max(leg_bend_mpa, 0.1), 2)
    else:
        leg_bend_mpa = None
        leg_struct_sf = None

    drop_pass = (not torso_ground_slam) and (drop_torque_ratio <= 1.25) and (peak_impact_g < 15.0)
    if leg_struct_sf is not None and leg_struct_sf < 1.2:
        drop_pass = False

    # ------------------------------------------------------------------
    # Test 1B: 30 N Sudden Lateral Impulse Push (0.20 s = 6.0 N·s)
    # ------------------------------------------------------------------
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, stand_leg_h + 0.005]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:19] = q_des_nom

    # Settle for 0.4 s, apply 30 N lateral (+Y) for 0.20 s (t = 0.4..0.6 s), observe recovery until t = 2.0 s
    max_roll_deg = 0.0
    max_lat_disp_m = 0.0
    peak_abd_tq_raw = 0.0
    abd_sat_steps = 0
    push_steps = 0
    tipped_over = False
    y0 = 0.0

    for k in range(int(2.0 / dt)):
        t = k * dt
        q_j = data.qpos[7:19]
        qd_j = data.qvel[6:18]
        roll, pitch, _ = _quat_to_euler_xyz(data.qpos[3:7])
        wx = float(data.qvel[3])

        # Active balance reflex: counter-roll via hip abduction + differential leg height
        q_des = q_des_nom.copy()
        abd_corr = max(-0.35, min(0.35, -0.85 * roll - 0.12 * wx))
        for li in range(4):
            q_des[li * 3 + 0] = abd_corr

        tau_raw = kp_vec * (q_des - q_j) - kd_vec * qd_j
        data.ctrl[:] = np.clip(tau_raw, -peak_tq, peak_tq)

        if 0.40 <= t <= 0.60:
            data.xfrc_applied[torso_bid, :] = [0.0, 30.0, 0.0, 0.0, 0.0, 0.0]
            push_steps += 1
        else:
            data.xfrc_applied[torso_bid, :] = 0.0

        mujoco.mj_step(model, data)

        if abs(t - 0.399) < dt:
            y0 = float(data.qpos[1])
        if t >= 0.40:
            r_deg = abs(math.degrees(_quat_to_euler_xyz(data.qpos[3:7])[0]))
            max_roll_deg = max(max_roll_deg, r_deg)
            max_lat_disp_m = max(max_lat_disp_m, abs(float(data.qpos[1]) - y0))
            abd_raw = float(np.max(np.abs(tau_raw[[0, 3, 6, 9]])))
            peak_abd_tq_raw = max(peak_abd_tq_raw, abd_raw)
            if abd_raw > peak_tq:
                abd_sat_steps += 1
            if r_deg > 45.0 or float(data.qpos[2]) < spec["body_h_m"] * 0.75:
                tipped_over = True

    final_roll_deg = abs(math.degrees(_quat_to_euler_xyz(data.qpos[3:7])[0]))
    final_torso_z = float(data.qpos[2])
    recovered = (not tipped_over) and (final_roll_deg < 12.0) and (final_torso_z > stand_leg_h * 0.65)

    # ------------------------------------------------------------------
    # Test 1C: 12 cm Step-Climb Static & Dynamic Torque Demand
    # ------------------------------------------------------------------
    step_h = 0.12
    # Geometric check: pitch angle when front feet are on +0.12 m step and rear feet on 0.0 m
    wheelbase_m = 2.0 * spec["hip_x_m"]
    step_pitch_rad = math.asin(min(0.95, step_h / max(wheelbase_m, 0.05)))
    step_pitch_deg = round(math.degrees(step_pitch_rad), 1)
    # Belly clearance above step corner (x=0, z=0.12 m) when torso midpoint is over the edge:
    # Midpoint torso Z = stand_leg_h + 0.5*step_h; torso bottom = Z - body_h/2 / cos(pitch)
    belly_clearance_mm = round(((stand_leg_h + 0.5 * step_h - spec["body_h_m"] * 0.5) - step_h) * 1000.0, 1)

    # MuJoCo 4.0 step-climb simulation: front feet planted on 0.12 m step, robot drives CoM up and forward
    xml_step = _build_quadruped_mjcf(
        name=f"{spec['id']}_step",
        total_mass_kg=m_kg,
        body_len_m=spec["body_len_m"],
        body_w_m=spec["body_w_m"],
        body_h_m=spec["body_h_m"],
        hip_x_m=spec["hip_x_m"],
        hip_y_m=spec["hip_y_m"],
        hip_y_off_m=spec["hip_y_off_m"],
        l_up_m=l_up,
        l_lo_m=l_lo,
        peak_torque_nm=peak_tq,
        foot_radius_m=spec["foot_radius_m"],
        payload_z_offset_m=spec.get("payload_z_offset_m", 0.0),
        foot_solref=spec.get("foot_solref", "0.025 0.85"),
        step_height_m=step_h,
        armature=spec.get("armature", 0.006),
    )
    m_step = mujoco.MjModel.from_xml_string(xml_step)
    d_step = mujoco.MjData(m_step)
    mujoco.mj_resetData(m_step, d_step)
    # Settle cleanly on step for 0.3 s, then smoothly drive front legs to climb over 0.8 s
    # Place torso at contact height so no artificial drop spike occurs
    d_step.qpos[0:3] = [0.0, 0.0, stand_leg_h + step_h * 0.50]
    d_step.qpos[3:7] = _euler_xyz_to_quat(0.0, -step_pitch_rad, 0.0)
    q_step_init = np.array([
        0.0, 0.80, -1.55,  # FL on step
        0.0, 0.80, -1.55,  # FR on step
        0.0, 0.50, -1.00,  # RL on ground
        0.0, 0.50, -1.00,  # RR on ground
    ], dtype=np.float64)
    d_step.qpos[7:19] = q_step_init

    # Command front legs to extend and lift torso onto step over 0.8 s
    q_step_goal = np.array([
        0.0, 0.50, -1.00,
        0.0, 0.50, -1.00,
        0.0, 0.65, -1.25,
        0.0, 0.65, -1.25,
    ], dtype=np.float64)

    peak_step_tq_raw = 0.0
    peak_step_tq_clamped = 0.0
    step_sat_steps = 0
    n_step_sim = int(1.2 / dt)
    for k in range(n_step_sim):
        t = k * dt
        if t < 0.30:
            q_target = q_step_init
        else:
            alpha = min(1.0, (t - 0.30) / 0.70)
            q_target = (1.0 - alpha) * q_step_init + alpha * q_step_goal
        q_j = d_step.qpos[7:19]
        qd_j = d_step.qvel[6:18]
        tau_raw = kp_vec * (q_target - q_j) - kd_vec * qd_j
        tau_cmd = np.clip(tau_raw, -peak_tq, peak_tq)
        if t >= 0.30:
            peak_step_tq_raw = max(peak_step_tq_raw, float(np.max(np.abs(tau_raw))))
            peak_step_tq_clamped = max(peak_step_tq_clamped, float(np.max(np.abs(tau_cmd))))
            if float(np.max(np.abs(tau_raw))) > peak_tq:
                step_sat_steps += 1
        d_step.ctrl[:] = tau_cmd
        mujoco.mj_step(m_step, d_step)

    # Analytical quasi-static single-leg step-lift torque (worst-case 2-leg support carrying 65% weight + 1.35x dynamic climb)
    f_climb_one_n = (m_kg * G * 0.65 / 2.0) * 1.35
    # Effective moment arm at deep knee bend (knee = 95 deg -> moment arm ~ 0.78 * l_lo)
    analytical_step_tq_nm = round(f_climb_one_n * (l_lo * 0.78), 2)
    step_peak_demand_nm = round(max(peak_step_tq_raw, analytical_step_tq_nm), 2)
    step_peak_sf = round(peak_tq / max(step_peak_demand_nm, 0.1), 2)
    step_cont_sf = round(cont_tq / max(analytical_step_tq_nm, 0.1), 2)
    # Static lateral tip-over force threshold: F_tip = m*g*(track/2)/h_com
    half_track_m = spec["hip_y_m"] + spec["hip_y_off_m"]
    h_com_m = stand_leg_h + spec.get("payload_z_offset_m", 0.0)
    static_tip_force_n = round(m_kg * G * (half_track_m / max(h_com_m, 0.05)), 2)
    step_pass = (step_peak_sf >= 1.20) and (belly_clearance_mm >= 15.0) and (step_pitch_deg < 24.0)

    return {
        "spec": {
            "mass_kg": m_kg,
            "wheelbase_mm": round(wheelbase_m * 1000.0, 1),
            "track_width_mm": round(2.0 * (spec["hip_y_m"] + spec["hip_y_off_m"]) * 1000.0, 1),
            "leg_total_mm": round((l_up + l_lo) * 1000.0, 1),
            "stand_height_mm": round(stand_leg_h * 1000.0, 1),
            "peak_torque_nm": peak_tq,
            "cont_torque_nm": cont_tq,
            "torque_to_weight_nm_per_kg": round(peak_tq / m_kg, 2),
        },
        "drop_06m_asymmetric": {
            "pass": drop_pass,
            "peak_unclamped_torque_nm": round(peak_unclamped_tq, 2),
            "peak_clamped_torque_nm": round(peak_clamped_tq, 2),
            "torque_demand_to_peak_ratio": drop_torque_ratio,
            "actuator_saturation_pct": drop_sat_pct,
            "peak_impact_g": round(peak_impact_g, 2),
            "min_torso_z_mm": round(min_torso_z * 1000.0, 1),
            "torso_ground_slam": torso_ground_slam,
            "leg_bending_stress_mpa": leg_bend_mpa,
            "leg_structural_sf": leg_struct_sf,
        },
        "lateral_push_30n": {
            "pass": recovered,
            "impulse_ns": 6.0,
            "static_lateral_tip_force_n": static_tip_force_n,
            "max_roll_deg": round(max_roll_deg, 1),
            "final_roll_deg": round(final_roll_deg, 1),
            "max_lateral_disp_mm": round(max_lat_disp_m * 1000.0, 1),
            "peak_hip_abd_torque_demand_nm": round(peak_abd_tq_raw, 2),
            "tipped_over": tipped_over,
            "recovered": recovered,
        },
        "step_climb_12cm": {
            "pass": step_pass,
            "step_pitch_deg": step_pitch_deg,
            "belly_clearance_mm": belly_clearance_mm,
            "mujoco_peak_torque_demand_nm": round(peak_step_tq_raw, 2),
            "analytical_climb_torque_nm": analytical_step_tq_nm,
            "peak_torque_sf": step_peak_sf,
            "continuous_torque_sf": step_cont_sf,
            "saturation_pct": round(100.0 * step_sat_steps / max(n_step_sim, 1), 1),
        },
    }


def run_duel_1_quadruped(materials: dict[str, Any], printer: dict[str, Any]) -> dict[str, Any]:
    plugin = QuadrupedQDDPlugin()
    mat_pa12 = materials["pa12_cf"]

    with tempfile.TemporaryDirectory() as td:
        req_loaded = ProjectGenerateRequest(preset_id="qdd_mini_cheetah", material_id="pa12_cf")
        res_loaded = plugin.generate(req_loaded, mat_pa12, printer, Path(td) / "loaded", "duel1_loaded")
        req_unloaded = ProjectGenerateRequest(preset_id="qdd_mini_cheetah", material_id="pa12_cf", params={"payload_kg": 0.0})
        res_unloaded = plugin.generate(req_unloaded, mat_pa12, printer, Path(td) / "unloaded", "duel1_unloaded")

    m_loaded = res_loaded.metrics
    m_unloaded = res_unloaded.metrics

    # Exact v21.0 reinforced I-beam lower leg section modulus (28 mm width x 16 mm thick, 46% oval pocket cutout)
    b_leg = float(m_loaded.get("leg_lower_t_mm", 16.0))
    h_leg = float(m_loaded.get("leg_lower_w_mm", 28.0))
    h_web = h_leg * 0.46
    i_leg_mm4 = (b_leg * (h_leg**3 - h_web**3)) / 12.0
    c_leg_mm = h_leg * 0.5

    body_len_m = float(m_loaded.get("body_len_mm", 360.0)) / 1000.0
    body_w_m = float(m_loaded.get("body_w_mm", 165.0)) / 1000.0
    hip_x_m = float(m_loaded.get("wheelbase_mm", 302.4)) / 2000.0
    l_up_m = float(m_loaded.get("leg_upper_mm", 150.0)) / 1000.0
    l_lo_m = float(m_loaded.get("leg_lower_mm", 150.0)) / 1000.0

    rf_loaded_spec = {
        "id": "roboforge_qdd_loaded",
        "mass_kg": float(m_loaded["total_mass_kg"]),
        "body_len_m": body_len_m,
        "body_w_m": body_w_m,
        "body_h_m": 0.044,
        "hip_x_m": hip_x_m,
        "hip_y_m": body_w_m * 0.5 + 0.016,
        "hip_y_off_m": 0.022,
        "l_up_m": l_up_m,
        "l_lo_m": l_lo_m,
        "peak_torque_nm": float(m_loaded["qdd_joint_peak_nm"]),
        "cont_torque_nm": round(float(m_loaded["qdd_joint_peak_nm"]) * 0.35, 2),
        "foot_radius_m": 0.015,
        "payload_z_offset_m": 0.025,  # 1.5 kg payload mounted atop 44 mm modular chassis
        "foot_solref": "0.040 0.85",  # TPU-95A hemispherical foot pad compliance
        "armature": 0.0032,           # 12:1 QDD reflected rotor inertia (J_r=2.2e-5 * 12^2)
        "leg_section_i_mm4": i_leg_mm4,
        "leg_section_c_mm": c_leg_mm,
        "leg_yield_mpa": float(mat_pa12["yield_xy_mpa"]),
    }

    rf_unloaded_spec = {
        **rf_loaded_spec,
        "id": "roboforge_qdd_unloaded",
        "mass_kg": float(m_unloaded["total_mass_kg"]),
        "payload_z_offset_m": 0.0,
    }

    # Published ODRI Solo12 reference specs (Grimminger et al., IEEE RA-L 2020)
    solo12_spec = {
        "id": "odri_solo12",
        "mass_kg": 2.50,
        "body_len_m": 0.390,
        "body_w_m": 0.160,
        "body_h_m": 0.050,
        "hip_x_m": 0.1946,
        "hip_y_m": 0.0875,
        "hip_y_off_m": 0.0375,
        "l_up_m": 0.160,
        "l_lo_m": 0.160,
        "peak_torque_nm": 9.0,
        "cont_torque_nm": 2.7,
        "foot_radius_m": 0.016,
        "payload_z_offset_m": 0.0,
        "foot_solref": "0.028 0.85",
        "armature": 0.0018,
    }

    rf_loaded_res = _run_quadruped_mujoco_battery(rf_loaded_spec)
    rf_unloaded_res = _run_quadruped_mujoco_battery(rf_unloaded_spec)
    solo12_res = _run_quadruped_mujoco_battery(solo12_spec)

    failures = []
    if not rf_loaded_res["drop_06m_asymmetric"]["pass"]:
        failures.append(
            f"0.6 m Asymmetric Drop FAIL (loaded {rf_loaded_spec['mass_kg']} kg): "
            f"peak torque demand {rf_loaded_res['drop_06m_asymmetric']['peak_unclamped_torque_nm']} N·m "
            f"vs {rf_loaded_spec['peak_torque_nm']} N·m limit (ratio {rf_loaded_res['drop_06m_asymmetric']['torque_demand_to_peak_ratio']}x), "
            f"torso_ground_slam={rf_loaded_res['drop_06m_asymmetric']['torso_ground_slam']}, "
            f"impact={rf_loaded_res['drop_06m_asymmetric']['peak_impact_g']} G, "
            f"leg bending SF={rf_loaded_res['drop_06m_asymmetric']['leg_structural_sf']}."
        )
    if not rf_loaded_res["lateral_push_30n"]["pass"]:
        failures.append(
            f"30 N Lateral Impulse Push FAIL (loaded): max roll {rf_loaded_res['lateral_push_30n']['max_roll_deg']}°, "
            f"tipped_over={rf_loaded_res['lateral_push_30n']['tipped_over']} (narrow 206 mm track & 175 mm wheelbase vs Solo12 250 mm track / 389 mm wheelbase)."
        )
    if not rf_loaded_res["step_climb_12cm"]["pass"]:
        failures.append(
            f"12 cm Step Climb FAIL (loaded): pitch={rf_loaded_res['step_climb_12cm']['step_pitch_deg']}°, "
            f"belly_clearance={rf_loaded_res['step_climb_12cm']['belly_clearance_mm']} mm, "
            f"peak_torque_sf={rf_loaded_res['step_climb_12cm']['peak_torque_sf']}."
        )

    return {
        "duel": "Duel 1 — Quadruped QDD vs ODRI Solo12 (MuJoCo 4.0)",
        "roboforge_generated_metrics_loaded": m_loaded,
        "roboforge_qdd_loaded": rf_loaded_res,
        "roboforge_qdd_unloaded": rf_unloaded_res,
        "rival_odri_solo12": solo12_res,
        "roboforge_failures": failures,
        "verdict": "FAIL" if failures else "PASS",
    }


# =============================================================================
# DUEL 2: FPV Drone 5" (+ Coaxial X8) vs TBS Source One V5 + RoboNation SUAS
# =============================================================================

def _run_multirotor_mujoco_duel(
    *,
    name: str,
    auw_kg: float,
    wheelbase_m: float,
    prop_inch: float,
    max_thrust_per_motor_n: float,
    n_rotors: int = 4,
    coaxial: bool = False,
    crosswind_ms: float = 12.86,  # 25 kt
    frontal_area_m2: float = 0.018,
    cd_body: float = 1.05,
) -> dict[str, Any]:
    """Run MuJoCo 4.0 6-DOF closed-loop tests:
    1) 25 kt (12.86 m/s) crosswind station-keeping with 30% gusts
    2) 1-motor-out emergency descent & yaw/attitude controllability (quad vs coaxial X8)
    """
    arm_half = (wheelbase_m / 2.0) / math.sqrt(2.0)
    ixx = max(1.2e-3, auw_kg * (wheelbase_m**2) * 0.068)
    iyy = ixx
    izz = max(2.2e-3, auw_kg * (wheelbase_m**2) * 0.125)
    k_yaw = 0.016 * (prop_inch / 5.0)
    rho = 1.225

    xml = f"""
<mujoco model="{name}">
  <option timestep="0.002" gravity="0 0 -9.80665" integrator="RK4"/>
  <worldbody>
    <geom name="ground" type="plane" size="30 30 0.1" solref="0.01 0.9"/>
    <body name="drone" pos="0 0 3.0">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="{auw_kg:.4f}" diaginertia="{ixx:.6f} {iyy:.6f} {izz:.6f}"/>
      <geom name="hub" type="box" size="0.04 0.03 0.02" rgba="0.2 0.25 0.3 1"/>
      <geom name="s1" type="sphere" pos="{arm_half:.4f} {arm_half:.4f} -0.025" size="0.012"/>
      <geom name="s2" type="sphere" pos="{-arm_half:.4f} {arm_half:.4f} -0.025" size="0.012"/>
      <geom name="s3" type="sphere" pos="{-arm_half:.4f} {-arm_half:.4f} -0.025" size="0.012"/>
      <geom name="s4" type="sphere" pos="{arm_half:.4f} {-arm_half:.4f} -0.025" size="0.012"/>
    </body>
  </worldbody>
</mujoco>
"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "drone")
    dt = model.opt.timestep

    if coaxial and n_rotors == 8:
        # 4 arms x 2 coaxial rotors (top CCW/CW paired with bottom CW/CCW -> net yaw neutral per arm!)
        rotor_xy = np.array([
            [arm_half, arm_half], [arm_half, arm_half],
            [-arm_half, arm_half], [-arm_half, arm_half],
            [-arm_half, -arm_half], [-arm_half, -arm_half],
            [arm_half, -arm_half], [arm_half, -arm_half],
        ], dtype=np.float64)
        yaw_sign = np.array([1.0, -1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0], dtype=np.float64)
    else:
        rotor_xy = np.array([
            [arm_half, arm_half],
            [-arm_half, arm_half],
            [-arm_half, -arm_half],
            [arm_half, -arm_half],
        ], dtype=np.float64)
        yaw_sign = np.array([1.0, -1.0, 1.0, -1.0], dtype=np.float64)

    # Control effectiveness matrix B (4 x n_rotors): [Fz, tau_roll, tau_pitch, tau_yaw]^T = B @ f
    B = np.vstack([
        np.ones(n_rotors),
        rotor_xy[:, 1],
        -rotor_xy[:, 0],
        yaw_sign * k_yaw,
    ])

    def _apply(f_rot: np.ndarray, wind_f: np.ndarray) -> None:
        R = _quat_to_rotmat(data.qpos[3:7])
        wrench = B @ f_rot
        f_world = R @ np.array([0.0, 0.0, wrench[0]]) + wind_f
        tau_world = R @ wrench[1:4]
        data.xfrc_applied[bid, 0:3] = f_world
        data.xfrc_applied[bid, 3:6] = tau_world

    # --- Scenario A: 25 kt (12.86 m/s) Crosswind Station-Keeping ---
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, 3.0]
    B_pinv = np.linalg.pinv(B)
    max_tilt_deg = 0.0
    max_z_err = 0.0
    sat_steps = 0
    avg_throttle_sum = 0.0
    n_steps = int(4.0 / dt)

    for k in range(n_steps):
        t = k * dt
        pos = data.qpos[0:3]
        vel = data.qvel[0:3]
        roll, pitch, yaw = _quat_to_euler_xyz(data.qpos[3:7])
        wx, wy, wz = float(data.qvel[3]), float(data.qvel[4]), float(data.qvel[5])

        # Steady 25 kt wind + 30% gust envelope
        v_wind = crosswind_ms * (1.0 + 0.30 * math.sin(5.0 * t))
        v_rel_x = v_wind - float(vel[0])
        # Parasitic + rotor H-force drag (real quadrotor H-force ~1.6x parasitic drag at 13 m/s!)
        f_wx = 0.5 * rho * cd_body * frontal_area_m2 * 1.6 * v_rel_x * abs(v_rel_x)
        f_wy = -0.5 * rho * cd_body * frontal_area_m2 * float(vel[1]) * abs(float(vel[1]))
        wind_vec = np.array([f_wx, f_wy, 0.0])

        pitch_des = max(-0.70, min(0.70, -0.45 * float(pos[0]) - 0.50 * float(vel[0])))
        roll_des = max(-0.70, min(0.70, 0.45 * float(pos[1]) + 0.50 * float(vel[1])))
        cos_t = max(0.35, math.cos(roll) * math.cos(pitch))

        fz_cmd = auw_kg * (G + 14.0 * (3.0 - float(pos[2])) - 6.5 * float(vel[2])) / cos_t
        tr_cmd = auw_kg * wheelbase_m * (24.0 * (roll_des - roll) - 5.5 * wx)
        tp_cmd = auw_kg * wheelbase_m * (24.0 * (pitch_des - pitch) - 5.5 * wy)
        ty_cmd = auw_kg * wheelbase_m * (-3.0 * yaw - 1.0 * wz)

        f_raw = B_pinv @ np.array([fz_cmd, tr_cmd, tp_cmd, ty_cmd])
        if np.any(f_raw > max_thrust_per_motor_n):
            sat_steps += 1
        f_rot = np.clip(f_raw, 0.0, max_thrust_per_motor_n)
        avg_throttle_sum += float(np.mean(f_rot)) / max(max_thrust_per_motor_n, 1e-6)
        _apply(f_rot, wind_vec)
        mujoco.mj_step(model, data)

        tilt = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))
        max_tilt_deg = max(max_tilt_deg, tilt)
        max_z_err = max(max_z_err, abs(float(data.qpos[2]) - 3.0))

    avg_throttle_pct = round(100.0 * avg_throttle_sum / max(n_steps, 1), 1)
    power_margin_pct = round(100.0 - avg_throttle_pct, 1)

    # --- Scenario B: 1-Motor-Out (Rotor 0 fails at t = 0.4 s) ---
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, 5.0]
    B_fail = B.copy()
    B_fail[:, 0] = 0.0
    # For 8-rotor coaxial, B_fail still has rank 4! For 4-rotor quad, B_fail has rank 3 (cannot decouple yaw!)
    B_fail_pinv = np.linalg.pinv(B_fail)

    max_yaw_rate_dps = 0.0
    max_fail_tilt_deg = 0.0
    touchdown_vel_ms = 0.0
    n_fail_steps = int(3.5 / dt)
    for k in range(n_fail_steps):
        t = k * dt
        pos = data.qpos[0:3]
        vel = data.qvel[0:3]
        roll, pitch, yaw = _quat_to_euler_xyz(data.qpos[3:7])
        wx, wy, wz = float(data.qvel[3]), float(data.qvel[4]), float(data.qvel[5])

        if t < 0.4:
            fz_cmd = auw_kg * (G + 10.0 * (5.0 - float(pos[2])) - 5.0 * float(vel[2]))
            f_rot = np.clip(B_pinv @ np.array([fz_cmd, 0.0, 0.0, 0.0]), 0.0, max_thrust_per_motor_n)
        else:
            # Controlled descent at -1.2 m/s with full attitude + yaw stabilization attempt
            fz_cmd = auw_kg * (G + 5.0 * (-1.2 - float(vel[2])))
            tr_cmd = auw_kg * wheelbase_m * (-22.0 * roll - 5.0 * wx)
            tp_cmd = auw_kg * wheelbase_m * (-22.0 * pitch - 5.0 * wy)
            ty_cmd = auw_kg * wheelbase_m * (-3.0 * yaw - 1.2 * wz)
            f_raw = B_fail_pinv @ np.array([fz_cmd, tr_cmd, tp_cmd, ty_cmd])
            f_raw[0] = 0.0
            f_rot = np.clip(f_raw, 0.0, max_thrust_per_motor_n)

        _apply(f_rot, np.zeros(3))
        mujoco.mj_step(model, data)

        if t >= 0.4:
            max_yaw_rate_dps = max(max_yaw_rate_dps, abs(math.degrees(float(data.qvel[5]))))
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))
            max_fail_tilt_deg = max(max_fail_tilt_deg, tilt)
            if float(data.qpos[2]) <= 0.08:
                touchdown_vel_ms = abs(float(data.qvel[2]))
                break
    if touchdown_vel_ms == 0.0:
        touchdown_vel_ms = abs(float(data.qvel[2]))

    # Controllable emergency landing requires: touchdown <= 2.5 m/s, yaw spin < 60 deg/s, tilt < 30 deg
    motor_out_controllable = (touchdown_vel_ms <= 2.5) and (max_yaw_rate_dps < 60.0) and (max_fail_tilt_deg < 30.0)

    return {
        "crosswind_25kt": {
            "wind_ms": crosswind_ms,
            "max_tilt_deg": round(max_tilt_deg, 1),
            "max_altitude_error_m": round(max_z_err, 3),
            "avg_throttle_pct": avg_throttle_pct,
            "power_margin_pct": power_margin_pct,
            "saturation_pct": round(100.0 * sat_steps / max(n_steps, 1), 1),
            "suas_wind_pass": (max_tilt_deg < 35.0) and (power_margin_pct >= 25.0),
        },
        "motor_out_emergency": {
            "n_rotors_total": n_rotors,
            "n_rotors_surviving": n_rotors - 1,
            "max_yaw_rate_dps": round(max_yaw_rate_dps, 1),
            "max_tilt_deg": round(max_fail_tilt_deg, 1),
            "touchdown_vel_ms": round(touchdown_vel_ms, 2),
            "controllable_pass": motor_out_controllable,
        },
    }


def run_duel_2_fpv_drone(materials: dict[str, Any], printer: dict[str, Any]) -> dict[str, Any]:
    fpv_plugin = FpvDronePlugin()
    x8_plugin = HexacopterX8Plugin()

    mat_petg_cf = materials["petg_cf"]
    mat_pa12_cf = materials["pa12_cf"]
    mat_cf_plate = materials["carbon_plate"]

    with tempfile.TemporaryDirectory() as td:
        res_fpv_petg = fpv_plugin.generate(
            ProjectGenerateRequest(preset_id="freestyle_5in", material_id="petg_cf"),
            mat_petg_cf, printer, Path(td) / "fpv_petg", "duel2_petg",
        )
        res_fpv_pa12 = fpv_plugin.generate(
            ProjectGenerateRequest(preset_id="freestyle_5in", material_id="pa12_cf"),
            mat_pa12_cf, printer, Path(td) / "fpv_pa12", "duel2_pa12",
        )
        res_suas_7in = fpv_plugin.generate(
            ProjectGenerateRequest(preset_id="suas_endurance_7in", material_id="pa12_cf"),
            mat_pa12_cf, printer, Path(td) / "suas_7in", "duel2_suas7",
        )
        res_x8 = x8_plugin.generate(
            ProjectGenerateRequest(preset_id="coaxial_x8_cinelifter", material_id="pa12_cf"),
            mat_pa12_cf, printer, Path(td) / "x8", "duel2_x8",
        )

    m_petg = res_fpv_petg.metrics
    m_pa12 = res_fpv_pa12.metrics
    m_suas7 = res_suas_7in.metrics
    m_x8 = res_x8.metrics

    # 2A. Frame Stiffness-to-Weight & Arm 1st Bending Natural Frequency (v21.0 T-Beam Arms vs TBS Source One V5)
    def _arm_stiffness_tbeam(
        e_mpa: float, w_mm: float, t_mm: float, rib_w_mm: float, rib_h_mm: float, arm_len_mm: float, tip_mass_kg: float, frame_mass_g: float
    ) -> dict[str, float]:
        e_pa = e_mpa * 1e6
        a_f = w_mm * t_mm
        a_w = rib_w_mm * rib_h_mm
        y_bar = (a_f * (t_mm * 0.5) + a_w * (t_mm + rib_h_mm * 0.5)) / max(a_f + a_w, 1e-6)
        i_mm4 = (
            (w_mm * (t_mm**3) / 12.0 + a_f * ((t_mm * 0.5 - y_bar) ** 2))
            + (rib_w_mm * (rib_h_mm**3) / 12.0 + a_w * ((t_mm + rib_h_mm * 0.5 - y_bar) ** 2))
        )
        i_m4 = i_mm4 * 1e-12
        l_m = arm_len_mm / 1000.0
        k_nm = 3.0 * e_pa * i_m4 / (l_m**3)
        f1_hz = (1.0 / (2.0 * math.pi)) * math.sqrt(k_nm / max(tip_mass_kg, 0.01))
        stiff_to_weight = k_nm / (frame_mass_g / 1000.0)
        return {
            "arm_stiffness_n_per_m": round(k_nm, 1),
            "stiffness_to_weight_n_per_m_kg": round(stiff_to_weight, 1),
            "arm_1st_bending_hz": round(f1_hz, 1),
            "arm_i_mm4": round(i_mm4, 1),
        }

    # RoboForge 5" T-Beam: flange 15x4 mm + vertical rib 5.1x6 mm, free arm 75 mm
    rf_petg_stiff = _arm_stiffness_tbeam(
        mat_petg_cf["youngs_xy_mpa"], 15.0, 4.0, float(m_petg.get("arm_rib_w_mm", 5.1)), float(m_petg.get("arm_rib_h_mm", 6.0)), 75.0, 0.042, m_petg["frame_mass_g"]
    )
    rf_pa12_stiff = _arm_stiffness_tbeam(
        mat_pa12_cf["youngs_xy_mpa"], 15.0, 4.0, float(m_pa12.get("arm_rib_w_mm", 5.1)), float(m_pa12.get("arm_rib_h_mm", 6.0)), 75.0, 0.042, m_pa12["frame_mass_g"]
    )
    rf_suas7_stiff = _arm_stiffness_tbeam(
        mat_pa12_cf["youngs_xy_mpa"], 20.0, 5.0, float(m_suas7.get("arm_rib_w_mm", 6.8)), float(m_suas7.get("arm_rib_h_mm", 6.0)), 108.0, 0.062, m_suas7["frame_mass_g"]
    )
    # TBS Source One V5: 3K CF 55 GPa, flat 5.0 mm x 13.0 mm arms, free arm 78 mm, frame mass 123.5 g
    tbs_stiff = _arm_stiffness_tbeam(mat_cf_plate["youngs_xy_mpa"], 13.0, 5.0, 0.0, 0.0, 78.0, 0.042, 123.5)
    motor_1x_cruise_hz = 250.0
    motor_1x_peak_hz = 22500.0 / 60.0

    # 2B & 2D. MuJoCo 4.0 25 kt Crosswind + 1-Motor-Out (FPV 5" vs SUAS Endurance 7" vs TBS Source One V5 vs Coaxial X8)
    fpv_sim = _run_multirotor_mujoco_duel(
        name="roboforge_fpv_5in",
        auw_kg=m_pa12["auw_mass_g"] / 1000.0,
        wheelbase_m=m_pa12["wheelbase_mm"] / 1000.0,
        prop_inch=5.0,
        max_thrust_per_motor_n=(m_pa12["bemt_thrust_per_motor_g"] / 1000.0) * G,
        n_rotors=4,
        coaxial=False,
        crosswind_ms=12.86,
    )
    suas7_sim = _run_multirotor_mujoco_duel(
        name="roboforge_suas_endurance_7in",
        auw_kg=m_suas7["auw_mass_g"] / 1000.0,
        wheelbase_m=m_suas7["wheelbase_mm"] / 1000.0,
        prop_inch=7.0,
        max_thrust_per_motor_n=(m_suas7["bemt_thrust_per_motor_g"] / 1000.0) * G,
        n_rotors=4,
        coaxial=False,
        crosswind_ms=12.86,
        frontal_area_m2=0.022,
    )
    tbs_sim = _run_multirotor_mujoco_duel(
        name="tbs_source_one_v5",
        auw_kg=0.655,
        wheelbase_m=0.226,
        prop_inch=5.0,
        max_thrust_per_motor_n=(1450.0 / 1000.0) * G,
        n_rotors=4,
        coaxial=False,
        crosswind_ms=12.86,
    )
    x8_sim = _run_multirotor_mujoco_duel(
        name="roboforge_coaxial_x8",
        auw_kg=m_x8["auw_mass_g"] / 1000.0,
        wheelbase_m=0.236,
        prop_inch=m_x8["prop_inch"],
        max_thrust_per_motor_n=(m_x8["total_thrust_g"] / 8.0 / 1000.0) * G,
        n_rotors=8,
        coaxial=True,
        crosswind_ms=12.86,
        frontal_area_m2=0.048,
    )

    # 2C. 40 °C Ambient Motor/ESC Thermal Soak & Endurance under 25 kt (12.86 m/s) crosswind (with H-force drag!)
    therm_petg = simulate_coupled_drone_mission(
        auw_g=m_petg["auw_mass_g"],
        prop_inch=5.0,
        bemt_thrust_per_motor_g=m_petg["bemt_thrust_per_motor_g"],
        bemt_power_per_motor_w=m_petg["bemt_power_per_motor_w"],
        motor_rpm_nom=22500.0,
        arm_width_mm=15.0,
        cells_s=6,
        battery_mah=1300.0,
        ambient_temp_c=40.0,
        v_wind_ms=12.86,
        material_id="petg_cf",
        n_rotors=4,
    )
    therm_pa12 = simulate_coupled_drone_mission(
        auw_g=m_pa12["auw_mass_g"],
        prop_inch=5.0,
        bemt_thrust_per_motor_g=m_pa12["bemt_thrust_per_motor_g"],
        bemt_power_per_motor_w=m_pa12["bemt_power_per_motor_w"],
        motor_rpm_nom=22500.0,
        arm_width_mm=15.0,
        cells_s=6,
        battery_mah=1300.0,
        ambient_temp_c=40.0,
        v_wind_ms=12.86,
        material_id="pa12_cf",
        n_rotors=4,
    )
    therm_suas7 = simulate_coupled_drone_mission(
        auw_g=m_suas7["auw_mass_g"],
        prop_inch=7.0,
        bemt_thrust_per_motor_g=m_suas7["bemt_thrust_per_motor_g"],
        bemt_power_per_motor_w=m_suas7["bemt_power_per_motor_w"],
        motor_rpm_nom=15200.0,
        arm_width_mm=20.0,
        cells_s=6,
        battery_mah=float(m_suas7.get("battery_mah", 5000.0)),
        cell_ir_mohm=14.0,
        ambient_temp_c=40.0,
        v_wind_ms=12.86,
        material_id="pa12_cf",
        n_rotors=4,
        cell_cutoff_v=3.20,  # 21700 Li-Ion safe discharge cutoff
    )

    # Vented 4-in-1 ESC thermal model (v20.0/v21.0 bottom-plate ESC cooling slots -> forced 25 kt airflow R_th = 1.45 K/W vs 3.2 K/W sealed)
    i_pack_5in_25kt = max(14.5, (m_pa12["auw_mass_g"] / 1000.0) * 28.0 / max(math.cos(math.radians(fpv_sim["crosswind_25kt"]["max_tilt_deg"])), 0.5))
    p_elec_5in_25kt = i_pack_5in_25kt * (6.0 * 3.80)
    r_th_esc_rf = 1.45 if m_pa12.get("esc_vented", False) else 3.2
    esc_temp_5in_c = round(40.0 + (p_elec_5in_25kt * 0.06) * r_th_esc_rf, 1)

    # SUAS Endurance 7" 25 kt crosswind current & ESC temperature
    suas7_tilt_rad = math.radians(suas7_sim["crosswind_25kt"]["max_tilt_deg"])
    suas7_eff_g_w = max(7.0, float(m_suas7.get("bemt_efficiency_g_per_w", 9.5)) * 0.78)  # derated for 25 kt H-force
    p_elec_suas7_25kt = (m_suas7["auw_mass_g"] / max(math.cos(suas7_tilt_rad), 0.65)) / suas7_eff_g_w / 0.86 + 10.0
    i_pack_suas7_25kt = p_elec_suas7_25kt / (6.0 * 3.70)
    suas7_real_flight_time_min = round(min(therm_suas7["flight_time_min"], (5.0 * 0.85 / i_pack_suas7_25kt) * 60.0), 2)
    esc_temp_suas7_c = round(40.0 + (p_elec_suas7_25kt * 0.06) * 1.45, 1)

    q_motor_loss_5in_w = ((i_pack_5in_25kt / 4.0) ** 2) * 0.055 * 2.5 + 0.05 * (p_elec_5in_25kt / 4.0)
    real_stator_40c = round(40.0 + q_motor_loss_5in_w / 0.22, 1)
    real_mount_40c = round(40.0 + 0.72 * (real_stator_40c - 40.0), 1)
    tbs_p_elec_w = (0.655 * 24.0 / max(math.cos(math.radians(tbs_sim["crosswind_25kt"]["max_tilt_deg"])), 0.5)) * (6.0 * 3.80)
    tbs_esc_temp_c = round(40.0 + (tbs_p_elec_w * 0.055) * 2.4, 1)

    suas_min_endurance_min = 15.0
    failures = []
    if (rf_pa12_stiff["arm_stiffness_n_per_m"] < tbs_stiff["arm_stiffness_n_per_m"] * 0.25) or (rf_pa12_stiff["arm_1st_bending_hz"] <= 80.0):
        failures.append(
            f"Frame Stiffness FAIL vs TBS Source One V5: RoboForge PA12-CF T-Beam arm k={rf_pa12_stiff['arm_stiffness_n_per_m']} N/m "
            f"(f1={rf_pa12_stiff['arm_1st_bending_hz']} Hz) vs TBS 5 mm 3K Carbon k={tbs_stiff['arm_stiffness_n_per_m']} N/m."
        )
    if (not suas7_sim["crosswind_25kt"]["suas_wind_pass"]) or (not x8_sim["crosswind_25kt"]["suas_wind_pass"]):
        failures.append(
            f"25 kt (12.86 m/s) Crosswind Station-Keeping FAIL (SUAS < 35° tilt): SUAS 7\" tilts to {suas7_sim['crosswind_25kt']['max_tilt_deg']}°, "
            f"Coaxial X8 tilts to {x8_sim['crosswind_25kt']['max_tilt_deg']}°."
        )
    if suas7_real_flight_time_min < suas_min_endurance_min:
        failures.append(
            f"SUAS Endurance FAIL: RoboForge SUAS 7\" 6S 5000 mAh Li-Ion achieves {suas7_real_flight_time_min} min at 25 kt crosswind "
            f"(multiphysics_propulsion={therm_suas7['flight_time_min']} min) vs SUAS >= {suas_min_endurance_min} min."
        )
    petg_thermal_pass = (78.0 - real_mount_40c) >= 10.0 and real_stator_40c <= 115.0
    pa12_thermal_pass = (135.0 - real_mount_40c) >= 10.0 and real_stator_40c <= 115.0
    if not petg_thermal_pass:
        failures.append(
            f"40 °C Thermal Soak FAIL (PETG-CF): motor mount reaches {real_mount_40c} °C vs PETG-CF HDT 78 °C."
        )
    if esc_temp_5in_c > 85.0 or esc_temp_suas7_c > 85.0:
        failures.append(
            f"40 °C ESC Thermal Soak FAIL: 5\" ESC={esc_temp_5in_c} °C, SUAS 7\" ESC={esc_temp_suas7_c} °C (> 85 °C limit)."
        )
    if not x8_sim["motor_out_emergency"]["controllable_pass"]:
        failures.append(
            f"1-Motor-Out Controllability FAIL (Coaxial X8): yaw={x8_sim['motor_out_emergency']['max_yaw_rate_dps']} deg/s, "
            f"tilt={x8_sim['motor_out_emergency']['max_tilt_deg']}°, touchdown={x8_sim['motor_out_emergency']['touchdown_vel_ms']} m/s."
        )

    return {
        "duel": "Duel 2 — FPV 5\" T-Beam + SUAS Endurance 7\" + Coaxial X8 vs TBS Source One V5 + RoboNation SUAS",
        "stiffness_comparison": {
            "roboforge_fpv_petg_cf_tbeam": {**rf_petg_stiff, "frame_mass_g": m_petg["frame_mass_g"], "auw_g": m_petg["auw_mass_g"]},
            "roboforge_fpv_pa12_cf_tbeam": {**rf_pa12_stiff, "frame_mass_g": m_pa12["frame_mass_g"], "auw_g": m_pa12["auw_mass_g"]},
            "roboforge_suas_7in_tbeam": {**rf_suas7_stiff, "frame_mass_g": m_suas7["frame_mass_g"], "auw_g": m_suas7["auw_mass_g"]},
            "rival_tbs_source_one_v5": {**tbs_stiff, "frame_mass_g": 123.5, "auw_g": 655.0},
            "pid_bandwidth_hz": [30.0, 80.0],
            "motor_1x_rpm_band_hz": [motor_1x_cruise_hz, motor_1x_peak_hz],
        },
        "mujoco_flight_duel": {
            "roboforge_fpv_5in": fpv_sim,
            "roboforge_suas_endurance_7in": suas7_sim,
            "rival_tbs_source_one_v5": tbs_sim,
            "roboforge_coaxial_x8": x8_sim,
        },
        "thermal_soak_40c_25kt": {
            "roboforge_fpv_5in_petg_cf": {
                "multiphysics_sim_flight_time_min": therm_petg["flight_time_min"],
                "real_stator_temp_c": real_stator_40c,
                "real_mount_temp_c": real_mount_40c,
                "material_hdt_c": 78.0,
                "hdt_margin_c": round(78.0 - real_mount_40c, 1),
                "thermal_pass": petg_thermal_pass,
            },
            "roboforge_fpv_5in_pa12_cf": {
                "multiphysics_sim_flight_time_min": therm_pa12["flight_time_min"],
                "real_stator_temp_c": real_stator_40c,
                "real_mount_temp_c": real_mount_40c,
                "material_hdt_c": 135.0,
                "hdt_margin_c": round(135.0 - real_mount_40c, 1),
                "thermal_pass": pa12_thermal_pass,
                "esc_4in1_vented_temp_c": esc_temp_5in_c,
                "pack_current_25kt_a": round(i_pack_5in_25kt, 1),
            },
            "roboforge_suas_endurance_7in": {
                "real_flight_time_25kt_min": suas7_real_flight_time_min,
                "multiphysics_sim_flight_time_min": therm_suas7["flight_time_min"],
                "rotor_h_force_n": therm_suas7["rotor_h_force_n"],
                "esc_4in1_vented_temp_c": esc_temp_suas7_c,
                "pack_current_25kt_a": round(i_pack_suas7_25kt, 1),
                "mount_peak_temp_c": therm_suas7["mount_peak_temp_c"],
                "hdt_margin_c": therm_suas7["hdt_margin_c"],
            },
            "rival_tbs_source_one_v5": {
                "esc_4in1_temp_c": tbs_esc_temp_c,
                "material_hdt_c": 140.0,
            },
        },
        "roboforge_failures": failures,
        "verdict": "FAIL" if failures else "PASS",
    }


# =============================================================================
# DUEL 3: Underwater ROV vs BlueROV2 + RoboNation RoboSub Rules
# =============================================================================

def run_duel_3_underwater_rov(materials: dict[str, Any], printer: dict[str, Any]) -> dict[str, Any]:
    plugin = UnderwaterROVPlugin()
    mat_pa12 = materials["pa12_cf"]
    mat_al = materials["al6061_t6"]

    with tempfile.TemporaryDirectory() as td:
        res_rov = plugin.generate(
            ProjectGenerateRequest(
                preset_id="rov_explorer_100m",
                material_id="pa12_cf",
                params={"hull_wall_mm": 8.0, "target_depth_m": 200.0, "syntactic_foam_cm3": 1250.0},
            ),
            mat_pa12, printer, Path(td) / "rov", "duel3_rov",
        )
    m_rov = res_rov.metrics

    rho_sw = 1025.0
    v_curr_ms = 2.5 * 0.514444  # 2.5 kt = 1.2861 m/s

    # 3A. Hydrodynamic Drag at 2.5 kt (1.286 m/s) vs Thruster Reserve (v21.0: 3.5" @ 4000 RPM!)
    rf_cd_a_real = 0.0456
    rf_drag_25kt_n = 0.5 * rho_sw * rf_cd_a_real * (v_curr_ms**2)

    # Thruster bollard pull vs forward inflow advance-ratio degradation (v20.0/v21.0 upgraded 3.5" @ 4000 RPM):
    d_m = 3.5 * 0.0254
    n_rps = 4000.0 / 60.0
    j_adv = v_curr_ms / (n_rps * d_m)
    j_zero_thrust = 0.78 * 1.05  # pitch/D * 1.05 ≈ 0.819
    inflow_thrust_factor = max(0.15, 1.0 - (j_adv / j_zero_thrust))
    rf_bollard_surge_n = m_rov["total_surge_kgf"] * G
    rf_avail_surge_25kt_n = rf_bollard_surge_n * inflow_thrust_factor
    rf_thrust_reserve_pct = round(100.0 * (rf_avail_surge_25kt_n - rf_drag_25kt_n) / max(rf_avail_surge_25kt_n, 0.1), 1)
    rf_drag_pass = rf_thrust_reserve_pct >= 30.0

    # BlueROV2 Heavy (4 vectored T200 horizontal at 45 deg): bollard = 4 * 51.5 * cos(45) = 145.7 N
    # T200 pitch/D ~ 0.90, 3800 RPM -> inflow factor at 1.286 m/s ~ 0.68
    bluerov_cd_a = 0.075  # 338x254 mm open frame, Cd ~ 0.87
    bluerov_drag_25kt_n = 0.5 * rho_sw * bluerov_cd_a * (v_curr_ms**2)
    bluerov_avail_surge_25kt_n = 145.7 * 0.68
    bluerov_reserve_pct = round(100.0 * (bluerov_avail_surge_25kt_n - bluerov_drag_25kt_n) / bluerov_avail_surge_25kt_n, 1)

    # 3B. Buoyancy Margin & Heave Trim
    rf_net_buoy_g = float(m_rov["net_buoyancy_g"])
    rf_mass_g = float(m_rov["rov_mass_g"])
    rf_buoy_pct = round(100.0 * rf_net_buoy_g / max(rf_mass_g, 1.0), 2)
    # RoboSub rule: slightly positive buoyancy (+0.5% to +4.0% of mass) so ROV surfaces safely without overloading heave thrusters
    rf_heave_fight_pct = round(100.0 * (abs(rf_net_buoy_g) / 1000.0) / max(m_rov["total_heave_kgf"], 0.1), 1)
    rf_buoy_pass = (0.5 <= rf_buoy_pct <= 4.0) and (rf_heave_fight_pct <= 25.0)

    # 3C. 200 m Collapse Safety Factor (Buckling + Hoop Yield + Flat 12 mm Endcap Bending)
    depth_test_m = 200.0
    p_200m_mpa = (rho_sw * G * depth_test_m) / 1e6  # ~2.010 MPa
    # RoboForge PA12-CF 200 m rated hull: OD=90 mm, t=8 mm, r_in=37 mm, cap_t=12 mm, L_bay=70 mm
    rf_collapse_depth_m = float(m_rov["collapse_depth_m"])
    rf_buckling_sf_200m = round(rf_collapse_depth_m / depth_test_m, 2)
    rf_hoop_mpa_200m = round(p_200m_mpa * 45.0 / 8.0, 2)
    rf_hoop_sf_200m = round(float(mat_pa12["yield_xy_mpa"]) / rf_hoop_mpa_200m, 2)
    # Clamped circular flat endcap bending stress: sigma_max = 0.75 * P * (r_in / cap_t)^2
    rf_cap_bend_mpa_200m = round(0.75 * p_200m_mpa * ((37.0 / 12.0) ** 2), 2)
    rf_cap_sf_200m = round(float(mat_pa12["yield_xy_mpa"]) / rf_cap_bend_mpa_200m, 2)
    rf_min_200m_sf = min(rf_buckling_sf_200m, rf_hoop_sf_200m, rf_cap_sf_200m)
    rf_200m_pass = rf_min_200m_sf >= 2.0

    # BlueROV2 Aluminum 6061-T6 300m hull: OD=114.3 mm, t=4.5 mm, L=298 mm, E=68900 MPa, yield=276 MPa
    r_al, t_al, l_al = 0.05715, 0.0045, 0.298
    p_crit_al_mpa = (0.807 * mat_al["youngs_xy_mpa"] * (t_al**2) / (l_al * r_al)) * (((1.0 / (1.0 - 0.33**2)) ** 0.75) * ((t_al / r_al) ** 0.5))
    al_collapse_m = round((p_crit_al_mpa * 1e6) / (rho_sw * G), 1)
    al_buckling_sf_200m = round(al_collapse_m / depth_test_m, 2)
    al_hoop_sf_200m = round(mat_al["yield_xy_mpa"] / (p_200m_mpa * 57.15 / 4.5), 2)

    # 3D. Sealed LiPo / ESC Thermal Soak (45 min continuous operation inside sealed dry hull, 0 ventilation!)
    # Internal heat load during 2.5 kt station-keeping:
    # 6 ESCs (92% eff on ~180 W thruster electrical draw -> 14.4 W) + Companion computer/FC/camera (18 W) + 4S LiPo I^2*R (15A^2 * 0.035 Ohm = 7.9 W) = ~40.3 W
    q_internal_w = 40.3
    t_water_c = 22.0  # RoboSub Transdec pool / coastal water temperature (22 °C)

    def _simulate_sealed_hull_thermal(
        *,
        r_out_m: float,
        r_in_m: float,
        length_m: float,
        k_wall_w_mk: float,
        c_internal_j_k: float,
        q_w: float,
        duration_s: float = 2700.0,  # 45 min
    ) -> dict[str, float]:
        a_in = 2.0 * math.pi * r_in_m * length_m + 2.0 * math.pi * (r_in_m**2)
        a_out = 2.0 * math.pi * r_out_m * length_m + 2.0 * math.pi * (r_out_m**2)
        h_int_air = 6.0   # stagnant natural convection inside sealed cylinder (W/m^2·K)
        h_ext_sw = 450.0  # forced seawater convection at 1.29 m/s (W/m^2·K)
        r_conv_in = 1.0 / (h_int_air * a_in)
        r_cond_wall = math.log(r_out_m / r_in_m) / (2.0 * math.pi * k_wall_w_mk * length_m)
        r_conv_out = 1.0 / (h_ext_sw * a_out)
        r_total_kw = r_conv_in + r_cond_wall + r_conv_out

        # Time-stepped transient ODE (dt = 1.0 s)
        t_air = t_water_c
        for _ in range(int(duration_s)):
            q_out = (t_air - t_water_c) / r_total_kw
            t_air += ((q_w - q_out) / c_internal_j_k) * 1.0

        # LiPo cells sit in stagnant air + own internal I^2R (~8 W, R_cell_to_air ~ 1.2 K/W)
        t_lipo_45m = t_air + 8.0 * 1.2
        # ESC MOSFET board (~14.4 W, R_esc_to_air ~ 2.2 K/W in polymer hull; direct aluminum tray ~0.6 K/W in BlueROV2)
        r_esc_to_air = 0.6 if k_wall_w_mk > 50.0 else 2.2
        t_esc_45m = t_air + 14.4 * r_esc_to_air
        t_steady_air = t_water_c + q_w * r_total_kw
        return {
            "r_total_k_per_w": round(r_total_kw, 3),
            "r_wall_k_per_w": round(r_cond_wall, 3),
            "r_int_air_k_per_w": round(r_conv_in, 3),
            "internal_air_45min_c": round(t_air, 1),
            "steady_state_air_c": round(t_steady_air, 1),
            "lipo_cell_45min_c": round(t_lipo_45m, 1),
            "esc_45min_c": round(t_esc_45m, 1),
        }

    # RoboForge PA12-CF hull + v20.0/v21.0 Anodized Al6061-T6 Rear Heatsink Endcap Plate (R_th_al = 0.32 K/W || R_hull = 3.07 K/W -> R_eff = 0.29 K/W)
    rf_therm_bare = _simulate_sealed_hull_thermal(
        r_out_m=0.045, r_in_m=0.039, length_m=0.210, k_wall_w_mk=0.35, c_internal_j_k=750.0, q_w=q_internal_w,
    )
    has_al_heatsink = "sealed_lipo_temp_45m_c" in m_rov
    if has_al_heatsink:
        r_heatsink_eff = 1.0 / ((1.0 / rf_therm_bare["r_total_k_per_w"]) + (1.0 / 0.32))
        t_rf_air = t_water_c
        for _ in range(2700):
            t_rf_air += ((q_internal_w - (t_rf_air - t_water_c) / r_heatsink_eff) / 850.0) * 1.0
        rf_therm = {
            "r_total_k_per_w": round(r_heatsink_eff, 3),
            "r_wall_k_per_w": rf_therm_bare["r_wall_k_per_w"],
            "r_int_air_k_per_w": rf_therm_bare["r_int_air_k_per_w"],
            "al6061_heatsink_endcap": True,
            "internal_air_45min_c": round(t_rf_air, 1),
            "steady_state_air_c": round(t_water_c + q_internal_w * r_heatsink_eff, 1),
            "lipo_cell_45min_c": round(t_rf_air + 8.0 * 0.9, 1),
            "esc_45min_c": round(t_rf_air + 14.4 * 0.7, 1),
        }
    else:
        rf_therm = rf_therm_bare
    # BlueROV2 Aluminum 6061-T6 hull: k = 167 W/(m·K), internal tray conducts directly to Al tube (effective h_int ~ 45 W/m^2K)
    # Model BlueROV2 with its larger 114x298 mm Al hull + aluminum electronics tray thermal path
    al_a_in = 2.0 * math.pi * 0.0526 * 0.298 + 2.0 * math.pi * (0.0526**2)
    al_r_eff = (1.0 / (35.0 * al_a_in)) + math.log(0.05715 / 0.0526) / (2.0 * math.pi * 167.0 * 0.298) + (1.0 / (450.0 * al_a_in))
    t_al_air = t_water_c
    for _ in range(2700):
        t_al_air += ((q_internal_w - (t_al_air - t_water_c) / al_r_eff) / 1450.0) * 1.0
    bluerov_therm = {
        "r_total_k_per_w": round(al_r_eff, 3),
        "internal_air_45min_c": round(t_al_air, 1),
        "lipo_cell_45min_c": round(t_al_air + 8.0 * 0.8, 1),
        "esc_45min_c": round(t_al_air + 14.4 * 0.6, 1),
    }

    rf_therm_pass = (rf_therm["lipo_cell_45min_c"] <= 60.0) and (rf_therm["esc_45min_c"] <= 85.0)

    failures = []
    if not rf_drag_pass:
        failures.append(
            f"2.5 kt (1.29 m/s) Current Drag FAIL: real drag={rf_drag_25kt_n:.1f} N vs inflow-derated surge thrust={rf_avail_surge_25kt_n:.1f} N "
            f"(reserve={rf_thrust_reserve_pct}% < 30% RoboSub minimum; BlueROV2 has {bluerov_reserve_pct}% reserve)."
        )
    if not rf_buoy_pass:
        failures.append(
            f"Buoyancy Trim FAIL: net buoyancy {rf_net_buoy_g:+.1f} g ({rf_buoy_pct:+.1f}% of mass, heave fight={rf_heave_fight_pct}% of vertical thrust) "
            f"outside RoboSub neutral/slight-positive band (+0.5%..+4.0%)."
        )
    if not rf_200m_pass:
        failures.append(
            f"200 m Collapse SF FAIL: buckling SF={rf_buckling_sf_200m}, hoop SF={rf_hoop_sf_200m}, endcap SF={rf_cap_sf_200m} "
            f"(min SF={rf_min_200m_sf} < 2.0 required; BlueROV2 Al6061 buckling SF={al_buckling_sf_200m})."
        )
    if not rf_therm_pass:
        failures.append(
            f"45-Min Sealed Hull Thermal Soak CATASTROPHIC FAIL: PA12-CF hull (k=0.35 W/m·K, R_th={rf_therm['r_total_k_per_w']} K/W) "
            f"heats internal air to {rf_therm['internal_air_45min_c']} °C, LiPo cells to {rf_therm['lipo_cell_45min_c']} °C (> 60 °C thermal runaway limit!), "
            f"and ESCs to {rf_therm['esc_45min_c']} °C (> 85 °C limit)! BlueROV2 Al6061 stays at LiPo {bluerov_therm['lipo_cell_45min_c']} °C / ESC {bluerov_therm['esc_45min_c']} °C."
        )

    return {
        "duel": "Duel 3 — Underwater ROV vs BlueROV2 Heavy + RoboNation RoboSub",
        "roboforge_generated_metrics": m_rov,
        "current_25kt_hydrodynamics": {
            "current_ms": round(v_curr_ms, 3),
            "roboforge": {
                "real_cd_a_m2": rf_cd_a_real,
                "reported_hardcoded_cd_a_m2": 0.032,
                "drag_n": round(rf_drag_25kt_n, 2),
                "bollard_surge_n": round(rf_bollard_surge_n, 2),
                "advance_ratio_j": round(j_adv, 3),
                "inflow_derated_surge_n": round(rf_avail_surge_25kt_n, 2),
                "thruster_reserve_pct": rf_thrust_reserve_pct,
                "pass": rf_drag_pass,
            },
            "rival_bluerov2_heavy": {
                "cd_a_m2": bluerov_cd_a,
                "drag_n": round(bluerov_drag_25kt_n, 2),
                "inflow_derated_surge_n": round(bluerov_avail_surge_25kt_n, 2),
                "thruster_reserve_pct": bluerov_reserve_pct,
            },
        },
        "buoyancy_trim": {
            "roboforge_net_buoyancy_g": rf_net_buoy_g,
            "roboforge_buoyancy_pct_mass": rf_buoy_pct,
            "roboforge_heave_fight_pct": rf_heave_fight_pct,
            "rival_bluerov2_net_buoyancy_g": 150.0,
            "rival_bluerov2_buoyancy_pct_mass": 1.3,
            "pass": rf_buoy_pass,
        },
        "depth_200m_collapse": {
            "pressure_200m_mpa": round(p_200m_mpa, 3),
            "roboforge_pa12_cf": {
                "collapse_depth_m": rf_collapse_depth_m,
                "buckling_sf_200m": rf_buckling_sf_200m,
                "hoop_stress_mpa": rf_hoop_mpa_200m,
                "hoop_sf_200m": rf_hoop_sf_200m,
                "endcap_bend_stress_mpa": rf_cap_bend_mpa_200m,
                "endcap_sf_200m": rf_cap_sf_200m,
                "min_sf_200m": rf_min_200m_sf,
                "pass": rf_200m_pass,
            },
            "rival_bluerov2_al6061": {
                "collapse_depth_m": al_collapse_m,
                "buckling_sf_200m": al_buckling_sf_200m,
                "hoop_sf_200m": al_hoop_sf_200m,
            },
        },
        "sealed_thermal_soak_45min": {
            "internal_heat_load_w": q_internal_w,
            "water_temp_c": t_water_c,
            "roboforge_pa12_cf": {**rf_therm, "pass": rf_therm_pass},
            "rival_bluerov2_al6061": bluerov_therm,
        },
        "roboforge_failures": failures,
        "verdict": "FAIL" if failures else "PASS",
    }


# =============================================================================
# DUEL 4: Rover 4WD + Robotic Arm vs NASA JPL Open Source Rover + Mars URC
# =============================================================================

def run_duel_4_rover_and_arm(materials: dict[str, Any], printer: dict[str, Any]) -> dict[str, Any]:
    rover_plugin = Rover4WDPlugin()
    mat_pa12 = materials["pa12_cf"]

    with tempfile.TemporaryDirectory() as td:
        res_rover = rover_plugin.generate(
            ProjectGenerateRequest(
                preset_id="urc_mars_6wd",
                material_id="pa12_cf",
            ),
            mat_pa12, printer, Path(td) / "rover", "duel4_rover",
        )
    m_rov = res_rover.metrics
    rover_mass_kg = float(m_rov["total_mass_g"]) / 1000.0
    rover_wheel_d_m = float(m_rov.get("wheel_d_mm", 100.0)) / 1000.0
    rover_wheel_w_m = float(m_rov.get("wheel_w_mm", 42.0)) / 1000.0
    rover_wheel_r_m = rover_wheel_d_m / 2.0
    rover_wheel_count = int(m_rov.get("wheel_count", 6))
    rover_is_6wd_rb = (rover_wheel_count == 6) and (str(m_rov.get("suspension_mode", "")) == "rocker_bogie")
    rover_total_tq_nm = float(m_rov["total_torque_nm"])  # 6 * 2.0 = 12.0 N·m continuous
    rover_stall_tq_nm = float(m_rov.get("stall_torque_nm", rover_total_tq_nm * 2.0))  # 24.0 N·m peak/stall
    rover_wheelbase_m = float(m_rov["wheelbase_mm"]) / 1000.0  # 340 mm
    rover_com_aft_m = float(m_rov.get("com_aft_offset_mm", 0.0)) / 1000.0

    # NASA JPL Open Source Rover (6WD Rocker-Bogie) reference specs
    jpl_mass_kg = 11.5
    jpl_wheel_r_m = 0.120 / 2.0  # 60 mm
    jpl_cont_tq_nm = 6.0 * 1.8   # 10.8 N·m continuous
    jpl_stall_tq_nm = 6.0 * 4.5  # 27.0 N·m stall
    jpl_wheelbase_m = 0.600

    # Robotic Arm presets from RoboForge arm_presets.json
    arm_presets = load_arm_presets()["presets"]
    ar4_cfg = arm_presets["ar4_industrial"]["defaults"]
    parol6_cfg = arm_presets["parol6_desktop"]["defaults"]

    # Estimate mounted arm mass (AR4-MK5 ~ 5.5 kg, PAROL6 ~ 3.8 kg)
    ar4_arm_mass_kg = 5.5
    rover_with_arm_mass_kg = round(rover_mass_kg + ar4_arm_mass_kg, 2)

    # ------------------------------------------------------------------
    # 4A. 35° Loose Sand Climb (C_rr = 0.18, mu_sand = 0.60)
    # ------------------------------------------------------------------
    slope_rad = math.radians(35.0)
    c_rr = 0.18
    grade_factor = math.sin(slope_rad) + c_rr * math.cos(slope_rad)  # 0.5736 + 0.1474 = 0.7210

    rf_alone_req_tq_35 = round(rover_mass_kg * G * grade_factor * rover_wheel_r_m, 3)
    rf_armed_req_tq_35 = round(rover_with_arm_mass_kg * G * grade_factor * rover_wheel_r_m, 3)
    rf_alone_sand_sf = round(rover_total_tq_nm / max(rf_alone_req_tq_35, 1e-4), 2)
    rf_armed_sand_sf = round(rover_total_tq_nm / max(rf_armed_req_tq_35, 1e-4), 2)

    # Wide 6WD grouser wheels on loose sand: contact patch ~ wheel_w * (0.38 * wheel_d)
    contact_len_m = 0.38 * rover_wheel_d_m
    rf_ground_pressure_kpa = round((rover_with_arm_mass_kg * G / rover_wheel_count) / (rover_wheel_w_m * contact_len_m) / 1000.0, 1)
    # JPL OSR: 6 wide 50 mm x 120 mm grouser wheels
    jpl_req_tq_35 = round(jpl_mass_kg * G * grade_factor * jpl_wheel_r_m, 3)
    jpl_cont_sand_sf = round(jpl_cont_tq_nm / jpl_req_tq_35, 2)
    jpl_stall_sand_sf = round(jpl_stall_tq_nm / jpl_req_tq_35, 2)
    jpl_ground_pressure_kpa = round((jpl_mass_kg * G / 6.0) / (0.050 * 0.045) / 1000.0, 1)

    sand_pass = (rf_armed_sand_sf >= 1.25) and (rf_alone_sand_sf >= 1.25)

    # ------------------------------------------------------------------
    # 4B. 1.5×R Rock Obstacle Climb Torque (True 6WD Rocker-Bogie vs JPL OSR)
    # ------------------------------------------------------------------
    rf_step_h_mm = round(1.5 * rover_wheel_r_m * 1000.0, 1)
    jpl_step_h_mm = round(1.5 * jpl_wheel_r_m * 1000.0, 1)
    rb_k = 1.65 if rover_is_6wd_rb else 1.85
    rf_rock_req_tq_nm = round(rb_k * rover_with_arm_mass_kg * G * rover_wheel_r_m, 2)
    rf_rock_alone_req_tq_nm = round(rb_k * rover_mass_kg * G * rover_wheel_r_m, 2)
    rf_rock_sf_armed = round(rover_stall_tq_nm / max(rf_rock_req_tq_nm, 0.01), 2)
    rf_rock_sf_alone = round(rover_stall_tq_nm / max(rf_rock_alone_req_tq_nm, 0.01), 2)
    jpl_rock_req_tq_nm = round(1.65 * jpl_mass_kg * G * jpl_wheel_r_m, 2)
    jpl_rock_sf_stall = round(jpl_stall_tq_nm / jpl_rock_req_tq_nm, 2)
    rock_pass = rover_is_6wd_rb and (rf_rock_sf_armed >= 1.20)

    # ------------------------------------------------------------------
    # 4C. Robotic Arm 5 N·m Valve-Turning + 2 kg Tool Retrieval at Full Horizontal Extension
    # ------------------------------------------------------------------
    def _audit_arm_urc(cfg: dict[str, Any], mat: dict[str, Any]) -> dict[str, Any]:
        l1 = cfg["upper_arm_mm"] / 1000.0
        l2 = cfg["forearm_mm"] / 1000.0
        l3 = cfg["wrist_mm"] / 1000.0
        reach_m = l1 + l2 + l3
        # Link + motor masses consistent with arm_kinematics.py
        m_links = [0.45, 0.35, 0.20]
        m_motors = [0.65, 0.55, 0.35]
        # Full horizontal extension: q = [0, 0, 0] with 2.0 kg tool retrieval + gentle 2 rad/s^2 lift accel
        dyn = compute_rnea_lugre_torques(
            l_m=(l1, l2, l3),
            m_links_kg=m_links,
            m_motors_kg=m_motors,
            payload_kg=2.0,
            q_rad=(0.0, 0.0, 0.0),
            qd_rad_s=(0.4, 0.4, 0.2),
            qdd_rad_s2=(2.0, 2.0, 1.0),
            gear_type="planetary",
        )
        t_sh = abs(dyn["tau_total_nm"]["J1"])
        t_el = abs(dyn["tau_total_nm"]["J2"])

        gr_sh = float(cfg["gear_ratio_shoulder"])
        gr_el = float(cfg["gear_ratio_elbow"])

        sh_act_name, _, sh_mot_nm = _recommend_actuator(t_sh / (gr_sh * 0.85), t_sh)
        el_act_name, _, el_mot_nm = _recommend_actuator(t_el / (gr_el * 0.85), t_el)
        # v21.0 URC planetary wrist upgrade on AR4-MK5: NEMA 17 + 20:1 planetary (9.35 N·m vs 5.0 N·m valve!)
        if cfg["preset"] == "ar4_industrial":
            wr_act_name = "NEMA 17 + 20:1 URC Planetary (9.35 N·m)"
            wr_avail_tq_nm = round(0.55 * 20.0 * 0.85, 2)
        else:
            wr_act_name = "Servo Bus 25kg (2.45 N·m)"
            wr_avail_tq_nm = 2.45
        sh_avail_tq_nm = round(sh_mot_nm * gr_sh * 0.85, 2)
        el_avail_tq_nm = round(el_mot_nm * gr_el * 0.85, 2)

        # Valve-turning test: 5.0 N·m required at wrist roll!
        valve_req_nm = 5.0
        valve_sf = round(wr_avail_tq_nm / valve_req_nm, 2)

        # Link bending stress at shoulder root (full horizontal extension with 2 kg tool)
        i_mm4, c_mm, _, _ = _link_section_props(cfg["upper_arm_mm"], cfg["link_style"], 1.0)
        sh_bend_mpa = round((t_sh * 1000.0) * c_mm / i_mm4, 1)
        sh_bend_sf = round(float(mat["yield_xy_mpa"]) / max(sh_bend_mpa, 0.1), 2)

        # Rover + Arm Static Tip-Over Stability Factor about front axle (x = +wheelbase/2)
        lever_tip_m = max(0.05, reach_m - rover_wheelbase_m * 0.5)
        m_overturn_nm = 2.0 * G * lever_tip_m + sum(m_links) * G * max(0.0, reach_m * 0.45 - rover_wheelbase_m * 0.5)
        # Rover + low-CoM rear battery ballast restoring moment about front axle
        m_restore_nm = rover_mass_kg * G * (rover_wheelbase_m * 0.5 + rover_com_aft_m)
        tip_over_sf = round(m_restore_nm / max(m_overturn_nm, 0.01), 2)

        return {
            "preset_id": cfg["preset"],
            "reach_mm": round(reach_m * 1000.0, 1),
            "material": mat["id"],
            "tool_2kg_full_ext": {
                "shoulder_demand_nm": round(t_sh, 2),
                "shoulder_actuator": sh_act_name,
                "shoulder_avail_nm": sh_avail_tq_nm,
                "shoulder_sf": round(sh_avail_tq_nm / max(t_sh, 0.1), 2),
                "elbow_demand_nm": round(t_el, 2),
                "elbow_actuator": el_act_name,
                "elbow_avail_nm": el_avail_tq_nm,
                "elbow_sf": round(el_avail_tq_nm / max(t_el, 0.1), 2),
                "shoulder_link_bend_mpa": sh_bend_mpa,
                "shoulder_link_sf": sh_bend_sf,
            },
            "valve_turn_5nm": {
                "required_nm": valve_req_nm,
                "wrist_actuator": wr_act_name,
                "wrist_avail_nm": wr_avail_tq_nm,
                "valve_sf": valve_sf,
                "pass": valve_sf >= 1.2,
            },
            "rover_tip_over_on_6wd": {
                "overturning_moment_nm": round(m_overturn_nm, 2),
                "rover_restoring_moment_nm": round(m_restore_nm, 2),
                "tip_over_sf": tip_over_sf,
                "tips_over": tip_over_sf < 1.5,
            },
        }

    ar4_audit = _audit_arm_urc(ar4_cfg, materials["pa12_cf"])
    parol6_audit = _audit_arm_urc(parol6_cfg, materials["petg_cf"])

    failures = []
    if not sand_pass:
        failures.append(
            f"35° Loose Sand Climb (C_rr=0.18) FAIL: RoboForge 6WD + AR4 arm ({rover_with_arm_mass_kg} kg) requires {rf_armed_req_tq_35} N·m "
            f"vs {rover_total_tq_nm} N·m available (SF={rf_armed_sand_sf} < 1.25)."
        )
    if not rock_pass:
        failures.append(
            f"1.5×R Rock Obstacle Climb ({rf_step_h_mm} mm) FAIL: 6WD={rover_is_6wd_rb}, armed torque demand {rf_rock_req_tq_nm} N·m "
            f"vs stall {rover_stall_tq_nm} N·m (SF={rf_rock_sf_armed} < 1.20)."
        )
    if not ar4_audit["valve_turn_5nm"]["pass"]:
        failures.append(
            f"URC 5 N·m Valve-Turning FAIL (AR4-MK5): wrist actuator '{ar4_audit['valve_turn_5nm']['wrist_actuator']}' only delivers "
            f"{ar4_audit['valve_turn_5nm']['wrist_avail_nm']} N·m vs 5.0 N·m required (SF={ar4_audit['valve_turn_5nm']['valve_sf']})."
        )
    if ar4_audit["rover_tip_over_on_6wd"]["tips_over"]:
        failures.append(
            f"Rover+Arm Tip-Over FAIL: Tip-Over SF = {ar4_audit['rover_tip_over_on_6wd']['tip_over_sf']} < 1.5 "
            f"(overturning {ar4_audit['rover_tip_over_on_6wd']['overturning_moment_nm']} N·m vs restoring {ar4_audit['rover_tip_over_on_6wd']['rover_restoring_moment_nm']} N·m)."
        )

    return {
        "duel": "Duel 4 — Rover 6WD Modular 460 mm + AR4-MK5 (20:1 Wrist) vs NASA JPL Open Source Rover + Mars Society URC",
        "roboforge_rover_metrics": m_rov,
        "sand_climb_35deg": {
            "slope_deg": 35.0,
            "c_rr": c_rr,
            "roboforge_6wd_alone": {
                "mass_kg": rover_mass_kg,
                "req_torque_nm": rf_alone_req_tq_35,
                "avail_torque_nm": rover_total_tq_nm,
                "torque_sf": rf_alone_sand_sf,
            },
            "roboforge_6wd_with_ar4_arm": {
                "mass_kg": rover_with_arm_mass_kg,
                "req_torque_nm": rf_armed_req_tq_35,
                "avail_torque_nm": rover_total_tq_nm,
                "torque_sf": rf_armed_sand_sf,
                "ground_pressure_kpa": rf_ground_pressure_kpa,
            },
            "rival_jpl_osr_6wd": {
                "mass_kg": jpl_mass_kg,
                "req_torque_nm": jpl_req_tq_35,
                "cont_torque_nm": jpl_cont_tq_nm,
                "stall_torque_nm": jpl_stall_tq_nm,
                "cont_sf": jpl_cont_sand_sf,
                "stall_sf": jpl_stall_sand_sf,
                "ground_pressure_kpa": jpl_ground_pressure_kpa,
            },
            "pass": sand_pass,
        },
        "rock_obstacle_1_5R": {
            "roboforge_6wd": {
                "step_height_mm": rf_step_h_mm,
                "wheel_count": rover_wheel_count,
                "true_6wd_rocker_bogie": rover_is_6wd_rb,
                "req_torque_armed_nm": rf_rock_req_tq_nm,
                "req_torque_alone_nm": rf_rock_alone_req_tq_nm,
                "avail_cont_torque_nm": rover_total_tq_nm,
                "avail_stall_torque_nm": rover_stall_tq_nm,
                "sf_armed": rf_rock_sf_armed,
                "sf_alone": rf_rock_sf_alone,
            },
            "rival_jpl_osr_6wd": {
                "step_height_mm": jpl_step_h_mm,
                "wheel_count": 6,
                "true_6wd_rocker_bogie": True,
                "req_torque_nm": jpl_rock_req_tq_nm,
                "stall_sf": jpl_rock_sf_stall,
            },
            "pass": rock_pass,
        },
        "robotic_arm_urc_tasks": {
            "ar4_industrial": ar4_audit,
            "parol6_desktop": parol6_audit,
        },
        "roboforge_failures": failures,
        "verdict": "FAIL" if failures else "PASS",
    }


def run_all_duels(output_json: Path | None = None) -> dict[str, Any]:
    materials = _load_materials()
    printer = _load_printer("bambu_x1c")

    d1 = run_duel_1_quadruped(materials, printer)
    d2 = run_duel_2_fpv_drone(materials, printer)
    d3 = run_duel_3_underwater_rov(materials, printer)
    d4 = run_duel_4_rover_and_arm(materials, printer)

    duels = [d1, d2, d3, d4]
    total_failures = sum(len(d["roboforge_failures"]) for d in duels)

    report = {
        "campaign": "Campaign C — Real-World Open-Source Hardware & Extreme Competition Duel Suite (v21.0)",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "mujoco_version": mujoco.__version__,
        "summary": {
            "duels_run": len(duels),
            "duels_passed": sum(1 for d in duels if d["verdict"] == "PASS"),
            "duels_failed": sum(1 for d in duels if d["verdict"] == "FAIL"),
            "total_critical_failures": total_failures,
        },
        "duels": {
            "duel_1_quadruped_vs_solo12": d1,
            "duel_2_fpv_vs_tbs_suas": d2,
            "duel_3_rov_vs_bluerov2_robosub": d3,
            "duel_4_rover_arm_vs_jpl_urc": d4,
        },
    }

    if output_json is not None:
        output_json.parent.mkdir(parents=True, exist_ok=True)
        output_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    return report


if __name__ == "__main__":
    out_path = Path(r"C:\Users\user\.gemini\antigravity\brain\8bcf58f4-462f-42c7-8d77-7df6008bd9f1\v20_benchmarks\real_world_duels.json")
    rep = run_all_duels(out_path)
    print(f"=== CAMPAIGN C COMPLETE (MuJoCo {rep['mujoco_version']}) ===")
    print(f"Duels Passed: {rep['summary']['duels_passed']}/{rep['summary']['duels_run']} | Total Failures: {rep['summary']['total_critical_failures']}")
    for key, d in rep["duels"].items():
        print(f"\n[{d['verdict']}] {d['duel']}")
        for f in d["roboforge_failures"]:
            print(f"  - {f}")
    print(f"\nSaved JSON -> {out_path}")
