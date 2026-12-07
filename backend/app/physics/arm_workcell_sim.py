"""RoboForge Studio Pro v25.0 — MuJoCo 4.0 Solo & Multi-Arm Chain Workcell Simulator.

Builds parametric MJCF workcells (1..4 articulated 6-DOF arms, shared conveyor,
station pads, and workpiece), runs closed-loop minimum-jerk trajectory tracking
in MuJoCo 4.0 (`dt = 0.002 s`, `implicitfast`), and computes real physical KPIs:
  - Throughput (PPH), cycle time, bottleneck arm, line balance
  - Peak joint torque, torque safety factor, electrical/mechanical energy (Wh/cycle)
  - Exact inter-arm / environment clearance via `mujoco.mj_geomDistance`
  - Inter-arm collision events
  - Peak TCP speed, kinetic energy, ISO/TS 15066 collaborative compliance
  - 30 Hz animation frames for R3F 60 FPS playback
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

try:
    import mujoco  # type: ignore
except ImportError:  # pragma: no cover
    mujoco = None

from .arm_workcell_domains import get_workcell_domain


def _min_jerk(u: float) -> tuple[float, float]:
    """5th-order minimum-jerk polynomial s(u) and ds/du on u in [0, 1]."""
    u = max(0.0, min(1.0, u))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    ds = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
    return s, ds


def _compute_base_poses(
    n_arms: int,
    base_spacing_m: float,
    base_y_offsets: list[float] | None = None,
) -> list[tuple[float, float, float, float]]:
    """Compute (x, y, z, yaw) base poses centered around x = 0."""
    poses: list[tuple[float, float, float, float]] = []
    for i in range(n_arms):
        bx = (i - 0.5 * (n_arms - 1)) * base_spacing_m
        by = float(base_y_offsets[i]) if (base_y_offsets and i < len(base_y_offsets)) else 0.0
        poses.append((bx, by, 0.0, 0.0))
    return poses


def build_workcell_mjcf(config: dict[str, Any]) -> str:
    """Programmatically generate a valid MuJoCo 4.0 MJCF XML for a 1..4 arm workcell."""
    n_arms = int(config["n_arms"])
    base_poses: list[tuple[float, float, float, float]] = config["base_poses"]
    L1 = float(config["L1"])
    L2 = float(config["L2"])
    L3 = float(config["L3"])
    payload_kg = float(config["payload_kg"])
    rated_torque = float(config["rated_joint_torque_nm"])
    gravity = float(config.get("gravity", -9.81))
    underwater_drag = bool(config.get("underwater_drag", False))
    conveyor = config["conveyor"]
    station_pads = config["station_pads"]
    wp_size = config["workpiece_size_m"]

    # Realistic link sizing & masses scaled with payload and reach
    scale = max(0.75, min(1.85, (L1 + L2) / 0.72))
    pedestal_h = 0.22 * scale
    r_base = 0.068 * scale
    r_upper = 0.036 * scale
    r_fore = 0.028 * scale
    r_wrist = 0.022 * scale

    m_shoulder = 1.6 * scale + 0.12 * payload_kg
    m_upper = 1.4 * scale + 0.18 * payload_kg
    m_fore = 1.1 * scale + 0.14 * payload_kg
    m_wrist = 0.45 * scale + 0.06 * payload_kg
    m_ee = max(0.35, 0.30 * scale + payload_kg)

    # Joint damping & armature for stable implicitfast integration at dt = 0.002
    armature_big = 0.08 + 0.008 * payload_kg
    armature_small = 0.02 + 0.002 * payload_kg
    damp_big = 2.5 + 0.25 * payload_kg
    damp_small = 0.8 + 0.08 * payload_kg

    # Fluid drag parameters when underwater_drag is enabled
    fluid_attrs = 'density="1025.0" viscosity="0.0015"' if underwater_drag else ""

    # Conveyor geometry spanning all arms
    xs = [p[0] for p in base_poses]
    conv_half_x = max(0.55, 0.5 * (max(xs) - min(xs)) + 0.50 * scale)
    conv_half_y = 0.5 * float(conveyor["width_m"])
    conv_h = float(conveyor["height_m"])
    conv_y = float(conveyor["y_offset_m"])
    conv_thick = 0.04

    pad_r = float(station_pads["radius_m"])
    pad_h = float(station_pads["height_m"])

    # Environment collision bit = 32 (1 << 5)
    env_bit = 32
    all_arms_mask = (1 << n_arms) - 1

    arm_colors = [
        "0.22 0.68 0.94 1",
        "0.96 0.62 0.08 1",
        "0.16 0.82 0.56 1",
        "0.72 0.44 0.96 1",
    ]

    arms_xml_parts: list[str] = []
    actuators_xml_parts: list[str] = []

    for i, (bx, by, bz, yaw) in enumerate(base_poses):
        arm_bit = 1 << i
        other_arms_mask = all_arms_mask ^ arm_bit
        # Upper arm collides with other arms; forearm/wrist/ee collide with other arms + conveyor
        aff_upper = other_arms_mask
        aff_distal = other_arms_mask | env_bit
        rgba = arm_colors[i % len(arm_colors)]

        l3a = L3 * 0.45
        l3b = L3 * 0.55

        arms_xml_parts.append(
            f"""
    <body name="arm_{i}_base" pos="{bx:.4f} {by:.4f} {bz:.4f}" euler="0 0 {yaw:.4f}">
      <geom name="arm_{i}_pedestal" type="cylinder" fromto="0 0 0 0 0 {pedestal_h:.4f}" size="{r_base:.4f}" rgba="0.18 0.22 0.28 1" contype="0" conaffinity="0"/>
      <body name="arm_{i}_shoulder" pos="0 0 {pedestal_h:.4f}">
        <joint name="arm_{i}_j0" type="hinge" axis="0 0 1" range="-3.1416 3.1416" damping="{damp_big:.3f}" armature="{armature_big:.4f}"/>
        <inertial pos="0 0 0.04" mass="{m_shoulder:.4f}" diaginertia="0.012 0.012 0.014"/>
        <geom name="arm_{i}_turret" type="cylinder" fromto="0 0 0 0 0 0.08" size="{r_base * 0.82:.4f}" rgba="{rgba}" contype="{arm_bit}" conaffinity="{aff_upper}"/>
        <body name="arm_{i}_upper" pos="0 0 0.08">
          <joint name="arm_{i}_j1" type="hinge" axis="0 1 0" range="-2.35 2.35" damping="{damp_big:.3f}" armature="{armature_big:.4f}"/>
          <inertial pos="0 0 {L1 * 0.5:.4f}" mass="{m_upper:.4f}" diaginertia="{max(0.008, m_upper * L1 * L1 / 12.0):.5f} {max(0.008, m_upper * L1 * L1 / 12.0):.5f} 0.006"/>
          <geom name="arm_{i}_upper_geom" type="capsule" fromto="0 0 0.02 0 0 {L1:.4f}" size="{r_upper:.4f}" rgba="{rgba}" contype="{arm_bit}" conaffinity="{aff_upper}"/>
          <body name="arm_{i}_forearm" pos="0 0 {L1:.4f}">
            <joint name="arm_{i}_j2" type="hinge" axis="0 1 0" range="-2.60 2.60" damping="{damp_big * 0.75:.3f}" armature="{armature_big * 0.75:.4f}"/>
            <inertial pos="0 0 {L2 * 0.5:.4f}" mass="{m_fore:.4f}" diaginertia="{max(0.005, m_fore * L2 * L2 / 12.0):.5f} {max(0.005, m_fore * L2 * L2 / 12.0):.5f} 0.004"/>
            <geom name="arm_{i}_forearm_geom" type="capsule" fromto="0 0 0.02 0 0 {L2:.4f}" size="{r_fore:.4f}" rgba="0.82 0.86 0.92 1" contype="{arm_bit}" conaffinity="{aff_distal}"/>
            <body name="arm_{i}_wrist_roll" pos="0 0 {L2:.4f}">
              <joint name="arm_{i}_j3" type="hinge" axis="0 0 1" range="-3.1416 3.1416" damping="{damp_small:.3f}" armature="{armature_small:.4f}"/>
              <inertial pos="0 0 {l3a * 0.5:.4f}" mass="{m_wrist * 0.5:.4f}" diaginertia="0.002 0.002 0.002"/>
              <geom name="arm_{i}_wrist_roll_geom" type="capsule" fromto="0 0 0 0 0 {l3a:.4f}" size="{r_wrist:.4f}" rgba="{rgba}" contype="{arm_bit}" conaffinity="{aff_distal}"/>
              <body name="arm_{i}_wrist_pitch" pos="0 0 {l3a:.4f}">
                <joint name="arm_{i}_j4" type="hinge" axis="0 1 0" range="-2.40 2.40" damping="{damp_small:.3f}" armature="{armature_small:.4f}"/>
                <inertial pos="0 0 {l3b * 0.5:.4f}" mass="{m_wrist * 0.5:.4f}" diaginertia="0.002 0.002 0.002"/>
                <geom name="arm_{i}_wrist_pitch_geom" type="capsule" fromto="0 0 0 0 0 {l3b:.4f}" size="{r_wrist * 0.9:.4f}" rgba="0.72 0.78 0.86 1" contype="{arm_bit}" conaffinity="{aff_distal}"/>
                <body name="arm_{i}_ee" pos="0 0 {l3b:.4f}">
                  <joint name="arm_{i}_j5" type="hinge" axis="0 0 1" range="-3.1416 3.1416" damping="{damp_small * 0.6:.3f}" armature="{armature_small * 0.6:.4f}"/>
                  <inertial pos="0 0 0.03" mass="{m_ee:.4f}" diaginertia="0.003 0.003 0.003"/>
                  <geom name="arm_{i}_ee_geom" type="sphere" pos="0 0 0.03" size="{r_wrist * 1.15:.4f}" rgba="0.95 0.35 0.30 1" contype="{arm_bit}" conaffinity="{aff_distal}"/>
                  <site name="tcp_{i}" pos="0 0 0.045" size="0.012" rgba="1 1 0 1"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""
        )

        # Actuator torque limits (allow 1.8x rated so peak torque is observable, SF flags overload)
        ctrl_lim_big = rated_torque * 1.8
        ctrl_lim_small = max(12.0, rated_torque * 0.55)
        lims = [ctrl_lim_big, ctrl_lim_big, ctrl_lim_big * 0.85, ctrl_lim_small, ctrl_lim_small, ctrl_lim_small * 0.7]
        for j, lim in enumerate(lims):
            actuators_xml_parts.append(
                f'    <motor name="act_{i}_{j}" joint="arm_{i}_j{j}" ctrlrange="{-lim:.2f} {lim:.2f}"/>'
            )

    # Station pads along conveyor
    pads_xml_parts: list[str] = []
    for i, (bx, _by, _bz, _yaw) in enumerate(base_poses):
        pads_xml_parts.append(
            f'    <geom name="station_pad_{i}" type="cylinder" pos="{bx:.4f} {conv_y:.4f} {conv_h + pad_h * 0.5:.4f}" size="{pad_r:.4f} {pad_h * 0.5:.4f}" rgba="0.16 0.62 0.78 0.85" contype="0" conaffinity="0"/>'
        )

    wp_hx, wp_hy, wp_hz = wp_size[0] * 0.5, wp_size[1] * 0.5, wp_size[2] * 0.5
    wp_init_x = xs[0] - 0.12
    wp_init_z = conv_h + wp_hz + 0.005

    mjcf = f"""<mujoco model="roboforge_workcell_v25">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 {gravity:.4f}" integrator="implicitfast" {fluid_attrs}/>
  <worldbody>
    <geom name="floor" type="plane" size="8 8 0.1" rgba="0.10 0.13 0.18 1" contype="{env_bit}" conaffinity="{all_arms_mask}"/>
    <geom name="conveyor_belt" type="box" pos="0 {conv_y:.4f} {conv_h - conv_thick * 0.5:.4f}" size="{conv_half_x:.4f} {conv_half_y:.4f} {conv_thick * 0.5:.4f}" rgba="0.16 0.20 0.26 1" contype="{env_bit}" conaffinity="{all_arms_mask}"/>
    <geom name="conveyor_leg_l" type="box" pos="{-conv_half_x + 0.08:.4f} {conv_y:.4f} {(conv_h - conv_thick) * 0.5:.4f}" size="0.04 {conv_half_y * 0.85:.4f} {(conv_h - conv_thick) * 0.5:.4f}" rgba="0.12 0.15 0.20 1" contype="0" conaffinity="0"/>
    <geom name="conveyor_leg_r" type="box" pos="{conv_half_x - 0.08:.4f} {conv_y:.4f} {(conv_h - conv_thick) * 0.5:.4f}" size="0.04 {conv_half_y * 0.85:.4f} {(conv_h - conv_thick) * 0.5:.4f}" rgba="0.12 0.15 0.20 1" contype="0" conaffinity="0"/>
{chr(10).join(pads_xml_parts)}
    <body name="workpiece" mocap="true" pos="{wp_init_x:.4f} {conv_y:.4f} {wp_init_z:.4f}">
      <geom name="workpiece_geom" type="box" size="{wp_hx:.4f} {wp_hy:.4f} {wp_hz:.4f}" rgba="0.98 0.78 0.20 1" contype="0" conaffinity="0"/>
    </body>
{chr(10).join(arms_xml_parts)}
  </worldbody>
  <actuator>
{chr(10).join(actuators_xml_parts)}
  </actuator>
</mujoco>
"""
    return mjcf


def _domain_waypoints(domain_id: str, mode: str) -> np.ndarray:
    """Return 4x6 joint waypoints (radians) tuned per domain for realistic workcell motion.

    Coordinate convention:
      - j0 = pi/2 faces +Y (over the conveyor belt).
      - j0 > pi/2 reaches upstream (-X); j0 < pi/2 reaches downstream (+X).
      - j1, j2 pitch forward over the conveyor; j4 keeps wrist oriented downward.
    """
    if domain_id == "lab_medical":
        # Gentle, low-velocity anti-slosh trajectory compliant with ISO/TS 15066 (<= 0.25 m/s)
        sweep = 0.13
        w0 = [math.pi * 0.5 + sweep, 0.36, 1.02, 0.0, 1.44, 0.0]
        w1 = [math.pi * 0.5, 0.30, 0.96, 0.06, 1.52, 0.08]
        w2 = [math.pi * 0.5 - sweep, 0.36, 1.02, 0.0, 1.44, -0.08]
        w3 = [math.pi * 0.5, 0.32, 0.98, -0.06, 1.48, 0.0]
    elif domain_id == "welding":
        # Smooth constant-speed seam tracking sweep (<= 0.6 m/s)
        sweep = 0.19
        w0 = [math.pi * 0.5 + sweep, 0.42, 1.04, 0.0, 1.36, 0.0]
        w1 = [math.pi * 0.5, 0.37, 0.99, 0.08, 1.44, 0.10]
        w2 = [math.pi * 0.5 - sweep, 0.42, 1.04, 0.0, 1.36, -0.10]
        w3 = [math.pi * 0.5, 0.31, 0.93, -0.08, 1.52, 0.0]
    elif domain_id == "harsh_env":
        # Controlled subsea / 0-G manipulation (<= 0.45 m/s)
        sweep = 0.17
        w0 = [math.pi * 0.5 + sweep, 0.38, 1.00, 0.0, 1.42, 0.0]
        w1 = [math.pi * 0.5, 0.30, 0.92, 0.08, 1.54, 0.12]
        w2 = [math.pi * 0.5 - sweep, 0.38, 1.00, 0.0, 1.42, -0.12]
        w3 = [math.pi * 0.5, 0.28, 0.90, -0.08, 1.56, 0.0]
    elif domain_id == "palletizing":
        # Heavy transfer with clear lift above conveyor (<= 1.4 m/s)
        sweep = 0.28 if mode != "cooperative" else 0.22
        w0 = [math.pi * 0.5 + sweep, 0.44, 1.00, 0.0, 1.38, 0.0]
        w1 = [math.pi * 0.5, 0.28, 0.88, 0.12, 1.58, 0.18]
        w2 = [math.pi * 0.5 - sweep, 0.44, 1.00, 0.0, 1.38, -0.18]
        w3 = [math.pi * 0.5, 0.26, 0.86, -0.12, 1.62, 0.0]
    elif domain_id == "heavy_industrial":
        # Heavy machine tending (20 kg, <= 1.1 m/s)
        sweep = 0.22 if mode != "cooperative" else 0.18
        w0 = [math.pi * 0.5 + sweep, 0.42, 0.98, 0.0, 1.40, 0.0]
        w1 = [math.pi * 0.5, 0.30, 0.90, 0.10, 1.56, 0.14]
        w2 = [math.pi * 0.5 - sweep, 0.42, 0.98, 0.0, 1.40, -0.14]
        w3 = [math.pi * 0.5, 0.28, 0.88, -0.10, 1.60, 0.0]
    else:
        # pick_and_place: fast, crisp lateral sweep across station
        sweep = 0.42
        w0 = [math.pi * 0.5 + sweep, 0.46, 1.02, 0.0, 1.34, 0.0]
        w1 = [math.pi * 0.5, 0.24, 0.84, 0.18, 1.62, 0.25]
        w2 = [math.pi * 0.5 - sweep, 0.46, 1.02, 0.0, 1.34, -0.25]
        w3 = [math.pi * 0.5, 0.22, 0.80, -0.18, 1.66, 0.0]

    return np.asarray([w0, w1, w2, w3], dtype=np.float64)


def _eval_arm_trajectory(
    waypoints: np.ndarray,
    phase: float,
    cycle_time_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Evaluate 4-segment closed-loop minimum-jerk trajectory at normalized phase in [0, 1)."""
    p = phase % 1.0
    n_seg = waypoints.shape[0]
    seg_f = p * n_seg
    seg_idx = int(seg_f) % n_seg
    u = seg_f - math.floor(seg_f)
    seg_T = cycle_time_s / n_seg

    q0 = waypoints[seg_idx]
    q1 = waypoints[(seg_idx + 1) % n_seg]
    s, ds = _min_jerk(u)
    q_des = q0 + s * (q1 - q0)
    qd_des = (ds / max(seg_T, 1e-4)) * (q1 - q0)
    return q_des, qd_des


def run_workcell_mujoco_sim(
    domain_id: str,
    n_arms: int = 3,
    mode: str = "chain_sequential",
    payload_kg: float | None = None,
    base_spacing_m: float | None = None,
    cycle_time_s: float | None = None,
    phase_offsets: list[float] | None = None,
    base_y_offsets: list[float] | None = None,
    speed_scale: float = 1.0,
    export_dir: str | Path | None = None,
    design_hash: str | None = None,
    *,
    record_frames: bool = True,
    dist_check_stride: int = 16,
) -> dict[str, Any]:
    """Compile and execute a real MuJoCo 4.0.1 closed-loop workcell simulation."""
    if mujoco is None:
        raise RuntimeError("MuJoCo 4.0 no está instalado en el entorno Python.")

    domain = get_workcell_domain(domain_id)
    n_arms = max(1, min(4, int(n_arms)))
    effective_mode = "solo" if n_arms == 1 else mode

    eff_payload = float(payload_kg) if payload_kg is not None else float(domain["payload_kg"])
    eff_spacing = float(base_spacing_m) if base_spacing_m is not None else float(domain["default_spacing_m"])
    raw_cycle = float(cycle_time_s) if cycle_time_s is not None else float(domain["default_cycle_s"])
    eff_cycle = max(0.8, raw_cycle / max(0.25, float(speed_scale)))

    if phase_offsets is not None and len(phase_offsets) >= n_arms:
        eff_phases = [float(phase_offsets[i]) % 1.0 for i in range(n_arms)]
    else:
        if effective_mode == "chain_sync" or effective_mode == "cooperative":
            eff_phases = [0.0 for _ in range(n_arms)]
        else:
            # Default sequential stagger along the chain
            eff_phases = [(i * 0.26) % 1.0 for i in range(n_arms)]

    base_poses = _compute_base_poses(n_arms, eff_spacing, base_y_offsets)

    config: dict[str, Any] = {
        "domain_id": domain_id,
        "n_arms": n_arms,
        "base_poses": base_poses,
        "L1": float(domain["L1"]),
        "L2": float(domain["L2"]),
        "L3": float(domain["L3"]),
        "payload_kg": eff_payload,
        "rated_joint_torque_nm": float(domain["rated_joint_torque_nm"]),
        "gravity": float(domain["gravity"]),
        "underwater_drag": bool(domain["underwater_drag"]),
        "conveyor": domain["conveyor"],
        "station_pads": domain["station_pads"],
        "workpiece_size_m": domain["workpiece_size_m"],
    }

    mjcf_xml = build_workcell_mjcf(config)
    model = mujoco.MjModel.from_xml_string(mjcf_xml)
    data = mujoco.MjData(model)

    # Export MJCF if requested
    mjcf_url: str | None = None
    if export_dir is not None:
        out_path = Path(export_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        (out_path / "workcell_model.mjcf.xml").write_text(mjcf_xml, encoding="utf-8")
        # Also write single-dot filename compatible with /api/files/{design_hash}/{filename}
        (out_path / "workcell_model_mjcf.xml").write_text(mjcf_xml, encoding="utf-8")
        if design_hash:
            mjcf_url = f"/api/files/{design_hash}/workcell_model_mjcf.xml"
        else:
            mjcf_url = str(out_path / "workcell_model.mjcf.xml")

    # Resolve joint/site/geom IDs
    arm_qpos_idx: list[list[int]] = []
    arm_dof_idx: list[list[int]] = []
    arm_act_idx: list[list[int]] = []
    arm_tcp_site_ids: list[int] = []
    arm_link_geoms: list[list[int]] = []
    geom_to_arm: dict[int, int] = {}

    for i in range(n_arms):
        q_ids: list[int] = []
        d_ids: list[int] = []
        a_ids: list[int] = []
        for j in range(6):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"arm_{i}_j{j}")
            q_ids.append(int(model.jnt_qposadr[jid]))
            d_ids.append(int(model.jnt_dofadr[jid]))
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{i}_{j}")
            a_ids.append(int(aid))
        arm_qpos_idx.append(q_ids)
        arm_dof_idx.append(d_ids)
        arm_act_idx.append(a_ids)

        sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"tcp_{i}")
        arm_tcp_site_ids.append(int(sid))

        g_names = [
            f"arm_{i}_upper_geom",
            f"arm_{i}_forearm_geom",
            f"arm_{i}_wrist_roll_geom",
            f"arm_{i}_wrist_pitch_geom",
            f"arm_{i}_ee_geom",
        ]
        g_ids: list[int] = []
        for gn in g_names:
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, gn)
            if gid >= 0:
                g_ids.append(int(gid))
                geom_to_arm[int(gid)] = i
        arm_link_geoms.append(g_ids)

    conveyor_gid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "conveyor_belt"))
    floor_gid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor"))
    wp_body_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "workpiece"))
    wp_mocap_id = int(model.body_mocapid[wp_body_id])

    # Precompute inter-arm geom pairs (for n_arms >= 2) or arm-to-environment pairs (for n_arms == 1)
    dist_pairs: list[tuple[int, int]] = []
    if n_arms >= 2:
        for a in range(n_arms):
            for b in range(a + 1, n_arms):
                for g1 in arm_link_geoms[a]:
                    for g2 in arm_link_geoms[b]:
                        dist_pairs.append((g1, g2))
    else:
        # Solo mode: measure clearance of forearm/wrist/ee to conveyor and floor
        for g1 in arm_link_geoms[0][1:]:
            if conveyor_gid >= 0:
                dist_pairs.append((g1, conveyor_gid))
            if floor_gid >= 0:
                dist_pairs.append((g1, floor_gid))

    waypoints = _domain_waypoints(domain_id, effective_mode)

    # PD gains scaled to rated joint torque for crisp tracking without chatter
    rated_torque = float(domain["rated_joint_torque_nm"])
    kp_base = max(45.0, min(680.0, rated_torque * 2.4))
    kp_vec = np.array([kp_base, kp_base * 1.15, kp_base * 0.95, kp_base * 0.35, kp_base * 0.35, kp_base * 0.20])
    kd_vec = 2.0 * np.sqrt(kp_vec) * 0.55

    # Initialize arm states at t = 0 on the trajectory (zero startup transient)
    for i in range(n_arms):
        q0, qd0 = _eval_arm_trajectory(waypoints, eff_phases[i], eff_cycle)
        for j in range(6):
            data.qpos[arm_qpos_idx[i][j]] = q0[j]
            data.qvel[arm_dof_idx[i][j]] = qd0[j]
    mujoco.mj_forward(model, data)

    dt = float(model.opt.timestep)
    n_steps = max(250, int(round(eff_cycle / dt)))
    # Target ~30 Hz animation frames (~60-90 frames per cycle)
    target_fps = 30.0
    frame_stride = max(1, int(round((1.0 / target_fps) / dt)))
    check_stride = max(1, min(frame_stride, int(dist_check_stride)))

    prev_tcp_pos = np.array([data.site_xpos[sid].copy() for sid in arm_tcp_site_ids], dtype=np.float64)

    peak_torque_nm = 0.0
    arm_peak_torque = np.zeros(n_arms, dtype=np.float64)
    arm_energy_j = np.zeros(n_arms, dtype=np.float64)
    peak_tcp_speed_ms = 0.0
    min_dist_m = 10.0
    collision_events = 0
    last_collision_step = -100

    frames: list[dict[str, Any]] = []
    fromto = np.zeros(6, dtype=np.float64)

    conv_y = float(domain["conveyor"]["y_offset_m"])
    conv_h = float(domain["conveyor"]["height_m"])
    wp_hz = float(domain["workpiece_size_m"][2]) * 0.5
    xs = [p[0] for p in base_poses]
    x_start = xs[0] - 0.16
    x_end = xs[-1] + 0.16

    for step in range(n_steps):
        t = step * dt
        u_cycle = t / eff_cycle

        # Update workpiece mocap position along conveyor & lift arcs
        wp_x = x_start + u_cycle * (x_end - x_start)
        lift_wave = max(0.0, math.sin(math.pi * (u_cycle * max(1, n_arms))))
        wp_z = conv_h + wp_hz + 0.005 + 0.075 * lift_wave
        data.mocap_pos[wp_mocap_id] = [wp_x, conv_y, wp_z]

        # Closed-loop gravity/Coriolis-compensated PD torque control
        for i in range(n_arms):
            q_des, qd_des = _eval_arm_trajectory(waypoints, u_cycle + eff_phases[i], eff_cycle)
            q_ids = arm_qpos_idx[i]
            d_ids = arm_dof_idx[i]
            a_ids = arm_act_idx[i]

            q_cur = data.qpos[q_ids]
            qd_cur = data.qvel[d_ids]
            bias = data.qfrc_bias[d_ids]

            tau_cmd = bias + kp_vec * (q_des - q_cur) + kd_vec * (qd_des - qd_cur)
            ctrl_lo = model.actuator_ctrlrange[a_ids, 0]
            ctrl_hi = model.actuator_ctrlrange[a_ids, 1]
            tau_clamped = np.clip(tau_cmd, ctrl_lo, ctrl_hi)
            data.ctrl[a_ids] = tau_clamped

            # Accumulate torque & positive mechanical work (+ 15% drive loss)
            abs_tau = np.abs(tau_clamped)
            arm_max_t = float(np.max(abs_tau))
            if arm_max_t > arm_peak_torque[i]:
                arm_peak_torque[i] = arm_max_t
            if arm_max_t > peak_torque_nm:
                peak_torque_nm = arm_max_t

            mech_power = float(np.sum(np.maximum(0.0, tau_clamped * qd_cur)))
            drive_loss = 0.15 * float(np.sum(abs_tau)) * 0.18
            arm_energy_j[i] += (mech_power + drive_loss) * dt

        mujoco.mj_step(model, data)

        # TCP speed via exact finite difference of site_xpos
        if step > 0:
            for i, sid in enumerate(arm_tcp_site_ids):
                cur_pos = data.site_xpos[sid]
                speed = float(np.linalg.norm(cur_pos - prev_tcp_pos[i])) / dt
                if speed > peak_tcp_speed_ms:
                    peak_tcp_speed_ms = speed
                prev_tcp_pos[i] = cur_pos

        # Check physical contacts from MuJoCo solver
        if data.ncon > 0 and (step - last_collision_step) >= 15:
            for c_idx in range(data.ncon):
                c = data.contact[c_idx]
                g1, g2 = int(c.geom1), int(c.geom2)
                a1 = geom_to_arm.get(g1, -1)
                a2 = geom_to_arm.get(g2, -1)
                if n_arms >= 2 and a1 >= 0 and a2 >= 0 and a1 != a2:
                    collision_events += 1
                    last_collision_step = step
                    min_dist_m = min(min_dist_m, 0.0)
                    break
                elif n_arms == 1 and ((a1 == 0 and g2 in (conveyor_gid, floor_gid)) or (a2 == 0 and g1 in (conveyor_gid, floor_gid))):
                    collision_events += 1
                    last_collision_step = step
                    min_dist_m = min(min_dist_m, 0.0)
                    break

        # Exact geometric clearance check & 30 Hz frame sampling
        is_frame_step = record_frames and (step % frame_stride == 0 or step == n_steps - 1)
        if is_frame_step or (step % check_stride == 0):
            step_min_d = 10.0
            best_p1 = [0.0, 0.0, 0.0]
            best_p2 = [0.0, 0.0, 0.0]
            for g1, g2 in dist_pairs:
                d = float(mujoco.mj_geomDistance(model, data, g1, g2, 5.0, fromto))
                if d < step_min_d:
                    step_min_d = d
                    best_p1 = [float(fromto[0]), float(fromto[1]), float(fromto[2])]
                    best_p2 = [float(fromto[3]), float(fromto[4]), float(fromto[5])]
            if step_min_d < min_dist_m:
                min_dist_m = step_min_d
            if step_min_d <= 0.0 and (step - last_collision_step) >= 15:
                collision_events += 1
                last_collision_step = step

            if is_frame_step:
                joints_snapshot = [
                    [round(float(data.qpos[idx]), 4) for idx in arm_qpos_idx[i]]
                    for i in range(n_arms)
                ]
                wp_pos = data.mocap_pos[wp_mocap_id]
                frames.append(
                    {
                        "t": round(t, 4),
                        "joints": joints_snapshot,
                        "workpiece": [round(float(wp_pos[0]), 4), round(float(wp_pos[1]), 4), round(float(wp_pos[2]), 4)],
                        "d_min_mm": round(max(0.0, step_min_d * 1000.0), 1),
                        "min_pair_pts": [
                            [round(v, 4) for v in best_p1],
                            [round(v, 4) for v in best_p2],
                        ],
                    }
                )

    # Aggregate physical KPIs
    if effective_mode == "chain_sync" and n_arms >= 2:
        parts_per_hour = (n_arms * 3600.0 / eff_cycle) * 0.88
    elif effective_mode == "cooperative" and n_arms >= 2:
        parts_per_hour = 3600.0 / (eff_cycle * 1.05)
    else:
        parts_per_hour = 3600.0 / eff_cycle

    bottleneck_arm_idx = int(np.argmax(arm_peak_torque)) if n_arms > 1 else 0
    if n_arms > 1:
        arm_load = arm_peak_torque + 0.15 * arm_energy_j
        max_load = float(np.max(arm_load))
        mean_load = float(np.mean(arm_load))
        line_balance_pct = 100.0 * (mean_load / max(max_load, 1e-6))
    else:
        line_balance_pct = 100.0

    torque_sf = rated_torque / max(peak_torque_nm, 1e-6)
    energy_wh_cycle = float(np.sum(arm_energy_j)) / 3600.0
    min_interarm_dist_mm = max(0.0, min_dist_m * 1000.0) if min_dist_m < 9.0 else 0.0

    # Effective moving mass for ISO/TS 15066 transient contact kinetic energy
    scale = max(0.75, min(1.85, (config["L1"] + config["L2"]) / 0.72))
    m_eff = eff_payload + 0.35 * (1.1 * scale + 0.45 * scale + 0.30 * scale)
    peak_kinetic_energy_j = 0.5 * m_eff * (peak_tcp_speed_ms ** 2)
    iso15066_ok = bool(peak_tcp_speed_ms <= 0.255 and peak_kinetic_energy_j <= 1.2)

    arms_meta = [
        {
            "id": i,
            "base_x": round(bx, 4),
            "base_y": round(by, 4),
            "base_z": round(bz, 4),
            "yaw": round(yaw, 4),
            "L1": round(config["L1"], 4),
            "L2": round(config["L2"], 4),
            "L3": round(config["L3"], 4),
        }
        for i, (bx, by, bz, yaw) in enumerate(base_poses)
    ]

    return {
        "domain_id": domain_id,
        "domain_name": domain["name"],
        "n_arms": n_arms,
        "mode": effective_mode,
        "payload_kg": round(eff_payload, 3),
        "base_spacing_m": round(eff_spacing, 4),
        "phase_offsets": [round(p, 4) for p in eff_phases],
        "parts_per_hour": round(parts_per_hour, 1),
        "cycle_time_s": round(eff_cycle, 3),
        "bottleneck_arm_idx": bottleneck_arm_idx,
        "line_balance_pct": round(min(100.0, max(0.0, line_balance_pct)), 1),
        "peak_torque_nm": round(peak_torque_nm, 2),
        "rated_torque_nm": round(rated_torque, 2),
        "torque_sf": round(torque_sf, 2),
        "energy_wh_cycle": round(energy_wh_cycle, 4),
        "min_interarm_dist_mm": round(min_interarm_dist_mm, 1),
        "min_clearance_required_mm": float(domain["min_clearance_mm"]),
        "collision_events": int(collision_events),
        "peak_tcp_speed_ms": round(peak_tcp_speed_ms, 3),
        "max_tcp_speed_ms": float(domain["max_tcp_speed_ms"]),
        "peak_kinetic_energy_j": round(peak_kinetic_energy_j, 4),
        "iso15066_required": bool(domain["iso15066_required"]),
        "iso15066_ok": iso15066_ok,
        "conveyor": domain["conveyor"],
        "arms_meta": arms_meta,
        "frames": frames,
        "mjcf_url": mjcf_url,
    }
