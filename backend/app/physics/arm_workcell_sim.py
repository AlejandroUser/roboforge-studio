"""RoboForge Studio Pro v26.1 — MuJoCo 4.0 Solo & Multi-Arm Chain Workcell Simulator.

Builds parametric MJCF workcells (1..4 articulated 6-DOF arms, shared conveyor,
station pads, and workpiece), solves exact analytical 6-DOF IK to conveyor &
workpiece targets, runs closed-loop computed-torque minimum-jerk control in
MuJoCo 4.0 (`dt = 0.002 s`, `implicitfast`), and computes real physical KPIs:
  - Throughput (PPH), cycle time, bottleneck arm, heterogeneous line balance
  - Peak joint torque, torque safety factor, electrical/mechanical energy (Wh/cycle)
  - Exact inter-arm AND environment (conveyor/floor) clearance via `mj_geomDistance`
  - Inter-arm and environment collision events for ALL `n_arms >= 1`
  - Real operational-space effective mass `m_eff = 1 / (u^T J M^-1 J^T u)` and
    ISO/TS 15066 compliance (`v_tcp <= 0.25 m/s` AND `KE <= 0.49 J`)
  - Physically coupled workpiece motion during gripper carry & belt transfer
  - 30 Hz animation frames + exact link/conveyor geometry for R3F 60 FPS playback
"""

from __future__ import annotations

import math
import tempfile
import time
from pathlib import Path
from typing import Any

import numpy as np

_PROJECT_ROOT = Path(__file__).resolve().parents[3]


def _resolve_safe_export_dir(export_dir: str | Path) -> Path:
    """Resolve and validate a workcell export directory within allowed workspace/temp roots."""
    raw = Path(export_dir)
    if ".." in raw.parts or "\x00" in str(raw):
        raise ValueError(f"Unsafe export directory path: {export_dir!r}")
    cwd_root = Path.cwd().resolve()
    project_root = _PROJECT_ROOT.resolve()
    temp_root = Path(tempfile.gettempdir()).resolve()
    resolved = raw.resolve() if raw.is_absolute() else (cwd_root / raw).resolve()
    if not (
        resolved.is_relative_to(cwd_root)
        or resolved.is_relative_to(project_root)
        or resolved.is_relative_to(temp_root)
    ):
        raise ValueError(f"Export directory outside allowed workspace roots: {resolved}")
    return resolved

try:
    import mujoco  # type: ignore
except ImportError:  # pragma: no cover
    mujoco = None

try:
    import ruckig  # type: ignore
except ImportError:  # pragma: no cover
    ruckig = None

from .actuator_thermal_ode import (
    DEFAULT_AMBIENT_C,
    DEFAULT_DURATION_S,
    LIMIT_CLASS_F_C,
    LIMIT_CLASS_H_C,
    simulate_arm_thermal_600s,
)
from .arm_workcell_domains import get_workcell_domain
from .workcell_rrt_planner import (
    evaluate_cycle_obstacle_clearance_mm,
    plan_arm_cycle_rrt_star,
    sample_tcp_path,
)

_VALID_OBSTACLE_KINDS = frozenset({"box", "cylinder", "safety_fence", "pallet", "pillar"})


def _normalize_obstacles(obstacles: list[dict[str, Any]] | None) -> list[dict[str, Any]]:
    """Normalize obstacle specs (dicts or Pydantic models) into clean plain dicts."""
    clean: list[dict[str, Any]] = []
    if not obstacles:
        return clean
    for k, raw in enumerate(obstacles[:12]):
        item = raw.model_dump() if hasattr(raw, "model_dump") else dict(raw)
        kind = str(item.get("kind", "box")).strip().lower()
        if kind not in _VALID_OBSTACLE_KINDS:
            kind = "box"
        pos_raw = item.get("pos", (0.0, 0.0, 0.0))
        size_raw = item.get("size", (0.12, 0.12, 0.25))
        pos = [round(float(pos_raw[0]), 4), round(float(pos_raw[1]), 4), round(float(pos_raw[2]), 4)]
        size = [
            round(max(0.02, float(size_raw[0])), 4),
            round(max(0.02, float(size_raw[1])), 4),
            round(max(0.02, float(size_raw[2])), 4),
        ]
        clean.append(
            {
                "id": str(item.get("id") or f"obs_{k + 1}"),
                "kind": kind,
                "label": str(item.get("label") or f"Obstacle {k + 1}"),
                "pos": pos,
                "size": size,
                "color": str(item.get("color") or "#f59e0b"),
            }
        )
    return clean


def _hex_to_rgba_str(hex_color: str) -> str:
    """Convert `#RRGGBB` hex color string into MuJoCo RGBA string."""
    s = str(hex_color or "").strip().lstrip("#")
    if len(s) == 6:
        try:
            r = int(s[0:2], 16) / 255.0
            g = int(s[2:4], 16) / 255.0
            b = int(s[4:6], 16) / 255.0
            return f"{r:.3f} {g:.3f} {b:.3f} 0.92"
        except ValueError:
            pass
    return "0.96 0.62 0.04 0.92"

TURRET_H = 0.08
EE_OFFSET = 0.065

STATION_ROLES = [
    "Estación 1 · Pick / Preparación",
    "Estación 2 · Proceso Precisión",
    "Estación 3 · Transferencia / Empaque",
    "Estación 4 · Inspección / Paletizado",
]

# Heterogeneous per-station task profile multipliers:
# (pick_dx_scale, place_dx_scale, lift_dz_scale, carry_dy_scale, retract_dy_scale, torque_load_hint)
STATION_PROFILES = [
    (1.12, 1.00, 1.05, 0.00, 0.04, 1.00),
    (0.76, 0.80, 0.78, 0.03, 0.07, 0.85),
    (1.05, 1.24, 1.24, -0.02, 0.09, 1.15),
    (0.92, 1.12, 1.18, 0.02, 0.08, 1.05),
]


def _min_jerk(u: float) -> tuple[float, float, float]:
    """5th-order minimum-jerk polynomial s(u), s'(u), s''(u) on u in [0, 1]."""
    u = max(0.0, min(1.0, u))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    ds = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
    dds = 60.0 * u - 180.0 * u2 + 120.0 * u3
    return s, ds, dds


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


def _compute_arm_dimensions(L1: float, L2: float, L3: float) -> dict[str, float]:
    """Return exact MJCF link dimensions shared by MJCF builder, IK, FK, and R3F viewport."""
    scale = max(0.75, min(2.40, (L1 + L2) / 0.72))
    pedestal_h = 0.22 * scale
    l3a = L3 * 0.45
    l3b = L3 * 0.55
    ee_offset = EE_OFFSET if scale <= 1.85 else round(max(EE_OFFSET, 0.022 * scale * 0.95 + 0.045), 4)
    return {
        "scale": scale,
        "pedestal_h": pedestal_h,
        "base_h": TURRET_H,
        "L1": L1,
        "L2": L2,
        "L3": L3,
        "l3a": l3a,
        "l3b": l3b,
        "ee_offset": ee_offset,
    }


def _analytical_fk_tcp(
    q: np.ndarray,
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
) -> np.ndarray:
    """Exact 6-DOF analytical forward kinematics matching MJCF `tcp_{i}` site_xpos."""
    bx, by, bz, yaw = base_pose
    pedestal_h = dims["pedestal_h"]
    base_h = dims["base_h"]
    L1 = dims["L1"]
    L2 = dims["L2"]
    l3a = dims["l3a"]
    l3b = dims["l3b"]
    ee_off = dims["ee_offset"]

    def _rz(a: float) -> np.ndarray:
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    def _ry(a: float) -> np.ndarray:
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)

    p = np.array([bx, by, bz], dtype=np.float64)
    R = _rz(yaw)
    p = p + R @ np.array([0.0, 0.0, pedestal_h])
    R = R @ _rz(float(q[0]))
    p = p + R @ np.array([0.0, 0.0, base_h])
    R = R @ _ry(float(q[1]))
    p = p + R @ np.array([0.0, 0.0, L1])
    R = R @ _ry(float(q[2]))
    p = p + R @ np.array([0.0, 0.0, L2])
    R = R @ _rz(float(q[3]))
    p = p + R @ np.array([0.0, 0.0, l3a])
    R = R @ _ry(float(q[4]))
    p = p + R @ np.array([0.0, 0.0, l3b])
    R = R @ _rz(float(q[5]))
    p = p + R @ np.array([0.0, 0.0, ee_off])
    return p


def _solve_arm_ik(
    target_xyz: tuple[float, float, float],
    base_pose: tuple[float, float, float, float],
    dims: dict[str, float],
    tool_yaw: float = 0.0,
) -> np.ndarray:
    """Exact analytical 6-DOF elbow-up IK placing `tcp_{i}` at `target_xyz` pointing downward (-Z)."""
    bx, by, bz, yaw = base_pose
    tx, ty, tz = target_xyz

    # Transform target into arm base local frame
    dx_w = tx - bx
    dy_w = ty - by
    cy, sy = math.cos(-yaw), math.sin(-yaw)
    dx = cy * dx_w - sy * dy_w
    dy = sy * dx_w + cy * dy_w
    dz = tz - bz

    z_sh = dims["pedestal_h"] + dims["base_h"]
    L1 = dims["L1"]
    L2a = dims["L2"] + dims["l3a"]
    L_ee = dims["l3b"] + dims["ee_offset"]

    q0 = math.atan2(dy, dx)
    r_w = math.hypot(dx, dy)
    # Wrist pitch pivot sits L_ee directly above TCP so distal link points straight down (-Z)
    z_w = (dz + L_ee) - z_sh

    d = math.hypot(r_w, z_w)
    d_min = abs(L1 - L2a) + 0.02
    d_max = L1 + L2a - 0.02
    if d > d_max and d > 1e-6:
        scale_d = d_max / d
        r_w *= scale_d
        z_w *= scale_d
        d = d_max
    elif d < d_min and d > 1e-6:
        scale_d = d_min / d
        r_w *= scale_d
        z_w *= scale_d
        d = d_min

    cos_q2 = (r_w * r_w + z_w * z_w - L1 * L1 - L2a * L2a) / max(2.0 * L1 * L2a, 1e-9)
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    # Positive q2 keeps elbow UP and well clear of conveyor and pedestal
    q2 = math.acos(cos_q2)

    phi = math.atan2(r_w, z_w)
    beta = math.atan2(L2a * math.sin(q2), L1 + L2a * math.cos(q2))
    q1 = phi - beta

    # Point wrist downward: q1 + q2 + q4 = pi
    q4 = math.pi - (q1 + q2)

    q0 = max(-3.10, min(3.10, q0))
    q1 = max(-2.30, min(2.30, q1))
    q2 = max(-2.55, min(2.55, q2))
    q3 = 0.0
    q4 = max(-2.35, min(2.35, q4))
    q5 = max(-3.10, min(3.10, tool_yaw))
    return np.array([q0, q1, q2, q3, q4, q5], dtype=np.float64)


def build_workcell_mjcf(
    config: dict[str, Any],
    obstacles: list[dict[str, Any]] | None = None,
    planner: str = "direct",
) -> tuple[str, dict[str, Any]]:
    """Programmatically generate a valid MuJoCo 4.0 MJCF XML + exact geometry metadata."""
    _ = planner
    raw_obstacles = obstacles if obstacles is not None else config.get("obstacles")
    clean_obstacles = _normalize_obstacles(raw_obstacles)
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

    dims = _compute_arm_dimensions(L1, L2, L3)
    scale = dims["scale"]
    pedestal_h = dims["pedestal_h"]
    l3a = dims["l3a"]
    l3b = dims["l3b"]
    ee_off = dims["ee_offset"]

    # Per-joint peak torque limits (OEM datasheet array or scalar rated_torque fallback)
    raw_jnt_lims = config.get("max_joint_torques_nm")
    if isinstance(raw_jnt_lims, (list, tuple)) and len(raw_jnt_lims) >= 6:
        tau_peak_limits = [float(raw_jnt_lims[j]) for j in range(6)]
    else:
        lim_small = max(12.0, rated_torque * 0.55)
        tau_peak_limits = [
            rated_torque,
            rated_torque,
            rated_torque * 0.85,
            lim_small,
            lim_small,
            lim_small * 0.7,
        ]

    r_base = 0.068 * scale
    r_upper = 0.036 * scale
    r_fore = 0.028 * scale
    r_wrist = 0.022 * scale
    r_ee = r_wrist * 0.95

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

    fluid_attrs = 'density="1025.0" viscosity="0.0015"' if underwater_drag else ""

    # Conveyor geometry spanning all arms
    xs = [p[0] for p in base_poses]
    conv_half_x = max(0.55, 0.5 * (max(xs) - min(xs)) + 0.50 * scale)
    conv_half_y = 0.5 * float(conveyor["width_m"])
    conv_h = float(conveyor["height_m"])
    conv_y = float(conveyor["y_offset_m"])
    conv_thick = 0.04
    conv_center_z = conv_h - conv_thick * 0.5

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
        # All moving links collide with other arms AND environment (conveyor/floor)
        aff_turret = other_arms_mask
        aff_link = other_arms_mask | env_bit
        rgba = arm_colors[i % len(arm_colors)]

        arms_xml_parts.append(
            f"""
    <body name="arm_{i}_base" pos="{bx:.4f} {by:.4f} {bz:.4f}" euler="0 0 {yaw:.4f}">
      <geom name="arm_{i}_pedestal" type="cylinder" fromto="0 0 0 0 0 {pedestal_h:.4f}" size="{r_base:.4f}" rgba="0.18 0.22 0.28 1" contype="0" conaffinity="0"/>
      <body name="arm_{i}_shoulder" pos="0 0 {pedestal_h:.4f}">
        <joint name="arm_{i}_j0" type="hinge" axis="0 0 1" range="-3.1416 3.1416" damping="{damp_big:.3f}" armature="{armature_big:.4f}"/>
        <inertial pos="0 0 0.04" mass="{m_shoulder:.4f}" diaginertia="0.012 0.012 0.014"/>
        <geom name="arm_{i}_turret" type="cylinder" fromto="0 0 0 0 0 {TURRET_H:.4f}" size="{r_base * 0.82:.4f}" rgba="{rgba}" contype="{arm_bit}" conaffinity="{aff_turret}"/>
        <body name="arm_{i}_upper" pos="0 0 {TURRET_H:.4f}">
          <joint name="arm_{i}_j1" type="hinge" axis="0 1 0" range="-2.35 2.35" damping="{damp_big:.3f}" armature="{armature_big:.4f}"/>
          <inertial pos="0 0 {L1 * 0.5:.4f}" mass="{m_upper:.4f}" diaginertia="{max(0.008, m_upper * L1 * L1 / 12.0):.5f} {max(0.008, m_upper * L1 * L1 / 12.0):.5f} 0.006"/>
          <geom name="arm_{i}_upper_geom" type="capsule" fromto="0 0 0.02 0 0 {L1:.4f}" size="{r_upper:.4f}" rgba="{rgba}" contype="{arm_bit}" conaffinity="{aff_link}"/>
          <body name="arm_{i}_forearm" pos="0 0 {L1:.4f}">
            <joint name="arm_{i}_j2" type="hinge" axis="0 1 0" range="-2.60 2.60" damping="{damp_big * 0.75:.3f}" armature="{armature_big * 0.75:.4f}"/>
            <inertial pos="0 0 {L2 * 0.5:.4f}" mass="{m_fore:.4f}" diaginertia="{max(0.005, m_fore * L2 * L2 / 12.0):.5f} {max(0.005, m_fore * L2 * L2 / 12.0):.5f} 0.004"/>
            <geom name="arm_{i}_forearm_geom" type="capsule" fromto="0 0 0.02 0 0 {L2:.4f}" size="{r_fore:.4f}" rgba="0.82 0.86 0.92 1" contype="{arm_bit}" conaffinity="{aff_link}"/>
            <body name="arm_{i}_wrist_roll" pos="0 0 {L2:.4f}">
              <joint name="arm_{i}_j3" type="hinge" axis="0 0 1" range="-3.1416 3.1416" damping="{damp_small:.3f}" armature="{armature_small:.4f}"/>
              <inertial pos="0 0 {l3a * 0.5:.4f}" mass="{m_wrist * 0.5:.4f}" diaginertia="0.002 0.002 0.002"/>
              <geom name="arm_{i}_wrist_roll_geom" type="capsule" fromto="0 0 0 0 0 {l3a:.4f}" size="{r_wrist:.4f}" rgba="{rgba}" contype="{arm_bit}" conaffinity="{aff_link}"/>
              <body name="arm_{i}_wrist_pitch" pos="0 0 {l3a:.4f}">
                <joint name="arm_{i}_j4" type="hinge" axis="0 1 0" range="-2.40 2.40" damping="{damp_small:.3f}" armature="{armature_small:.4f}"/>
                <inertial pos="0 0 {l3b * 0.5:.4f}" mass="{m_wrist * 0.5:.4f}" diaginertia="0.002 0.002 0.002"/>
                <geom name="arm_{i}_wrist_pitch_geom" type="capsule" fromto="0 0 0 0 0 {l3b:.4f}" size="{r_wrist * 0.9:.4f}" rgba="0.72 0.78 0.86 1" contype="{arm_bit}" conaffinity="{aff_link}"/>
                <body name="arm_{i}_ee" pos="0 0 {l3b:.4f}">
                  <joint name="arm_{i}_j5" type="hinge" axis="0 0 1" range="-3.1416 3.1416" damping="{damp_small * 0.6:.3f}" armature="{armature_small * 0.6:.4f}"/>
                  <inertial pos="0 0 0.025" mass="{m_ee:.4f}" diaginertia="0.003 0.003 0.003"/>
                  <geom name="arm_{i}_ee_geom" type="sphere" pos="0 0 0.018" size="{r_ee:.4f}" rgba="0.95 0.35 0.30 1" contype="{arm_bit}" conaffinity="{aff_link}"/>
                  <site name="tcp_{i}" pos="0 0 {ee_off:.4f}" size="0.012" rgba="1 1 0 1"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""
        )

        # Actuator torque limits (allow 1.8x peak rating so peak torque is observable, SF/thermal flags overload)
        lims = [t_lim * 1.8 for t_lim in tau_peak_limits]
        for j, lim in enumerate(lims):
            actuators_xml_parts.append(
                f'    <motor name="act_{i}_{j}" joint="arm_{i}_j{j}" ctrlrange="{-lim:.2f} {lim:.2f}"/>'
            )

    pads_xml_parts: list[str] = []
    for i, (bx, _by, _bz, _yaw) in enumerate(base_poses):
        pads_xml_parts.append(
            f'    <geom name="station_pad_{i}" type="cylinder" pos="{bx:.4f} {conv_y:.4f} {conv_h + pad_h * 0.5:.4f}" size="{pad_r:.4f} {pad_h * 0.5:.4f}" rgba="0.16 0.62 0.78 0.85" contype="0" conaffinity="0"/>'
        )

    obstacles_xml_parts: list[str] = []
    for k, obs in enumerate(clean_obstacles):
        px, py, pz = obs["pos"]
        sx, sy, sz = obs["size"]
        obs_rgba = _hex_to_rgba_str(obs["color"])
        if obs["kind"] in ("cylinder", "pillar"):
            obs_r = 0.5 * sx
            obs_hh = 0.5 * sz
            obstacles_xml_parts.append(
                f'    <geom name="obstacle_{k}" type="cylinder" pos="{px:.4f} {py:.4f} {pz:.4f}" size="{obs_r:.4f} {obs_hh:.4f}" rgba="{obs_rgba}" contype="{env_bit}" conaffinity="{all_arms_mask}"/>'
            )
        else:
            obstacles_xml_parts.append(
                f'    <geom name="obstacle_{k}" type="box" pos="{px:.4f} {py:.4f} {pz:.4f}" size="{0.5 * sx:.4f} {0.5 * sy:.4f} {0.5 * sz:.4f}" rgba="{obs_rgba}" contype="{env_bit}" conaffinity="{all_arms_mask}"/>'
            )

    wp_hx, wp_hy, wp_hz = wp_size[0] * 0.5, wp_size[1] * 0.5, wp_size[2] * 0.5
    wp_init_x = xs[0] - 0.10
    wp_init_z = conv_h + wp_hz + 0.005

    mjcf = f"""<mujoco model="roboforge_workcell_v25_1">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 {gravity:.4f}" integrator="implicitfast" {fluid_attrs}/>
  <worldbody>
    <geom name="floor" type="plane" size="8 8 0.1" rgba="0.10 0.13 0.18 1" contype="{env_bit}" conaffinity="{all_arms_mask}"/>
    <geom name="conveyor_belt" type="box" pos="0 {conv_y:.4f} {conv_center_z:.4f}" size="{conv_half_x:.4f} {conv_half_y:.4f} {conv_thick * 0.5:.4f}" rgba="0.16 0.20 0.26 1" contype="{env_bit}" conaffinity="{all_arms_mask}"/>
    <geom name="conveyor_leg_l" type="box" pos="{-conv_half_x + 0.08:.4f} {conv_y:.4f} {(conv_h - conv_thick) * 0.5:.4f}" size="0.04 {conv_half_y * 0.85:.4f} {(conv_h - conv_thick) * 0.5:.4f}" rgba="0.12 0.15 0.20 1" contype="0" conaffinity="0"/>
    <geom name="conveyor_leg_r" type="box" pos="{conv_half_x - 0.08:.4f} {conv_y:.4f} {(conv_h - conv_thick) * 0.5:.4f}" size="0.04 {conv_half_y * 0.85:.4f} {(conv_h - conv_thick) * 0.5:.4f}" rgba="0.12 0.15 0.20 1" contype="0" conaffinity="0"/>
{chr(10).join(pads_xml_parts)}
{chr(10).join(obstacles_xml_parts)}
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
    conveyor_meta = {
        "y_offset_m": round(conv_y, 4),
        "height_m": round(conv_h, 4),
        "width_m": round(float(conveyor["width_m"]), 4),
        "speed_ms": float(conveyor["speed_ms"]),
        "x": 0.0,
        "y": round(conv_y, 4),
        "z": round(conv_center_z, 4),
        "hx": round(conv_half_x, 4),
        "hy": round(conv_half_y, 4),
        "hz": round(conv_thick * 0.5, 4),
        "workpiece_size_m": [round(float(v), 4) for v in wp_size],
        "pad_radius_m": round(pad_r, 4),
        "pad_height_m": round(pad_h, 4),
    }
    return mjcf, {"dims": dims, "conveyor_meta": conveyor_meta}


def _build_station_ik_waypoints(
    domain_id: str,
    mode: str,
    base_poses: list[tuple[float, float, float, float]],
    dims: dict[str, float],
    conveyor_meta: dict[str, Any],
    wp_size: list[float],
) -> tuple[list[np.ndarray], list[list[tuple[float, float, float]]]]:
    """Build per-arm 4x6 joint waypoints via exact analytical IK targeting conveyor & workpiece.

    Each station i gets a distinct task profile (W-08) while guaranteeing:
      - Pick (W0) & Place (W2) land directly on the workpiece grasp height over the conveyor.
      - Hover (W1) & Retract (W3) clear the conveyor and pedestal with elbow-up IK.
      - ISO/TS 15066 speed envelope for `lab_medical` (<= 0.25 m/s).
    """
    conv_y = float(conveyor_meta["y"])
    conv_h = float(conveyor_meta["height_m"])
    wp_hz = float(wp_size[2]) * 0.5

    # Nominal lateral pick/place half-stroke and lift height per domain
    if domain_id == "lab_medical":
        base_dx, base_dz, base_ret_dy = 0.052, 0.052, 0.030
    elif domain_id == "plant_pharma_ur5e":
        # Strict ISO/TS 15066 envelope: v_tcp <= 0.25 m/s, KE <= 0.49 J
        base_dx, base_dz, base_ret_dy = 0.068, 0.065, 0.038
    elif domain_id == "plant_smt_abb_irb1200":
        base_dx, base_dz, base_ret_dy = 0.145, 0.115, 0.065
    elif domain_id == "plant_biw_fanuc_r2000":
        base_dx = 0.400 if mode != "cooperative" else 0.320
        base_dz, base_ret_dy = 0.320, 0.180
    elif domain_id == "plant_pallet_kuka_kr210":
        base_dx = 0.460 if mode != "cooperative" else 0.360
        base_dz, base_ret_dy = 0.360, 0.200
    elif domain_id == "welding":
        base_dx, base_dz, base_ret_dy = 0.120, 0.085, 0.055
    elif domain_id == "harsh_env":
        base_dx, base_dz, base_ret_dy = 0.095, 0.075, 0.050
    elif domain_id == "palletizing":
        base_dx = 0.165 if mode != "cooperative" else 0.130
        base_dz, base_ret_dy = 0.145, 0.070
    elif domain_id == "heavy_industrial":
        base_dx = 0.170 if mode != "cooperative" else 0.135
        base_dz, base_ret_dy = 0.150, 0.075
    else:
        # pick_and_place
        base_dx, base_dz, base_ret_dy = 0.105, 0.095, 0.055

    # TCP grasp height right at workpiece top/grasp zone (~10 mm from workpiece center)
    z_pick = conv_h + wp_hz + 0.010

    all_joint_wps: list[np.ndarray] = []
    all_cart_wps: list[list[tuple[float, float, float]]] = []

    for i, bpose in enumerate(base_poses):
        bx = bpose[0]
        if len(base_poses) > 1:
            p_dx_s, pl_dx_s, dz_s, c_dy_s, r_dy_s, _ = STATION_PROFILES[i % len(STATION_PROFILES)]
        else:
            p_dx_s, pl_dx_s, dz_s, c_dy_s, r_dy_s = 1.0, 1.0, 1.0, 0.0, 0.04

        pick_dx = base_dx * p_dx_s
        place_dx = base_dx * pl_dx_s
        lift_dz = base_dz * dz_s
        carry_dy = c_dy_s
        retract_dy = base_ret_dy + r_dy_s * 0.45

        p_pick = (bx - pick_dx, conv_y, z_pick)
        p_lift = (bx + 0.15 * (place_dx - pick_dx), conv_y - carry_dy, z_pick + lift_dz)
        p_place = (bx + place_dx, conv_y, z_pick)
        p_retract = (bx, conv_y - retract_dy, z_pick + lift_dz * 1.12)

        cart_pts = [p_pick, p_lift, p_place, p_retract]
        yaws = [0.0, 0.12 if i % 2 == 0 else -0.10, 0.0, -0.10 if i % 2 == 0 else 0.12]
        q_wps = np.asarray(
            [_solve_arm_ik(pt, bpose, dims, tool_yaw=yw) for pt, yw in zip(cart_pts, yaws, strict=False)],
            dtype=np.float64,
        )
        all_joint_wps.append(q_wps)
        all_cart_wps.append(cart_pts)

    return all_joint_wps, all_cart_wps


def _stribeck_friction_torque(
    qd: np.ndarray,
    tau_peak_limits: np.ndarray,
) -> np.ndarray:
    """Stribeck + Coulomb + viscous joint friction torque [Nm]."""
    tau_c = 0.018 * tau_peak_limits
    tau_s = 1.35 * tau_c
    v_s = 0.12
    b_v = 0.004 * tau_peak_limits
    stribeck = tau_c + (tau_s - tau_c) * np.exp(-((np.abs(qd) / v_s) ** 2))
    return stribeck * np.tanh(qd / 0.02) + b_v * qd


def _build_ruckig_scurve_table(
    waypoints: np.ndarray,
    cycle_time_s: float,
    dt: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Precompute dense periodic C2 jerk-limited S-curve lookup table via Ruckig 0.19.4."""
    n_seg = int(waypoints.shape[0])
    seg_dur = max(cycle_time_s / n_seg, 1e-4)
    n_per_seg = max(64, int(round(seg_dur / max(dt, 1e-4))))
    n_total = n_seg * n_per_seg

    q_tab = np.zeros((n_total, 6), dtype=np.float64)
    qd_tab = np.zeros((n_total, 6), dtype=np.float64)
    qdd_tab = np.zeros((n_total, 6), dtype=np.float64)

    if ruckig is None:
        for idx in range(n_total):
            p = idx / n_total
            q_tab[idx], qd_tab[idx], qdd_tab[idx] = _eval_arm_trajectory(waypoints, p, cycle_time_s)
        return q_tab, qd_tab, qdd_tab

    otg = ruckig.Ruckig(6, dt)
    for seg_idx in range(n_seg):
        q0 = waypoints[seg_idx]
        q1 = waypoints[(seg_idx + 1) % n_seg]
        dq_abs = np.maximum(np.abs(q1 - q0), 1e-3)

        solved = False
        traj = ruckig.Trajectory(6)
        for mult in (1.0, 2.0, 4.0):
            inp = ruckig.InputParameter(6)
            inp.current_position = q0.tolist()
            inp.current_velocity = [0.0] * 6
            inp.current_acceleration = [0.0] * 6
            inp.target_position = q1.tolist()
            inp.target_velocity = [0.0] * 6
            inp.target_acceleration = [0.0] * 6
            inp.max_velocity = np.maximum(0.5, mult * 1.60 * dq_abs / seg_dur).tolist()
            inp.max_acceleration = np.maximum(2.0, mult * 9.0 * dq_abs / (seg_dur * seg_dur)).tolist()
            inp.max_jerk = np.maximum(10.0, mult * 65.0 * dq_abs / (seg_dur ** 3)).tolist()
            inp.minimum_duration = seg_dur
            res = otg.calculate(inp, traj)
            if res in (ruckig.Result.Working, ruckig.Result.Finished) and traj.duration <= seg_dur * 1.01:
                solved = True
                break

        base = seg_idx * n_per_seg
        if solved:
            dur_eff = float(traj.duration)
            for k in range(n_per_seg):
                t_local = (k / n_per_seg) * dur_eff
                pos, vel, acc = traj.at_time(t_local)
                q_tab[base + k] = pos
                qd_tab[base + k] = vel
                qdd_tab[base + k] = acc
        else:
            dq = q1 - q0
            for k in range(n_per_seg):
                u = k / n_per_seg
                s, ds, dds = _min_jerk(u)
                q_tab[base + k] = q0 + s * dq
                qd_tab[base + k] = (ds / seg_dur) * dq
                qdd_tab[base + k] = (dds / (seg_dur * seg_dur)) * dq

    return q_tab, qd_tab, qdd_tab


def _eval_ruckig_table(
    table: tuple[np.ndarray, np.ndarray, np.ndarray],
    phase: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Smoothly evaluate precomputed periodic Ruckig S-curve lookup table with linear interpolation."""
    q_tab, qd_tab, qdd_tab = table
    n_total = q_tab.shape[0]
    p = phase % 1.0
    f_idx = p * n_total
    i0 = int(math.floor(f_idx)) % n_total
    i1 = (i0 + 1) % n_total
    alpha = f_idx - math.floor(f_idx)
    one_m = 1.0 - alpha
    return (
        one_m * q_tab[i0] + alpha * q_tab[i1],
        one_m * qd_tab[i0] + alpha * qd_tab[i1],
        one_m * qdd_tab[i0] + alpha * qdd_tab[i1],
    )


def _eval_arm_trajectory(
    waypoints: np.ndarray,
    phase: float,
    cycle_time_s: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Evaluate 4-segment closed-loop min-jerk trajectory (q_des, qd_des, qdd_des)."""
    p = phase % 1.0
    n_seg = waypoints.shape[0]
    seg_f = p * n_seg
    seg_idx = int(seg_f) % n_seg
    u = seg_f - math.floor(seg_f)
    seg_T = max(cycle_time_s / n_seg, 1e-4)

    q0 = waypoints[seg_idx]
    q1 = waypoints[(seg_idx + 1) % n_seg]
    dq = q1 - q0
    s, ds, dds = _min_jerk(u)
    q_des = q0 + s * dq
    qd_des = (ds / seg_T) * dq
    qdd_des = (dds / (seg_T * seg_T)) * dq
    return q_des, qd_des, qdd_des


def _cyclic_joint_path_stats(waypoints: np.ndarray) -> tuple[float, float, int]:
    """Return `(total_joint_path_len, max_segment_len, n_segments)` for a cyclic waypoint array."""
    n_seg = int(waypoints.shape[0])
    if n_seg < 2:
        return 0.0, 0.0, n_seg
    total_len = 0.0
    max_seg = 0.0
    for k in range(n_seg):
        seg_len = float(np.linalg.norm(waypoints[(k + 1) % n_seg] - waypoints[k]))
        total_len += seg_len
        if seg_len > max_seg:
            max_seg = seg_len
    return total_len, max_seg, n_seg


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
    trajectory_profile: str = "min_jerk",
    record_frames: bool = True,
    dist_check_stride: int = 10,
    conveyor_height_override_m: float | None = None,
    obstacles: list[dict[str, Any]] | None = None,
    planner: str = "direct",
) -> dict[str, Any]:
    """Compile and execute a real MuJoCo 4.0.1 closed-loop workcell simulation."""
    if mujoco is None:
        raise RuntimeError("MuJoCo 4.0 no está instalado en el entorno Python.")

    sim_t0 = time.perf_counter()
    domain = get_workcell_domain(domain_id)
    canonical_domain_id = str(domain["id"])
    n_arms = max(1, min(4, int(n_arms)))
    effective_mode = "solo" if n_arms == 1 else mode
    effective_profile = (
        "ruckig_scurve"
        if str(trajectory_profile).strip().lower() == "ruckig_scurve"
        else "min_jerk"
    )
    effective_planner = (
        "rrt_star"
        if str(planner).strip().lower() == "rrt_star"
        else "direct"
    )
    clean_obstacles = _normalize_obstacles(obstacles)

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
            eff_phases = [(i * 0.26) % 1.0 for i in range(n_arms)]

    base_poses = _compute_base_poses(n_arms, eff_spacing, base_y_offsets)

    conv_cfg = dict(domain["conveyor"])
    if conveyor_height_override_m is not None:
        conv_cfg["height_m"] = float(conveyor_height_override_m)

    config: dict[str, Any] = {
        "domain_id": canonical_domain_id,
        "n_arms": n_arms,
        "base_poses": base_poses,
        "L1": float(domain["L1"]),
        "L2": float(domain["L2"]),
        "L3": float(domain["L3"]),
        "payload_kg": eff_payload,
        "rated_joint_torque_nm": float(domain["rated_joint_torque_nm"]),
        "max_joint_torques_nm": domain.get("max_joint_torques_nm"),
        "gravity": float(domain["gravity"]),
        "underwater_drag": bool(domain["underwater_drag"]),
        "conveyor": conv_cfg,
        "station_pads": domain["station_pads"],
        "workpiece_size_m": domain["workpiece_size_m"],
    }

    mjcf_xml, geom_info = build_workcell_mjcf(config, obstacles=clean_obstacles, planner=effective_planner)
    dims = geom_info["dims"]
    conveyor_meta = geom_info["conveyor_meta"]

    model = mujoco.MjModel.from_xml_string(mjcf_xml)
    data = mujoco.MjData(model)

    # Export MJCF if requested
    mjcf_url: str | None = None
    if export_dir is not None:
        out_path = _resolve_safe_export_dir(export_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        primary_mjcf = (out_path / Path("workcell_model.mjcf.xml").name).resolve()
        alias_mjcf = (out_path / Path("workcell_model_mjcf.xml").name).resolve()
        if not (primary_mjcf.is_relative_to(out_path) and alias_mjcf.is_relative_to(out_path)):
            raise ValueError(f"MJCF export target escaped output directory: {out_path}")
        primary_mjcf.write_text(mjcf_xml, encoding="utf-8")
        alias_mjcf.write_text(mjcf_xml, encoding="utf-8")
        if design_hash:
            safe_hash = Path(design_hash).name
            mjcf_url = f"/api/files/{safe_hash}/workcell_model_mjcf.xml"
        else:
            mjcf_url = str(primary_mjcf)

    # Resolve joint/site/geom IDs and joint limits
    arm_qpos_idx: list[list[int]] = []
    arm_dof_idx: list[list[int]] = []
    arm_act_idx: list[list[int]] = []
    arm_jnt_lo: list[np.ndarray] = []
    arm_jnt_hi: list[np.ndarray] = []
    arm_tcp_site_ids: list[int] = []
    arm_link_geoms: list[list[int]] = []
    geom_to_arm: dict[int, int] = {}

    for i in range(n_arms):
        q_ids: list[int] = []
        d_ids: list[int] = []
        a_ids: list[int] = []
        j_lo: list[float] = []
        j_hi: list[float] = []
        for j in range(6):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"arm_{i}_j{j}")
            q_ids.append(int(model.jnt_qposadr[jid]))
            d_ids.append(int(model.jnt_dofadr[jid]))
            j_lo.append(float(model.jnt_range[jid, 0]))
            j_hi.append(float(model.jnt_range[jid, 1]))
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{i}_{j}")
            a_ids.append(int(aid))
        arm_qpos_idx.append(q_ids)
        arm_dof_idx.append(d_ids)
        arm_act_idx.append(a_ids)
        arm_jnt_lo.append(np.array(j_lo, dtype=np.float64))
        arm_jnt_hi.append(np.array(j_hi, dtype=np.float64))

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
    obstacle_gids: set[int] = set()
    for k in range(len(clean_obstacles)):
        ogid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"obstacle_{k}"))
        if ogid >= 0:
            obstacle_gids.add(ogid)
    env_gids = {conveyor_gid, floor_gid} | obstacle_gids
    wp_body_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "workpiece"))
    wp_mocap_id = int(model.body_mocapid[wp_body_id])

    # W-06: Precompute BOTH inter-arm pairs AND arm-to-environment pairs for ALL n_arms >= 1
    inter_arm_pairs: list[tuple[int, int]] = []
    if n_arms >= 2:
        for a in range(n_arms):
            for b in range(a + 1, n_arms):
                for g1 in arm_link_geoms[a]:
                    for g2 in arm_link_geoms[b]:
                        inter_arm_pairs.append((g1, g2))

    env_pairs: list[tuple[int, int]] = []
    for a in range(n_arms):
        for g1 in arm_link_geoms[a]:
            if conveyor_gid >= 0:
                env_pairs.append((g1, conveyor_gid))
            if floor_gid >= 0:
                env_pairs.append((g1, floor_gid))
            for ogid in sorted(obstacle_gids):
                env_pairs.append((g1, ogid))

    # W-02 + W-08: Exact analytical IK waypoints per station (using nominal conveyor height so
    # an intentional conveyor_height_override_m tests real collision detection!)
    ik_conv_meta = dict(conveyor_meta)
    ik_conv_meta["height_m"] = float(domain["conveyor"]["height_m"])
    arm_waypoints, arm_cart_wps = _build_station_ik_waypoints(
        canonical_domain_id,
        effective_mode,
        base_poses,
        dims,
        ik_conv_meta,
        domain["workpiece_size_m"],
    )

    # v30.0 / v32.0: Optional 6-DOF Goal-Biased RRT* obstacle avoidance & adaptive ISO/TS 15066 cycle scaling
    planned_tcp_paths: list[list[list[float]]] = []
    if clean_obstacles:
        if effective_planner == "rrt_star":
            direct_path_stats = [_cyclic_joint_path_stats(arm_waypoints[i]) for i in range(n_arms)]
            total_replanned = 0
            all_free = True
            total_rrt_ms = 0.0
            min_obs_clr = 999.0
            for i in range(n_arms):
                plan_res = plan_arm_cycle_rrt_star(
                    arm_waypoints[i],
                    base_poses[i],
                    dims,
                    clean_obstacles,
                    conveyor=conveyor_meta,
                    seed=42 + i * 17,
                )
                arm_waypoints[i] = plan_res["waypoints_q"]
                total_replanned += int(plan_res["segments_replanned"])
                all_free = all_free and bool(plan_res["all_segments_collision_free"])
                total_rrt_ms += float(plan_res["rrt_elapsed_ms"])
                min_obs_clr = min(min_obs_clr, float(plan_res["min_obstacle_clearance_mm"]))
                planned_tcp_paths.append(plan_res["planned_tcp_path"])

            detour_ratio = 1.0
            if bool(domain["iso15066_required"]) and total_replanned > 0:
                for i in range(n_arms):
                    d_len, d_max_seg, d_nseg = direct_path_stats[i]
                    p_len, p_max_seg, p_nseg = _cyclic_joint_path_stats(arm_waypoints[i])
                    len_ratio = p_len / max(d_len, 1e-6)
                    peak_seg_ratio = (p_nseg * p_max_seg) / max(d_nseg * d_max_seg, 1e-6)
                    detour_ratio = max(detour_ratio, len_ratio, peak_seg_ratio)
                eff_cycle = max(eff_cycle, eff_cycle * max(1.0, detour_ratio * 1.15))

            planner_metrics: dict[str, Any] = {
                "planner": "rrt_star",
                "planner_used": "rrt_star",
                "obstacles_count": len(clean_obstacles),
                "segments_replanned": total_replanned,
                "all_segments_collision_free": all_free,
                "rrt_elapsed_ms": round(total_rrt_ms, 2),
                "min_obstacle_clearance_mm": round(min_obs_clr, 1),
                "total_waypoints": sum(int(w.shape[0]) for w in arm_waypoints),
                "detour_ratio": round(detour_ratio, 3),
                "iso15066_cycle_scaled_s": round(eff_cycle, 3),
            }
        else:
            min_obs_clr = 999.0
            for i in range(n_arms):
                planned_tcp_paths.append(sample_tcp_path(arm_waypoints[i], base_poses[i], dims, n_points=48))
                clr_i = evaluate_cycle_obstacle_clearance_mm(arm_waypoints[i], base_poses[i], dims, clean_obstacles)
                min_obs_clr = min(min_obs_clr, clr_i)
            planner_metrics = {
                "planner": "direct",
                "planner_used": "direct",
                "obstacles_count": len(clean_obstacles),
                "segments_replanned": 0,
                "all_segments_collision_free": bool(min_obs_clr > 1.0),
                "rrt_elapsed_ms": 0.0,
                "min_obstacle_clearance_mm": round(min_obs_clr, 1),
                "total_waypoints": sum(int(w.shape[0]) for w in arm_waypoints),
            }
    else:
        planner_metrics = {
            "planner": effective_planner,
            "planner_used": effective_planner,
            "obstacles_count": 0,
            "segments_replanned": 0,
            "all_segments_collision_free": True,
            "rrt_elapsed_ms": 0.0,
            "min_obstacle_clearance_mm": None,
            "total_waypoints": sum(int(w.shape[0]) for w in arm_waypoints),
        }

    # W-04: Computed-torque feedforward gains (critically damped wn = 28..32 rad/s)
    rated_torque = float(domain["rated_joint_torque_nm"])
    raw_jnt_lims = domain.get("max_joint_torques_nm")
    if isinstance(raw_jnt_lims, (list, tuple)) and len(raw_jnt_lims) >= 6:
        tau_peak_limits = np.array([float(raw_jnt_lims[j]) for j in range(6)], dtype=np.float64)
        has_per_joint_limits = True
    else:
        lim_small = max(12.0, rated_torque * 0.55)
        tau_peak_limits = np.array(
            [rated_torque, rated_torque, rated_torque * 0.85, lim_small, lim_small, lim_small * 0.7],
            dtype=np.float64,
        )
        has_per_joint_limits = False
    cont_thermal_limits = 0.65 * tau_peak_limits
    wn = np.array([28.0, 28.0, 30.0, 32.0, 32.0, 32.0], dtype=np.float64)
    kp_ct = wn * wn
    kd_ct = 2.0 * wn  # zeta = 1.0

    dt = float(model.opt.timestep)
    arm_ruckig_tables: list[tuple[np.ndarray, np.ndarray, np.ndarray]] | None = None
    if effective_profile == "ruckig_scurve":
        arm_ruckig_tables = [
            _build_ruckig_scurve_table(arm_waypoints[i], eff_cycle, dt)
            for i in range(n_arms)
        ]

    # Initialize arm states at t = 0 on the trajectory (zero startup transient)
    for i in range(n_arms):
        if arm_ruckig_tables is not None:
            q0, qd0, _ = _eval_ruckig_table(arm_ruckig_tables[i], eff_phases[i])
        else:
            q0, qd0, _ = _eval_arm_trajectory(arm_waypoints[i], eff_phases[i], eff_cycle)
        for j in range(6):
            data.qpos[arm_qpos_idx[i][j]] = q0[j]
            data.qvel[arm_dof_idx[i][j]] = qd0[j]
    mujoco.mj_forward(model, data)

    n_steps = max(250, int(round(eff_cycle / dt)))
    target_fps = 30.0
    frame_stride = max(1, int(round((1.0 / target_fps) / dt)))
    check_stride = max(1, min(frame_stride, int(dist_check_stride)))

    M_full = np.zeros((model.nv, model.nv), dtype=np.float64)
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    fromto = np.zeros(6, dtype=np.float64)

    peak_torque_nm = 0.0
    arm_peak_torque = np.zeros(n_arms, dtype=np.float64)
    arm_joint_peak_torque = np.zeros((n_arms, 6), dtype=np.float64)
    arm_tau_sq_sum = np.zeros((n_arms, 6), dtype=np.float64)
    arm_motor_tau_sq_sum = np.zeros((n_arms, 6), dtype=np.float64)
    arm_qd_sq_sum = np.zeros((n_arms, 6), dtype=np.float64)
    arm_energy_j = np.zeros(n_arms, dtype=np.float64)
    arm_friction_energy_j = np.zeros(n_arms, dtype=np.float64)
    arm_peak_speed = np.zeros(n_arms, dtype=np.float64)
    arm_max_track_err_m = np.zeros(n_arms, dtype=np.float64)
    arm_min_manip = np.full(n_arms, 1e9, dtype=np.float64)
    arm_min_jnt_margin_deg = np.full(n_arms, 180.0, dtype=np.float64)

    peak_tcp_speed_ms = 0.0
    peak_kinetic_energy_j = 0.0
    m_eff_samples: list[float] = []
    m_eff_at_peak = 0.0

    min_interarm_dist_m = 10.0
    min_env_dist_m = 10.0
    collision_events = 0
    last_collision_step = -100

    max_tcp_wp_carry_err_m = 0.0

    frames: list[dict[str, Any]] = []

    conv_y = float(conveyor_meta["y"])
    conv_h = float(conveyor_meta["height_m"])
    wp_hz = float(domain["workpiece_size_m"][2]) * 0.5
    z_belt = conv_h + wp_hz + 0.005
    grasp_z_offset = 0.008  # 8 mm between gripper TCP tip and workpiece center during grasp

    # Precompute per-station conveyor pick/place endpoints for N = n_arms synchronized workpieces
    arm_pick_pts = [
        np.array([arm_cart_wps[i][0][0], conv_y, z_belt], dtype=np.float64)
        for i in range(n_arms)
    ]
    arm_place_pts = [
        np.array([arm_cart_wps[i][2][0], conv_y, z_belt], dtype=np.float64)
        for i in range(n_arms)
    ]
    workpieces_pos = [arm_pick_pts[i].copy() for i in range(n_arms)]
    grasp_states = [0.0 for _ in range(n_arms)]

    # v32.0: Hoist contiguous DOF/qpos/actuator slices and ctrl limits outside n_steps loop
    arm_dof_slices: list[slice | None] = []
    arm_qpos_slices: list[slice | None] = []
    arm_act_slices: list[slice | None] = []
    ctrl_lo_list: list[np.ndarray] = []
    ctrl_hi_list: list[np.ndarray] = []
    for i in range(n_arms):
        d_ids = arm_dof_idx[i]
        q_ids = arm_qpos_idx[i]
        a_ids = arm_act_idx[i]
        arm_dof_slices.append(slice(d_ids[0], d_ids[0] + 6) if d_ids == list(range(d_ids[0], d_ids[0] + 6)) else None)
        arm_qpos_slices.append(slice(q_ids[0], q_ids[0] + 6) if q_ids == list(range(q_ids[0], q_ids[0] + 6)) else None)
        arm_act_slices.append(slice(a_ids[0], a_ids[0] + 6) if a_ids == list(range(a_ids[0], a_ids[0] + 6)) else None)
        ctrl_lo_list.append(model.actuator_ctrlrange[a_ids, 0].copy())
        ctrl_hi_list.append(model.actuator_ctrlrange[a_ids, 1].copy())

    for step in range(n_steps):
        t = step * dt
        u_cycle = t / eff_cycle

        # W-04: Compute full mass matrix M(q) once per step (MuJoCo 4.0 vs 3.x)
        if hasattr(data, "qM"):
            mujoco.mj_fullM(model, M_full, data.qM)
        else:
            mujoco.mj_fullM(model, data, M_full)

        q_des_list: list[np.ndarray] = []
        for i in range(n_arms):
            if arm_ruckig_tables is not None:
                q_des, qd_des, qdd_des = _eval_ruckig_table(arm_ruckig_tables[i], u_cycle + eff_phases[i])
            else:
                q_des, qd_des, qdd_des = _eval_arm_trajectory(arm_waypoints[i], u_cycle + eff_phases[i], eff_cycle)
            q_des_list.append(q_des)

            q_sl = arm_qpos_slices[i]
            d_sl = arm_dof_slices[i]
            a_sl = arm_act_slices[i]

            if d_sl is not None and q_sl is not None and a_sl is not None:
                q_cur = data.qpos[q_sl]
                qd_cur = data.qvel[d_sl]
                bias = data.qfrc_bias[d_sl]
                passive = data.qfrc_passive[d_sl]
                M_i = M_full[d_sl, d_sl]
            else:
                q_ids = arm_qpos_idx[i]
                d_ids = arm_dof_idx[i]
                q_cur = data.qpos[q_ids]
                qd_cur = data.qvel[d_ids]
                bias = data.qfrc_bias[d_ids]
                passive = data.qfrc_passive[d_ids]
                M_i = M_full[np.ix_(d_ids, d_ids)]

            # Computed-torque feedforward + PD feedback + exact gravity/Coriolis/damping compensation
            a_cmd = qdd_des + kp_ct * (q_des - q_cur) + kd_ct * (qd_des - qd_cur)
            tau_cmd = M_i @ a_cmd + bias - passive

            tau_clamped = np.clip(tau_cmd, ctrl_lo_list[i], ctrl_hi_list[i])
            if a_sl is not None:
                data.ctrl[a_sl] = tau_clamped
            else:
                data.ctrl[arm_act_idx[i]] = tau_clamped

            abs_tau = np.abs(tau_clamped)
            arm_tau_sq_sum[i] += tau_clamped * tau_clamped
            arm_qd_sq_sum[i] += qd_cur * qd_cur

            # Stribeck + viscous friction & harmonic/cycloidal gearbox efficiency (eta_fwd=0.85, eta_rev=0.78)
            tau_f = _stribeck_friction_torque(qd_cur, tau_peak_limits)
            tau_motor = np.where(
                tau_clamped * qd_cur >= 0.0,
                (tau_clamped + tau_f) / 0.85,
                (tau_clamped + tau_f) * 0.78,
            )
            arm_motor_tau_sq_sum[i] += tau_motor * tau_motor
            arm_friction_energy_j[i] += float(np.sum(np.abs(tau_f * qd_cur))) * dt

            np.maximum(arm_joint_peak_torque[i], abs_tau, out=arm_joint_peak_torque[i])
            arm_max_t = float(np.max(abs_tau))
            if arm_max_t > arm_peak_torque[i]:
                arm_peak_torque[i] = arm_max_t
            if arm_max_t > peak_torque_nm:
                peak_torque_nm = arm_max_t

            # Per-arm joint limit margin (deg)
            margin_rad = np.minimum(q_cur - arm_jnt_lo[i], arm_jnt_hi[i] - q_cur)
            step_margin_deg = float(np.min(margin_rad)) * (180.0 / math.pi)
            if step_margin_deg < arm_min_jnt_margin_deg[i]:
                arm_min_jnt_margin_deg[i] = step_margin_deg

            mech_power = float(np.sum(np.maximum(0.0, tau_clamped * qd_cur)))
            drive_loss = 0.15 * float(np.sum(abs_tau)) * 0.18
            arm_energy_j[i] += (mech_power + drive_loss) * dt

        # Phase 2: Synchronized N = n_arms workpieces + per-arm grasp states
        for i in range(n_arms):
            p_i = (u_cycle + eff_phases[i]) % 1.0
            if p_i <= 0.50:
                grasp_states[i] = 1.0
                tcp_pos = data.site_xpos[arm_tcp_site_ids[i]]
                wp_target_i = np.array(
                    [tcp_pos[0], tcp_pos[1], max(z_belt, tcp_pos[2] - grasp_z_offset)],
                    dtype=np.float64,
                )
                workpieces_pos[i] = wp_target_i
                carry_err = float(np.linalg.norm(tcp_pos - wp_target_i))
                if carry_err > max_tcp_wp_carry_err_m:
                    max_tcp_wp_carry_err_m = carry_err
            else:
                grasp_states[i] = 0.0
                alpha = (p_i - 0.50) / 0.50
                s_b, _, _ = _min_jerk(alpha)
                workpieces_pos[i] = arm_place_pts[i] + s_b * (arm_pick_pts[i] - arm_place_pts[i])

        # Keep primary MuJoCo mocap body synchronized with workpiece[0]
        data.mocap_pos[wp_mocap_id] = workpieces_pos[0]

        mujoco.mj_step(model, data)

        # W-06: Physical contacts from MuJoCo solver (ALL n_arms >= 1: inter-arm + conveyor + floor)
        if data.ncon > 0 and (step - last_collision_step) >= 15:
            for c_idx in range(data.ncon):
                c = data.contact[c_idx]
                g1, g2 = int(c.geom1), int(c.geom2)
                a1 = geom_to_arm.get(g1, -1)
                a2 = geom_to_arm.get(g2, -1)
                if a1 >= 0 and a2 >= 0 and a1 != a2:
                    collision_events += 1
                    last_collision_step = step
                    min_interarm_dist_m = 0.0
                    break
                if (a1 >= 0 and g2 in env_gids) or (a2 >= 0 and g1 in env_gids):
                    collision_events += 1
                    last_collision_step = step
                    min_env_dist_m = 0.0
                    break

        # Exact geometric clearance, operational-space m_eff / KE, tracking error, & 30 Hz frames
        is_frame_step = record_frames and (step % frame_stride == 0 or step == n_steps - 1)
        if is_frame_step or (step % check_stride == 0):
            # W-05: True operational-space effective mass & TCP velocity via mj_jacSite + mj_fullM
            if hasattr(data, "qM"):
                mujoco.mj_fullM(model, M_full, data.qM)
            else:
                mujoco.mj_fullM(model, data, M_full)
            for i in range(n_arms):
                d_sl = arm_dof_slices[i]
                d_ids = arm_dof_idx[i]
                sid = arm_tcp_site_ids[i]
                mujoco.mj_jacSite(model, data, jacp, None, sid)
                J_i = jacp[:, d_sl] if d_sl is not None else jacp[:, d_ids]  # 3x6

                # Phase 1: Yoshikawa translational manipulability index w(q) = sqrt(max(0, det(J @ J.T)))
                det_jjt = float(np.linalg.det(J_i @ J_i.T))
                w_manip = math.sqrt(max(0.0, det_jjt))
                if w_manip < arm_min_manip[i]:
                    arm_min_manip[i] = w_manip

                qd_i = data.qvel[d_sl] if d_sl is not None else data.qvel[d_ids]
                v_vec = J_i @ qd_i
                v_mag = float(np.linalg.norm(v_vec))

                if v_mag > arm_peak_speed[i]:
                    arm_peak_speed[i] = v_mag
                if v_mag > peak_tcp_speed_ms:
                    peak_tcp_speed_ms = v_mag

                if v_mag > 1e-3:
                    u_dir = v_vec / v_mag
                    M_i = M_full[d_sl, d_sl] if d_sl is not None else M_full[np.ix_(d_ids, d_ids)]
                    try:
                        M_inv_Jt = np.linalg.solve(M_i, J_i.T)
                        Lambda_inv = J_i @ M_inv_Jt
                        denom = float(u_dir @ Lambda_inv @ u_dir)
                        if denom > 1e-9:
                            m_eff_dir = 1.0 / denom
                            m_eff_samples.append(m_eff_dir)
                            ke_inst = 0.5 * m_eff_dir * (v_mag * v_mag)
                            if ke_inst > peak_kinetic_energy_j:
                                peak_kinetic_energy_j = ke_inst
                                m_eff_at_peak = m_eff_dir
                    except np.linalg.LinAlgError:
                        pass

                # W-04: Cartesian tracking error vs desired FK(q_des)
                p_des = _analytical_fk_tcp(q_des_list[i], base_poses[i], dims)
                p_act = data.site_xpos[sid]
                t_err = float(np.linalg.norm(p_act - p_des))
                if t_err > arm_max_track_err_m[i]:
                    arm_max_track_err_m[i] = t_err

            # W-06: Exact mj_geomDistance for inter-arm AND environment pairs
            step_inter_d = 10.0
            best_p1 = [0.0, 0.0, 0.0]
            best_p2 = [0.0, 0.0, 0.0]
            for g1, g2 in inter_arm_pairs:
                d = float(mujoco.mj_geomDistance(model, data, g1, g2, 5.0, fromto))
                if d < step_inter_d:
                    step_inter_d = d
                    best_p1 = [float(fromto[0]), float(fromto[1]), float(fromto[2])]
                    best_p2 = [float(fromto[3]), float(fromto[4]), float(fromto[5])]

            step_env_d = 10.0
            env_p1 = [0.0, 0.0, 0.0]
            env_p2 = [0.0, 0.0, 0.0]
            for g1, g2 in env_pairs:
                d = float(mujoco.mj_geomDistance(model, data, g1, g2, 5.0, fromto))
                if d < step_env_d:
                    step_env_d = d
                    env_p1 = [float(fromto[0]), float(fromto[1]), float(fromto[2])]
                    env_p2 = [float(fromto[3]), float(fromto[4]), float(fromto[5])]

            if n_arms >= 2:
                if step_inter_d < min_interarm_dist_m:
                    min_interarm_dist_m = step_inter_d
                step_display_d = step_inter_d
            else:
                if step_env_d < min_interarm_dist_m:
                    min_interarm_dist_m = step_env_d
                step_display_d = step_env_d
                best_p1, best_p2 = env_p1, env_p2

            if step_env_d < min_env_dist_m:
                min_env_dist_m = step_env_d

            if (step_inter_d <= 0.0 or step_env_d <= 0.0) and (step - last_collision_step) >= 15:
                collision_events += 1
                last_collision_step = step

            if is_frame_step:
                joints_snapshot = [
                    [round(float(data.qpos[idx]), 4) for idx in arm_qpos_idx[i]]
                    for i in range(n_arms)
                ]
                workpieces_snapshot = [
                    [round(float(wp[0]), 4), round(float(wp[1]), 4), round(float(wp[2]), 4)]
                    for wp in workpieces_pos
                ]
                frames.append(
                    {
                        "t": round(t, 4),
                        "joints": joints_snapshot,
                        "workpiece": workpieces_snapshot[0],
                        "workpieces": workpieces_snapshot,
                        "grasp_states": [round(float(g), 2) for g in grasp_states],
                        "d_min_mm": round(max(0.0, step_display_d * 1000.0), 1),
                        "d_env_mm": round(max(0.0, step_env_d * 1000.0), 1),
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

    arm_load = arm_peak_torque + 0.15 * arm_energy_j
    bottleneck_arm_idx = int(np.argmax(arm_load)) if n_arms > 1 else 0
    if n_arms > 1:
        max_load = float(np.max(arm_load))
        mean_load = float(np.mean(arm_load))
        line_balance_pct = 100.0 * (mean_load / max(max_load, 1e-6))
    else:
        line_balance_pct = 100.0

    # Phase 1: RMS thermal torque, Yoshikawa manipulability, and joint limit margin
    arm_rms_torques = np.sqrt(arm_tau_sq_sum / max(n_steps, 1))
    arm_motor_rms_torques = np.sqrt(arm_motor_tau_sq_sum / max(n_steps, 1))
    arm_rms_speeds = np.sqrt(arm_qd_sq_sum / max(n_steps, 1))
    arm_thermal_duty_pct = np.max(
        (arm_rms_torques / np.maximum(cont_thermal_limits[None, :], 1e-6)) * 100.0,
        axis=1,
    )
    max_thermal_duty_pct = float(np.max(arm_thermal_duty_pct))
    thermal_safe = bool(max_thermal_duty_pct <= 100.0)

    # Phase 2 (v26.2): Coupled 2-node LPTN actuator thermal ODE (600 s continuous shift)
    thermal_per_arm: list[dict[str, Any]] = []
    status_rank = {"OK": 0, "WARNING": 1, "DERATING": 2, "FAULT": 3}
    worst_thermal_status = "OK"
    max_winding_temp_600s_c = DEFAULT_AMBIENT_C
    max_housing_temp_600s_c = DEFAULT_AMBIENT_C
    time_to_130c_candidates: list[float] = []

    for i in range(n_arms):
        t_res = simulate_arm_thermal_600s(
            tau_rms_nm=arm_motor_rms_torques[i],
            tau_peak_limits_nm=tau_peak_limits,
            omega_rms_rad_s=arm_rms_speeds[i],
            duration_s=DEFAULT_DURATION_S,
            ambient_c=DEFAULT_AMBIENT_C,
        )
        t_res_with_arm = {"arm_idx": i, **t_res}
        thermal_per_arm.append(t_res_with_arm)
        if float(t_res["winding_temp_600s_c"]) > max_winding_temp_600s_c:
            max_winding_temp_600s_c = float(t_res["winding_temp_600s_c"])
        if float(t_res["housing_temp_600s_c"]) > max_housing_temp_600s_c:
            max_housing_temp_600s_c = float(t_res["housing_temp_600s_c"])
        st_i = str(t_res["thermal_status"])
        if status_rank.get(st_i, 0) > status_rank.get(worst_thermal_status, 0):
            worst_thermal_status = st_i
        if t_res["time_to_130c_s"] is not None:
            time_to_130c_candidates.append(float(t_res["time_to_130c_s"]))

    min_time_to_130c_s = round(min(time_to_130c_candidates), 1) if time_to_130c_candidates else None

    arm_min_manip_clean = np.where(arm_min_manip < 1e8, arm_min_manip, 0.0)
    min_manipulability = float(np.min(arm_min_manip_clean))
    singularity_warning = bool(min_manipulability < 0.03)

    min_joint_limit_margin_deg = float(np.min(arm_min_jnt_margin_deg))

    per_arm_metrics = [
        {
            "arm_idx": i,
            "station_role": STATION_ROLES[i % len(STATION_ROLES)],
            "peak_torque_nm": round(float(arm_peak_torque[i]), 2),
            "peak_joint_torques_nm": [round(float(v), 2) for v in arm_joint_peak_torque[i]],
            "rms_joint_torques_nm": [round(float(v), 2) for v in arm_rms_torques[i]],
            "thermal_duty_pct": round(float(arm_thermal_duty_pct[i]), 2),
            "winding_temp_600s_c": round(float(thermal_per_arm[i]["winding_temp_600s_c"]), 1),
            "housing_temp_600s_c": round(float(thermal_per_arm[i]["housing_temp_600s_c"]), 1),
            "thermal_status_600s": str(thermal_per_arm[i]["thermal_status"]),
            "min_manipulability": round(float(arm_min_manip_clean[i]), 4),
            "min_joint_limit_margin_deg": round(float(arm_min_jnt_margin_deg[i]), 2),
            "L1": round(dims["L1"], 4),
            "L2": round(dims["L2"], 4),
            "L3": round(dims["L3"], 4),
            "payload_kg": round(eff_payload, 3),
            "energy_wh": round(float(arm_energy_j[i] / 3600.0), 4),
            "friction_energy_wh": round(float(arm_friction_energy_j[i] / 3600.0), 4),
            "peak_tcp_speed_ms": round(float(arm_peak_speed[i]), 3),
            "max_tracking_error_mm": round(float(arm_max_track_err_m[i] * 1000.0), 2),
            "load_index": round(float(arm_load[i]), 2),
        }
        for i in range(n_arms)
    ]

    if has_per_joint_limits:
        all_jnt_peak = np.max(arm_joint_peak_torque, axis=0)
        torque_sf = float(np.min(tau_peak_limits / np.maximum(all_jnt_peak, 1e-6)))
    else:
        torque_sf = rated_torque / max(peak_torque_nm, 1e-6)
    energy_wh_cycle = float(np.sum(arm_energy_j)) / 3600.0
    friction_energy_wh_cycle = float(np.sum(arm_friction_energy_j)) / 3600.0
    min_interarm_dist_mm = max(0.0, min_interarm_dist_m * 1000.0) if min_interarm_dist_m < 9.0 else 0.0
    min_env_clearance_mm = max(0.0, min_env_dist_m * 1000.0) if min_env_dist_m < 9.0 else 0.0
    max_tracking_error_mm = float(np.max(arm_max_track_err_m) * 1000.0)

    # W-05: Genuine ISO/TS 15066 transient contact compliance (v_tcp <= 0.25 m/s AND KE <= 0.49 J)
    effective_mass_kg = m_eff_at_peak if m_eff_at_peak > 0.0 else (float(np.mean(m_eff_samples)) if m_eff_samples else eff_payload)
    iso15066_ok = bool(peak_tcp_speed_ms <= 0.25 and peak_kinetic_energy_j <= 0.49)

    arms_meta = [
        {
            "id": f"arm_{i}",
            "arm_index": i,
            "base_x": round(bx, 4),
            "base_y": round(by, 4),
            "base_z": round(bz, 4),
            "yaw": round(yaw, 4),
            "pedestal_h": round(dims["pedestal_h"], 4),
            "base_h": round(dims["base_h"], 4),
            "L1": round(dims["L1"], 4),
            "L2": round(dims["L2"], 4),
            "L3": round(dims["L3"], 4),
            "l3a": round(dims["l3a"], 4),
            "l3b": round(dims["l3b"], 4),
            "ee_offset": round(dims["ee_offset"], 4),
        }
        for i, (bx, by, bz, yaw) in enumerate(base_poses)
    ]

    min_clr_req = float(domain["min_clearance_mm"])
    sim_elapsed_ms = round((time.perf_counter() - sim_t0) * 1000.0, 1)

    return {
        "domain_id": canonical_domain_id,
        "domain_name": domain["name"],
        "n_arms": n_arms,
        "mode": effective_mode,
        "trajectory_profile": effective_profile,
        "payload_kg": round(eff_payload, 3),
        "base_spacing_m": round(eff_spacing, 4),
        "phase_offsets": [round(p, 4) for p in eff_phases],
        "parts_per_hour": round(parts_per_hour, 1),
        "cycle_time_s": round(eff_cycle, 3),
        "bottleneck_arm_idx": bottleneck_arm_idx,
        "line_balance_pct": round(min(100.0, max(0.0, line_balance_pct)), 1),
        "per_arm_metrics": per_arm_metrics,
        "peak_torque_nm": round(peak_torque_nm, 2),
        "rated_torque_nm": round(rated_torque, 2),
        "torque_sf": round(torque_sf, 2),
        "max_thermal_duty_pct": round(max_thermal_duty_pct, 2),
        "thermal_safe": thermal_safe,
        "max_winding_temp_600s_c": round(max_winding_temp_600s_c, 1),
        "max_housing_temp_600s_c": round(max_housing_temp_600s_c, 1),
        "thermal_status_600s": worst_thermal_status,
        "time_to_130c_s": min_time_to_130c_s,
        "thermal_600s": {
            "per_arm": thermal_per_arm,
            "ambient_c": DEFAULT_AMBIENT_C,
            "duration_s": DEFAULT_DURATION_S,
            "limit_class_f_c": LIMIT_CLASS_F_C,
            "limit_class_h_c": LIMIT_CLASS_H_C,
        },
        "min_manipulability": round(min_manipulability, 4),
        "singularity_warning": singularity_warning,
        "min_joint_limit_margin_deg": round(min_joint_limit_margin_deg, 2),
        "link_style": str(domain.get("link_style", "tapered_solid")),
        "is_oem_plant": bool(domain.get("is_oem_plant", False)),
        "oem_robot": domain.get("oem_robot"),
        "energy_wh_cycle": round(energy_wh_cycle, 4),
        "friction_energy_wh_cycle": round(friction_energy_wh_cycle, 4),
        "min_interarm_dist_mm": round(min_interarm_dist_mm, 1),
        "min_env_clearance_mm": round(min_env_clearance_mm, 1),
        "min_clearance_required_mm": min_clr_req,
        "min_clearance_req_mm": min_clr_req,
        "collision_events": int(collision_events),
        "peak_tcp_speed_ms": round(peak_tcp_speed_ms, 3),
        "peak_tcp_speed_m_s": round(peak_tcp_speed_ms, 3),
        "max_tcp_speed_ms": float(domain["max_tcp_speed_ms"]),
        "effective_mass_kg": round(effective_mass_kg, 3),
        "peak_kinetic_energy_j": round(peak_kinetic_energy_j, 4),
        "iso15066_required": bool(domain["iso15066_required"]),
        "iso15066_ok": iso15066_ok,
        "max_tracking_error_mm": round(max_tracking_error_mm, 2),
        "pick_place_tcp_wp_error_mm": round(max_tcp_wp_carry_err_m * 1000.0, 2),
        "sim_elapsed_ms": sim_elapsed_ms,
        "conveyor": conveyor_meta,
        "arms_meta": arms_meta,
        "frames": frames,
        "mjcf_url": mjcf_url,
        "planner": effective_planner,
        "obstacles": clean_obstacles,
        "planner_metrics": planner_metrics,
        "planned_tcp_paths": planned_tcp_paths,
    }
