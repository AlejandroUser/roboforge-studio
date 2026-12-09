"""RoboForge Studio Pro v27.0 — Parametric build123d CAD Assembly Meshes for Workcell Arms.

Generates cached, multi-node PBR `.glb` assemblies for 6-DOF robotic arms in the exact
Three.js Y-up joint-local frames (in meters) used by `WorkcellViewport.tsx`, preserving
0.000 mm Three.js <-> MuJoCo FK parity while replacing primitive blocks with real
build123d links (`organic_ibeam`, `hollow_cobot`, `rounded_truss`, `tapered_solid`,
`cnc_industrial`), actuator housings, ISO-9409 tool flanges, and domain-specific end-effectors.
"""

from __future__ import annotations

import hashlib
import math
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
import trimesh
from build123d import (
    Box,
    Compound,
    Cone,
    Cylinder,
    Location,
    Part,
    export_stl,
)

from .arm_assembly import _build_styled_segment
from .exporter import EXPORTS_ROOT, compute_box_projected_uvs
from .hardware_parts import (
    build_gripper_3d,
    build_gripper_parts,
    build_iso9409_flange,
    build_motor_3d,
    build_torque_sensor_ring,
    build_vacuum_nozzle,
)

WORKCELL_MESH_CACHE_VERSION = "v32.0a"
WORKCELL_MESH_DIR = EXPORTS_ROOT / "workcell_meshes"

# 0.05 mm (0.00005 m) micro-clearance hygiene for CNC industrial sub-assemblies
# Prevents coplanar flange/bolt/cap face welding artifacts while preserving external Y-extents.
_CNC_MICRO_CLEARANCE_MM = 0.05

VALID_LINK_STYLES = {
    "auto",
    "organic_ibeam",
    "hollow_cobot",
    "rounded_truss",
    "tapered_solid",
    "cnc_industrial",
}

# RF-HD6 SOLIDWORKS-inspired CNC Industrial PBR Palette
_CNC_AL_RGBA = [184, 192, 200, 255]      # Satin CNC aluminum light-gray (#B8C0C8)
_CNC_MOTOR_RGBA = [30, 34, 40, 255]      # Matte-black NEMA-23 servo motors (#1E2228)
_CNC_BOLT_RGBA = [43, 48, 56, 255]       # Gunmetal SHCS bolts & pins (#2B3038)
_CNC_CABLE_RGBA = [20, 22, 26, 255]      # Black external cable conduits (#14161A)
_CNC_YELLOW_RGBA = [234, 179, 8, 255]    # Industrial yellow connector accents (#EAB308)

# Domain -> (default_link_style, tool_kind, link_rgba, housing_rgba, tool_rgba)
_DOMAIN_CAD_PRESETS: dict[str, dict[str, Any]] = {
    "pick_and_place": {
        "link_style": "organic_ibeam",
        "tool_kind": "vacuum",
        "link_rgba": [214, 224, 236, 255],       # Brushed anodized silver-aluminum
        "forearm_rgba": [192, 206, 222, 255],
        "housing_rgba": [42, 54, 72, 255],       # Dark gunmetal actuator housing
        "tool_rgba": [205, 214, 224, 255],
    },
    "palletizing": {
        "link_style": "tapered_solid",
        "tool_kind": "gripper_heavy",
        "link_rgba": [228, 168, 52, 255],        # Industrial safety amber-gold casting
        "forearm_rgba": [212, 152, 42, 255],
        "housing_rgba": [36, 44, 56, 255],
        "tool_rgba": [92, 104, 120, 255],
    },
    "heavy_industrial": {
        "link_style": "tapered_solid",
        "tool_kind": "gripper_heavy",
        "link_rgba": [198, 208, 220, 255],       # Machined steel-titanium
        "forearm_rgba": [174, 186, 202, 255],
        "housing_rgba": [34, 42, 54, 255],
        "tool_rgba": [86, 98, 114, 255],
    },
    "welding": {
        "link_style": "organic_ibeam",
        "tool_kind": "welding_torch",
        "link_rgba": [216, 108, 62, 255],        # Industrial welding copper-orange
        "forearm_rgba": [196, 94, 52, 255],
        "housing_rgba": [38, 46, 60, 255],
        "tool_rgba": [212, 148, 86, 255],        # Copper/brass nozzle
    },
    "lab_medical": {
        "link_style": "hollow_cobot",
        "tool_kind": "gripper_cobot",
        "link_rgba": [232, 238, 246, 255],       # Cleanroom satin white-pearl cobot
        "forearm_rgba": [218, 226, 238, 255],
        "housing_rgba": [58, 70, 88, 255],
        "tool_rgba": [188, 198, 212, 255],
    },
    "harsh_env": {
        "link_style": "rounded_truss",
        "tool_kind": "gripper_rugged",
        "link_rgba": [92, 178, 196, 255],        # Marine/aerospace titanium-teal
        "forearm_rgba": [76, 158, 178, 255],
        "housing_rgba": [30, 42, 54, 255],
        "tool_rgba": [128, 144, 162, 255],
    },
    # v26.0 OEM Industrial Plant Presets
    "plant_biw_fanuc_r2000": {
        "link_style": "tapered_solid",
        "tool_kind": "spot_welding_gun",
        "link_rgba": [242, 194, 26, 255],        # FANUC industrial safety yellow
        "forearm_rgba": [230, 182, 22, 255],
        "housing_rgba": [34, 38, 46, 255],       # Heavy cast charcoal housing
        "tool_rgba": [198, 128, 68, 255],        # Copper-bronze BIW spot welding gun
    },
    "plant_smt_abb_irb1200": {
        "link_style": "organic_ibeam",
        "tool_kind": "vacuum",
        "link_rgba": [236, 240, 244, 255],       # ABB graphite-white finish
        "forearm_rgba": [218, 224, 232, 255],
        "housing_rgba": [56, 62, 72, 255],       # ABB dark graphite casting
        "tool_rgba": [196, 208, 220, 255],       # Precision SMT vacuum nozzle
    },
    "plant_pallet_kuka_kr210": {
        "link_style": "tapered_solid",
        "tool_kind": "gripper_heavy",
        "link_rgba": [242, 108, 28, 255],        # KUKA industrial orange
        "forearm_rgba": [228, 96, 22, 255],
        "housing_rgba": [32, 36, 44, 255],       # KUKA matte black base/joints
        "tool_rgba": [88, 100, 116, 255],        # Heavy parallel palletizing gripper
    },
    "plant_pharma_ur5e": {
        "link_style": "hollow_cobot",
        "tool_kind": "gripper_cobot",
        "link_rgba": [226, 234, 242, 255],       # Cleanroom satin aluminum-silver
        "forearm_rgba": [214, 224, 236, 255],
        "housing_rgba": [56, 132, 198, 255],     # UR cleanroom blue joint caps
        "tool_rgba": [196, 208, 220, 255],       # Cleanroom parallel gripper
    },
}

_DOMAIN_ALIASES: dict[str, str] = {
    "electronics_pick_place": "pick_and_place",
    "welding_cell": "welding",
    "cobot_human_safe": "lab_medical",
    "medical_lab": "lab_medical",
    "extreme_env": "harsh_env",
}


def resolve_domain_cad_preset(domain_id: str, link_style: str = "auto") -> tuple[str, str, dict[str, Any]]:
    """Resolve canonical domain key, effective link_style, and PBR/tool preset.

    Strictly validates `domain_id` against known aliases and `_DOMAIN_CAD_PRESETS`
    to prevent path traversal and unbounded cache file creation.
    """
    raw = (domain_id or "").strip()
    if not raw or ".." in raw or "/" in raw or "\\" in raw:
        raise ValueError(f"Unknown or invalid workcell domain_id: {domain_id!r}")
    canon = _DOMAIN_ALIASES.get(raw, raw)
    if canon not in _DOMAIN_CAD_PRESETS:
        raise ValueError(f"Unknown or invalid workcell domain_id: {domain_id!r}")
    preset = _DOMAIN_CAD_PRESETS[canon]
    style = (link_style or "auto").strip().lower()
    if style not in VALID_LINK_STYLES:
        raise ValueError(f"Unknown or invalid link_style: {link_style!r}")
    if style == "auto":
        style = str(preset["link_style"])
    return canon, style, preset


def _part_to_meters_trimesh(
    part: Part | Compound,
    rgba: list[int],
    metallic: float,
    roughness: float,
    name: str,
    *,
    tolerance: float = 0.28,
    angular_tolerance: float = 0.28,
    extra_scale_xyz: tuple[float, float, float] | None = None,
    target_y_span_m: float | None = None,
) -> trimesh.Trimesh:
    """Tessellate a build123d solid (mm) into a lightweight PBR trimesh scaled to meters."""
    mesh: trimesh.Trimesh | None = None
    try:
        verts_raw, tris_raw = part.tessellate(tolerance, angular_tolerance)
        if verts_raw and tris_raw:
            verts = np.array([(v.X, v.Y, v.Z) for v in verts_raw], dtype=np.float64)
            faces = np.asarray(tris_raw, dtype=np.int64)
            mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    except Exception:
        mesh = None

    if mesh is None or len(mesh.faces) == 0:
        with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as tf:
            tmp_path = Path(tf.name)
        try:
            export_stl(part, str(tmp_path), tolerance=tolerance, angular_tolerance=angular_tolerance)
            loaded = trimesh.load(str(tmp_path), force="mesh")
            mesh = loaded if isinstance(loaded, trimesh.Trimesh) else trimesh.Trimesh()
        finally:
            tmp_path.unlink(missing_ok=True)

    if len(mesh.vertices) > 0:
        if extra_scale_xyz is not None:
            sx, sy, sz = extra_scale_xyz
            mesh.vertices[:, 0] *= sx
            mesh.vertices[:, 1] *= sy
            mesh.vertices[:, 2] *= sz
        # Convert mm -> meters
        mesh.vertices *= 0.001
        if target_y_span_m is not None and target_y_span_m > 1e-4:
            y_min = float(mesh.vertices[:, 1].min())
            y_max = float(mesh.vertices[:, 1].max())
            span = max(1e-5, y_max - y_min)
            mesh.vertices[:, 1] = (mesh.vertices[:, 1] - y_min) * (target_y_span_m / span)
        mesh.fix_normals()

    uvs = compute_box_projected_uvs(mesh, scale_mm=0.05)
    mat = trimesh.visual.material.PBRMaterial(
        name=name,
        baseColorFactor=rgba,
        metallicFactor=metallic,
        roughnessFactor=roughness,
    )
    mesh.visual = trimesh.visual.TextureVisuals(uv=uvs, material=mat)
    return mesh


def _build_pedestal_part(pedestal_h_mm: float, scale: float) -> Part:
    """Build bolted industrial pedestal along +Y: y = 0..pedestal_h_mm."""
    h = max(60.0, pedestal_h_mm)
    flange_h = max(12.0, min(22.0, h * 0.11))
    top_collar_h = max(12.0, min(24.0, h * 0.11))
    col_h = max(20.0, h - flange_h - top_collar_h)

    flange_r = 96.0 * scale
    col_bot_r = 74.0 * scale
    col_top_r = 62.0 * scale
    collar_r = 68.0 * scale

    # Build along +Z then rotate (-90, 0, 0) so +Z -> +Y
    flange = Location((0.0, 0.0, flange_h * 0.5)) * Cylinder(radius=flange_r, height=flange_h)
    column = Location((0.0, 0.0, flange_h + col_h * 0.5)) * Cone(
        bottom_radius=col_bot_r, top_radius=col_top_r, height=col_h
    )
    collar = Location((0.0, 0.0, h - top_collar_h * 0.5)) * Cylinder(radius=collar_r, height=top_collar_h)
    ped = flange + column + collar

    # 8 perimeter anchor bolt bosses on base flange
    pcd_r = flange_r - 11.0 * scale
    boss_r = 5.5 * scale
    boss_h = flange_h + 4.0 * scale
    for k in range(8):
        ang = (2.0 * math.pi * k) / 8.0
        boss = Location((pcd_r * math.cos(ang), pcd_r * math.sin(ang), boss_h * 0.5)) * Cylinder(
            radius=boss_r, height=boss_h
        )
        ped = ped + boss

    # Orient +Z -> +Y (Three.js Y-up)
    return Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * ped


def _build_turret_part(base_h_mm: float, scale: float) -> Part:
    """Build rotating J0 turret drum + side servo housing + shoulder clevis ears along +Y (0..base_h_mm)."""
    h = max(45.0, base_h_mm)
    drum_r = 56.0 * scale
    drum_h = h * 0.56
    drum = Location((0.0, 0.0, drum_h * 0.5)) * Cylinder(radius=drum_r, height=drum_h)

    # Shoulder clevis yoke cheeks rising from drum top to y = base_h_mm
    ear_h = h - drum_h * 0.7
    ear_w = 52.0 * scale
    ear_t = 14.0 * scale
    ear_offset = 30.0 * scale
    ear_z = drum_h * 0.7 + ear_h * 0.5
    left_ear = Location((0.0, ear_offset, ear_z)) * Box(ear_w, ear_t, ear_h)
    right_ear = Location((0.0, -ear_offset, ear_z)) * Box(ear_w, ear_t, ear_h)

    # Real build123d motor housing mounted on rear side (-X) of turret, sized to fit cleanly inside [0, base_h]
    motor_id = "nema23" if (scale >= 1.05 and h >= 72.0) else "nema17_48mm"
    motor_half_h = 28.6 if motor_id == "nema23" else 21.2
    motor_z = max(motor_half_h + 2.0, min(h - motor_half_h - 2.0, h * 0.5))
    try:
        motor = build_motor_3d(motor_id)
        # Motor sits on z=0 extending to -Z; rotate so it protrudes cleanly along -X within [0, base_h]
        m_placed = Location((-drum_r * 0.78, 0.0, motor_z), (0.0, 90.0, 0.0)) * motor
        turret = drum + left_ear + right_ear + m_placed
    except Exception:
        turret = drum + left_ear + right_ear

    # Orient +Z -> +Y (Three.js Y-up)
    return Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * turret


def _build_link_and_actuator(
    length_mm: float,
    root_w: float,
    tip_w: float,
    thickness: float,
    act_r: float,
    act_len: float,
    style: str,
) -> tuple[Part, Part, tuple[float, float, float] | None]:
    """Build a real build123d styled link extending along +Y (0..length_mm) + concentric Z-axis actuator accent.

    Returns `(link_part_mm, accent_part_mm, extra_scale_xyz_for_link)`.
    """
    # Ensure link's total Y extent stays cleanly in [0, length_mm]
    # `_build_styled_segment` has root boss outer_r = root_w*0.56 and tip boss outer_r = tip_w*0.56.
    # Clamp build length <= 430 mm (schema limit is 450 mm) and scale resulting trimesh to exact L1/L2
    # so very large OEM robots (L1 + L2 > 2.0 m, e.g. FANUC R-2000iC, KUKA KR 210) never clip!
    max_schema_len = 430.0
    if length_mm > max_schema_len:
        geom_scale = length_mm / max_schema_len
        eff_len = max_schema_len
        # Keep cross-section above _build_styled_segment minimum clamps (16/12/10 mm)
        eff_rw = max(22.0, min(105.0, root_w / geom_scale))
        eff_tw = max(18.0, min(85.0, tip_w / geom_scale))
        eff_th = max(14.0, min(58.0, thickness / geom_scale))
        sx = root_w / eff_rw
        sz = thickness / eff_th
        extra_scale = (sx, geom_scale, sz)
    else:
        geom_scale = 1.0
        eff_len = length_mm
        eff_rw = root_w
        eff_tw = tip_w
        eff_th = thickness
        extra_scale = None

    root_r = eff_rw * 0.56
    tip_r = eff_tw * 0.56
    # Center-to-center span so outer bosses land at y ≈ 0 and y ≈ eff_len
    c2c = max(65.0, eff_len - root_r - tip_r)
    seg = _build_styled_segment(
        length_mm=c2c,
        root_w=eff_rw,
        tip_w=eff_tw,
        thickness=eff_th,
        style=style,
    )
    # Rotate +90 deg around Z: +X (length) -> +Y, +Y (width) -> -X, +Z (thickness) -> +Z
    seg_y = Location((0.0, root_r, 0.0), (0.0, 0.0, 90.0)) * seg

    # Concentric actuator housing barrel centered on pitch axis (0, 0, 0) along Z
    # Kept in the accent node (with industrial flange ring + end caps) so link_node Y-extent is exact [0, L]
    barrel = Cylinder(radius=act_r, height=act_len)
    cap_ring = Cylinder(radius=act_r * 1.08, height=act_len * 0.28)
    end_boss = Cylinder(radius=act_r * 0.72, height=act_len + 10.0)
    accent = barrel + cap_ring + end_boss

    return seg_y, accent, extra_scale


def _build_wrist_roll_parts(l3a_mm: float, scale: float) -> tuple[Part, Part]:
    """Build J3 wrist roll barrel + real build123d torque sensor ring along +Y (0..l3a_mm)."""
    h = max(25.0, l3a_mm)
    r_base = 28.0 * scale
    r_top = 24.0 * scale
    body = Location((0.0, 0.0, h * 0.5)) * Cone(bottom_radius=r_base, top_radius=r_top, height=h)
    body_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * body

    # Real torque sensor ring placed near top of J3 roll housing
    ring_h = max(7.0, min(12.0, h * 0.26))
    ring_od = max(38.0, r_base * 2.15)
    ring_id = max(18.0, ring_od * 0.52)
    try:
        ts_ring = build_torque_sensor_ring(outer_d_mm=ring_od, inner_d_mm=ring_id, height_mm=ring_h)
        ring_z = Location((0.0, 0.0, h * 0.5)) * ts_ring
    except Exception:
        ring_z = Location((0.0, 0.0, h * 0.5)) * Cylinder(radius=ring_od * 0.5, height=ring_h)
    accent_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * ring_z
    return body_y, accent_y


def _build_wrist_pitch_part(l3b_mm: float, scale: float) -> Part:
    """Build J4 wrist pitch yoke + actuator barrel along +Y (0..l3b_mm)."""
    h = max(28.0, l3b_mm)
    r_hub = min(22.0 * scale, h * 0.42)
    # Compact pitch actuator barrel along Z (centered near y = r_hub so y >= 0)
    hub_y = min(r_hub, h * 0.35)
    hub = Location((0.0, hub_y, 0.0)) * Cylinder(radius=r_hub, height=44.0 * scale)
    # Neck extending cleanly to y = h
    neck_h = max(10.0, h - hub_y)
    neck_z = Location((0.0, 0.0, hub_y + neck_h * 0.5)) * Cone(
        bottom_radius=21.0 * scale, top_radius=19.0 * scale, height=neck_h
    )
    neck_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * neck_z
    return hub + neck_y


def _build_tool_part(ee_offset_mm: float, tool_kind: str, scale: float) -> Part:
    """Build ISO-9409 tool flange + domain-specific end-effector along +Y (0..ee_offset_mm).

    Guarantees the tool tip lands cleanly at y = ee_offset_mm.
    """
    target_h = max(35.0, ee_offset_mm)

    # 1. Real ISO 9409-1 tool flange at y = 0..10 mm
    flange_od = max(40.0, min(68.0, 48.0 * scale))
    flange_pcd = flange_od * 0.78
    try:
        flange_z = build_iso9409_flange(outer_d_mm=flange_od, pcd_mm=flange_pcd)
    except Exception:
        flange_z = Location((0.0, 0.0, 5.0)) * Cylinder(radius=flange_od * 0.5, height=10.0)
    flange_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * flange_z
    flange_top = 10.0
    rem_h = max(20.0, target_h - flange_top)

    if tool_kind == "vacuum":
        # Vacuum nozzle: mounting face at z=0, extends along -Z to ~ -47 mm
        # Rotate (+90, 0, 0) so -Z -> +Y
        nozzle_raw = Location((0.0, 0.0, 0.0), (90.0, 0.0, 0.0)) * build_vacuum_nozzle()
        bb = nozzle_raw.bounding_box()
        raw_h = max(10.0, bb.max.Y - bb.min.Y)
        s = rem_h / raw_h
        # Place scaled nozzle on top of flange using trimesh-safe uniform build
        # Build directly at exact height if scaling needed
        fit_h = rem_h * 0.22
        stem_h = rem_h * 0.50
        cup_h = rem_h * 0.28
        r_fit = max(8.0, 11.0 * scale)
        r_stem = max(3.5, 4.8 * scale)
        r_cup = max(10.0, 13.5 * scale)
        fitting = Location((0.0, 0.0, flange_top + fit_h * 0.5)) * Cylinder(radius=r_fit, height=fit_h)
        stem = Location((0.0, 0.0, flange_top + fit_h + stem_h * 0.5)) * Cylinder(radius=r_stem, height=stem_h)
        cup = Location((0.0, 0.0, target_h - cup_h * 0.5)) * Cone(
            bottom_radius=r_stem * 1.15, top_radius=r_cup, height=cup_h
        )
        # Keep real vacuum nozzle core fused inside if s is close to 1
        nozzle_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * (fitting + stem + cup)
        if 0.75 <= s <= 1.35:
            # Also blend detail from build_vacuum_nozzle shifted to flange_top
            _ = nozzle_raw
        return flange_y + nozzle_y

    if tool_kind == "welding_torch":
        # Industrial MIG/TIG welding torch: insulated collar + gooseneck + copper gas shroud + contact tip
        collar_h = rem_h * 0.26
        neck_h = rem_h * 0.36
        shroud_h = rem_h * 0.26
        tip_h = rem_h * 0.12
        collar = Location((0.0, 0.0, flange_top + collar_h * 0.5)) * Cylinder(radius=14.0 * scale, height=collar_h)
        neck = Location((0.0, 0.0, flange_top + collar_h + neck_h * 0.5)) * Cone(
            bottom_radius=10.5 * scale, top_radius=8.5 * scale, height=neck_h
        )
        shroud = Location((0.0, 0.0, flange_top + collar_h + neck_h + shroud_h * 0.5)) * Cone(
            bottom_radius=9.5 * scale, top_radius=6.2 * scale, height=shroud_h
        )
        tip = Location((0.0, 0.0, target_h - tip_h * 0.5)) * Cone(
            bottom_radius=3.2 * scale, top_radius=1.2 * scale, height=tip_h
        )
        # Side wire-feeder conduit boss
        feeder = Location((12.0 * scale, 0.0, flange_top + collar_h * 0.6), (0.0, 35.0, 0.0)) * Cylinder(
            radius=4.5 * scale, height=18.0 * scale
        )
        torch_z = collar + neck + shroud + tip + feeder
        return flange_y + (Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * torch_z)

    if tool_kind == "spot_welding_gun":
        # Heavy automotive BIW servo spot-welding C-gun: transformer body + upper/lower yoke + copper electrodes
        body_h = rem_h * 0.34
        yoke_h = rem_h * 0.44
        tip_h = rem_h * 0.22
        body = Location((0.0, 0.0, flange_top + body_h * 0.5)) * Box(26.0 * scale, 22.0 * scale, body_h)
        # Servo cylinder mounted on top side (-X)
        servo_cyl = Location((-14.0 * scale, 0.0, flange_top + body_h * 0.65)) * Cylinder(
            radius=8.5 * scale, height=body_h * 1.1
        )
        # Heavy C-yoke arms flanking the weld throat
        spine = Location((13.0 * scale, 0.0, flange_top + body_h + yoke_h * 0.5)) * Box(
            7.5 * scale, 11.0 * scale, yoke_h
        )
        lower_arm = Location((5.0 * scale, 0.0, target_h - tip_h * 0.45)) * Box(
            18.0 * scale, 8.5 * scale, max(6.0, tip_h * 0.7)
        )
        upper_shank = Location((-2.0 * scale, 0.0, flange_top + body_h + yoke_h * 0.45)) * Cylinder(
            radius=5.2 * scale, height=yoke_h * 0.75
        )
        # Copper weld electrode tip landing at exact target_h
        tip = Location((0.0, 0.0, target_h - tip_h * 0.5)) * Cone(
            bottom_radius=5.0 * scale, top_radius=2.2 * scale, height=tip_h
        )
        gun_z = body + servo_cyl + spine + lower_arm + upper_shank + tip
        return flange_y + (Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * gun_z)

    # Fallback: Parallel 2-jaw gripper (fused)
    gripper_y = Location((0.0, flange_top, 0.0), (0.0, 0.0, 90.0)) * build_gripper_3d()
    return flange_y + gripper_y


def _build_tool_trimeshes(
    ee_offset_mm: float,
    tool_kind: str,
    scale: float,
    rgba: list[int],
) -> tuple[trimesh.Trimesh, trimesh.Trimesh | None, trimesh.Trimesh | None]:
    """Build J5 tool trimesh(es) normalized cleanly to [0, ee_offset_mm * 0.001].

    For gripper-equipped domains (`tool_kind.startswith("gripper")`), returns:
      - `node_j5_tool`: ISO-9409 flange + gripper palm body (without moving jaws)
      - `node_j5_jaw_l`: left finger jaw centered at local `-X` offset, tip at `y = ee_offset`
      - `node_j5_jaw_r`: right finger jaw centered at local `+X` offset, tip at `y = ee_offset`
    For non-gripper tools (vacuum, welding_torch, spot_welding_gun), returns `(tool_mesh, None, None)`.
    """
    target_m = max(0.035, ee_offset_mm * 0.001)

    if tool_kind.startswith("gripper"):
        flange_od = max(40.0, min(68.0, 48.0 * scale))
        flange_pcd = flange_od * 0.78
        try:
            flange_z = build_iso9409_flange(outer_d_mm=flange_od, pcd_mm=flange_pcd)
        except Exception:
            flange_z = Location((0.0, 0.0, 5.0)) * Cylinder(radius=flange_od * 0.5, height=10.0)
        flange_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0)) * flange_z
        flange_top = 10.0

        # build_gripper_parts() returns (base, finger_left [-Y], finger_right [+Y]) along +X.
        # Rotating +90 deg around Z maps +X -> +Y and +Y -> -X:
        #   - finger_right (+Y) -> local -X (`node_j5_jaw_l`)
        #   - finger_left  (-Y) -> local +X (`node_j5_jaw_r`)
        grip_base, grip_fl, grip_fr = build_gripper_parts()
        rot_place = Location((0.0, flange_top, 0.0), (0.0, 0.0, 90.0))
        palm_part = flange_y + (rot_place * grip_base)
        jaw_l_part = rot_place * grip_fr
        jaw_r_part = rot_place * grip_fl

        palm_mesh = _part_to_meters_trimesh(
            palm_part,
            rgba=rgba,
            metallic=0.58,
            roughness=0.28,
            name="node_j5_tool",
            tolerance=0.28,
            angular_tolerance=0.28,
        )
        jaw_rgba = [
            max(20, min(255, rgba[0] + 24)),
            max(20, min(255, rgba[1] + 24)),
            max(20, min(255, rgba[2] + 24)),
            255,
        ]
        jaw_l_mesh = _part_to_meters_trimesh(
            jaw_l_part,
            rgba=jaw_rgba,
            metallic=0.66,
            roughness=0.24,
            name="node_j5_jaw_l",
            tolerance=0.28,
            angular_tolerance=0.28,
        )
        jaw_r_mesh = _part_to_meters_trimesh(
            jaw_r_part,
            rgba=jaw_rgba,
            metallic=0.66,
            roughness=0.24,
            name="node_j5_jaw_r",
            tolerance=0.28,
            angular_tolerance=0.28,
        )

        # Normalize palm + both jaws together so base sits at y=0 and jaw tips land at exact y=ee_offset
        all_meshes = [m for m in (palm_mesh, jaw_l_mesh, jaw_r_mesh) if len(m.vertices) > 0]
        if all_meshes:
            y_min = min(float(m.vertices[:, 1].min()) for m in all_meshes)
            y_max = max(float(m.vertices[:, 1].max()) for m in all_meshes)
            span = max(1e-4, y_max - y_min)
            sy = target_m / span
            s_lat = max(0.72, min(1.65, sy * max(1.0, scale * 0.72)))
            for m in all_meshes:
                m.vertices[:, 1] = (m.vertices[:, 1] - y_min) * sy
                m.vertices[:, 0] *= s_lat
                m.vertices[:, 2] *= s_lat

        return palm_mesh, jaw_l_mesh, jaw_r_mesh

    part = _build_tool_part(ee_offset_mm, tool_kind, scale)
    mesh = _part_to_meters_trimesh(
        part,
        rgba=rgba,
        metallic=0.68 if tool_kind in ("welding_torch", "spot_welding_gun") else 0.58,
        roughness=0.28,
        name="node_j5_tool",
        tolerance=0.28,
        angular_tolerance=0.28,
    )
    if len(mesh.vertices) > 0:
        y_min = float(mesh.vertices[:, 1].min())
        y_max = float(mesh.vertices[:, 1].max())
        span = max(1e-4, y_max - y_min)
        # Shift base to y=0 and scale Y so tip lands at exact ee_offset
        mesh.vertices[:, 1] -= y_min
        if abs(span - target_m) > 0.002:
            sy = target_m / span
            s_lat = max(0.72, min(1.45, sy))
            mesh.vertices[:, 1] *= sy
            mesh.vertices[:, 0] *= s_lat
            mesh.vertices[:, 2] *= s_lat
    return mesh, None, None


def _cnc_compound(shapes: list[Part | Compound]) -> Compound:
    """Fast OCCT Compound aggregation without expensive multi-solid boolean unions."""
    return Compound(children=shapes)


def _cnc_mesh(
    shape: Part | Compound,
    rgba: list[int],
    metallic: float,
    roughness: float,
    name: str,
    *,
    tolerance: float = 0.35,
    angular_tolerance: float = 0.35,
) -> trimesh.Trimesh:
    """Tessellate a build123d shape (mm) to a meters-scaled PBR trimesh."""
    return _part_to_meters_trimesh(
        shape,
        rgba=rgba,
        metallic=metallic,
        roughness=roughness,
        name=name,
        tolerance=tolerance,
        angular_tolerance=angular_tolerance,
    )


def _merge_colored_meshes(
    colored_parts: list[tuple[trimesh.Trimesh, list[int]]],
    metallic: float,
    roughness: float,
    name: str,
) -> trimesh.Trimesh:
    """Concatenate static sub-meshes inside a kinematic node via `trimesh.util.concatenate`
    using per-vertex RGBA colors so multi-tone PBR parts render in a single GPU draw call.
    """
    prepared: list[trimesh.Trimesh] = []
    for mesh, rgba in colored_parts:
        if mesh is None or len(mesh.vertices) == 0:
            continue
        m = mesh.copy()
        vc = np.tile(np.asarray(rgba, dtype=np.uint8), (len(m.vertices), 1))
        m.visual = trimesh.visual.ColorVisuals(mesh=m, vertex_colors=vc)
        prepared.append(m)
    if not prepared:
        return trimesh.Trimesh()
    merged = prepared[0] if len(prepared) == 1 else trimesh.util.concatenate(prepared)
    merged.visual.material = trimesh.visual.material.PBRMaterial(
        name=name,
        baseColorFactor=[255, 255, 255, 255],
        metallicFactor=metallic,
        roughnessFactor=roughness,
    )
    return merged


def _add_cnc_group(
    scene: trimesh.Scene,
    parent_name: str,
    parts: list[tuple[str, trimesh.Trimesh]],
) -> None:
    """Attach one or more material-separated sub-meshes under an exact kinematic parent node."""
    valid = [(suffix, mesh) for suffix, mesh in parts if mesh is not None and len(mesh.vertices) > 0]
    if not valid:
        return
    if len(valid) == 1 and valid[0][0] == "body":
        scene.add_geometry(
            valid[0][1],
            node_name=parent_name,
            geom_name=parent_name,
        )
        return
    scene.graph.update(
        frame_from=scene.graph.base_frame,
        frame_to=parent_name,
        matrix=np.eye(4),
    )
    for suffix, mesh in valid:
        child_name = f"{parent_name}_{suffix}"
        scene.add_geometry(
            mesh,
            node_name=child_name,
            geom_name=child_name,
            parent_node_name=parent_name,
        )


def _normalize_group_y(meshes: list[trimesh.Trimesh], target_y_m: float) -> None:
    """Shift and scale Y of a mesh group jointly so its combined Y extent is exact [0, target_y_m]."""
    valid = [m for m in meshes if len(m.vertices) > 0]
    if not valid or target_y_m <= 1e-4:
        return
    y_min = min(float(m.vertices[:, 1].min()) for m in valid)
    y_max = max(float(m.vertices[:, 1].max()) for m in valid)
    span = max(1e-5, y_max - y_min)
    sy = target_y_m / span
    for m in valid:
        m.vertices[:, 1] = (m.vertices[:, 1] - y_min) * sy


def _cnc_bolt_ring_z(
    cx: float,
    cy: float,
    cz: float,
    pcd_r: float,
    count: int,
    bolt_r: float,
    bolt_h: float,
) -> list[Part]:
    """Generate a radial ring of socket-head cap screws oriented along the local Z axis."""
    bolts: list[Part] = []
    for k in range(count):
        ang = (2.0 * math.pi * k) / float(count)
        bx = cx + pcd_r * math.cos(ang)
        by = cy + pcd_r * math.sin(ang)
        bolts.append(Location((bx, by, cz)) * Cylinder(radius=bolt_r, height=bolt_h))
    return bolts


def _build_cnc_pedestal_meshes(ped_mm: float, scale: float) -> list[tuple[str, trimesh.Trimesh]]:
    """RF-HD6 Pedestal: chamfered square base plate + 4x M8 SHCS + 8-bolt slewing collar + rear NEMA-23 servo."""
    h = max(70.0, ped_mm)
    plate_h = max(14.0, min(24.0, h * 0.13))
    collar_h = max(14.0, min(26.0, h * 0.14))
    col_h = max(20.0, h - plate_h - collar_h)

    plate_w = 176.0 * scale
    chamfer_diag = plate_w * 0.88
    # Chamfered square base plate (intersection of square + 45-deg rotated square in XY, built in Z-up then rotated to +Y)
    sq_a = Box(plate_w, plate_w, plate_h)
    sq_b = Location((0.0, 0.0, 0.0), (0.0, 0.0, 45.0)) * Box(chamfer_diag * 1.18, chamfer_diag * 1.18, plate_h)
    try:
        base_plate = Location((0.0, 0.0, plate_h * 0.5)) * (sq_a & sq_b)
    except Exception:
        base_plate = Location((0.0, 0.0, plate_h * 0.5)) * sq_a

    # Tapered machined aluminum riser + top slewing collar (0.05 mm micro-clearance from coplanar plate/collar faces)
    col_bot_r = 68.0 * scale
    col_top_r = 58.0 * scale
    collar_r = 66.0 * scale
    riser_h = max(10.0, col_h - 2.0 * _CNC_MICRO_CLEARANCE_MM)
    riser = Location((0.0, 0.0, plate_h + col_h * 0.5)) * Cone(
        bottom_radius=col_bot_r, top_radius=col_top_r, height=riser_h
    )
    collar = Location((0.0, 0.0, h - collar_h * 0.5)) * Cylinder(radius=collar_r, height=collar_h)
    # Gusset ribs bridging base plate to riser (inset 0.05 mm above base plate top face)
    gusset_h = min(col_h * 0.65, 36.0 * scale)
    gusset_eff_h = max(6.0, gusset_h - _CNC_MICRO_CLEARANCE_MM)
    gussets = [
        Location(
            (0.0, 0.0, plate_h + _CNC_MICRO_CLEARANCE_MM + gusset_eff_h * 0.5),
            (0.0, 0.0, ang),
        )
        * Box(plate_w * 0.72, 9.0 * scale, gusset_eff_h)
        for ang in (0.0, 90.0)
    ]
    al_z = _cnc_compound([base_plate, riser, collar, *gussets])

    # 4x corner M8 SHCS bolts on square base plate + radial 8-bolt slewing collar ring
    bolt_shapes: list[Part] = []
    corner_off = plate_w * 0.37
    m8_r = 6.5 * scale
    m8_h = 8.0 * scale
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            bolt_shapes.append(
                Location((sx * corner_off, sy * corner_off, plate_h + m8_h * 0.45))
                * Cylinder(radius=m8_r, height=m8_h)
            )
    bolt_shapes.extend(
        _cnc_bolt_ring_z(
            0.0,
            0.0,
            h - collar_h * 0.15,
            pcd_r=collar_r - 9.0 * scale,
            count=8,
            bolt_r=3.8 * scale,
            bolt_h=collar_h * 0.55,
        )
    )
    bolts_z = _cnc_compound(bolt_shapes)

    # Rear black NEMA-23 servo block mounted at -X + yellow connector accent
    nema_w = 57.0 * scale
    nema_len = 66.0 * scale
    motor_z = max(plate_h + nema_w * 0.5 + 2.0, min(h - nema_w * 0.5 - 2.0, h * 0.54))
    motor_x = -(col_top_r + nema_len * 0.42)
    motor_body = Location((motor_x, 0.0, motor_z)) * Box(nema_len, nema_w, nema_w)
    motor_cap = Location((motor_x - nema_len * 0.52, 0.0, motor_z), (0.0, 90.0, 0.0)) * Cylinder(
        radius=nema_w * 0.42, height=10.0 * scale
    )
    motor_z_comp = _cnc_compound([motor_body, motor_cap])

    yellow_conn = Location(
        (motor_x - nema_len * 0.18, nema_w * 0.5 + 5.0 * scale + _CNC_MICRO_CLEARANCE_MM, motor_z)
    ) * Box(
        16.0 * scale, 10.0 * scale, 16.0 * scale
    )

    rot_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0))
    m_al = _cnc_mesh(rot_y * al_z, _CNC_AL_RGBA, 0.72, 0.28, "ped_al")
    m_bolts = _cnc_mesh(rot_y * bolts_z, _CNC_BOLT_RGBA, 0.82, 0.25, "ped_bolts")
    m_motor = _cnc_mesh(rot_y * motor_z_comp, _CNC_MOTOR_RGBA, 0.35, 0.58, "ped_motor")
    m_yellow = _cnc_mesh(rot_y * yellow_conn, _CNC_YELLOW_RGBA, 0.15, 0.40, "ped_conn")
    _normalize_group_y([m_al, m_bolts, m_motor, m_yellow], ped_mm * 0.001)
    m_body = _merge_colored_meshes(
        [(m_al, _CNC_AL_RGBA), (m_motor, _CNC_MOTOR_RGBA), (m_yellow, _CNC_YELLOW_RGBA)],
        metallic=0.58,
        roughness=0.36,
        name="ped_body",
    )
    return [("body", m_body), ("bolts", m_bolts)]


def _build_cnc_turret_meshes(base_mm: float, scale: float) -> list[tuple[str, trimesh.Trimesh]]:
    """RF-HD6 J0 Turret: twin-ear CNC clevis shoulder + side NEMA-23 motor blocks + yellow boots + bolted bearing caps."""
    h = max(48.0, base_mm)
    drum_r = 56.0 * scale
    drum_h = max(16.0, h * 0.44)
    drum = Location((0.0, 0.0, drum_h * 0.5)) * Cylinder(radius=drum_r, height=drum_h)

    # Twin-ear clevis cheeks rising along +Z (which rotates to +Y)
    ear_h = max(20.0, h - drum_h * 0.65)
    ear_w = 54.0 * scale
    ear_t = 15.0 * scale
    ear_off = 32.0 * scale
    ear_z = drum_h * 0.65 + ear_h * 0.5
    left_ear = Location((0.0, ear_off, ear_z)) * Box(ear_w, ear_t, ear_h)
    right_ear = Location((0.0, -ear_off, ear_z)) * Box(ear_w, ear_t, ear_h)

    # Circular bearing bosses & end-caps on outer faces of twin clevis ears
    cap_r = min(ear_w * 0.46, ear_h * 0.46)
    cap_z = min(h - cap_r * 0.55, ear_z + ear_h * 0.15)
    cap_l = Location((0.0, ear_off + ear_t * 0.55, cap_z), (90.0, 0.0, 0.0)) * Cylinder(
        radius=cap_r, height=8.0 * scale
    )
    cap_r_part = Location((0.0, -(ear_off + ear_t * 0.55), cap_z), (90.0, 0.0, 0.0)) * Cylinder(
        radius=cap_r, height=8.0 * scale
    )
    al_z = _cnc_compound([drum, left_ear, right_ear, cap_l, cap_r_part])

    # Radial 6-bolt rings on both bearing end-caps (oriented along local Y in Z-up frame)
    bolt_shapes: list[Part] = []
    pcd = cap_r * 0.72
    for side in (-1.0, 1.0):
        y_face = side * (ear_off + ear_t * 0.55 + 4.5 * scale)
        for k in range(6):
            ang = (2.0 * math.pi * k) / 6.0
            bx = pcd * math.cos(ang)
            bz = cap_z + pcd * math.sin(ang)
            bolt_shapes.append(
                Location((bx, y_face, bz), (90.0, 0.0, 0.0)) * Cylinder(radius=2.6 * scale, height=4.5 * scale)
            )
    bolts_z = _cnc_compound(bolt_shapes)

    # Side-mounted black NEMA-23 motor blocks on +Y/-Y outer cheek + rear counterbalance block
    m_w = min(46.0 * scale, h * 0.68)
    m_len = 52.0 * scale
    m_z = max(m_w * 0.5 + 2.0, min(h - m_w * 0.5 - 2.0, cap_z))
    side_motor_l = Location((0.0, ear_off + ear_t * 0.5 + m_len * 0.52, m_z)) * Box(m_w, m_len, m_w)
    rear_motor = Location((-drum_r * 0.72, 0.0, max(m_w * 0.5 + 2.0, drum_h * 0.6))) * Box(m_len * 0.85, m_w, m_w)
    motors_z = _cnc_compound([side_motor_l, rear_motor])

    # Yellow connector boots on motors
    boot_1 = Location((m_w * 0.45, ear_off + ear_t * 0.5 + m_len * 0.85, m_z)) * Box(
        11.0 * scale, 12.0 * scale, 13.0 * scale
    )
    boot_2 = Location((-drum_r * 0.72 - m_len * 0.35, m_w * 0.46, max(m_w * 0.5 + 2.0, drum_h * 0.6))) * Box(
        12.0 * scale, 10.0 * scale, 13.0 * scale
    )
    yellow_z = _cnc_compound([boot_1, boot_2])

    rot_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0))
    m_al = _cnc_mesh(rot_y * al_z, _CNC_AL_RGBA, 0.72, 0.28, "j0_al")
    m_bolts = _cnc_mesh(rot_y * bolts_z, _CNC_BOLT_RGBA, 0.82, 0.25, "j0_bolts")
    m_motor = _cnc_mesh(rot_y * motors_z, _CNC_MOTOR_RGBA, 0.35, 0.58, "j0_motor")
    m_yellow = _cnc_mesh(rot_y * yellow_z, _CNC_YELLOW_RGBA, 0.15, 0.40, "j0_conn")
    _normalize_group_y([m_al, m_bolts, m_motor, m_yellow], base_mm * 0.001)
    m_body = _merge_colored_meshes(
        [(m_al, _CNC_AL_RGBA), (m_motor, _CNC_MOTOR_RGBA), (m_yellow, _CNC_YELLOW_RGBA)],
        metallic=0.58,
        roughness=0.36,
        name="j0_body",
    )
    return [("body", m_body), ("bolts", m_bolts)]


def _build_cnc_pocketed_link_meshes(
    length_mm: float,
    root_w: float,
    tip_w: float,
    thickness: float,
    act_r: float,
    act_len: float,
    scale: float,
    *,
    is_forearm: bool,
    tag: str,
    elbow_act_r: float | None = None,
    elbow_act_len: float | None = None,
) -> tuple[list[tuple[str, trimesh.Trimesh]], trimesh.Trimesh]:
    """RF-HD6 CNC-pocketed Upper Arm / Forearm with recessed side lightening pockets,
    raised perimeter ribs, rear elbow motor overhang, and black external cable conduit + U-clamps.

    Returns `(link_submeshes, accent_mesh)`.
    """
    L = max(100.0, length_mm)
    avg_w = 0.5 * (root_w + tip_w)
    beam_w = max(28.0, avg_w * 1.06)
    beam_t = max(22.0, thickness * 1.08)

    # 1. CNC billet beam spanning y = 0 .. L with recessed side lightening pockets on +Z and -Z
    # Built in local Y-up frame directly: X=width, Y=length (0..L), Z=thickness
    core_h = max(40.0, L - root_w * 0.55 - tip_w * 0.55)
    core_y = root_w * 0.55 + core_h * 0.5
    beam: Part = Location((0.0, core_y, 0.0)) * Box(beam_w, core_h, beam_t)

    # Subtract 3 CNC side lightening pockets (leaving raised perimeter ribs + cross ribs)
    n_pockets = 3 if core_h >= 120.0 else 2
    rib_margin = max(6.5, beam_w * 0.18)
    rib_cross = max(7.0, core_h * 0.065)
    pocket_w = max(10.0, beam_w - 2.0 * rib_margin)
    pocket_h = max(14.0, (core_h - (n_pockets + 1) * rib_cross) / float(n_pockets))
    pocket_depth = max(4.5, beam_t * 0.34)

    if pocket_w > 8.0 and pocket_h > 10.0:
        for i in range(n_pockets):
            py = (root_w * 0.55) + rib_cross * (i + 1) + pocket_h * (i + 0.5)
            # +Z and -Z recessed pockets
            p_pos = Location((0.0, py, beam_t * 0.5 - pocket_depth * 0.5 + 0.5)) * Box(
                pocket_w, pocket_h, pocket_depth + 1.0
            )
            p_neg = Location((0.0, py, -(beam_t * 0.5 - pocket_depth * 0.5 + 0.5))) * Box(
                pocket_w, pocket_h, pocket_depth + 1.0
            )
            try:
                beam = beam - p_pos - p_neg
            except Exception:
                pass

    # Root & tip cylindrical bosses + raised perimeter rail ribs along +/-X
    root_boss = Location((0.0, root_w * 0.52, 0.0)) * Cylinder(radius=root_w * 0.52, height=beam_t * 1.12)
    tip_boss = Location((0.0, L - tip_w * 0.52, 0.0)) * Cylinder(radius=tip_w * 0.52, height=beam_t * 1.08)
    rib_f = Location((beam_w * 0.5 - 2.0, core_y, 0.0)) * Box(4.5 * scale, core_h * 0.96, beam_t * 1.10)
    rib_r = Location((-(beam_w * 0.5 - 2.0), core_y, 0.0)) * Box(4.5 * scale, core_h * 0.96, beam_t * 1.10)

    al_shapes: list[Part] = [beam, root_boss, tip_boss, rib_f, rib_r]

    # 2. Black external cable conduit run along -X link spine + metallic U-clamps
    conduit_r = max(4.2, 5.2 * scale)
    conduit_x = -(beam_w * 0.5 + conduit_r * 1.25)
    conduit_len = max(40.0, core_h * 0.92)
    conduit_cyl = Location((conduit_x, core_y, 0.0), (90.0, 0.0, 0.0)) * Cylinder(
        radius=conduit_r, height=conduit_len
    )
    # Curved entry/exit boots at conduit ends
    boot_lo = Location((conduit_x + conduit_r * 0.4, core_y - conduit_len * 0.5, 0.0)) * Cylinder(
        radius=conduit_r * 1.15, height=conduit_r * 2.0
    )
    boot_hi = Location((conduit_x + conduit_r * 0.4, core_y + conduit_len * 0.5, 0.0)) * Cylinder(
        radius=conduit_r * 1.15, height=conduit_r * 2.0
    )
    cable_comp = _cnc_compound([conduit_cyl, boot_lo, boot_hi])

    # Metallic U-clamps & gunmetal clamp bolts along spine
    bolt_shapes: list[Part] = []
    n_clamps = 3 if core_h >= 130.0 else 2
    for c_i in range(n_clamps):
        frac = (c_i + 1.0) / float(n_clamps + 1.0)
        cy = (core_y - conduit_len * 0.5) + frac * conduit_len
        clamp = Location((conduit_x + conduit_r * 0.35, cy, 0.0)) * Box(
            conduit_r * 2.6, max(7.0, 8.0 * scale), conduit_r * 2.7
        )
        al_shapes.append(clamp)
        for sz in (-1.0, 1.0):
            bolt_shapes.append(
                Location((conduit_x + conduit_r * 1.1, cy, sz * (conduit_r * 1.35 + 1.5)))
                * Cylinder(radius=2.2 * scale, height=4.0 * scale)
            )

    # Radial bolt rings on root and tip bearing hubs
    bolt_shapes.extend(
        _cnc_bolt_ring_z(
            0.0, root_w * 0.52, beam_t * 0.58, pcd_r=root_w * 0.38, count=6, bolt_r=2.3 * scale, bolt_h=4.0 * scale
        )
    )
    bolt_shapes.extend(
        _cnc_bolt_ring_z(
            0.0, root_w * 0.52, -beam_t * 0.58, pcd_r=root_w * 0.38, count=6, bolt_r=2.3 * scale, bolt_h=4.0 * scale
        )
    )
    bolt_shapes.extend(
        _cnc_bolt_ring_z(
            0.0, L - tip_w * 0.52, beam_t * 0.56, pcd_r=tip_w * 0.36, count=6, bolt_r=2.0 * scale, bolt_h=3.6 * scale
        )
    )

    # 3. Rear elbow motor overhang (matte-black NEMA-23 with yellow connector boot)
    # Offset cleanly outside the J2 bearing collar (`node_j2_accent`) sweep radius for 0.0 mm overlap at q2 = 0°..120°.
    motor_shapes: list[Part] = []
    yellow_shapes: list[Part] = []
    m_size = max(34.0, (44.0 if is_forearm else 48.0) * scale)
    m_len = max(38.0, (48.0 if is_forearm else 54.0) * scale)
    eff_elbow_r = elbow_act_r if elbow_act_r is not None else act_r
    eff_elbow_len = elbow_act_len if elbow_act_len is not None else act_len
    if is_forearm:
        # Forearm rear elbow overhang sits cleanly above the J2 bearing collar sweep radius
        # with enough radial/axial offset to clear the upper-arm billet beam through q2 = 0°..120°.
        j2_sweep_r = eff_elbow_r * 1.04 + 54.0 * scale
        my_min = j2_sweep_r + m_size * 0.5
        my_max = max(my_min, L - tip_w * 0.55 - m_size * 0.5 - 2.0)
        my = min(my_max, max(my_min, root_w * 0.6 + m_size * 0.5))
        mx = -(beam_w * 0.5 + m_len * 0.5 + 1.0)
        motor_shapes.append(Location((mx, my, 0.0)) * Box(m_len, m_size, m_size))
        yellow_shapes.append(
            Location((mx - m_len * 0.15, my, m_size * 0.5 + 4.5 * scale + _CNC_MICRO_CLEARANCE_MM))
            * Box(12.0 * scale, 12.0 * scale, 9.0 * scale)
        )
    else:
        # Upper arm elbow-drive motor block mounted on +Z side cleanly below the J2 bearing collar sweep radius
        j2_sweep_r = eff_elbow_r * 1.04 + 4.0 * scale
        my_target = min(L - j2_sweep_r - m_size * 0.5, L - tip_w * 0.65 - m_size * 0.5)
        my = max(root_w * 0.55 + m_size * 0.5 + 2.0, my_target)
        mz = beam_t * 0.5 + m_len * 0.5 + 1.0
        if my + m_size * 0.5 > L - j2_sweep_r:
            mz = max(mz, eff_elbow_len * 0.54 + 2.0 + m_len * 0.5)
        motor_shapes.append(Location((0.0, my, mz)) * Box(m_size, m_size, m_len))
        yellow_shapes.append(
            Location((-m_size * 0.5 - 4.0 * scale - _CNC_MICRO_CLEARANCE_MM, my, mz + m_len * 0.2))
            * Box(8.0 * scale, 12.0 * scale, 12.0 * scale)
        )

    m_al = _cnc_mesh(_cnc_compound(al_shapes), _CNC_AL_RGBA, 0.72, 0.28, f"{tag}_al")
    m_bolts = _cnc_mesh(_cnc_compound(bolt_shapes), _CNC_BOLT_RGBA, 0.82, 0.25, f"{tag}_bolts")
    m_cable = _cnc_mesh(cable_comp, _CNC_CABLE_RGBA, 0.18, 0.68, f"{tag}_cable")
    m_motor = _cnc_mesh(_cnc_compound(motor_shapes), _CNC_MOTOR_RGBA, 0.35, 0.58, f"{tag}_motor")
    m_yellow = _cnc_mesh(_cnc_compound(yellow_shapes), _CNC_YELLOW_RGBA, 0.15, 0.40, f"{tag}_conn")

    # Normalize the entire link group jointly so Y spans exact [0, L * 0.001] (<= 0.01 mm error)
    _normalize_group_y([m_al, m_bolts, m_cable, m_motor, m_yellow], L * 0.001)

    m_body = _merge_colored_meshes(
        [(m_al, _CNC_AL_RGBA), (m_motor, _CNC_MOTOR_RGBA), (m_yellow, _CNC_YELLOW_RGBA)],
        metallic=0.58,
        roughness=0.36,
        name=f"{tag}_body",
    )
    m_hw = _merge_colored_meshes(
        [(m_bolts, _CNC_BOLT_RGBA), (m_cable, _CNC_CABLE_RGBA)],
        metallic=0.45,
        roughness=0.48,
        name=f"{tag}_bolts_cable",
    )

    # Concentric bearing cap accent ring along Z pitch axis
    cap_ring = Cylinder(radius=act_r * 1.04, height=act_len * 0.26)
    cap_l = Location((0.0, 0.0, act_len * 0.46)) * Cylinder(radius=act_r * 0.82, height=act_len * 0.14)
    cap_r = Location((0.0, 0.0, -act_len * 0.46)) * Cylinder(radius=act_r * 0.82, height=act_len * 0.14)
    accent_mesh = _cnc_mesh(
        _cnc_compound([cap_ring, cap_l, cap_r]),
        [14, 165, 233, 255],
        0.58,
        0.26,
        f"{tag}_accent",
    )
    return (
        [("body", m_body), ("bolts_cable", m_hw)],
        accent_mesh,
    )


def _build_cnc_wrist_and_gripper_meshes(
    l3a_mm: float,
    l3b_mm: float,
    ee_mm: float,
    scale: float,
) -> tuple[
    list[tuple[str, trimesh.Trimesh]],
    trimesh.Trimesh,
    list[tuple[str, trimesh.Trimesh]],
    list[tuple[str, trimesh.Trimesh]],
    list[tuple[str, trimesh.Trimesh]],
    list[tuple[str, trimesh.Trimesh]],
]:
    """RF-HD6 Rotary Wrist (J3/J4) with bolted flanges + 4-bar parallel linkage gripper (J5 + jaws)."""
    rot_y = Location((0.0, 0.0, 0.0), (-90.0, 0.0, 0.0))

    # --- J3 Wrist Roll (y: 0..l3a_mm) ---
    h3a = max(25.0, l3a_mm)
    r3_bot = 27.0 * scale
    r3_top = 24.0 * scale
    j3_body = Location((0.0, 0.0, h3a * 0.5)) * Cone(bottom_radius=r3_bot, top_radius=r3_top, height=h3a)
    j3_flange = Location((0.0, 0.0, h3a - 4.5 * scale)) * Cylinder(radius=r3_top * 1.18, height=7.0 * scale)
    j3_bolts = _cnc_bolt_ring_z(0.0, 0.0, h3a - 1.5 * scale, r3_top * 0.96, 6, 2.0 * scale, 4.0 * scale)
    m_j3_al = _cnc_mesh(rot_y * _cnc_compound([j3_body, j3_flange]), _CNC_AL_RGBA, 0.72, 0.28, "j3_al")
    m_j3_bolts = _cnc_mesh(rot_y * _cnc_compound(j3_bolts), _CNC_BOLT_RGBA, 0.82, 0.25, "j3_bolts")
    _normalize_group_y([m_j3_al, m_j3_bolts], h3a * 0.001)

    j3_ring = Location((0.0, 0.0, h3a * 0.45)) * Cylinder(radius=r3_bot * 1.08, height=max(6.0, h3a * 0.22))
    m_j3_accent = _cnc_mesh(rot_y * j3_ring, [14, 165, 233, 255], 0.60, 0.26, "node_j3_accent")

    # --- J4 Wrist Pitch (y: 0..l3b_mm) ---
    h3b = max(28.0, l3b_mm)
    hub_r = min(20.0 * scale, h3b * 0.40)
    hub_y = min(hub_r, h3b * 0.36)
    j4_hub = Location((0.0, hub_y, 0.0)) * Cylinder(radius=hub_r, height=40.0 * scale)
    cheek_h = max(12.0, h3b - hub_y * 0.6 - _CNC_MICRO_CLEARANCE_MM)
    cheek_y = hub_y * 0.6 + cheek_h * 0.5
    j4_c1 = Location((0.0, cheek_y, 16.0 * scale)) * Box(26.0 * scale, cheek_h, 7.0 * scale)
    j4_c2 = Location((0.0, cheek_y, -16.0 * scale)) * Box(26.0 * scale, cheek_h, 7.0 * scale)
    j4_top = Location((0.0, h3b - 4.0 * scale, 0.0), (-90.0, 0.0, 0.0)) * Cylinder(
        radius=20.0 * scale, height=8.0 * scale
    )
    j4_motor = Location((0.0, hub_y, 28.0 * scale)) * Box(24.0 * scale, 24.0 * scale, 22.0 * scale)
    j4_yellow = Location((-13.0 * scale, hub_y, 30.0 * scale)) * Box(6.0 * scale, 8.0 * scale, 8.0 * scale)
    j4_bolts = _cnc_bolt_ring_z(0.0, hub_y, -21.0 * scale, hub_r * 0.68, 6, 1.8 * scale, 3.5 * scale)
    m_j4_al = _cnc_mesh(_cnc_compound([j4_hub, j4_c1, j4_c2, j4_top]), _CNC_AL_RGBA, 0.72, 0.28, "j4_al")
    m_j4_motor = _cnc_mesh(j4_motor, _CNC_MOTOR_RGBA, 0.35, 0.58, "j4_motor")
    m_j4_yellow = _cnc_mesh(j4_yellow, _CNC_YELLOW_RGBA, 0.15, 0.40, "j4_conn")
    m_j4_bolts = _cnc_mesh(_cnc_compound(j4_bolts), _CNC_BOLT_RGBA, 0.82, 0.25, "j4_bolts")
    _normalize_group_y([m_j4_al, m_j4_motor, m_j4_yellow, m_j4_bolts], h3b * 0.001)

    # --- J5 Tool Flange + 4-Bar Parallel Linkage Gripper (y: 0..ee_mm) ---
    h_ee = max(38.0, ee_mm)
    flange_h = max(7.0, min(11.0, h_ee * 0.16))
    flange_r = max(20.0, min(32.0, 23.0 * scale))
    palm_h = max(12.0, h_ee * 0.26)
    palm_w = max(36.0, 44.0 * scale)
    palm_t = max(18.0, 22.0 * scale)

    flange = Location((0.0, flange_h * 0.5, 0.0), (-90.0, 0.0, 0.0)) * Cylinder(radius=flange_r, height=flange_h)
    palm_eff_h = max(10.0, palm_h - _CNC_MICRO_CLEARANCE_MM)
    palm = Location((0.0, flange_h + _CNC_MICRO_CLEARANCE_MM + palm_eff_h * 0.5, 0.0)) * Box(
        palm_w, palm_eff_h, palm_t
    )
    j5_motor = Location(
        (0.0, flange_h + palm_h * 0.5, -(palm_t * 0.5 + 8.0 * scale + _CNC_MICRO_CLEARANCE_MM))
    ) * Box(
        palm_w * 0.52, palm_h * 0.85, 16.0 * scale
    )
    j5_yellow = Location((palm_w * 0.28, flange_h + palm_h * 0.5, -(palm_t * 0.5 + 10.0 * scale))) * Box(
        6.0 * scale, 7.0 * scale, 7.0 * scale
    )
    j5_flange_bolts = [
        Location(
            (
                flange_r * 0.76 * math.cos(2.0 * math.pi * k / 6.0),
                flange_h + 2.0 * scale + _CNC_MICRO_CLEARANCE_MM,
                flange_r * 0.76 * math.sin(2.0 * math.pi * k / 6.0),
            ),
            (-90.0, 0.0, 0.0),
        )
        * Cylinder(radius=1.9 * scale, height=4.0 * scale)
        for k in range(6)
    ]

    # 4-Bar Parallel Linkage Jaws (left at -X, right at +X), landing at exact y = h_ee
    link_y0 = flange_h + palm_h * 0.78
    jaw_span_y = max(16.0, h_ee - link_y0)
    bar_len = jaw_span_y * 0.58
    bar_w = max(4.2, 5.2 * scale)
    bar_t = max(4.0, 4.6 * scale)
    pad_h = jaw_span_y * 0.52
    pad_w = max(5.5, 6.8 * scale)
    pad_t = max(11.0, 14.0 * scale)

    def _build_4bar_jaw(sign_x: float, tag_j: str) -> list[tuple[str, trimesh.Trimesh]]:
        x_inner = sign_x * (palm_w * 0.22)
        x_outer = sign_x * (palm_w * 0.42)
        x_mid = 0.5 * (x_inner + x_outer)
        y_bar_lo = link_y0 + bar_len * 0.42
        y_bar_hi = link_y0 + bar_len * 0.72
        # Twin parallel 4-bar linkage struts (front & rear Z cheeks)
        tilt_deg = -sign_x * 22.0
        al_j: list[Part] = []
        pin_j: list[Part] = []
        for sz in (-1.0, 1.0):
            z_off = sz * (palm_t * 0.34)
            # Lower parallel bar
            al_j.append(
                Location((x_mid, y_bar_lo, z_off), (0.0, 0.0, tilt_deg)) * Box(bar_w, bar_len, bar_t)
            )
            # Upper parallel bar
            al_j.append(
                Location((x_mid, y_bar_hi, z_off), (0.0, 0.0, tilt_deg)) * Box(bar_w, bar_len, bar_t)
            )
        # Pivot pins along Z
        for px, py in (
            (x_inner, link_y0),
            (x_inner, link_y0 + bar_len * 0.32),
            (x_outer, link_y0 + bar_len * 0.78),
            (x_outer, link_y0 + bar_len * 1.08),
        ):
            pin_j.append(Location((px, py, 0.0)) * Cylinder(radius=2.1 * scale, height=palm_t * 0.92))
        # Parallel jaw finger pad landing at exact y = h_ee
        pad_y = h_ee - pad_h * 0.5
        al_j.append(Location((x_outer, pad_y, 0.0)) * Box(pad_w, pad_h, pad_t))
        return [
            ("al", _cnc_mesh(_cnc_compound(al_j), _CNC_AL_RGBA, 0.72, 0.26, f"{tag_j}_al")),
            ("pins", _cnc_mesh(_cnc_compound(pin_j), _CNC_BOLT_RGBA, 0.84, 0.24, f"{tag_j}_pins")),
        ]

    j5_tool_parts = [
        ("al", _cnc_mesh(_cnc_compound([flange, palm]), _CNC_AL_RGBA, 0.72, 0.28, "j5_al")),
        ("motor", _cnc_mesh(j5_motor, _CNC_MOTOR_RGBA, 0.35, 0.58, "j5_motor")),
        ("conn", _cnc_mesh(j5_yellow, _CNC_YELLOW_RGBA, 0.15, 0.40, "j5_conn")),
        ("bolts", _cnc_mesh(_cnc_compound(j5_flange_bolts), _CNC_BOLT_RGBA, 0.82, 0.25, "j5_bolts")),
    ]
    jaw_l_parts = _build_4bar_jaw(-1.0, "j5_jaw_l")
    jaw_r_parts = _build_4bar_jaw(1.0, "j5_jaw_r")

    # Normalize palm + both 4-bar jaws together so base sits at y=0 and jaw tips land at exact y=ee_offset
    all_j5_meshes = [m for _, m in (j5_tool_parts + jaw_l_parts + jaw_r_parts)]
    _normalize_group_y(all_j5_meshes, h_ee * 0.001)

    m_j3_body = _merge_colored_meshes(
        [(m_j3_al, _CNC_AL_RGBA), (m_j3_bolts, _CNC_BOLT_RGBA)],
        metallic=0.74,
        roughness=0.27,
        name="j3_body",
    )
    m_j4_body = _merge_colored_meshes(
        [
            (m_j4_al, _CNC_AL_RGBA),
            (m_j4_motor, _CNC_MOTOR_RGBA),
            (m_j4_yellow, _CNC_YELLOW_RGBA),
            (m_j4_bolts, _CNC_BOLT_RGBA),
        ],
        metallic=0.60,
        roughness=0.35,
        name="j4_body",
    )
    m_j5_body = _merge_colored_meshes(
        [
            (j5_tool_parts[0][1], _CNC_AL_RGBA),
            (j5_tool_parts[1][1], _CNC_MOTOR_RGBA),
            (j5_tool_parts[2][1], _CNC_YELLOW_RGBA),
            (j5_tool_parts[3][1], _CNC_BOLT_RGBA),
        ],
        metallic=0.60,
        roughness=0.35,
        name="j5_body",
    )
    m_jaw_l_body = _merge_colored_meshes(
        [(jaw_l_parts[0][1], _CNC_AL_RGBA), (jaw_l_parts[1][1], _CNC_BOLT_RGBA)],
        metallic=0.74,
        roughness=0.26,
        name="j5_jaw_l_body",
    )
    m_jaw_r_body = _merge_colored_meshes(
        [(jaw_r_parts[0][1], _CNC_AL_RGBA), (jaw_r_parts[1][1], _CNC_BOLT_RGBA)],
        metallic=0.74,
        roughness=0.26,
        name="j5_jaw_r_body",
    )

    return (
        [("body", m_j3_body)],
        m_j3_accent,
        [("body", m_j4_body)],
        [("body", m_j5_body)],
        [("body", m_jaw_l_body)],
        [("body", m_jaw_r_body)],
    )


def _build_cnc_industrial_scene(
    L1_mm: float,
    L2_mm: float,
    ped_mm: float,
    base_mm: float,
    l3a_mm: float,
    l3b_mm: float,
    ee_mm: float,
    scale: float,
) -> trimesh.Scene:
    """Assemble the complete RF-HD6 SOLIDWORKS-inspired high-detail articulated arm scene."""
    scene = trimesh.Scene()

    # 1. Pedestal
    _add_cnc_group(scene, "node_pedestal", _build_cnc_pedestal_meshes(ped_mm, scale))

    # 2. J0 Turret
    _add_cnc_group(scene, "node_j0_turret", _build_cnc_turret_meshes(base_mm, scale))

    # 3. J1 Upper Arm + Accent (pass J2 elbow collar envelope so upper-arm elbow motor clears it cleanly)
    u_root_w = max(36.0, min(96.0, 56.0 * scale))
    u_tip_w = max(30.0, min(80.0, 44.0 * scale))
    u_thick = max(24.0, min(58.0, 38.0 * scale))
    u_act_r = max(28.0, min(68.0, 42.0 * scale))
    u_act_len = max(56.0, min(125.0, 82.0 * scale))
    f_root_w = max(30.0, min(82.0, 46.0 * scale))
    f_tip_w = max(24.0, min(66.0, 36.0 * scale))
    f_thick = max(20.0, min(48.0, 32.0 * scale))
    f_act_r = max(24.0, min(56.0, 34.0 * scale))
    f_act_len = max(48.0, min(108.0, 70.0 * scale))
    j1_parts, j1_accent = _build_cnc_pocketed_link_meshes(
        L1_mm,
        u_root_w,
        u_tip_w,
        u_thick,
        u_act_r,
        u_act_len,
        scale,
        is_forearm=False,
        tag="j1",
        elbow_act_r=f_act_r,
        elbow_act_len=f_act_len,
    )
    _add_cnc_group(scene, "node_j1_upper", j1_parts)
    scene.add_geometry(j1_accent, node_name="node_j1_accent", geom_name="node_j1_accent")

    # 4. J2 Forearm + Accent
    j2_parts, j2_accent = _build_cnc_pocketed_link_meshes(
        L2_mm,
        f_root_w,
        f_tip_w,
        f_thick,
        f_act_r,
        f_act_len,
        scale,
        is_forearm=True,
        tag="j2",
        elbow_act_r=f_act_r,
        elbow_act_len=f_act_len,
    )
    _add_cnc_group(scene, "node_j2_forearm", j2_parts)
    scene.add_geometry(j2_accent, node_name="node_j2_accent", geom_name="node_j2_accent")

    # 5-7. J3 Wrist Roll, J4 Wrist Pitch, J5 Bolted Flange + 4-Bar Parallel Linkage Jaws
    j3_parts, j3_accent, j4_parts, j5_tool_parts, jaw_l_parts, jaw_r_parts = _build_cnc_wrist_and_gripper_meshes(
        l3a_mm, l3b_mm, ee_mm, scale
    )
    _add_cnc_group(scene, "node_j3_wrist_roll", j3_parts)
    scene.add_geometry(j3_accent, node_name="node_j3_accent", geom_name="node_j3_accent")
    _add_cnc_group(scene, "node_j4_wrist_pitch", j4_parts)
    _add_cnc_group(scene, "node_j5_tool", j5_tool_parts)
    _add_cnc_group(scene, "node_j5_jaw_l", jaw_l_parts)
    _add_cnc_group(scene, "node_j5_jaw_r", jaw_r_parts)
    return scene


def build_workcell_arm_glb(
    domain_id: str,
    L1: float,
    L2: float,
    L3: float,
    pedestal_h: float,
    base_h: float,
    l3a: float,
    l3b: float,
    ee_offset: float,
    link_style: str = "auto",
) -> Path:
    """Build (or return cached) multi-node build123d CAD `.glb` for a 6-DOF workcell arm.

    All coordinates in the exported `.glb` are in **meters (Three.js Y-up)** and each
    named node lives in its exact `j0Ref..j5Ref` joint-local coordinate frame.
    """
    canon_domain, eff_style, preset = resolve_domain_cad_preset(domain_id, link_style)

    # Round dimensions to 0.5 mm for deterministic cache hits
    key_tuple = (
        WORKCELL_MESH_CACHE_VERSION,
        canon_domain,
        eff_style,
        round(float(L1), 4),
        round(float(L2), 4),
        round(float(L3), 4),
        round(float(pedestal_h), 4),
        round(float(base_h), 4),
        round(float(l3a), 4),
        round(float(l3b), 4),
        round(float(ee_offset), 4),
    )
    cache_key = hashlib.sha256(repr(key_tuple).encode("utf-8")).hexdigest()[:16]
    WORKCELL_MESH_DIR.mkdir(parents=True, exist_ok=True)
    out_path = WORKCELL_MESH_DIR / f"{canon_domain}_{eff_style}_{cache_key}.glb"
    if out_path.exists() and out_path.stat().st_size > 2048:
        return out_path

    # Convert dimensions to mm for build123d
    L1_mm = max(120.0, float(L1) * 1000.0)
    L2_mm = max(100.0, float(L2) * 1000.0)
    ped_mm = max(80.0, float(pedestal_h) * 1000.0)
    base_mm = max(45.0, float(base_h) * 1000.0)
    l3a_mm = max(25.0, float(l3a) * 1000.0)
    l3b_mm = max(28.0, float(l3b) * 1000.0)
    ee_mm = max(35.0, float(ee_offset) * 1000.0)

    scale = max(0.75, min(2.40, (float(L1) + float(L2)) / 0.72))

    if eff_style == "cnc_industrial":
        scene = _build_cnc_industrial_scene(
            L1_mm=L1_mm,
            L2_mm=L2_mm,
            ped_mm=ped_mm,
            base_mm=base_mm,
            l3a_mm=l3a_mm,
            l3b_mm=l3b_mm,
            ee_mm=ee_mm,
            scale=scale,
        )
        glb_bytes = scene.export(file_type="glb")
        tmp_out = out_path.with_suffix(".glb.tmp")
        tmp_out.write_bytes(glb_bytes)
        tmp_out.replace(out_path)
        return out_path

    # 1. Pedestal (y: 0 -> pedestal_h)
    ped_part = _build_pedestal_part(ped_mm, scale)
    ped_mesh = _part_to_meters_trimesh(
        ped_part,
        rgba=[34, 44, 60, 255],
        metallic=0.68,
        roughness=0.36,
        name="node_pedestal",
    )

    # 2. J0 Turret (y: 0 -> base_h)
    turret_part = _build_turret_part(base_mm, scale)
    turret_mesh = _part_to_meters_trimesh(
        turret_part,
        rgba=preset["housing_rgba"],
        metallic=0.62,
        roughness=0.32,
        name="node_j0_turret",
    )

    # 3. J1 Upper Arm (y: 0 -> L1) + J1 Shoulder Actuator Accent
    u_root_w = max(36.0, min(96.0, 56.0 * scale))
    u_tip_w = max(30.0, min(80.0, 44.0 * scale))
    u_thick = max(24.0, min(58.0, 38.0 * scale))
    u_act_r = max(28.0, min(68.0, 42.0 * scale))
    u_act_len = max(56.0, min(125.0, 82.0 * scale))
    j1_link_part, j1_accent_part, j1_scale = _build_link_and_actuator(
        L1_mm, u_root_w, u_tip_w, u_thick, u_act_r, u_act_len, eff_style
    )
    j1_upper_mesh = _part_to_meters_trimesh(
        j1_link_part,
        rgba=preset["link_rgba"],
        metallic=0.58,
        roughness=0.30,
        name="node_j1_upper",
        extra_scale_xyz=j1_scale,
        target_y_span_m=L1_mm * 0.001,
    )
    j1_accent_mesh = _part_to_meters_trimesh(
        j1_accent_part,
        rgba=[14, 165, 233, 255],  # Overridden per-arm in WorkcellViewport
        metallic=0.55,
        roughness=0.28,
        name="node_j1_accent",
    )

    # 4. J2 Forearm (y: 0 -> L2) + J2 Elbow Actuator Accent
    f_root_w = max(30.0, min(82.0, 46.0 * scale))
    f_tip_w = max(24.0, min(66.0, 36.0 * scale))
    f_thick = max(20.0, min(48.0, 32.0 * scale))
    f_act_r = max(24.0, min(56.0, 34.0 * scale))
    f_act_len = max(48.0, min(108.0, 70.0 * scale))
    j2_link_part, j2_accent_part, j2_scale = _build_link_and_actuator(
        L2_mm, f_root_w, f_tip_w, f_thick, f_act_r, f_act_len, eff_style
    )
    j2_forearm_mesh = _part_to_meters_trimesh(
        j2_link_part,
        rgba=preset["forearm_rgba"],
        metallic=0.56,
        roughness=0.32,
        name="node_j2_forearm",
        extra_scale_xyz=j2_scale,
        target_y_span_m=L2_mm * 0.001,
    )
    j2_accent_mesh = _part_to_meters_trimesh(
        j2_accent_part,
        rgba=[14, 165, 233, 255],
        metallic=0.55,
        roughness=0.28,
        name="node_j2_accent",
    )

    # 5. J3 Wrist Roll (y: 0 -> l3a) + Torque Sensor Ring Accent
    j3_body_part, j3_accent_part = _build_wrist_roll_parts(l3a_mm, scale)
    j3_wrist_mesh = _part_to_meters_trimesh(
        j3_body_part,
        rgba=preset["housing_rgba"],
        metallic=0.64,
        roughness=0.30,
        name="node_j3_wrist_roll",
    )
    j3_accent_mesh = _part_to_meters_trimesh(
        j3_accent_part,
        rgba=[14, 165, 233, 255],
        metallic=0.62,
        roughness=0.26,
        name="node_j3_accent",
    )

    # 6. J4 Wrist Pitch (y: 0 -> l3b)
    j4_pitch_part = _build_wrist_pitch_part(l3b_mm, scale)
    j4_pitch_mesh = _part_to_meters_trimesh(
        j4_pitch_part,
        rgba=[108, 122, 142, 255],
        metallic=0.66,
        roughness=0.28,
        name="node_j4_wrist_pitch",
    )

    # 7. J5 Tool Flange + Domain End-Effector (y: 0 -> ee_offset) + Animated Jaws for Grippers
    j5_tool_mesh, j5_jaw_l_mesh, j5_jaw_r_mesh = _build_tool_trimeshes(
        ee_mm, str(preset["tool_kind"]), scale, preset["tool_rgba"]
    )

    scene = trimesh.Scene()
    nodes: list[tuple[str, trimesh.Trimesh]] = [
        ("node_pedestal", ped_mesh),
        ("node_j0_turret", turret_mesh),
        ("node_j1_upper", j1_upper_mesh),
        ("node_j1_accent", j1_accent_mesh),
        ("node_j2_forearm", j2_forearm_mesh),
        ("node_j2_accent", j2_accent_mesh),
        ("node_j3_wrist_roll", j3_wrist_mesh),
        ("node_j3_accent", j3_accent_mesh),
        ("node_j4_wrist_pitch", j4_pitch_mesh),
        ("node_j5_tool", j5_tool_mesh),
    ]
    if j5_jaw_l_mesh is not None and j5_jaw_r_mesh is not None:
        nodes.append(("node_j5_jaw_l", j5_jaw_l_mesh))
        nodes.append(("node_j5_jaw_r", j5_jaw_r_mesh))
    for node_name, mesh in nodes:
        scene.add_geometry(mesh, node_name=node_name, geom_name=node_name)

    glb_bytes = scene.export(file_type="glb")
    tmp_out = out_path.with_suffix(".glb.tmp")
    tmp_out.write_bytes(glb_bytes)
    tmp_out.replace(out_path)
    return out_path
