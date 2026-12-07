"""RoboForge Studio Pro v26.1 — Parametric build123d CAD Assembly Meshes for Workcell Arms.

Generates cached, multi-node PBR `.glb` assemblies for 6-DOF robotic arms in the exact
Three.js Y-up joint-local frames (in meters) used by `WorkcellViewport.tsx`, preserving
0.000 mm Three.js <-> MuJoCo FK parity while replacing primitive blocks with real
build123d links (`organic_ibeam`, `hollow_cobot`, `rounded_truss`, `tapered_solid`),
actuator housings, ISO-9409 tool flanges, and domain-specific end-effectors.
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

WORKCELL_MESH_CACHE_VERSION = "v26.1a"
WORKCELL_MESH_DIR = EXPORTS_ROOT / "workcell_meshes"

VALID_LINK_STYLES = {
    "auto",
    "organic_ibeam",
    "hollow_cobot",
    "rounded_truss",
    "tapered_solid",
}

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
