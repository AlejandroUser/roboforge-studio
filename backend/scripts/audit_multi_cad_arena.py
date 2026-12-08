"""
RoboForge v27.0 Multi-CAD Arena — Ola 3 Audit & Studio Comparison Renderer.

Audits all 4 CAD engine outputs (build123d, freecad, openscad, blender):
  1. Loads metrics.json, rf_hd6.stl, and rf_hd6.glb for all 4 engines.
  2. Runs trimesh geometric verification on every .stl and .glb:
     - Exact bounding box in mm, height delta vs canonical spec
     - Triangle count, vertex count, watertightness, non-manifold edge count
     - Distinct PBR material count in .glb (via glTF JSON chunk + trimesh)
  3. Runs FreeCADCmd.exe B-Rep validity check on build123d/rf_hd6.step and freecad/rf_hd6.step.
  4. Invokes Blender 5.1 headless to render all 4 .glb assemblies in the exact same
     SOLIDWORKS-style studio scene with Freestyle "Shaded With Edges" crease lines (960x960).
  5. Composes a labeled 2x2 comparison grid arena_4way_comparison.png (1920x1920) via Pillow.
  6. Copies all 5 PNGs to the artifact arena_renders directory and writes audit_summary.json.
"""

from __future__ import annotations

import json
import math
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[2]
ARENA_DIR = REPO_ROOT / "exports" / "multi_cad_arena"
RENDERS_DIR = ARENA_DIR / "renders"
ARTIFACT_RENDERS_DIR = Path(
    r"C:\Users\user\.gemini\antigravity\brain\8bcf58f4-462f-42c7-8d77-7df6008bd9f1\arena_renders"
)

FREECAD_CMD = Path(r"C:\Users\user\AppData\Local\Programs\FreeCAD 1.1\bin\freecadcmd.exe")
BLENDER_EXE = Path(r"C:\Program Files\Blender Foundation\Blender 5.1\blender.exe")

ENGINES = ["build123d", "freecad", "openscad", "blender"]
ENGINE_META: Dict[str, Dict[str, str]] = {
    "build123d": {"label": "build123d 0.13", "sub": "OpenCASCADE B-Rep"},
    "freecad": {"label": "FreeCAD 1.1", "sub": "OpenCASCADE B-Rep"},
    "openscad": {"label": "OpenSCAD", "sub": "CSG Manifold Mesh"},
    "blender": {"label": "Blender 5.1", "sub": "Procedural bmesh"},
}


# ---------------------------------------------------------------------------
# Mesh & glTF Inspection Helpers
# ---------------------------------------------------------------------------

def edge_manifold_stats(mesh: trimesh.Trimesh) -> Dict[str, int]:
    """Compute exact boundary (count==1) and non-manifold (count>2) edge counts."""
    if len(mesh.faces) == 0:
        return {
            "unique_edges": 0,
            "boundary_edges": 0,
            "non_manifold_edges": 0,
            "non_2manifold_edges_total": 0,
        }
    edges = mesh.edges_sorted
    _, counts = np.unique(edges, axis=0, return_counts=True)
    boundary = int(np.sum(counts == 1))
    non_manifold_gt2 = int(np.sum(counts > 2))
    return {
        "unique_edges": int(len(counts)),
        "boundary_edges": boundary,
        "non_manifold_edges": non_manifold_gt2,
        "non_2manifold_edges_total": boundary + non_manifold_gt2,
    }


def read_glb_materials(glb_path: Path) -> Dict[str, Any]:
    """Read glTF 2.0 JSON chunk from a .glb file to extract exact PBR materials."""
    data = glb_path.read_bytes()
    if len(data) < 20 or data[:4] != b"glTF":
        return {"count": 0, "names": []}
    chunk_len, chunk_type = struct.unpack_from("<II", data, 12)
    if chunk_type != 0x4E4F534A:  # 'JSON'
        return {"count": 0, "names": []}
    gltf_json = json.loads(data[20 : 20 + chunk_len].decode("utf-8"))
    mats = gltf_json.get("materials", [])
    names = [m.get("name", f"material_{i}") for i, m in enumerate(mats)]
    # Also compute distinct PBR signatures (baseColorFactor, metallicFactor, roughnessFactor)
    distinct_pbr = set()
    for m in mats:
        pbr = m.get("pbrMetallicRoughness", {})
        color = tuple(round(float(c), 4) for c in pbr.get("baseColorFactor", [1, 1, 1, 1]))
        met = round(float(pbr.get("metallicFactor", 1.0)), 4)
        rough = round(float(pbr.get("roughnessFactor", 1.0)), 4)
        distinct_pbr.add((color, met, rough))
    return {
        "material_slots": len(mats),
        "distinct_pbr_count": len(distinct_pbr),
        "names": names,
        "node_count": len(gltf_json.get("nodes", [])),
        "mesh_count": len(gltf_json.get("meshes", [])),
    }


def audit_stl(stl_path: Path) -> Dict[str, Any]:
    """Verify STL mesh with trimesh (millimeters, Z-up)."""
    mesh = trimesh.load(stl_path, force="mesh")
    bounds = mesh.bounds
    extents = mesh.extents
    edge_stats = edge_manifold_stats(mesh)
    return {
        "file_size_bytes": stl_path.stat().st_size,
        "bbox_min_mm": [round(float(v), 3) for v in bounds[0]],
        "bbox_max_mm": [round(float(v), 3) for v in bounds[1]],
        "extents_mm": [round(float(v), 3) for v in extents],
        "height_mm": round(float(extents[2]), 3),
        "triangles": int(len(mesh.faces)),
        "vertices": int(len(mesh.vertices)),
        "is_watertight": bool(mesh.is_watertight),
        "is_volume": bool(mesh.is_volume),
        **edge_stats,
    }


def audit_glb(glb_path: Path) -> Dict[str, Any]:
    """Verify GLB scene with trimesh + glTF JSON chunk (meters, Y-up -> mm, Z-up)."""
    scene_or_mesh = trimesh.load(glb_path)
    mat_info = read_glb_materials(glb_path)

    if isinstance(scene_or_mesh, trimesh.Scene):
        bounds_m = scene_or_mesh.bounds
        extents_m = scene_or_mesh.extents
        # Convert glTF Y-up meters to CAD Z-up mm: (X, Y, Z)_cad = (X, -Z, Y)_gltf * 1000
        min_mm = [
            round(float(bounds_m[0][0] * 1000.0), 3),
            round(float(-bounds_m[1][2] * 1000.0), 3),
            round(float(bounds_m[0][1] * 1000.0), 3),
        ]
        max_mm = [
            round(float(bounds_m[1][0] * 1000.0), 3),
            round(float(-bounds_m[0][2] * 1000.0), 3),
            round(float(bounds_m[1][1] * 1000.0), 3),
        ]
        extents_mm = [
            round(float(extents_m[0] * 1000.0), 3),
            round(float(extents_m[2] * 1000.0), 3),
            round(float(extents_m[1] * 1000.0), 3),
        ]
        # Concatenate dumped meshes for watertight/edge stats
        dumped = scene_or_mesh.dump(concatenate=False)
        total_tris = sum(len(m.faces) for m in dumped if isinstance(m, trimesh.Trimesh))
        total_verts = sum(len(m.vertices) for m in dumped if isinstance(m, trimesh.Trimesh))
        all_watertight = all(
            bool(m.is_watertight) for m in dumped if isinstance(m, trimesh.Trimesh) and len(m.faces) > 0
        )
        non_manifold_sum = 0
        boundary_sum = 0
        for m in dumped:
            if isinstance(m, trimesh.Trimesh) and len(m.faces) > 0:
                st = edge_manifold_stats(m)
                non_manifold_sum += st["non_manifold_edges"]
                boundary_sum += st["boundary_edges"]
        trimesh_geoms = len(scene_or_mesh.geometry)
    else:
        m = scene_or_mesh
        bounds_m = m.bounds
        extents_m = m.extents
        min_mm = [round(float(v * 1000.0), 3) for v in bounds_m[0]]
        max_mm = [round(float(v * 1000.0), 3) for v in bounds_m[1]]
        extents_mm = [round(float(v * 1000.0), 3) for v in extents_m]
        total_tris = int(len(m.faces))
        total_verts = int(len(m.vertices))
        all_watertight = bool(m.is_watertight)
        st = edge_manifold_stats(m)
        non_manifold_sum = st["non_manifold_edges"]
        boundary_sum = st["boundary_edges"]
        trimesh_geoms = 1

    return {
        "file_size_bytes": glb_path.stat().st_size,
        "bbox_min_mm_zup": min_mm,
        "bbox_max_mm_zup": max_mm,
        "extents_mm_zup": extents_mm,
        "height_mm": extents_mm[2],
        "triangles": int(total_tris),
        "vertices": int(total_verts),
        "trimesh_geometry_count": int(trimesh_geoms),
        "all_submeshes_watertight": bool(all_watertight),
        "boundary_edges": int(boundary_sum),
        "non_manifold_edges": int(non_manifold_sum),
        "non_2manifold_edges_total": int(boundary_sum + non_manifold_sum),
        "distinct_pbr_materials": int(mat_info["distinct_pbr_count"]),
        "gltf_material_slots": int(mat_info["material_slots"]),
        "gltf_material_names": mat_info["names"],
    }


# ---------------------------------------------------------------------------
# FreeCADCmd B-Rep STEP Validity Check
# ---------------------------------------------------------------------------

FREECAD_CHECK_SCRIPT = r'''
import json
import sys
import Part

out_path = sys.argv[-1]
step_paths = sys.argv[1:-1]

# When invoked via freecadcmd.exe script.py -- arg1 arg2 ..., filter args after '--'
if "--" in sys.argv:
    idx = sys.argv.index("--")
    args = sys.argv[idx + 1:]
    out_path = args[-1]
    step_paths = args[:-1]

results = {}
for item in step_paths:
    eng, sp = item.split("=", 1)
    try:
        shape = Part.read(sp)
        solids = shape.Solids
        shells = shape.Shells
        faces = shape.Faces
        bb = shape.BoundBox
        invalid_solids = sum(1 for s in solids if (not s.isValid()) or s.isNull())
        null_solids = sum(1 for s in solids if s.isNull())
        results[eng] = {
            "step_path": sp,
            "valid_brep": bool(shape.isValid()),
            "is_null": bool(shape.isNull()),
            "solid_count": len(solids),
            "shell_count": len(shells),
            "face_count": len(faces),
            "invalid_solid_count": int(invalid_solids),
            "null_solid_count": int(null_solids),
            "volume_cm3": round(float(shape.Volume) / 1000.0, 2),
            "bbox_min_mm": [round(float(bb.XMin), 3), round(float(bb.YMin), 3), round(float(bb.ZMin), 3)],
            "bbox_max_mm": [round(float(bb.XMax), 3), round(float(bb.YMax), 3), round(float(bb.ZMax), 3)],
            "extents_mm": [round(float(bb.XLength), 3), round(float(bb.YLength), 3), round(float(bb.ZLength), 3)],
        }
    except Exception as exc:
        results[eng] = {"step_path": sp, "error": str(exc), "valid_brep": False}

with open(out_path, "w", encoding="utf-8") as fh:
    json.dump(results, fh, indent=2)
print("FREECAD_STEP_AUDIT_OK")
'''


def run_freecad_step_audit(step_map: Dict[str, Path]) -> Dict[str, Any]:
    """Run FreeCADCmd.exe B-Rep validity check on STEP files."""
    if not FREECAD_CMD.exists():
        return {"error": f"FreeCADCmd not found at {FREECAD_CMD}"}

    with tempfile.TemporaryDirectory(prefix="rf_fc_audit_") as tmpdir:
        tmp = Path(tmpdir)
        script_path = tmp / "check_step.py"
        out_json = tmp / "step_results.json"
        script_path.write_text(FREECAD_CHECK_SCRIPT, encoding="utf-8")

        # Pass paths via environment or embedded JSON to avoid FreeCADCmd argv quirks
        manifest_path = tmp / "manifest.json"
        manifest_path.write_text(
            json.dumps({k: str(v) for k, v in step_map.items()}), encoding="utf-8"
        )
        runner_code = f'''
import json, Part
manifest = json.loads(open(r"{manifest_path}", "r", encoding="utf-8").read())
results = {{}}
for eng, sp in manifest.items():
    try:
        shape = Part.read(sp)
        solids = shape.Solids
        shells = shape.Shells
        faces = shape.Faces
        bb = shape.BoundBox
        invalid_solids = sum(1 for s in solids if (not s.isValid()) or s.isNull())
        null_solids = sum(1 for s in solids if s.isNull())
        results[eng] = {{
            "step_path": sp,
            "valid_brep": bool(shape.isValid()),
            "is_null": bool(shape.isNull()),
            "solid_count": len(solids),
            "shell_count": len(shells),
            "face_count": len(faces),
            "invalid_solid_count": int(invalid_solids),
            "null_solid_count": int(null_solids),
            "volume_cm3": round(float(shape.Volume) / 1000.0, 2),
            "bbox_min_mm": [round(float(bb.XMin), 3), round(float(bb.YMin), 3), round(float(bb.ZMin), 3)],
            "bbox_max_mm": [round(float(bb.XMax), 3), round(float(bb.YMax), 3), round(float(bb.ZMax), 3)],
            "extents_mm": [round(float(bb.XLength), 3), round(float(bb.YLength), 3), round(float(bb.ZLength), 3)],
        }}
    except Exception as exc:
        results[eng] = {{"step_path": sp, "error": str(exc), "valid_brep": False}}
with open(r"{out_json}", "w", encoding="utf-8") as fh:
    json.dump(results, fh, indent=2)
print("FREECAD_STEP_AUDIT_OK")
'''
        script_path.write_text(runner_code, encoding="utf-8")
        proc = subprocess.run(
            [str(FREECAD_CMD), str(script_path)],
            capture_output=True,
            text=True,
            timeout=180,
        )
        if proc.returncode != 0 or not out_json.exists():
            return {
                "error": f"FreeCADCmd failed (rc={proc.returncode})",
                "stdout": proc.stdout[-1000:],
                "stderr": proc.stderr[-1000:],
            }
        return json.loads(out_json.read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# Blender 5.1 Studio Renderer (SOLIDWORKS-style + Freestyle Shaded With Edges)
# ---------------------------------------------------------------------------

BLENDER_STUDIO_SCRIPT = r'''
import json
import math
import os
import sys
from pathlib import Path

import bpy
from mathutils import Vector

def srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4

def hex_to_linear_rgb(hex_str):
    h = hex_str.lstrip("#")
    r, g, b = (int(h[i:i+2], 16) / 255.0 for i in (0, 2, 4))
    return (srgb_to_linear(r), srgb_to_linear(g), srgb_to_linear(b))

def detect_eevee_engine():
    engines = [i.identifier for i in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items]
    for candidate in ("BLENDER_EEVEE_NEXT", "BLENDER_EEVEE"):
        if candidate in engines:
            return candidate
    return engines[0]

def build_studio_scene(glb_path: str, out_png: str):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    view_layer = bpy.context.view_layer

    # Render engine
    engine_id = detect_eevee_engine()
    scene.render.engine = engine_id
    scene.render.resolution_x = 960
    scene.render.resolution_y = 960
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.film_transparent = False

    # Color management: AgX prevents highlight washout on satin metallic PBR surfaces
    try:
        scene.view_settings.view_transform = "AgX"
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        scene.view_settings.view_transform = "Standard"
    scene.view_settings.exposure = -0.15
    scene.view_settings.gamma = 1.0

    # EEVEE quality settings (guard attributes across Blender 4.x / 5.x)
    eevee = getattr(scene, "eevee", None)
    if eevee is not None:
        if hasattr(eevee, "taa_render_samples"):
            eevee.taa_render_samples = 64
        if hasattr(eevee, "use_gtao"):
            eevee.use_gtao = True
        if hasattr(eevee, "use_shadows"):
            eevee.use_shadows = True

    # World backdrop: SOLIDWORKS light gray #D8DEE6
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    bg = nt.nodes.new("ShaderNodeBackground")
    r, g, b = hex_to_linear_rgb("#D8DEE6")
    bg.inputs["Color"].default_value = (r, g, b, 1.0)
    bg.inputs["Strength"].default_value = 0.85
    out_node = nt.nodes.new("ShaderNodeOutputWorld")
    nt.links.new(bg.outputs["Background"], out_node.inputs["Surface"])

    # Floor collection (excluded from Freestyle so no floor border lines appear)
    floor_col = bpy.data.collections.new("StudioFloor")
    scene.collection.children.link(floor_col)

    bpy.ops.mesh.primitive_plane_add(size=24.0, location=(0.08, 0.02, -0.0006))
    floor_obj = bpy.context.active_object
    floor_obj.name = "StudioFloorPlane"
    # Move floor strictly to floor_col
    for c in list(floor_obj.users_collection):
        c.objects.unlink(floor_obj)
    floor_col.objects.link(floor_obj)

    floor_mat = bpy.data.materials.new("StudioFloorMat")
    floor_mat.use_nodes = True
    bsdf = floor_mat.node_tree.nodes.get("Principled BSDF")
    fr, fg, fb = hex_to_linear_rgb("#C8D0DC")
    bsdf.inputs["Base Color"].default_value = (fr, fg, fb, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.94
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.12
    floor_obj.data.materials.append(floor_mat)

    # Robot collection for Freestyle targeting
    robot_col = bpy.data.collections.new("RobotAssembly")
    scene.collection.children.link(robot_col)

    before_objs = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=glb_path)
    imported_objs = [o for o in bpy.data.objects if o not in before_objs]
    for obj in imported_objs:
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        robot_col.objects.link(obj)

    # 3-point studio lighting aimed at target (0.08, 0.02, 0.30)
    target = Vector((0.08, 0.02, 0.30))

    def add_area_light(name, loc, energy, color, size):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.color = color
        ldata.shape = "RECTANGLE"
        ldata.size = size
        ldata.size_y = size * 0.8
        lobj = bpy.data.objects.new(name=name, object_data=ldata)
        scene.collection.objects.link(lobj)
        lobj.location = Vector(loc)
        direction = target - lobj.location
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        return lobj

    add_area_light("KeyLight",  (1.55, -1.35, 1.85), 75.0, (1.00, 0.99, 0.96), 1.3)
    add_area_light("FillLight", (-1.40, -1.05, 1.15), 32.0, (0.90, 0.95, 1.00), 1.8)
    add_area_light("RimLight",  (-0.65,  1.55, 1.65), 55.0, (0.96, 0.98, 1.00), 1.3)

    # Camera: identical isometric 3/4 framing with clean margin for HUD overlays
    cam_data = bpy.data.cameras.new("StudioCam")
    cam_data.lens = 38.0
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 0.01
    cam_data.clip_end = 50.0
    cam_obj = bpy.data.objects.new("StudioCam", cam_data)
    scene.collection.objects.link(cam_obj)
    cam_obj.location = Vector((0.88, -0.86, 0.64))
    cam_dir = target - cam_obj.location
    cam_obj.rotation_euler = cam_dir.to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam_obj

    # Freestyle "Shaded With Edges" crease lines
    scene.render.use_freestyle = True
    scene.render.line_thickness_mode = "ABSOLUTE"
    scene.render.line_thickness = 0.9
    view_layer.use_freestyle = True

    fs = view_layer.freestyle_settings
    fs.crease_angle = math.radians(135.0)
    # Clear default linesets and create a clean one targeting only RobotAssembly
    while len(fs.linesets) > 0:
        fs.linesets.remove(fs.linesets[0])
    ls = fs.linesets.new("CAD_Edges")
    ls.select_silhouette = True
    ls.select_border = True
    ls.select_crease = True
    ls.select_contour = True
    ls.select_external_contour = True
    ls.select_edge_mark = False
    ls.select_by_collection = True
    ls.collection = robot_col
    ls.collection_negation = "INCLUSIVE"

    style = ls.linestyle
    style.color = (0.09, 0.11, 0.14)
    style.alpha = 0.85
    style.thickness = 0.9

    # Render to PNG
    scene.render.filepath = out_png
    bpy.ops.render.render(write_still=True)
    return engine_id

def main():
    argv = sys.argv
    idx = argv.index("--")
    manifest_path = argv[idx + 1]
    jobs = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    meta = {}
    for job in jobs:
        eng = job["engine"]
        engine_id = build_studio_scene(job["glb"], job["png"])
        meta[eng] = {"render_engine": engine_id, "png": job["png"]}
        print(f"RENDERED {eng} -> {job['png']} ({engine_id})")
    out_meta = argv[idx + 2]
    Path(out_meta).write_text(json.dumps(meta, indent=2), encoding="utf-8")

if __name__ == "__main__":
    main()
'''


def run_blender_renders(renders_dir: Path) -> Dict[str, Any]:
    """Invoke Blender 5.1 headless to render all 4 engine GLBs."""
    if not BLENDER_EXE.exists():
        raise FileNotFoundError(f"Blender 5.1 not found at {BLENDER_EXE}")

    jobs = [
        {
            "engine": eng,
            "glb": str(ARENA_DIR / eng / "rf_hd6.glb"),
            "png": str(renders_dir / f"render_{eng}.png"),
        }
        for eng in ENGINES
    ]

    with tempfile.TemporaryDirectory(prefix="rf_blender_studio_") as tmpdir:
        tmp = Path(tmpdir)
        script_path = tmp / "studio_render.py"
        manifest_path = tmp / "jobs.json"
        meta_path = tmp / "render_meta.json"
        script_path.write_text(BLENDER_STUDIO_SCRIPT, encoding="utf-8")
        manifest_path.write_text(json.dumps(jobs, indent=2), encoding="utf-8")

        t0 = time.perf_counter()
        proc = subprocess.run(
            [
                str(BLENDER_EXE),
                "--background",
                "--python",
                str(script_path),
                "--",
                str(manifest_path),
                str(meta_path),
            ],
            capture_output=True,
            text=True,
            timeout=600,
        )
        elapsed = time.perf_counter() - t0
        if proc.returncode != 0 or not meta_path.exists():
            raise RuntimeError(
                f"Blender render failed (rc={proc.returncode}):\n"
                f"STDOUT:\n{proc.stdout[-1500:]}\nSTDERR:\n{proc.stderr[-1500:]}"
            )
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        meta["_total_render_time_s"] = round(elapsed, 2)
        return meta


# ---------------------------------------------------------------------------
# Pillow 2x2 Comparison Grid Composer (1920x1920)
# ---------------------------------------------------------------------------

def load_font(size: int, bold: bool = False, mono: bool = False) -> ImageFont.FreeTypeFont:
    candidates: List[str] = []
    if mono:
        candidates = [
            r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf",
            r"C:\Windows\Fonts\lucon.ttf",
        ]
    elif bold:
        candidates = [
            r"C:\Windows\Fonts\segoeuib.ttf",
            r"C:\Windows\Fonts\arialbd.ttf",
            r"C:\Windows\Fonts\calibrib.ttf",
        ]
    else:
        candidates = [
            r"C:\Windows\Fonts\segoeui.ttf",
            r"C:\Windows\Fonts\arial.ttf",
            r"C:\Windows\Fonts\calibri.ttf",
        ]
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def compose_4way_grid(
    renders_dir: Path,
    engine_audits: Dict[str, Any],
    out_path: Path,
) -> Dict[str, Any]:
    """Compose a crisp 1920x1920 2x2 comparison grid with HUD telemetry badges."""
    grid = Image.new("RGB", (1920, 1920), (216, 222, 230))
    positions = {
        "build123d": (0, 0),
        "freecad": (960, 0),
        "openscad": (0, 960),
        "blender": (960, 960),
    }

    font_title = load_font(30, bold=True)
    font_sub = load_font(18, bold=False)
    font_badge = load_font(17, bold=True)
    font_metric = load_font(20, bold=True, mono=True)
    font_caption = load_font(15, bold=False)

    for eng in ENGINES:
        png_path = renders_dir / f"render_{eng}.png"
        tile = Image.open(png_path).convert("RGB")
        if tile.size != (960, 960):
            tile = tile.resize((960, 960), Image.Resampling.LANCZOS)

        # Draw translucent overlays on tile
        overlay = Image.new("RGBA", (960, 960), (0, 0, 0, 0))
        odraw = ImageDraw.Draw(overlay)

        # Top header bar
        odraw.rounded_rectangle([(18, 16), (942, 92)], radius=10, fill=(22, 28, 38, 215))
        # Bottom metrics bar
        odraw.rounded_rectangle([(18, 886), (942, 944)], radius=10, fill=(22, 28, 38, 210))

        m = engine_audits[eng]["metrics"]
        stl = engine_audits[eng]["stl"]
        step_ok = bool(m.get("step_exported", False))

        # STEP badge in top-right of header
        badge_text = "STEP B-Rep OK" if step_ok else "MESH ONLY"
        badge_fill = (24, 138, 72, 240) if step_ok else (168, 92, 22, 235)
        odraw.rounded_rectangle([(748, 31), (928, 75)], radius=8, fill=badge_fill)

        tile_rgba = Image.alpha_composite(tile.convert("RGBA"), overlay)
        draw = ImageDraw.Draw(tile_rgba)

        meta = ENGINE_META[eng]
        draw.text((34, 24), meta["label"], font=font_title, fill=(246, 249, 252))
        draw.text((34, 60), meta["sub"], font=font_sub, fill=(176, 192, 212))

        # Center badge text
        bbox = draw.textbbox((0, 0), badge_text, font=font_badge)
        bw, bh = bbox[2] - bbox[0], bbox[3] - bbox[1]
        draw.text(
            (748 + (180 - bw) // 2, 31 + (44 - bh) // 2 - 2),
            badge_text,
            font=font_badge,
            fill=(255, 255, 255),
        )

        # Bottom telemetry strip
        build_s = m.get("build_time_s", 0.0)
        parts = m.get("part_count", 0)
        fasteners = m.get("fastener_count", 0)
        tris = stl.get("triangles", m.get("triangles", 0))
        h_mm = stl.get("height_mm", 0.0)

        metric_line = (
            f"Build: {build_s:.2f}s  |  "
            f"Parts: {parts} ({fasteners} fast.)  |  "
            f"Tris: {tris:,}  |  H: {h_mm:.1f}mm"
        )
        draw.text((34, 902), metric_line, font=font_metric, fill=(238, 244, 250))

        grid.paste(tile_rgba.convert("RGB"), positions[eng])

    # Crisp 4px dark divider cross between quadrants
    gdraw = ImageDraw.Draw(grid)
    gdraw.rectangle([(958, 0), (962, 1920)], fill=(38, 46, 58))
    gdraw.rectangle([(0, 958), (1920, 962)], fill=(38, 46, 58))

    # Subtle center pill watermark
    pill_w, pill_h = 370, 38
    px0, py0 = (1920 - pill_w) // 2, (1920 - pill_h) // 2
    gdraw.rounded_rectangle(
        [(px0, py0), (px0 + pill_w, py0 + pill_h)],
        radius=19,
        fill=(22, 28, 38),
        outline=(95, 112, 134),
        width=2,
    )
    center_label = "RoboForge v27.0  •  RF-HD6 Multi-CAD Arena"
    cb = gdraw.textbbox((0, 0), center_label, font=font_caption)
    cw, ch = cb[2] - cb[0], cb[3] - cb[1]
    gdraw.text(
        (px0 + (pill_w - cw) // 2, py0 + (pill_h - ch) // 2 - 1),
        center_label,
        font=font_caption,
        fill=(232, 240, 248),
    )

    grid.save(out_path, format="PNG", optimize=True)
    return verify_png(out_path)


def verify_png(png_path: Path) -> Dict[str, Any]:
    """Confirm PNG exists, is non-empty, and has non-trivial visual variance (non-blank)."""
    img = Image.open(png_path).convert("RGB")
    arr = np.asarray(img, dtype=np.float32)
    std_rgb = float(arr.std())
    return {
        "path": str(png_path),
        "width": img.width,
        "height": img.height,
        "file_size_bytes": png_path.stat().st_size,
        "pixel_std": round(std_rgb, 2),
        "non_blank": bool(std_rgb > 5.0),
    }


# ---------------------------------------------------------------------------
# Main Orchestrator
# ---------------------------------------------------------------------------

def main() -> int:
    t_start = time.perf_counter()
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    ARTIFACT_RENDERS_DIR.mkdir(parents=True, exist_ok=True)

    spec_path = ARENA_DIR / "rf_hd6_spec.json"
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    spec_j2_z_mm = float(spec["frames"]["j2"][2][3])
    spec_max_x_mm = float(spec["fixture_center_mm"][0] + spec["dims_mm"]["fixture_w"] / 2.0)

    print("=== [1/5] Loading metrics.json & auditing STL / GLB meshes with trimesh ===")
    engine_audits: Dict[str, Any] = {}
    stl_heights: List[float] = []

    for eng in ENGINES:
        eng_dir = ARENA_DIR / eng
        metrics = json.loads((eng_dir / "metrics.json").read_text(encoding="utf-8"))
        stl_info = audit_stl(eng_dir / "rf_hd6.stl")
        glb_info = audit_glb(eng_dir / "rf_hd6.glb")
        stl_heights.append(stl_info["height_mm"])
        engine_audits[eng] = {
            "metrics": metrics,
            "stl": stl_info,
            "glb": glb_info,
        }
        print(
            f"  {eng:10s} | STL tris={stl_info['triangles']:>7,d} wt={str(stl_info['is_watertight']):5s} "
            f"nm_gt2={stl_info['non_manifold_edges']:>4d} bnd={stl_info['boundary_edges']:>4d} "
            f"H={stl_info['height_mm']:.2f}mm | GLB mats={glb_info['distinct_pbr_materials']} "
            f"tris={glb_info['triangles']:>7,d}"
        )

    # Canonical height reference: build123d (canonical B-Rep baseline) + ensemble median
    canonical_height_mm = engine_audits["build123d"]["stl"]["height_mm"]
    median_height_mm = float(np.median(stl_heights))

    for eng in ENGINES:
        stl_info = engine_audits[eng]["stl"]
        stl_info["height_delta_vs_canonical_mm"] = round(stl_info["height_mm"] - canonical_height_mm, 3)
        stl_info["height_delta_vs_median_mm"] = round(stl_info["height_mm"] - median_height_mm, 3)
        stl_info["max_x_delta_vs_spec_mm"] = round(stl_info["bbox_max_mm"][0] - spec_max_x_mm, 3)
        stl_info["min_z_delta_vs_spec_mm"] = round(stl_info["bbox_min_mm"][2] - 0.0, 3)

    print("=== [2/5] Running FreeCADCmd.exe B-Rep STEP validity check ===")
    step_map = {
        "build123d": ARENA_DIR / "build123d" / "rf_hd6.step",
        "freecad": ARENA_DIR / "freecad" / "rf_hd6.step",
    }
    step_audit = run_freecad_step_audit(step_map)
    for eng, res in step_audit.items():
        if isinstance(res, dict) and "valid_brep" in res:
            engine_audits[eng]["step_brep"] = res
            print(
                f"  {eng:10s} | STEP valid={res['valid_brep']} null={res['is_null']} "
                f"solids={res['solid_count']} invalid_solids={res['invalid_solid_count']} "
                f"vol={res['volume_cm3']} cm3"
            )
        else:
            print(f"  STEP audit note ({eng}): {res}")

    print("=== [3/5] Rendering all 4 GLBs in Blender 5.1 Studio + Freestyle ===")
    render_meta = run_blender_renders(RENDERS_DIR)
    print(f"  Blender renders complete in {render_meta.get('_total_render_time_s')}s")

    png_checks: Dict[str, Any] = {}
    for eng in ENGINES:
        png_path = RENDERS_DIR / f"render_{eng}.png"
        chk = verify_png(png_path)
        png_checks[f"render_{eng}.png"] = chk
        print(
            f"  render_{eng}.png: {chk['width']}x{chk['height']} "
            f"{chk['file_size_bytes']:,} B std={chk['pixel_std']} non_blank={chk['non_blank']}"
        )

    print("=== [4/5] Composing 1920x1920 2x2 comparison grid via Pillow ===")
    grid_path = RENDERS_DIR / "arena_4way_comparison.png"
    grid_chk = compose_4way_grid(RENDERS_DIR, engine_audits, grid_path)
    png_checks["arena_4way_comparison.png"] = grid_chk
    print(
        f"  arena_4way_comparison.png: {grid_chk['width']}x{grid_chk['height']} "
        f"{grid_chk['file_size_bytes']:,} B std={grid_chk['pixel_std']} non_blank={grid_chk['non_blank']}"
    )

    print("=== [5/5] Copying 5 PNGs to artifact arena_renders/ and saving audit_summary.json ===")
    copied_files: List[str] = []
    for fname in [f"render_{e}.png" for e in ENGINES] + ["arena_4way_comparison.png"]:
        src = RENDERS_DIR / fname
        dst = ARTIFACT_RENDERS_DIR / fname
        shutil.copy2(src, dst)
        copied_files.append(str(dst))

    summary = {
        "model_id": spec.get("model_id", "RF-HD6"),
        "version": spec.get("version", "27.0"),
        "canonical_spec": {
            "j2_z_mm": round(spec_j2_z_mm, 3),
            "fixture_max_x_mm": round(spec_max_x_mm, 3),
            "canonical_height_ref_mm": canonical_height_mm,
            "ensemble_median_height_mm": round(median_height_mm, 3),
            "expected_pbr_materials": len(spec.get("materials", {})),
        },
        "engines": engine_audits,
        "step_brep_audit": step_audit,
        "blender_render_meta": render_meta,
        "png_verification": png_checks,
        "artifact_copies": copied_files,
        "total_audit_time_s": round(time.perf_counter() - t_start, 2),
    }

    summary_path = RENDERS_DIR / "audit_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"Saved {summary_path} ({summary_path.stat().st_size:,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
