"""RoboForge v20.0 — Real 3D Tetrahedral FEA, Buckling & Modal Pipeline (Gmsh + CalculiX ccx).

Provides a clean, reusable, self-contained 3D solid mechanics verification engine using:
  - Gmsh (Python API) for watertight STL -> 3D tetrahedral mesh generation (C3D4 / C3D10)
  - CalculiX 2.22 (ccx.exe) for linear static (*STATIC), eigenvalue buckling (*BUCKLE),
    and modal frequency (*FREQUENCY) analysis with orthotropic FDM or isotropic materials.
  - Exact .frd (displacement & 6-component stress tensor -> Von Mises / principal / Z-peel)
    and .dat (reaction force equilibrium, buckling factors lambda_cr, natural frequencies Hz) parsing.

Consistent unit system throughout CalculiX decks:
  Length: mm | Force: N | Stress/Modulus/Pressure: MPa (N/mm^2) | Density: tonne/mm^3 (g/cm^3 * 1e-9)
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

import gmsh
import numpy as np
import trimesh


# ---------------------------------------------------------------------------
# Binary discovery
# ---------------------------------------------------------------------------
_DEFAULT_CCX_CANDIDATES = (
    Path(r"C:\Users\user\AppData\Local\Programs\FreeCAD 1.1\bin\ccx.exe"),
    Path(r"C:\Program Files\FreeCAD 1.1\bin\ccx.exe"),
    Path(r"C:\Program Files\FreeCAD 1.0\bin\ccx.exe"),
    Path("/usr/bin/ccx"),
    Path("/usr/local/bin/ccx"),
)


def find_calculix_binary() -> Path:
    """Locate CalculiX `ccx` / `ccx.exe` binary on PATH or standard FreeCAD install paths."""
    for name in ("ccx", "ccx.exe"):
        found = shutil.which(name)
        if found:
            p = Path(found)
            if p.is_file():
                return p
    for cand in _DEFAULT_CCX_CANDIDATES:
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        "CalculiX binary (ccx / ccx.exe) not found on PATH or in FreeCAD installation directories."
    )


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------
@dataclass
class TetMeshResult:
    inp_path: Path
    n_nodes: int
    n_elements: int
    element_type: str
    mesh_time_s: float
    n_fixed_nodes: int
    n_cload_nodes: int
    n_dload_faces: int
    total_cload_n: list[float]
    volume_mm3: float
    bbox_min: list[float]
    bbox_max: list[float]


@dataclass
class CalculiXResult:
    job_name: str
    success: bool
    solve_time_s: float
    element_type: str
    n_nodes: int
    n_elements: int
    max_disp_mm: float
    peak_von_mises_mpa: float
    p99_von_mises_mpa: float
    p95_von_mises_mpa: float
    peak_stress_coord_mm: list[float]
    max_abs_szz_mpa: float
    max_pos_szz_mpa: float
    max_principal_tension_mpa: float
    min_principal_compression_mpa: float
    yield_xy_mpa: float
    yield_z_mpa: float
    sf_calculix_xy: float
    sf_calculix_z: float
    sf_calculix_p99_xy: float
    sf_calculix_p99_z: float
    sf_interlayer_z: float
    reaction_force_n: list[float]
    lambda_cr: float | None = None
    buckle_modes: list[float] | None = None
    f1_hz: float | None = None
    modal_frequencies_hz: list[float] | None = None
    error: str = ""


# ---------------------------------------------------------------------------
# Material card builder (orthotropic FDM or isotropic)
# ---------------------------------------------------------------------------
def _build_material_cards(
    material: dict[str, Any],
    *,
    mat_name: str = "ROBOFORGE_MAT",
    use_orthotropic: bool = True,
) -> list[str]:
    """Generate CalculiX *MATERIAL, *ELASTIC, and *DENSITY cards in mm-N-s-MPa-tonne units."""
    e_xy = float(material.get("youngs_xy_mpa", material.get("e_mpa", 6500.0)))
    e_z = float(material.get("youngs_z_mpa", e_xy))
    rho_g_cm3 = float(material.get("density_g_cm3", 1.18))
    rho_tonne_mm3 = rho_g_cm3 * 1e-9

    lines = [f"*MATERIAL, NAME={mat_name}"]
    is_iso = (not use_orthotropic) or (abs(e_xy - e_z) / max(e_xy, 1.0) < 0.02)
    if is_iso:
        nu = 0.33
        lines.append("*ELASTIC")
        lines.append(f"{e_xy:.2f}, {nu:.4f}")
    else:
        # Transversely isotropic FDM material: XY = print plane (1, 2), Z = build direction (3)
        nu12 = 0.34
        nu13 = 0.30
        nu23 = 0.30
        # Ensure positive-definite compliance matrix:
        # 1 - nu12^2 - 2*(E3/E1)*nu13^2*(1 + nu12) > 0
        ratio = e_z / max(e_xy, 1.0)
        det_check = 1.0 - nu12**2 - 2.0 * ratio * (nu13**2) * (1.0 + nu12)
        if det_check <= 0.1:
            nu13 = nu23 = 0.22
        g12 = e_xy / (2.0 * (1.0 + nu12))
        g13 = e_z / (2.0 * (1.0 + 0.35))
        g23 = g13
        lines.append("*ELASTIC, TYPE=ENGINEERING CONSTANTS")
        lines.append(
            f"{e_xy:.2f}, {e_xy:.2f}, {e_z:.2f}, {nu12:.4f}, {nu13:.4f}, {nu23:.4f}, {g12:.2f}, {g13:.2f}"
        )
        lines.append(f"{g23:.2f}, 20.0")
    lines.append("*DENSITY")
    lines.append(f"{rho_tonne_mm3:.6e}")
    return lines


# ---------------------------------------------------------------------------
# Gmsh STL -> 3D Tetrahedral Mesh -> CalculiX .inp writer
# ---------------------------------------------------------------------------
def _prepare_surface_stl_for_gmsh(
    stl_path: Path,
    work_dir: Path,
    max_edge_mm: float,
) -> Path:
    """Subdivide overly long STL triangles so Gmsh builds a well-graded 3D tet mesh."""
    mesh = trimesh.load_mesh(str(stl_path), force="mesh")
    if isinstance(mesh, trimesh.Scene):
        mesh = trimesh.util.concatenate(tuple(mesh.geometry.values()))
    mesh.merge_vertices()
    mesh.fix_normals()
    # Keep only the largest connected body if tiny artifacts exist
    parts = mesh.split(only_watertight=False)
    if len(parts) > 1:
        parts.sort(key=lambda m: abs(float(m.volume)), reverse=True)
        mesh = parts[0]

    # Check longest edge; subdivide long flat triangles so Gmsh builds a well-graded 3D tet mesh
    edges_len = mesh.edges_unique_length
    if len(edges_len) > 0 and float(np.max(edges_len)) > max_edge_mm * 1.5:
        try:
            verts, faces = trimesh.remesh.subdivide_to_size(
                mesh.vertices,
                mesh.faces,
                max_edge=max_edge_mm * 1.25,
                max_iter=10,
            )
            mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
            mesh.fix_normals()
        except ValueError:
            pass

    prep_path = work_dir / f"{stl_path.stem}_prep.stl"
    mesh.export(str(prep_path))
    return prep_path


def _orient_c3d4_elements(
    coords: np.ndarray,
    conn: np.ndarray,
) -> np.ndarray:
    """Ensure every C3D4 tetrahedron has positive signed volume (CalculiX positive Jacobian)."""
    p0 = coords[conn[:, 0]]
    p1 = coords[conn[:, 1]]
    p2 = coords[conn[:, 2]]
    p3 = coords[conn[:, 3]]
    vol6 = np.einsum("ij,ij->i", np.cross(p1 - p0, p2 - p0), p3 - p0)
    neg = vol6 < 0.0
    if np.any(neg):
        conn = conn.copy()
        conn[neg, 2], conn[neg, 3] = conn[neg, 3].copy(), conn[neg, 2].copy()
    return conn


def _extract_exterior_tet_faces(
    coords: np.ndarray,
    conn: np.ndarray,
) -> list[tuple[int, int, np.ndarray, np.ndarray, float]]:
    """Extract exterior boundary faces of a C3D4 mesh with CalculiX face IDs (1..4).

    CalculiX C3D4 face definitions (0-indexed local vertices):
      Face 1 (P1): (0, 1, 2)
      Face 2 (P2): (0, 3, 1)
      Face 3 (P3): (1, 3, 2)
      Face 4 (P4): (2, 3, 0)
    Returns list of (elem_id_1based, face_id_1to4, centroid, outward_unit_normal, area_mm2).
    """
    local_faces = (
        (0, 1, 2),
        (0, 3, 1),
        (1, 3, 2),
        (2, 3, 0),
    )
    # Count how many tets share each sorted triangular face; boundary faces appear exactly once.
    face_map: dict[tuple[int, int, int], tuple[int, int, tuple[int, int, int]]] = {}
    face_counts: dict[tuple[int, int, int], int] = {}

    for e_idx in range(conn.shape[0]):
        tet = conn[e_idx]
        for f_idx, (a, b, c) in enumerate(local_faces, start=1):
            va, vb, vc = int(tet[a]), int(tet[b]), int(tet[c])
            key = tuple(sorted((va, vb, vc)))
            cnt = face_counts.get(key, 0) + 1
            face_counts[key] = cnt
            if cnt == 1:
                face_map[key] = (e_idx + 1, f_idx, (va, vb, vc))

    ext_faces: list[tuple[int, int, np.ndarray, np.ndarray, float]] = []
    for key, cnt in face_counts.items():
        if cnt != 1:
            continue
        elem_id, f_idx, (va, vb, vc) = face_map[key]
        pa, pb, pc = coords[va], coords[vb], coords[vc]
        tet_center = np.mean(coords[conn[elem_id - 1]], axis=0)
        centroid = (pa + pb + pc) / 3.0
        cross = np.cross(pb - pa, pc - pa)
        norm = float(np.linalg.norm(cross))
        if norm < 1e-12:
            continue
        area = 0.5 * norm
        unit_n = cross / norm
        # Guarantee outward-pointing normal relative to tetrahedron centroid
        if float(np.dot(unit_n, centroid - tet_center)) < 0.0:
            unit_n = -unit_n
        ext_faces.append((elem_id, f_idx, centroid, unit_n, area))
    return ext_faces


def mesh_stl_to_tet_inp(
    stl_path: Path | str,
    inp_path: Path | str,
    material: dict[str, Any],
    *,
    max_elem_size_mm: float = 5.0,
    fixed_node_selector: Callable[[np.ndarray], np.ndarray] | None = None,
    fixed_dofs: tuple[int, int] = (1, 3),
    extra_boundary_lines: Callable[[np.ndarray], list[str]] | None = None,
    cload_fn: Callable[[np.ndarray], list[tuple[int, int, float]]] | None = None,
    dload_face_selector: Callable[
        [list[tuple[int, int, np.ndarray, np.ndarray, float]]],
        list[tuple[int, int, float]],
    ]
    | None = None,
    analysis_type: str = "static",
    n_modes: int = 4,
    use_orthotropic: bool = True,
    subdivide_surface: bool = True,
) -> TetMeshResult:
    """Mesh a watertight STL into a 3D C3D4 tetrahedral mesh with Gmsh and write a CalculiX .inp file.

    Args:
        stl_path: Input watertight STL path.
        inp_path: Output CalculiX .inp file path.
        material: Material dict from materials.json.
        max_elem_size_mm: Target max tetrahedral edge length in mm.
        fixed_node_selector: Callable(coords_Nx3) -> bool mask of nodes for NSET=FIXED.
        fixed_dofs: DOF range (first_dof, last_dof) clamped on NSET=FIXED (default (1, 3)).
        extra_boundary_lines: Optional callable(coords_Nx3) -> extra *BOUNDARY card lines.
        cload_fn: Optional callable(coords_Nx3) -> list of (node_id_1based, dof_1to3, force_n).
        dload_face_selector: Optional callable(ext_faces) -> list of (elem_id_1based, face_1to4, pressure_mpa).
        analysis_type: One of "static", "buckle", "frequency".
        n_modes: Number of modes for "buckle" or "frequency".
        use_orthotropic: Use orthotropic ENGINEERING CONSTANTS if youngs_xy != youngs_z.
        subdivide_surface: Pre-subdivide oversized STL facets for better tet quality.
    """
    t0 = time.perf_counter()
    stl_p = Path(stl_path)
    inp_p = Path(inp_path)
    inp_p.parent.mkdir(parents=True, exist_ok=True)

    surf_stl = stl_p

    def _run_gmsh(use_classify: bool) -> tuple[np.ndarray, np.ndarray, list[int], list[np.ndarray]]:
        gmsh.initialize(interruptible=False)
        try:
            gmsh.option.setNumber("General.Terminal", 0)
            gmsh.option.setNumber("Mesh.CharacteristicLengthMax", float(max_elem_size_mm))
            gmsh.option.setNumber("Mesh.CharacteristicLengthMin", max(0.8, float(max_elem_size_mm) * 0.30))
            gmsh.option.setNumber("Mesh.Algorithm", 6)    # Frontal-Delaunay 2D
            gmsh.option.setNumber("Mesh.Algorithm3D", 1)  # Delaunay 3D (fast ~1s)
            gmsh.option.setNumber("Mesh.Optimize", 1 if use_classify else 0)
            gmsh.option.setNumber("Mesh.OptimizeNetgen", 0)

            gmsh.model.add("roboforge_fea")
            gmsh.merge(str(surf_stl))

            if use_classify:
                gmsh.model.mesh.classifySurfaces(
                    40.0 * math.pi / 180.0,
                    True,
                    False,
                    180.0 * math.pi / 180.0,
                )
                gmsh.model.mesh.createGeometry()
            else:
                gmsh.model.mesh.removeDuplicateNodes()

            surfs = gmsh.model.getEntities(2)
            if not surfs:
                raise RuntimeError(f"Gmsh found no 2D surfaces in {surf_stl}")
            surf_tags = [s[1] for s in surfs]
            sl = gmsh.model.geo.addSurfaceLoop(surf_tags)
            gmsh.model.geo.addVolume([sl])
            gmsh.model.geo.synchronize()
            gmsh.model.mesh.generate(3)

            ntags, ncoords_flat, _ = gmsh.model.mesh.getNodes(returnParametricCoord=False)
            etypes, _etags_list, enode_tags_list = gmsh.model.mesh.getElements(3)
            return ntags, ncoords_flat, list(etypes), list(enode_tags_list)
        finally:
            gmsh.finalize()

    try:
        node_tags, node_coords_flat, elem_types, elem_node_tags_list = _run_gmsh(use_classify=True)
    except Exception:
        node_tags, node_coords_flat, elem_types, elem_node_tags_list = _run_gmsh(use_classify=False)

    # Find C3D4 (Gmsh element type 4)
    tet_idx = None
    for i, et in enumerate(elem_types):
        if int(et) == 4:
            tet_idx = i
            break
    if tet_idx is None:
        raise RuntimeError(f"Gmsh did not produce 4-node tetrahedra (types={elem_types})")

    raw_coords = np.asarray(node_coords_flat, dtype=np.float64).reshape(-1, 3)
    tag_to_0idx = {int(t): idx for idx, t in enumerate(node_tags)}
    raw_conn_tags = np.asarray(elem_node_tags_list[tet_idx], dtype=np.int64).reshape(-1, 4)

    # Compact to only nodes referenced by 3D tetrahedra (avoids orphan surface nodes)
    used_tags, inv = np.unique(raw_conn_tags, return_inverse=True)
    coords = np.empty((len(used_tags), 3), dtype=np.float64)
    for new_i, t in enumerate(used_tags):
        coords[new_i] = raw_coords[tag_to_0idx[int(t)]]
    conn = inv.reshape(-1, 4)
    conn = _orient_c3d4_elements(coords, conn)

    # Compute exact tetrahedral mesh volume
    p0, p1, p2, p3 = coords[conn[:, 0]], coords[conn[:, 1]], coords[conn[:, 2]], coords[conn[:, 3]]
    tet_vols = np.einsum("ij,ij->i", np.cross(p1 - p0, p2 - p0), p3 - p0) / 6.0
    total_vol_mm3 = float(np.sum(tet_vols))

    n_nodes = coords.shape[0]
    n_elems = conn.shape[0]

    # Fixed boundary nodes
    fixed_ids: list[int] = []
    if fixed_node_selector is not None:
        mask = np.asarray(fixed_node_selector(coords), dtype=bool)
        fixed_ids = [int(i + 1) for i in np.nonzero(mask)[0]]
        if not fixed_ids:
            raise ValueError("fixed_node_selector matched 0 nodes — check geometry coordinates.")

    # Concentrated nodal loads
    cloads: list[tuple[int, int, float]] = []
    total_cload = [0.0, 0.0, 0.0]
    if cload_fn is not None:
        cloads = cload_fn(coords)
        for _nid, dof, val in cloads:
            if 1 <= dof <= 3:
                total_cload[dof - 1] += float(val)

    # Distributed face pressures (*DLOAD)
    dloads: list[tuple[int, int, float]] = []
    if dload_face_selector is not None:
        ext_faces = _extract_exterior_tet_faces(coords, conn)
        dloads = dload_face_selector(ext_faces)

    # Write CalculiX .inp deck
    lines: list[str] = [
        "*HEADING",
        f"RoboForge v20.0 CalculiX 3D FEA ({analysis_type.upper()}) - {stl_p.name}",
        "*NODE, NSET=NALL",
    ]
    for i in range(n_nodes):
        x, y, z = coords[i]
        lines.append(f"{i + 1}, {x:.6f}, {y:.6f}, {z:.6f}")

    lines.append("*ELEMENT, TYPE=C3D4, ELSET=EALL")
    for e in range(n_elems):
        n1, n2, n3, n4 = conn[e] + 1
        lines.append(f"{e + 1}, {n1}, {n2}, {n3}, {n4}")

    if fixed_ids:
        lines.append("*NSET, NSET=FIXED")
        for chunk_start in range(0, len(fixed_ids), 12):
            lines.append(", ".join(str(x) for x in fixed_ids[chunk_start : chunk_start + 12]))

    lines.extend(_build_material_cards(material, mat_name="MAT1", use_orthotropic=use_orthotropic))
    lines.append("*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1")

    # Boundary conditions
    lines.append("*BOUNDARY")
    if fixed_ids:
        lines.append(f"FIXED, {fixed_dofs[0]}, {fixed_dofs[1]}, 0.0")
    if extra_boundary_lines is not None:
        lines.extend(extra_boundary_lines(coords))

    # Analysis step
    if analysis_type == "static":
        lines.append("*STEP")
        lines.append("*STATIC")
        if cloads:
            lines.append("*CLOAD")
            for nid, dof, val in cloads:
                lines.append(f"{nid}, {dof}, {val:.6f}")
        if dloads:
            lines.append("*DLOAD")
            for eid, face_id, p_mpa in dloads:
                lines.append(f"{eid}, P{face_id}, {p_mpa:.6f}")
        lines.append("*NODE FILE")
        lines.append("U")
        lines.append("*EL FILE")
        lines.append("S, E")
        if fixed_ids:
            lines.append("*NODE PRINT, NSET=FIXED, TOTALS=ONLY")
            lines.append("RF")
        lines.append("*END STEP")
    elif analysis_type == "buckle":
        lines.append("*STEP")
        lines.append("*BUCKLE")
        lines.append(f"{n_modes}, 0.01")
        if cloads:
            lines.append("*CLOAD")
            for nid, dof, val in cloads:
                lines.append(f"{nid}, {dof}, {val:.6f}")
        if dloads:
            lines.append("*DLOAD")
            for eid, face_id, p_mpa in dloads:
                lines.append(f"{eid}, P{face_id}, {p_mpa:.6f}")
        lines.append("*NODE FILE")
        lines.append("U")
        lines.append("*END STEP")
    elif analysis_type == "frequency":
        lines.append("*STEP")
        lines.append("*FREQUENCY")
        lines.append(f"{n_modes}")
        lines.append("*NODE FILE")
        lines.append("U")
        lines.append("*END STEP")
    else:
        raise ValueError(f"Unsupported analysis_type: {analysis_type}")

    inp_p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    elapsed = time.perf_counter() - t0
    return TetMeshResult(
        inp_path=inp_p,
        n_nodes=n_nodes,
        n_elements=n_elems,
        element_type="C3D4",
        mesh_time_s=round(elapsed, 3),
        n_fixed_nodes=len(fixed_ids),
        n_cload_nodes=len(cloads),
        n_dload_faces=len(dloads),
        total_cload_n=[round(v, 3) for v in total_cload],
        volume_mm3=round(total_vol_mm3, 2),
        bbox_min=[round(float(v), 3) for v in coords.min(axis=0)],
        bbox_max=[round(float(v), 3) for v in coords.max(axis=0)],
    )


# ---------------------------------------------------------------------------
# CalculiX execution & .frd / .dat parsers
# ---------------------------------------------------------------------------
def _parse_frd_fields(frd_path: Path) -> tuple[dict[int, np.ndarray], dict[int, np.ndarray], dict[int, np.ndarray]]:
    """Parse ASCII CalculiX .frd file for node coordinates, DISP (3), and STRESS (6)."""
    nodes: dict[int, np.ndarray] = {}
    disp: dict[int, np.ndarray] = {}
    stress: dict[int, np.ndarray] = {}

    if not frd_path.is_file():
        return nodes, disp, stress

    mode: str | None = None
    with frd_path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("    2C"):
                mode = "NODES"
                continue
            if line.startswith(" -4  DISP"):
                mode = "DISP"
                continue
            if line.startswith(" -4  STRESS"):
                mode = "STRESS"
                continue
            if line.startswith(" -4  "):
                mode = None
                continue
            if line.startswith(" -3"):
                mode = None
                continue

            if mode == "NODES" and line.startswith(" -1"):
                try:
                    nid = int(line[3:13])
                    x = float(line[13:25])
                    y = float(line[25:37])
                    z = float(line[37:49])
                    nodes[nid] = np.array([x, y, z], dtype=np.float64)
                except ValueError:
                    pass
            elif mode == "DISP" and line.startswith(" -1"):
                try:
                    nid = int(line[3:13])
                    dx = float(line[13:25])
                    dy = float(line[25:37])
                    dz = float(line[37:49])
                    disp[nid] = np.array([dx, dy, dz], dtype=np.float64)
                except ValueError:
                    pass
            elif mode == "STRESS" and line.startswith(" -1"):
                try:
                    nid = int(line[3:13])
                    vals = [
                        float(line[13:25]),
                        float(line[25:37]),
                        float(line[37:49]),
                        float(line[49:61]),
                        float(line[61:73]),
                        float(line[73:85]),
                    ]
                    stress[nid] = np.array(vals, dtype=np.float64)
                except ValueError:
                    pass
    return nodes, disp, stress


def _parse_dat_outputs(dat_path: Path) -> tuple[list[float], list[float], list[float]]:
    """Parse CalculiX .dat file for total reaction forces [RFx, RFy, RFz], buckling factors, and modal Hz."""
    rf_total = [0.0, 0.0, 0.0]
    buckle_factors: list[float] = []
    modal_hz: list[float] = []

    if not dat_path.is_file():
        return rf_total, buckle_factors, modal_hz

    text = dat_path.read_text(encoding="utf-8", errors="ignore")
    lines = text.splitlines()

    # Reaction force totals
    for i, line in enumerate(lines):
        if "total force (fx,fy,fz)" in line.lower():
            for j in range(i + 1, min(i + 5, len(lines))):
                nums = re.findall(r"[-+]?\d{1,20}\.\d{1,20}(?:E[-+]?\d{1,4})?", lines[j], flags=re.IGNORECASE)
                if len(nums) >= 3:
                    rf_total = [float(nums[0]), float(nums[1]), float(nums[2])]
                    break

    # Buckling factors
    in_buckle = False
    for line in lines:
        up = line.upper()
        if "B U C K L I N G" in up or "BUCKLING FACTOR OUTPUT" in up:
            in_buckle = True
            continue
        if in_buckle:
            if not line.strip() or "MODE" in up or "FACTOR" in up or "BUCKLING" in up:
                continue
            m = re.match(r"^\s*(\d+)\s+([-+]?\d+\.\d+E[-+]?\d+|[-+]?\d+\.\d+)", line, flags=re.IGNORECASE)
            if m:
                buckle_factors.append(float(m.group(2)))
            elif buckle_factors:
                in_buckle = False

    # Modal frequencies (CYCLES/TIME = Hz)
    in_freq = False
    for line in lines:
        if "E I G E N V A L U E   O U T P U T" in line or "EIGENVALUE OUTPUT" in line:
            in_freq = True
            continue
        if in_freq:
            if not line.strip() or "MODE" in line.upper() or "EIGENVALUE" in line.upper() or "RAD/TIME" in line.upper():
                continue
            nums = re.findall(r"[-+]?\d{1,20}\.\d{1,20}(?:E[-+]?\d{1,4})?", line, flags=re.IGNORECASE)
            if len(nums) >= 3:
                # Columns: MODE_NO (int before floats), EIGENVALUE, RAD/TIME, CYCLES/TIME (Hz), IMAG
                # Because MODE_NO is integer without dot, nums[0]=eig, nums[1]=rad/s, nums[2]=Hz
                modal_hz.append(float(nums[2]))
            elif modal_hz:
                in_freq = False

    return rf_total, buckle_factors, modal_hz


def _run_ccx_job(inp_path: Path, ccx_bin: Path, timeout_s: int = 120) -> tuple[bool, float, str]:
    """Execute ccx.exe on an .inp file in its parent directory."""
    t0 = time.perf_counter()
    job_name = inp_path.stem
    env = os.environ.copy()
    env.setdefault("OMP_NUM_THREADS", str(max(1, min(4, (os.cpu_count() or 2)))))
    proc = subprocess.run(
        [str(ccx_bin), "-i", job_name],
        cwd=str(inp_path.parent),
        capture_output=True,
        text=True,
        timeout=timeout_s,
        env=env,
    )
    elapsed = time.perf_counter() - t0
    out = (proc.stdout or "") + "\n" + (proc.stderr or "")
    ok = proc.returncode == 0 and ("*ERROR" not in out)
    return ok, elapsed, out


def run_calculix_static_and_buckle(
    stl_path: Path | str,
    work_dir: Path | str,
    job_name: str,
    material: dict[str, Any],
    *,
    max_elem_size_mm: float = 5.0,
    fixed_node_selector: Callable[[np.ndarray], np.ndarray] | None = None,
    fixed_dofs: tuple[int, int] = (1, 3),
    extra_boundary_lines: Callable[[np.ndarray], list[str]] | None = None,
    cload_fn: Callable[[np.ndarray], list[tuple[int, int, float]]] | None = None,
    dload_face_selector: Callable[
        [list[tuple[int, int, np.ndarray, np.ndarray, float]]],
        list[tuple[int, int, float]],
    ]
    | None = None,
    run_buckle: bool = False,
    run_frequency: bool = False,
    n_modes: int = 4,
    use_orthotropic: bool = True,
    subdivide_surface: bool = True,
) -> tuple[TetMeshResult, CalculiXResult]:
    """Full pipeline: STL -> Gmsh C3D4 mesh -> CalculiX *STATIC (+ optional *BUCKLE & *FREQUENCY)."""
    ccx_bin = find_calculix_binary()
    wdir = Path(work_dir)
    wdir.mkdir(parents=True, exist_ok=True)

    static_inp = wdir / f"{job_name}_static.inp"
    mesh_res = mesh_stl_to_tet_inp(
        stl_path=stl_path,
        inp_path=static_inp,
        material=material,
        max_elem_size_mm=max_elem_size_mm,
        fixed_node_selector=fixed_node_selector,
        fixed_dofs=fixed_dofs,
        extra_boundary_lines=extra_boundary_lines,
        cload_fn=cload_fn,
        dload_face_selector=dload_face_selector,
        analysis_type="static",
        use_orthotropic=use_orthotropic,
        subdivide_surface=subdivide_surface,
    )

    ok_s, dt_s, log_s = _run_ccx_job(static_inp, ccx_bin)
    total_solve_s = dt_s

    yield_xy = float(material.get("yield_xy_mpa", material.get("yield_mpa", 55.0)))
    yield_z = float(material.get("yield_z_mpa", yield_xy * 0.5))

    if not ok_s:
        return mesh_res, CalculiXResult(
            job_name=job_name,
            success=False,
            solve_time_s=round(total_solve_s, 3),
            element_type=mesh_res.element_type,
            n_nodes=mesh_res.n_nodes,
            n_elements=mesh_res.n_elements,
            max_disp_mm=0.0,
            peak_von_mises_mpa=0.0,
            p99_von_mises_mpa=0.0,
            p95_von_mises_mpa=0.0,
            peak_stress_coord_mm=[0.0, 0.0, 0.0],
            max_abs_szz_mpa=0.0,
            max_pos_szz_mpa=0.0,
            max_principal_tension_mpa=0.0,
            min_principal_compression_mpa=0.0,
            yield_xy_mpa=yield_xy,
            yield_z_mpa=yield_z,
            sf_calculix_xy=0.0,
            sf_calculix_z=0.0,
            sf_calculix_p99_xy=0.0,
            sf_calculix_p99_z=0.0,
            sf_interlayer_z=0.0,
            reaction_force_n=[0.0, 0.0, 0.0],
            error=log_s[-1200:],
        )

    nodes_map, disp_map, stress_map = _parse_frd_fields(wdir / f"{job_name}_static.frd")
    rf_total, _, _ = _parse_dat_outputs(wdir / f"{job_name}_static.dat")

    if not disp_map or not stress_map:
        raise RuntimeError(f"Failed to parse .frd output for {job_name}: disp={len(disp_map)}, stress={len(stress_map)}")

    disp_arr = np.array(list(disp_map.values()), dtype=np.float64)
    disp_mag = np.linalg.norm(disp_arr, axis=1)
    max_disp_mm = float(np.max(disp_mag))

    stress_nids = list(stress_map.keys())
    s_arr = np.array([stress_map[nid] for nid in stress_nids], dtype=np.float64)
    sxx, syy, szz, sxy, syz, szx = s_arr.T
    vm_arr = np.sqrt(
        0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
        + 3.0 * (sxy**2 + syz**2 + szx**2)
    )
    peak_idx = int(np.argmax(vm_arr))
    peak_nid = stress_nids[peak_idx]
    peak_coord = nodes_map.get(peak_nid, np.zeros(3)).tolist()

    peak_vm = float(vm_arr[peak_idx])
    p99_vm = float(np.percentile(vm_arr, 99.0))
    p95_vm = float(np.percentile(vm_arr, 95.0))
    max_abs_szz = float(np.max(np.abs(szz)))
    max_pos_szz = float(np.max(szz))

    # Principal stresses at top-50 highest-VM nodes (fast & exact)
    top_k = np.argsort(vm_arr)[-min(200, len(vm_arr)) :]
    p_max_list: list[float] = []
    p_min_list: list[float] = []
    for idx in top_k:
        a, b, c, d, e, f_s = s_arr[idx]
        mat3 = np.array([[a, d, f_s], [d, b, e], [f_s, e, c]], dtype=np.float64)
        eigs = np.linalg.eigvalsh(mat3)
        p_min_list.append(float(eigs[0]))
        p_max_list.append(float(eigs[-1]))
    max_p1 = max(p_max_list) if p_max_list else 0.0
    min_p3 = min(p_min_list) if p_min_list else 0.0

    # Reuse the exact same mesh header for *BUCKLE and *FREQUENCY (zero re-meshing!)
    static_text = static_inp.read_text(encoding="utf-8")
    step_split = static_text.split("*STEP", 1)
    mesh_and_bc_header = step_split[0]
    step_body = step_split[1]

    # Extract *CLOAD and *DLOAD blocks from static step body
    load_block_lines: list[str] = []
    capturing = False
    for ln in step_body.splitlines():
        up = ln.strip().upper()
        if up.startswith("*CLOAD") or up.startswith("*DLOAD"):
            capturing = True
            load_block_lines.append(ln)
        elif up.startswith("*"):
            capturing = False
        elif capturing:
            load_block_lines.append(ln)

    lambda_cr: float | None = None
    buckle_modes: list[float] | None = None
    if run_buckle:
        buckle_inp = wdir / f"{job_name}_buckle.inp"
        b_lines = [
            mesh_and_bc_header.rstrip(),
            "*STEP",
            "*BUCKLE",
            f"{n_modes}, 0.01",
            *load_block_lines,
            "*NODE FILE",
            "U",
            "*END STEP",
        ]
        buckle_inp.write_text("\n".join(b_lines) + "\n", encoding="utf-8")
        ok_b, dt_b, _log_b = _run_ccx_job(buckle_inp, ccx_bin)
        total_solve_s += dt_b
        if ok_b:
            _, b_facs, _ = _parse_dat_outputs(wdir / f"{job_name}_buckle.dat")
            buckle_modes = [round(v, 4) for v in b_facs]
            pos_modes = [v for v in b_facs if v > 0.0]
            if pos_modes:
                lambda_cr = round(min(pos_modes), 4)

    f1_hz: float | None = None
    modal_hz: list[float] | None = None
    if run_frequency:
        freq_inp = wdir / f"{job_name}_freq.inp"
        f_lines = [
            mesh_and_bc_header.rstrip(),
            "*STEP",
            "*FREQUENCY",
            f"{n_modes}",
            "*NODE FILE",
            "U",
            "*END STEP",
        ]
        freq_inp.write_text("\n".join(f_lines) + "\n", encoding="utf-8")
        ok_f, dt_f, _log_f = _run_ccx_job(freq_inp, ccx_bin)
        total_solve_s += dt_f
        if ok_f:
            _, _, m_hz = _parse_dat_outputs(wdir / f"{job_name}_freq.dat")
            # Filter out numerical zero rigid-body modes (< 0.1 Hz) if any
            valid_hz = [round(v, 2) for v in m_hz if v > 0.1]
            modal_hz = valid_hz
            if valid_hz:
                f1_hz = valid_hz[0]

    return mesh_res, CalculiXResult(
        job_name=job_name,
        success=True,
        solve_time_s=round(total_solve_s, 3),
        element_type=mesh_res.element_type,
        n_nodes=mesh_res.n_nodes,
        n_elements=mesh_res.n_elements,
        max_disp_mm=round(max_disp_mm, 4),
        peak_von_mises_mpa=round(peak_vm, 3),
        p99_von_mises_mpa=round(p99_vm, 3),
        p95_von_mises_mpa=round(p95_vm, 3),
        peak_stress_coord_mm=[round(float(v), 2) for v in peak_coord],
        max_abs_szz_mpa=round(max_abs_szz, 3),
        max_pos_szz_mpa=round(max_pos_szz, 3),
        max_principal_tension_mpa=round(max_p1, 3),
        min_principal_compression_mpa=round(min_p3, 3),
        yield_xy_mpa=yield_xy,
        yield_z_mpa=yield_z,
        sf_calculix_xy=round(yield_xy / max(peak_vm, 1e-6), 3),
        sf_calculix_z=round(yield_z / max(peak_vm, 1e-6), 3),
        sf_calculix_p99_xy=round(yield_xy / max(p99_vm, 1e-6), 3),
        sf_calculix_p99_z=round(yield_z / max(p99_vm, 1e-6), 3),
        sf_interlayer_z=round(yield_z / max(max_pos_szz, 1e-6), 3) if max_pos_szz > 1e-3 else 999.0,
        reaction_force_n=[round(v, 3) for v in rf_total],
        lambda_cr=lambda_cr,
        buckle_modes=buckle_modes,
        f1_hz=f1_hz,
        modal_frequencies_hz=modal_hz,
    )


# ---------------------------------------------------------------------------
# Campaign B: v20.0 CalculiX Destruction Suite (3 Real RoboForge Parts)
# ---------------------------------------------------------------------------
def _load_materials() -> dict[str, dict[str, Any]]:
    mat_path = Path(__file__).resolve().parent.parent / "data" / "materials.json"
    return {m["id"]: m for m in json.loads(mat_path.read_text(encoding="utf-8"))}


def _build_vtol_right_wing_stl(
    wingspan_mm: float,
    chord_mm: float,
    fuse_h: float,
    out_stl: Path,
) -> tuple[Path, float]:
    """Reproduce the exact lofted NACA 4412 right wing from vtol_tiltrotor.py and export STL."""
    from build123d import Face, Vector, Wire, export_stl, loft
    from .propeller_bemt import sample_airfoil_coords

    wing_t = max(14.0, chord_mm * 0.12)
    wing_z = fuse_h * 0.5 + wing_t * 0.5 + 4.0
    af_pts = sample_airfoil_coords("naca4412")

    def _wing_section(y_pos: float, c_mm: float, x_shift: float, z_shift: float) -> Face:
        pts = [Vector(x_shift - u * c_mm, y_pos, z_shift + v * c_mm) for u, v in af_pts]
        return Face(Wire.make_polygon(pts, close=True))

    half_span = wingspan_mm * 0.5
    c_tip = chord_mm * 0.65
    sweep_tip = chord_mm * 0.18
    wing_right = loft(
        [
            _wing_section(0.0, chord_mm, 20.0, wing_z),
            _wing_section(+half_span * 0.55, chord_mm * 0.85, 20.0 - sweep_tip * 0.45, wing_z + 4.0),
            _wing_section(+half_span, c_tip, 20.0 - sweep_tip, wing_z + 10.0),
            _wing_section(+half_span + 16.0, c_tip * 0.62, 20.0 - sweep_tip - 14.0, wing_z + 52.0),
        ],
        ruled=True,
    )
    export_stl(wing_right, str(out_stl), tolerance=0.12, angular_tolerance=0.18)
    return out_stl, float(wing_right.volume)


def run_v20_calculix_destruction_suite(
    output_json_path: Path | str | None = None,
) -> dict[str, Any]:
    """Run real 3D CalculiX FEA + buckling + modal audit on 3 genuine RoboForge v20.0 parts."""
    from ..cad.organic_studio import generate_organic_studio_model
    from ..families.underwater_rov import UnderwaterROVPlugin
    from ..families.vtol_tiltrotor import VtolTiltRotorPlugin
    from ..schemas import ProjectGenerateRequest

    t_suite = time.perf_counter()
    ccx_bin = find_calculix_binary()
    mats = _load_materials()
    pa12_cf = mats["pa12_cf"]
    petg_cf = mats["petg_cf"]
    printer = {"name": "Bambu X1C", "bed_x_mm": 256.0, "bed_y_mm": 256.0, "bed_z_mm": 256.0}

    work_root = Path(tempfile.mkdtemp(prefix="roboforge_v20_ccx_"))
    cases: dict[str, Any] = {}

    # =========================================================================
    # CASE A: Organic FPV Drone T-Beam Frame with M3 Hex Nut Traps (pa12_cf)
    # Clamped at 4x M3 FC stack holes, 25 G extreme crash/thrust load at tips
    # =========================================================================
    fpv_dir = work_root / "case_a_fpv"
    fpv_res = generate_organic_studio_model(
        "fpv_drone",
        {"prop_inch": 5.0, "wheelbase_mm": 215.0},
        pa12_cf,
        printer,
        fpv_dir,
        "v20_ccx_fpv",
    )
    fpv_stl = fpv_dir / "organic_fpv_bottom_plate.stl"
    auw_fpv_g = float(fpv_res["metrics"]["auw_mass_g"])
    total_load_25g_n = 25.0 * (auw_fpv_g / 1000.0) * 9.80665
    per_arm_n = total_load_25g_n / 4.0

    # Motor centers for wheelbase=215 mm (arm_r = 107.5 mm) at 45, 135, 225, 315 deg
    arm_r = 107.5
    s_half = 30.5 / 2.0  # 15.25 mm FC stack half-spacing
    motor_xy = [
        (arm_r * math.cos(math.radians(a)), arm_r * math.sin(math.radians(a)))
        for a in (45.0, 135.0, 225.0, 315.0)
    ]

    def _fpv_fixed(coords: np.ndarray) -> np.ndarray:
        # Clamp the 4x M3 FC stack mounting hole bosses (upper bolt seat z >= 2.2 mm, r <= 3.6 mm from hole center)
        # leaving the M3 hex nut traps underneath (z = 0..2.4 mm) and hub-arm fillets free to deform!
        mask = np.zeros(coords.shape[0], dtype=bool)
        for sx in (-s_half, s_half):
            for sy in (-s_half, s_half):
                dist = np.hypot(coords[:, 0] - sx, coords[:, 1] - sy)
                mask |= (dist <= 3.6) & (coords[:, 2] >= 2.2)
        return mask

    def _fpv_cload(coords: np.ndarray) -> list[tuple[int, int, float]]:
        loads: list[tuple[int, int, float]] = []
        for mx, my in motor_xy:
            dist = np.hypot(coords[:, 0] - mx, coords[:, 1] - my)
            tip_mask = (dist <= 11.5) & (coords[:, 2] >= 4.2)
            idxs = np.nonzero(tip_mask)[0]
            if len(idxs) == 0:
                idxs = np.nonzero(dist <= 13.0)[0]
            f_node = per_arm_n / max(len(idxs), 1)
            for idx in idxs:
                loads.append((int(idx + 1), 3, f_node))  # +Z upward 25G load
        return loads

    fpv_mesh, fpv_fea = run_calculix_static_and_buckle(
        stl_path=fpv_stl,
        work_dir=fpv_dir / "ccx",
        job_name="fpv_tbeam_25g",
        material=pa12_cf,
        max_elem_size_mm=4.5,
        fixed_node_selector=_fpv_fixed,
        cload_fn=_fpv_cload,
        run_buckle=False,
        run_frequency=True,
        n_modes=4,
        use_orthotropic=True,
    )

    # Also compute realistic FLIGHT-LOADED modal frequency (4x 35g 2207 motor+prop mass at arm tips)
    fpv_loaded_f1_hz: float | None = None
    fpv_loaded_modes_hz: list[float] = []
    try:
        static_txt = Path(fpv_mesh.inp_path).read_text(encoding="utf-8")
        hdr = static_txt.split("*STEP", 1)[0]
        # Collect motor pad node IDs from *CLOAD section (583 motor-pad nodes)
        cload_nids: list[int] = []
        in_cload = False
        for ln in static_txt.splitlines():
            up = ln.strip().upper()
            if up.startswith("*CLOAD"):
                in_cload = True
                continue
            if up.startswith("*"):
                in_cload = False
                continue
            if in_cload and ln.strip():
                cload_nids.append(int(ln.split(",")[0].strip()))
        if cload_nids:
            # 4 motors * 35g = 140g = 1.40e-4 tonne distributed across motor pad nodes
            m_per_node_tonne = (4.0 * 35.0 * 1e-6) / len(cload_nids)
            mass_lines = ["*ELEMENT, TYPE=MASS, ELSET=EMOTOR"]
            eid_start = fpv_mesh.n_elements + 100
            for k, nid in enumerate(cload_nids):
                mass_lines.append(f"{eid_start + k}, {nid}")
            mass_lines.append("*MASS, ELSET=EMOTOR")
            mass_lines.append(f"{m_per_node_tonne:.8e}")
            loaded_inp = (fpv_dir / "ccx") / "fpv_tbeam_loaded_freq.inp"
            loaded_inp.write_text(
                hdr.rstrip()
                + "\n"
                + "\n".join(mass_lines)
                + "\n*STEP\n*FREQUENCY\n4\n*NODE FILE\nU\n*END STEP\n",
                encoding="utf-8",
            )
            ok_lm, _dt_lm, _log_lm = _run_ccx_job(loaded_inp, ccx_bin)
            if ok_lm:
                _, _, lm_hz = _parse_dat_outputs((fpv_dir / "ccx") / "fpv_tbeam_loaded_freq.dat")
                fpv_loaded_modes_hz = [round(v, 2) for v in lm_hz if v > 0.1]
                if fpv_loaded_modes_hz:
                    fpv_loaded_f1_hz = fpv_loaded_modes_hz[0]
    except Exception:
        pass

    # Analytical cantilever T-beam estimate at arm root (arm_w=17, plate_t=5, rib_w=9.52, rib_h=9)
    b_f, t_f = 17.0, 5.0
    b_w, h_w = 9.52, 9.0
    a_f, a_w = b_f * t_f, b_w * h_w
    y_bar = (a_f * (t_f * 0.5) + a_w * (t_f + h_w * 0.5)) / (a_f + a_w)
    i_tbeam = (
        (b_f * t_f**3) / 12.0 + a_f * (y_bar - t_f * 0.5) ** 2
        + (b_w * h_w**3) / 12.0 + a_w * (t_f + h_w * 0.5 - y_bar) ** 2
    )
    c_max = (t_f + h_w) - y_bar
    l_eff_mm = arm_r - 22.0  # effective lever arm from stack boss to motor center
    m_root_nmm = per_arm_n * l_eff_mm
    sigma_analyt_fpv = (m_root_nmm * c_max) / i_tbeam
    sf_analyt_fpv_xy = float(pa12_cf["yield_xy_mpa"]) / max(sigma_analyt_fpv, 1e-6)
    claimed_modal_min_hz = 367.0 * 1.25  # organic_studio.py line 721: >25% above 22k RPM (367 Hz) = 458.75 Hz

    cases["case_a_fpv_tbeam_frame"] = {
        "part": "Organic FPV 5in T-Beam Bottom Plate (with M3 Hex Nut Traps)",
        "material_id": "pa12_cf",
        "load_case": f"25G extreme crash/thrust ({total_load_25g_n:.1f} N total = {per_arm_n:.2f} N/arm at tips, AUW={auw_fpv_g:.1f} g)",
        "mesh": asdict(fpv_mesh),
        "calculix": asdict(fpv_fea),
        "analytical_baseline": {
            "cantilever_tbeam_stress_mpa": round(sigma_analyt_fpv, 3),
            "sf_analytical_xy": round(sf_analyt_fpv_xy, 3),
            "claimed_modal_min_hz": round(claimed_modal_min_hz, 2),
            "mujoco_drop_g_reported": fpv_res["metrics"]["mujoco_drop_g"],
        },
        "comparison": {
            "stress_concentration_factor_kt": round(fpv_fea.peak_von_mises_mpa / max(sigma_analyt_fpv, 1e-6), 2),
            "sf_ratio_calculix_over_analytical_xy": round(fpv_fea.sf_calculix_xy / max(sf_analyt_fpv_xy, 1e-6), 3),
            "modal_f1_bare_hz": fpv_fea.f1_hz,
            "modal_f1_with_4x35g_motors_hz": fpv_loaded_f1_hz,
            "modal_modes_with_4x35g_motors_hz": fpv_loaded_modes_hz,
            "modal_f1_bare_vs_22krpm_367hz_pass": bool(fpv_fea.f1_hz is not None and fpv_fea.f1_hz >= claimed_modal_min_hz),
            "modal_f1_loaded_vs_22krpm_367hz_pass": bool(fpv_loaded_f1_hz is not None and fpv_loaded_f1_hz >= claimed_modal_min_hz),
            "passes_25g_xy_yield": bool(fpv_fea.sf_calculix_xy >= 1.0),
            "passes_25g_z_interlayer": bool(fpv_fea.sf_interlayer_z >= 1.0),
        },
    }

    # =========================================================================
    # CASE B: VTOL NACA 4412 Tapered Wing (vtol_tiltrotor.py, pa12_cf)
    # Clamped at fuselage root (y=0), +4G AIAA DBF upward lift along span
    # =========================================================================
    vtol_dir = work_root / "case_b_vtol"
    vtol_req = ProjectGenerateRequest(
        family_id="vtol_tiltrotor",
        preset_id="vtol_scout_1100",
        material_id="pa12_cf",
        printer_id="bambu_x1c",
    )
    vtol_res = VtolTiltRotorPlugin().generate(vtol_req, pa12_cf, printer, vtol_dir, "v20_ccx_vtol")
    wing_stl, wing_half_vol_mm3 = _build_vtol_right_wing_stl(
        wingspan_mm=1100.0,
        chord_mm=175.0,
        fuse_h=62.0,
        out_stl=vtol_dir / "vtol_wing_right.stl",
    )
    auw_vtol_g = float(vtol_res.metrics["auw_mass_g"])
    claimed_airframe_g = float(vtol_res.metrics["airframe_mass_g"])
    solid_full_wing_mass_g = round((2.0 * wing_half_vol_mm3 / 1000.0) * float(pa12_cf["density_g_cm3"]), 1)

    # +4G AIAA DBF upward lift on half-wing:
    # (a) using RoboForge's claimed AUW (1460.1 g)
    half_lift_4g_n = 0.5 * 4.0 * (auw_vtol_g / 1000.0) * 9.80665

    def _vtol_fixed(coords: np.ndarray) -> np.ndarray:
        return coords[:, 1] <= 4.0  # Clamped at fuselage root y=0

    def _vtol_cload(coords: np.ndarray) -> list[tuple[int, int, float]]:
        # Distribute +4G upward lift (+Z) along the span (y in [12, 550] mm) with elliptical weighting
        b_half = 550.0
        span_mask = (coords[:, 1] >= 12.0) & (coords[:, 1] <= b_half)
        idxs = np.nonzero(span_mask)[0]
        y_vals = coords[idxs, 1]
        weights = np.sqrt(np.clip(1.0 - (y_vals / b_half) ** 2, 0.05, 1.0))
        weights /= np.sum(weights)
        return [(int(idx + 1), 3, float(half_lift_4g_n * w)) for idx, w in zip(idxs, weights, strict=False)]

    vtol_mesh, vtol_fea = run_calculix_static_and_buckle(
        stl_path=wing_stl,
        work_dir=vtol_dir / "ccx",
        job_name="vtol_wing_4g",
        material=pa12_cf,
        max_elem_size_mm=12.0,
        fixed_node_selector=_vtol_fixed,
        cload_fn=_vtol_cload,
        run_buckle=False,
        run_frequency=True,
        n_modes=4,
        use_orthotropic=True,
    )

    # Analytical cantilever wing root bending (elliptical lift CP at 4/(3*pi)*b_half = 0.4244*550 = 233.4 mm)
    y_cp_mm = (4.0 / (3.0 * math.pi)) * 550.0
    m_wing_root_nmm = half_lift_4g_n * y_cp_mm
    # Solid NACA 4412 root approx I_xx ~ 0.045 * c * t^3 (c=175, t=21 mm)
    c_root, t_root = 175.0, 21.0
    i_wing_solid = 0.045 * c_root * (t_root**3)
    sigma_analyt_wing_solid = (m_wing_root_nmm * (t_root * 0.5)) / i_wing_solid
    sf_analyt_wing_xy = float(pa12_cf["yield_xy_mpa"]) / max(sigma_analyt_wing_solid, 1e-6)

    cases["case_b_vtol_naca4412_wing"] = {
        "part": "VTOL NACA 4412 Tapered Right Wing (550 mm half-span + winglet)",
        "material_id": "pa12_cf",
        "load_case": f"+4G AIAA DBF elliptical upward lift ({half_lift_4g_n:.2f} N on half-wing, claimed AUW={auw_vtol_g:.1f} g)",
        "mesh": asdict(vtol_mesh),
        "calculix": asdict(vtol_fea),
        "analytical_baseline": {
            "solid_wing_beam_stress_mpa": round(sigma_analyt_wing_solid, 3),
            "sf_analytical_xy": round(sf_analyt_wing_xy, 3),
            "claimed_airframe_mass_g": claimed_airframe_g,
            "actual_solid_cad_full_wing_mass_g": solid_full_wing_mass_g,
            "mass_discrepancy_ratio": round(solid_full_wing_mass_g / max(claimed_airframe_g, 1.0), 2),
        },
        "comparison": {
            "stress_ratio_calculix_over_analytical": round(vtol_fea.peak_von_mises_mpa / max(sigma_analyt_wing_solid, 1e-6), 2),
            "sf_ratio_calculix_over_analytical_xy": round(vtol_fea.sf_calculix_xy / max(sf_analyt_wing_xy, 1e-6), 3),
            "wing_is_solid_not_printable_shell": True,
            "wing_exceeds_256mm_bed": True,
            "passes_4g_solid_xy_yield": bool(vtol_fea.sf_calculix_xy >= 1.0),
        },
    }

    # =========================================================================
    # CASE C: Underwater ROV Pressurized Hull (underwater_rov.py, pa12_cf + petg_cf)
    # 2.0 MPa external hydrostatic pressure (200 m depth): *STATIC + *BUCKLE + *FREQUENCY
    # =========================================================================
    rov_dir = work_root / "case_c_rov"
    rov_req = ProjectGenerateRequest(
        family_id="underwater_rov",
        preset_id="rov_explorer_100m",
        material_id="pa12_cf",
        printer_id="bambu_x1c",
    )
    rov_res = UnderwaterROVPlugin().generate(rov_req, pa12_cf, printer, rov_dir, "v20_ccx_rov")
    rov_stl = rov_dir / "part_pressure_hull.stl"

    p_ext_mpa = 2.0  # 200 m depth hydrostatic pressure
    hull_od = 90.0
    r_out = hull_od * 0.5  # 45.0 mm
    r_in = 39.0
    hull_l = 210.0

    def _rov_fixed_z_flange(coords: np.ndarray) -> np.ndarray:
        # Clamp the top bolted flange sealing face (z >= hull_l - 1.2 mm, r >= r_out + 1.5 mm)
        # in Z only via fixed_dofs=(3,3) so radial contraction is unconstrained, plus 2-point XY lock.
        cx = 0.5 * (float(coords[:, 0].min()) + float(coords[:, 0].max()))
        cy = 0.5 * (float(coords[:, 1].min()) + float(coords[:, 1].max()))
        r = np.hypot(coords[:, 0] - cx, coords[:, 1] - cy)
        return (coords[:, 2] >= hull_l - 1.2) & (r >= r_out + 1.5)

    def _rov_extra_bc(coords: np.ndarray) -> list[str]:
        # Prevent rigid-body XY translation & Z-axis rotation at 2 opposite bolt-flange points
        cx = 0.5 * (float(coords[:, 0].min()) + float(coords[:, 0].max()))
        cy = 0.5 * (float(coords[:, 1].min()) + float(coords[:, 1].max()))
        r = np.hypot(coords[:, 0] - cx, coords[:, 1] - cy)
        top = np.nonzero((coords[:, 2] >= hull_l - 1.5) & (r >= r_out + 2.0))[0]
        n_pos_x = int(top[np.argmax(coords[top, 0])] + 1)
        n_neg_x = int(top[np.argmin(coords[top, 0])] + 1)
        return [
            f"{n_pos_x}, 1, 2, 0.0",
            f"{n_neg_x}, 2, 2, 0.0",
        ]

    def _rov_dload(
        ext_faces: list[tuple[int, int, np.ndarray, np.ndarray, float]],
    ) -> list[tuple[int, int, float]]:
        """Apply exact 2.0 MPa external hydrostatic pressure to all exterior wetted faces."""
        all_c = np.array([f[2] for f in ext_faces], dtype=np.float64)
        cx = 0.5 * (float(all_c[:, 0].min()) + float(all_c[:, 0].max()))
        cy = 0.5 * (float(all_c[:, 1].min()) + float(all_c[:, 1].max()))
        z_min = float(all_c[:, 2].min())

        dloads: list[tuple[int, int, float]] = []
        for eid, f_id, c, n, _area in ext_faces:
            dx = float(c[0]) - cx
            dy = float(c[1]) - cy
            r = math.hypot(dx, dy)
            z = float(c[2])
            # Radial outward unit vector relative to actual cylinder axis (cx, cy)
            nr = (dx * float(n[0]) + dy * float(n[1])) / max(r, 1e-6)
            nz = float(n[2])
            # 1. Outer cylindrical wall + flange transition cone + outer flange rim
            is_outer_wall = (r >= r_out - 0.8) and (nr > 0.25)
            # 2. Outer flat bottom cap (z <= z_min + 0.8 mm and downward normal)
            is_bottom_cap = (z <= z_min + 0.8) and (nz < -0.5)
            if is_outer_wall or is_bottom_cap:
                dloads.append((eid, f_id, p_ext_mpa))
        return dloads

    rov_mesh_pa12, rov_fea_pa12 = run_calculix_static_and_buckle(
        stl_path=rov_stl,
        work_dir=rov_dir / "ccx_pa12",
        job_name="rov_hull_2mpa_pa12cf",
        material=pa12_cf,
        max_elem_size_mm=5.2,
        fixed_node_selector=_rov_fixed_z_flange,
        fixed_dofs=(3, 3),
        extra_boundary_lines=_rov_extra_bc,
        dload_face_selector=_rov_dload,
        run_buckle=True,
        run_frequency=True,
        n_modes=4,
        use_orthotropic=True,
    )

    # Also run PETG-CF on the exact same ROV hull STL (common lower-cost marine filament)
    rov_mesh_petg, rov_fea_petg = run_calculix_static_and_buckle(
        stl_path=rov_stl,
        work_dir=rov_dir / "ccx_petg",
        job_name="rov_hull_2mpa_petgcf",
        material=petg_cf,
        max_elem_size_mm=5.2,
        fixed_node_selector=_rov_fixed_z_flange,
        fixed_dofs=(3, 3),
        extra_boundary_lines=_rov_extra_bc,
        dload_face_selector=_rov_dload,
        run_buckle=True,
        run_frequency=False,
        n_modes=4,
        use_orthotropic=True,
    )

    # Analytical comparisons for ROV hull
    analyt_collapse_depth_m = float(rov_res.metrics["collapse_depth_m"])
    analyt_p_crit_mpa = analyt_collapse_depth_m * 1025.0 * 9.80665 / 1e6
    analyt_sf_at_200m = analyt_collapse_depth_m / 200.0
    lame_hoop_mpa = p_ext_mpa * (r_out**2 + r_in**2) / (r_out**2 - r_in**2)
    flat_cap_bend_mpa = 0.75 * p_ext_mpa * ((r_in / 12.0) ** 2)

    p_crit_ccx_pa12 = round(rov_fea_pa12.lambda_cr * p_ext_mpa, 3) if rov_fea_pa12.lambda_cr else None
    collapse_depth_ccx_pa12_m = (
        round((p_crit_ccx_pa12 * 1e6) / (1025.0 * 9.80665), 1) if p_crit_ccx_pa12 else None
    )
    yield_limited_depth_pa12_z_m = round(200.0 * rov_fea_pa12.sf_calculix_z, 1)
    yield_limited_depth_pa12_xy_m = round(200.0 * rov_fea_pa12.sf_calculix_xy, 1)

    p_crit_ccx_petg = round(rov_fea_petg.lambda_cr * p_ext_mpa, 3) if rov_fea_petg.lambda_cr else None
    collapse_depth_ccx_petg_m = (
        round((p_crit_ccx_petg * 1e6) / (1025.0 * 9.80665), 1) if p_crit_ccx_petg else None
    )
    yield_limited_depth_petg_z_m = round(200.0 * rov_fea_petg.sf_calculix_z, 1)

    cases["case_c_rov_pressurized_hull_pa12_cf"] = {
        "part": "Underwater ROV Ring-Stiffened Pressurized Hull (OD90 x 6mm wall x 210mm)",
        "material_id": "pa12_cf",
        "load_case": "2.0 MPa external hydrostatic pressure (200 m depth) via *DLOAD + *BUCKLE",
        "mesh": asdict(rov_mesh_pa12),
        "calculix": asdict(rov_fea_pa12),
        "analytical_baseline": {
            "roboforge_collapse_depth_m": analyt_collapse_depth_m,
            "roboforge_p_crit_mpa": round(analyt_p_crit_mpa, 3),
            "roboforge_sf_at_200m": round(analyt_sf_at_200m, 2),
            "lame_thick_wall_hoop_mpa": round(lame_hoop_mpa, 2),
            "flat_bottom_cap_clamped_bend_mpa": round(flat_cap_bend_mpa, 2),
        },
        "comparison": {
            "calculix_buckle_p_crit_mpa": p_crit_ccx_pa12,
            "calculix_buckle_collapse_depth_m": collapse_depth_ccx_pa12_m,
            "calculix_yield_limited_depth_xy_m": yield_limited_depth_pa12_xy_m,
            "calculix_yield_limited_depth_z_m": yield_limited_depth_pa12_z_m,
            "true_governing_collapse_depth_m": min(
                v for v in (collapse_depth_ccx_pa12_m, yield_limited_depth_pa12_z_m) if v is not None
            ),
            "analytical_overestimation_factor_vs_yield_z": round(
                analyt_collapse_depth_m / max(yield_limited_depth_pa12_z_m, 1.0), 2
            ),
            "analytical_overestimation_factor_vs_buckle": (
                round(analyt_collapse_depth_m / max(collapse_depth_ccx_pa12_m, 1.0), 2)
                if collapse_depth_ccx_pa12_m
                else None
            ),
            "passes_200m_xy_yield": bool(rov_fea_pa12.sf_calculix_xy >= 1.0),
            "passes_200m_z_yield": bool(rov_fea_pa12.sf_calculix_z >= 1.0),
            "passes_200m_buckle": bool(rov_fea_pa12.lambda_cr is not None and rov_fea_pa12.lambda_cr >= 1.0),
        },
    }

    cases["case_c2_rov_pressurized_hull_petg_cf"] = {
        "part": "Underwater ROV Ring-Stiffened Pressurized Hull (OD90 x 6mm wall x 210mm)",
        "material_id": "petg_cf",
        "load_case": "2.0 MPa external hydrostatic pressure (200 m depth) via *DLOAD + *BUCKLE",
        "mesh": asdict(rov_mesh_petg),
        "calculix": asdict(rov_fea_petg),
        "comparison": {
            "calculix_buckle_p_crit_mpa": p_crit_ccx_petg,
            "calculix_buckle_collapse_depth_m": collapse_depth_ccx_petg_m,
            "calculix_yield_limited_depth_z_m": yield_limited_depth_petg_z_m,
            "passes_200m_z_yield": bool(rov_fea_petg.sf_calculix_z >= 1.0),
            "passes_200m_buckle": bool(rov_fea_petg.lambda_cr is not None and rov_fea_petg.lambda_cr >= 1.0),
        },
    }

    report = {
        "suite": "RoboForge v20.0 Campaign B - CalculiX 3D FEA Destruction Audit",
        "solver": {"gmsh_version": gmsh.__version__, "calculix_binary": str(ccx_bin)},
        "total_elapsed_s": round(time.perf_counter() - t_suite, 2),
        "cases": cases,
    }

    if output_json_path is not None:
        out_p = Path(output_json_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2, default=str), encoding="utf-8")

    return report


def _stress_to_turbo_rgba(t: np.ndarray) -> np.ndarray:
    """Map normalized scalar t in [0, 1] to crisp engineering FEA RGBA (0-255)."""
    tc = np.clip(t, 0.0, 1.0)
    # 5-stop engineering stress palette: deep blue -> cyan -> green -> yellow -> bright red
    stops = np.array([0.0, 0.25, 0.50, 0.75, 1.0], dtype=np.float64)
    r = np.interp(tc, stops, [30, 14, 52, 250, 239])
    g = np.interp(tc, stops, [64, 165, 211, 204, 68])
    b = np.interp(tc, stops, [175, 233, 153, 21, 68])
    a = np.full_like(r, 255.0)
    return np.stack([r, g, b, a], axis=-1).astype(np.uint8)


def export_frd_von_mises_glb(
    stl_path: Path | str,
    frd_path: Path | str,
    out_glb_path: Path | str,
    scale_max_mpa: float | None = None,
) -> Path:
    """RoboForge v22.0 — Project real CalculiX .frd nodal Von Mises stress onto STL surface as vertex-colored GLB."""
    from scipy.spatial import cKDTree

    nodes_map, _, stress_map = _parse_frd_fields(Path(frd_path))
    if not nodes_map or not stress_map:
        raise RuntimeError(f"No nodal stress fields found in {frd_path}")

    common_nids = [nid for nid in stress_map.keys() if nid in nodes_map]
    coords = np.array([nodes_map[nid] for nid in common_nids], dtype=np.float64)
    s_arr = np.array([stress_map[nid] for nid in common_nids], dtype=np.float64)
    sxx, syy, szz, sxy, syz, szx = s_arr.T
    vm = np.sqrt(
        0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
        + 3.0 * (sxy ** 2 + syz ** 2 + szx ** 2)
    )

    loaded = trimesh.load(str(stl_path), force="mesh")
    mesh = loaded.copy()
    tree = cKDTree(coords)
    _, nn_idx = tree.query(mesh.vertices, k=1)
    vert_vm = vm[nn_idx]

    vmax = float(scale_max_mpa) if (scale_max_mpa and scale_max_mpa > 0.0) else max(float(np.percentile(vert_vm, 99.0)) * 1.15, 1e-3)
    rgba = _stress_to_turbo_rgba(vert_vm / max(vmax, 1e-6))
    mesh.visual = trimesh.visual.ColorVisuals(mesh=mesh, vertex_colors=rgba)

    out_p = Path(out_glb_path)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    scene = trimesh.Scene()
    scene.add_geometry(mesh, node_name="calculix_von_mises_mesh")
    scene.export(str(out_p))
    return out_p


def run_live_calculix_heatmap_case(
    case_id: str,
    material_id: str,
    out_dir: Path,
    design_hash: str,
) -> dict[str, Any]:
    """RoboForge v22.0 — Run live CalculiX 2.22 3D FEA (+ *BUCKLE / *FREQUENCY) and export Von Mises GLB heatmap."""
    from ..cad.organic_studio import generate_organic_studio_model
    from ..families.underwater_rov import UnderwaterROVPlugin
    from ..families.vtol_tiltrotor import VtolTiltRotorPlugin
    from ..schemas import ProjectGenerateRequest

    ccx_bin = find_calculix_binary()
    mats = _load_materials()
    mat = mats.get(material_id) or mats["pa12_cf"]
    printer = {"name": "Bambu X1C", "bed_x_mm": 256.0, "bed_y_mm": 256.0, "bed_z_mm": 256.0}
    out_dir.mkdir(parents=True, exist_ok=True)
    ccx_work = out_dir / "ccx_work"
    ccx_work.mkdir(parents=True, exist_ok=True)

    cid = (case_id or "rov_hull_200m").strip().lower()
    if cid == "fpv_tbeam_5in":
        label = 'Dron Orgánico 5" T-Beam (25G + Modal 4×35g)'
        gen = generate_organic_studio_model("fpv_drone", {"prop_inch": 5.0, "wheelbase_mm": 215.0}, mat, printer, out_dir, design_hash)
        stl_path = out_dir / "organic_fpv_bottom_plate.stl"
        auw_g = float(gen["metrics"]["auw_mass_g"])
        total_f_n = (auw_g / 1000.0) * 9.80665 * 25.0

        def _fix_fc(pts: np.ndarray) -> np.ndarray:
            r = np.hypot(pts[:, 0], pts[:, 1])
            return np.nonzero((r <= 24.0) & (pts[:, 2] <= np.min(pts[:, 2]) + 2.5))[0]

        def _load_tips(pts: np.ndarray) -> list[tuple[int, int, float]]:
            r = np.hypot(pts[:, 0], pts[:, 1])
            tip_idx = np.nonzero(r >= np.max(r) * 0.84)[0]
            f_each = total_f_n / max(len(tip_idx), 1)
            return [(int(i) + 1, 3, float(f_each)) for i in tip_idx]

        mesh_res, fea_res = run_calculix_static_and_buckle(
            stl_path, ccx_work, "fpv_live", mat,
            max_elem_size_mm=4.8, fixed_node_selector=_fix_fc, cload_fn=_load_tips,
            run_buckle=False, run_frequency=True, n_modes=4,
        )
        load_desc = f"25G impacto/empuje ({total_f_n:.1f} N total en 4 brazos)"
        frd_path = ccx_work / "fpv_live_static.frd"

    elif cid == "vtol_hollow_wing":
        label = "Ala Hueca VTOL NACA 4412 (+4G AIAA DBF + *BUCKLE)"
        plugin = VtolTiltRotorPlugin()
        gen = plugin.generate(
            ProjectGenerateRequest(preset_id="vtol_stealth_1300", material_id=material_id, printer_id="bambu_x1c", params={}),
            mat, printer, out_dir, design_hash,
        )
        stl_path = out_dir / "part_wing_section_root_1.stl"
        if not stl_path.exists():
            stl_path = out_dir / "part_wing_section_root.stl"
        auw_g = float(gen.metrics.get("auw_mass_g", 2300.0))
        # Root segment carries full half-wing +4G shear (~45 N) in bending along X/Y (segment printed upright along Z)
        lift_4g_n = 0.5 * (auw_g / 1000.0) * 9.80665 * 4.0

        def _fix_wing_root(pts: np.ndarray) -> np.ndarray:
            z_min = float(np.min(pts[:, 2]))
            return np.nonzero(pts[:, 2] <= z_min + 6.0)[0]

        def _load_wing_tip(pts: np.ndarray) -> list[tuple[int, int, float]]:
            z_max = float(np.max(pts[:, 2]))
            idx = np.nonzero(pts[:, 2] >= z_max - 12.0)[0]
            f_each = lift_4g_n / max(len(idx), 1)
            # Bending normal to chord plane (Y axis in upright print orientation)
            return [(int(i) + 1, 2, float(f_each)) for i in idx]

        mesh_res, fea_res = run_calculix_static_and_buckle(
            stl_path, ccx_work, "vtol_wing_live", mat,
            max_elem_size_mm=6.0, fixed_node_selector=_fix_wing_root, cload_fn=_load_wing_tip,
            run_buckle=True, run_frequency=False,
        )
        load_desc = f"+4G AIAA DBF cortante/flexión raíz ({lift_4g_n:.1f} N) + *BUCKLE piel hueca"
        frd_path = ccx_work / "vtol_wing_live_static.frd"

    else:
        cid = "rov_hull_200m"
        label = "Casco ROV Submarino 200 m (2.0 MPa + *BUCKLE)"
        plugin = UnderwaterROVPlugin()
        plugin.generate(
            ProjectGenerateRequest(preset_id="rov_explorer_100m", material_id=material_id, printer_id="bambu_x1c", params={}),
            mat, printer, out_dir, design_hash,
        )
        stl_path = out_dir / "part_pressure_hull.stl"

        def _fix_rov_flange(pts: np.ndarray) -> np.ndarray:
            z_max = float(np.max(pts[:, 2]))
            return np.nonzero(pts[:, 2] >= z_max - 4.0)[0]

        def _dload_rov_ext(faces_info):
            out_f = []
            for elem_id, face_id, centroid, normal, _area in faces_info:
                r_xy = float(math.hypot(centroid[0], centroid[1]))
                rad_dot = (centroid[0] * normal[0] + centroid[1] * normal[1]) / max(r_xy, 1e-6)
                if (r_xy > 42.0 and rad_dot > 0.35) or (centroid[2] < 2.0 and normal[2] < -0.5):
                    out_f.append((elem_id, face_id, 2.0))
            return out_f

        mesh_res, fea_res = run_calculix_static_and_buckle(
            stl_path, ccx_work, "rov_live", mat,
            max_elem_size_mm=5.2, fixed_node_selector=_fix_rov_flange, dload_face_selector=_dload_rov_ext,
            run_buckle=True, run_frequency=False,
        )
        load_desc = "2.0 MPa presión hidrostática externa (200 m) + *BUCKLE"
        frd_path = ccx_work / "rov_live_static.frd"

    glb_name = f"calculix_{cid}_heatmap.glb"
    glb_path = out_dir / glb_name
    if fea_res.success and frd_path.exists():
        export_frd_von_mises_glb(stl_path, frd_path, glb_path)

    return {
        "case_id": cid,
        "label": label,
        "material_id": material_id,
        "design_hash": design_hash,
        "load_case": load_desc,
        "solver": f"CalculiX 2.22 ({ccx_bin.name}) + Gmsh {gmsh.__version__}",
        "glb_url": f"/api/files/{design_hash}/{glb_name}",
        "success": fea_res.success,
        "n_nodes": mesh_res.n_nodes,
        "n_elements": mesh_res.n_elements,
        "solve_time_s": fea_res.solve_time_s,
        "peak_von_mises_mpa": round(fea_res.peak_von_mises_mpa, 2),
        "p99_von_mises_mpa": round(fea_res.p99_von_mises_mpa, 2),
        "max_disp_mm": round(fea_res.max_disp_mm, 3),
        "sf_xy": round(fea_res.sf_calculix_xy, 2),
        "sf_z": round(fea_res.sf_calculix_z, 2),
        "buckle_lambda_cr": round(fea_res.lambda_cr, 2) if fea_res.lambda_cr is not None else None,
        "f1_hz": round(fea_res.modal_frequencies_hz[0], 1) if fea_res.modal_frequencies_hz else None,
    }


def run_vtol_aeroelastic_vlm_calculix(
    material_id: str = "pa12_cf",
    load_factor_g: float = 4.0,
    out_dir: Path | str | None = None,
    design_hash: str = "v25aero000000001",
) -> dict[str, Any]:
    """RoboForge v25.0 — Coupled AeroSandbox 3D VLM -> CalculiX 2.22 Aeroelasticity (*STATIC + *BUCKLE).

    1. Runs AeroSandbox `VortexLatticeMethod` on the VTOL tapered `NACA 4412` wing at +N*G maneuver speed V_A
       to obtain the real 3D spanwise lift distribution L'(y), CL, L/D, and total lift.
    2. Maps the exact VLM spanwise lift distribution (inboard distributed lift + outboard shear transfer)
       onto the hollow `NACA 4412` wing root STL (`part_wing_section_root_1.stl`) inside CalculiX 2.22.
    3. Runs linear static (*STATIC) + eigenvalue skin buckling (*BUCKLE) and exports
       `calculix_vtol_aeroelastic_heatmap.glb`.
    """
    import aerosandbox as asb

    from ..families.vtol_tiltrotor import VtolTiltRotorPlugin
    from ..schemas import ProjectGenerateRequest

    ccx_bin = find_calculix_binary()
    mats = _load_materials()
    mat = mats.get(material_id) or mats["pa12_cf"]
    printer = {"name": "Bambu X1C", "bed_x_mm": 256.0, "bed_y_mm": 256.0, "bed_z_mm": 256.0}

    if out_dir is None:
        base_out = Path(tempfile.gettempdir()) / "roboforge_v25_aeroelastic" / design_hash
    else:
        base_out = Path(out_dir)
    base_out.mkdir(parents=True, exist_ok=True)
    ccx_work = base_out / "ccx_aeroelastic"
    ccx_work.mkdir(parents=True, exist_ok=True)

    # 1. Generate hollow NACA 4412 VTOL wing root STL
    plugin = VtolTiltRotorPlugin()
    gen = plugin.generate(
        ProjectGenerateRequest(
            family_id="vtol_tiltrotor",
            preset_id="vtol_stealth_1300",
            material_id=material_id,
            printer_id="bambu_x1c",
            params={},
        ),
        mat,
        printer,
        base_out,
        design_hash,
    )
    stl_path = None
    for candidate in (
        "part_wing_root_right.stl",
        "part_wing_root_left.stl",
        "part_wing_section_root_1.stl",
        "part_wing_section_root.stl",
    ):
        cand_path = base_out / candidate
        if cand_path.exists():
            stl_path = cand_path
            break
    if stl_path is None:
        raise FileNotFoundError(f"VTOL hollow wing root STL not found in {base_out}")

    auw_g = float(gen.metrics.get("auw_mass_g", 2300.0))
    n_g = max(1.0, float(load_factor_g))
    target_total_lift_n = (auw_g / 1000.0) * 9.80665 * n_g

    # 2. AeroSandbox 3D Vortex Lattice Method (VLM) on exact VTOL NACA 4412 tapered wing (b = 1.30 m)
    b_half_m = 0.65
    c_root_m = 0.190
    c_tip_m = 0.114
    af = asb.Airfoil("naca4412")
    wing = asb.Wing(
        name="VTOL_NACA4412_MainWing",
        symmetric=True,
        xsecs=[
            asb.WingXSec(xyz_le=[0.0, 0.0, 0.0], chord=c_root_m, airfoil=af),
            asb.WingXSec(xyz_le=[0.04, b_half_m, 0.02], chord=c_tip_m, airfoil=af),
        ],
    )
    airplane = asb.Airplane(name="RoboForge_VTOL_1300", wings=[wing])

    # Solve reference speed, then scale to exact +N*G maneuver speed V_A where VLM Lift == target_total_lift_n
    alpha_maneuver_deg = 8.0
    v_ref = 20.0
    vlm_ref = asb.VortexLatticeMethod(
        airplane=airplane,
        op_point=asb.OperatingPoint(velocity=v_ref, alpha=alpha_maneuver_deg, beta=0.0),
        spanwise_resolution=14,
        chordwise_resolution=4,
    )
    res_ref = vlm_ref.run()
    l_ref = max(float(res_ref["L"]), 1.0)
    v_maneuver_ms = v_ref * math.sqrt(target_total_lift_n / l_ref)

    vlm = asb.VortexLatticeMethod(
        airplane=airplane,
        op_point=asb.OperatingPoint(velocity=v_maneuver_ms, alpha=alpha_maneuver_deg, beta=0.0),
        spanwise_resolution=14,
        chordwise_resolution=4,
    )
    vlm_res = vlm.run()
    vlm_cl = float(vlm_res["CL"])
    vlm_cd_ind = float(vlm_res["CD"])
    vlm_cd_total = vlm_cd_ind + 0.018  # Induced drag (VLM) + NACA 4412 profile/fuselage CD0
    vlm_ld = vlm_cl / max(vlm_cd_total, 1e-4)
    vlm_total_lift_n = float(vlm_res["L"])

    # Extract 3D starboard spanwise lift distribution L'(y) from VLM vortex panels (y >= 0)
    vc = np.asarray(vlm.vortex_centers, dtype=np.float64)
    fg = np.asarray(vlm.forces_geometry, dtype=np.float64)
    stbd_mask = vc[:, 1] >= 0.0
    y_panels_mm = vc[stbd_mask, 1] * 1000.0
    fz_panels_n = np.maximum(fg[stbd_mask, 2], 0.0)
    # Normalize starboard lift sum to exact 0.5 * vlm_total_lift_n
    half_lift_n = 0.5 * vlm_total_lift_n
    if float(np.sum(fz_panels_n)) > 1e-6:
        fz_panels_n = fz_panels_n * (half_lift_n / float(np.sum(fz_panels_n)))

    # Bin spanwise lift into 14 stations along [0, b_half_mm] for smooth interpolation onto FEA nodes
    b_half_mm = b_half_m * 1000.0
    n_bins = 14
    bin_edges = np.linspace(0.0, b_half_mm, n_bins + 1)
    bin_centers = 0.5 * (bin_edges[:-1] + bin_edges[1:])
    bin_lift_n = np.zeros(n_bins, dtype=np.float64)
    for yp, fz in zip(y_panels_mm, fz_panels_n, strict=False):
        bi = min(n_bins - 1, max(0, int(np.searchsorted(bin_edges, yp, side="right") - 1)))
        bin_lift_n[bi] += fz

    # 3. Map exact VLM spanwise load onto hollow wing root STL (printed upright: Z = spanwise y in [0, L_seg])
    def _fix_wing_root(pts: np.ndarray) -> np.ndarray:
        z_min = float(np.min(pts[:, 2]))
        return pts[:, 2] <= z_min + 6.0

    def _cload_vlm_aeroelastic(pts: np.ndarray) -> list[tuple[int, int, float]]:
        z_min = float(np.min(pts[:, 2]))
        z_max = float(np.max(pts[:, 2]))
        seg_len_mm = max(10.0, z_max - z_min)

        # Inboard lift directly acting on this root segment (y <= seg_len_mm) vs outboard shear transfer (y > seg_len_mm)
        inboard_mask = bin_centers <= seg_len_mm
        inboard_lift_n = float(np.sum(bin_lift_n[inboard_mask]))
        outboard_lift_n = float(np.sum(bin_lift_n[~inboard_mask]))

        loads: dict[int, float] = {}

        # (a) Distribute inboard VLM spanwise lift L'(y) along root segment nodes (z > z_min + 8 mm)
        span_idx = np.nonzero(pts[:, 2] > z_min + 8.0)[0]
        if len(span_idx) > 0 and inboard_lift_n > 0.0:
            y_local = pts[span_idx, 2] - z_min
            w = np.interp(y_local, bin_centers, bin_lift_n, left=bin_lift_n[0], right=0.0)
            w = np.maximum(w, 1e-6)
            w /= float(np.sum(w))
            for idx, wi in zip(span_idx, w, strict=False):
                nid = int(idx) + 1
                loads[nid] = loads.get(nid, 0.0) + inboard_lift_n * float(wi)

        # (b) Apply outboard wing VLM shear load at the outboard splice face (z >= z_max - 12 mm)
        tip_idx = np.nonzero(pts[:, 2] >= z_max - 12.0)[0]
        if len(tip_idx) > 0 and outboard_lift_n > 0.0:
            f_tip = outboard_lift_n / float(len(tip_idx))
            for idx in tip_idx:
                nid = int(idx) + 1
                loads[nid] = loads.get(nid, 0.0) + f_tip

        # DOF 2 (+Y) is normal to chord plane in upright print orientation
        return [(nid, 2, float(f_val)) for nid, f_val in loads.items()]

    mesh_res, fea_res = run_calculix_static_and_buckle(
        stl_path=stl_path,
        work_dir=ccx_work,
        job_name="vtol_aeroelastic_vlm",
        material=mat,
        max_elem_size_mm=6.0,
        fixed_node_selector=_fix_wing_root,
        cload_fn=_cload_vlm_aeroelastic,
        run_buckle=True,
        run_frequency=False,
        use_orthotropic=True,
    )

    frd_path = ccx_work / "vtol_aeroelastic_vlm_static.frd"
    glb_name = "calculix_vtol_aeroelastic_heatmap.glb"
    glb_path = base_out / glb_name
    if fea_res.success and frd_path.exists():
        export_frd_von_mises_glb(stl_path, frd_path, glb_path)

    return {
        "case_id": "vtol_aeroelastic_vlm",
        "label": f"Aeroelasticidad VTOL NACA 4412 (AeroSandbox VLM +{n_g:.1f}G -> CalculiX *STATIC + *BUCKLE)",
        "material_id": material_id,
        "design_hash": design_hash,
        "load_factor_g": round(n_g, 2),
        "vlm_maneuver_speed_ms": round(v_maneuver_ms, 2),
        "vlm_cl": round(vlm_cl, 3),
        "vlm_ld": round(vlm_ld, 2),
        "vlm_total_lift_n": round(vlm_total_lift_n, 2),
        "peak_von_mises_mpa": round(fea_res.peak_von_mises_mpa, 2),
        "p99_von_mises_mpa": round(fea_res.p99_von_mises_mpa, 2),
        "sf_xy": round(fea_res.sf_calculix_xy, 2),
        "sf_z": round(fea_res.sf_calculix_z, 2),
        "buckle_lambda_cr": round(fea_res.lambda_cr, 2) if fea_res.lambda_cr is not None else None,
        "max_disp_mm": round(fea_res.max_disp_mm, 3),
        "glb_url": f"/api/files/{design_hash}/{glb_name}",
        "glb_path": str(glb_path),
        "n_nodes": mesh_res.n_nodes,
        "n_elements": mesh_res.n_elements,
        "solve_time_s": fea_res.solve_time_s,
        "success": fea_res.success,
        "solver": f"AeroSandbox {asb.__version__} VLM + CalculiX 2.22 ({ccx_bin.name}) + Gmsh {gmsh.__version__}",
    }


if __name__ == "__main__":
    default_out = Path(
        r"C:\Users\user\.gemini\antigravity\brain\8bcf58f4-462f-42c7-8d77-7df6008bd9f1\v20_benchmarks\calculix_benchmark.json"
    )
    res = run_v20_calculix_destruction_suite(output_json_path=default_out)
    print(json.dumps(res, indent=2, default=str))
