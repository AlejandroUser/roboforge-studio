"""Shared base protocol & export packager for RoboForge v9.0 Multi-Project Families."""

from __future__ import annotations

import csv
import hashlib
import json
import zipfile
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Any

import trimesh
from build123d import Compound, Part, export_step, export_stl

from ..cad.dfm_auditor import audit_assembly_dfm, compute_design_quality_score
from ..cad.exporter import infer_node_semantics, part_to_studio_trimesh
from ..cad.print_prep import generate_print_readiness_pack
from ..schemas import (
    MasterBomItem,
    ProjectGenerateRequest,
    ProjectGenerateResponse,
)


def compute_project_hash(family_id: str, req: ProjectGenerateRequest) -> str:
    """Compute a deterministic `prj_<16hex>` hash for a multi-project generation request."""
    canonical = (
        f"prj_v120:{family_id}:"
        + json.dumps(req.model_dump(), sort_keys=True, separators=(",", ":"))
    )
    return "prj_" + hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:16]


def write_simple_dxf_outline(
    circles: list[tuple[float, float, float]],
    rects: list[tuple[float, float, float, float]],
    output_path: Path,
    title: str = "ROBOFORGE v13.1 CNC PLATE (MM)",
) -> Path:
    """Write a clean R12 ASCII DXF with standard CAM layers (OUTLINE, CUT_HOLES, CENTERLINES, ANNOTATIONS)."""
    lines = [
        "0", "SECTION", "2", "HEADER",
        "9", "$ACADVER", "1", "AC1009",
        "9", "$INSUNITS", "70", "4",  # millimeters
        "0", "ENDSEC",
        "0", "SECTION", "2", "TABLES",
        "0", "TABLE", "2", "LAYER", "70", "4",
        # Layer 1: OUTLINE (Color 1 = Red, external contour)
        "0", "LAYER", "2", "OUTLINE", "70", "0", "62", "1", "6", "CONTINUOUS",
        # Layer 2: CUT_HOLES (Color 5 = Blue, internal bores/holes)
        "0", "LAYER", "2", "CUT_HOLES", "70", "0", "62", "5", "6", "CONTINUOUS",
        # Layer 3: CENTERLINES (Color 4 = Cyan, drill center marks)
        "0", "LAYER", "2", "CENTERLINES", "70", "0", "62", "4", "6", "CONTINUOUS",
        # Layer 4: ANNOTATIONS (Color 3 = Green, title & overall dimensions)
        "0", "LAYER", "2", "ANNOTATIONS", "70", "0", "62", "3", "6", "CONTINUOUS",
        "0", "ENDTAB",
        "0", "ENDSEC",
        "0", "SECTION", "2", "ENTITIES",
    ]
    all_x: list[float] = []
    all_y: list[float] = []
    for cx, cy, r in circles:
        all_x.extend([cx - r, cx + r])
        all_y.extend([cy - r, cy + r])
        lines.extend([
            "0", "CIRCLE", "8", "CUT_HOLES",
            "10", f"{cx:.3f}", "20", f"{cy:.3f}", "30", "0.0",
            "40", f"{r:.3f}",
        ])
        # Add drill center crosshairs on CENTERLINES layer
        tick = max(1.2, min(3.5, r * 0.65))
        lines.extend([
            "0", "LINE", "8", "CENTERLINES",
            "10", f"{cx - tick:.3f}", "20", f"{cy:.3f}", "30", "0.0",
            "11", f"{cx + tick:.3f}", "21", f"{cy:.3f}", "31", "0.0",
            "0", "LINE", "8", "CENTERLINES",
            "10", f"{cx:.3f}", "20", f"{cy - tick:.3f}", "30", "0.0",
            "11", f"{cx:.3f}", "21", f"{cy + tick:.3f}", "31", "0.0",
        ])
    for x0, y0, x1, y1 in rects:
        all_x.extend([x0, x1])
        all_y.extend([y0, y1])
        pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        for i in range(4):
            a, b = pts[i], pts[(i + 1) % 4]
            lines.extend([
                "0", "LINE", "8", "OUTLINE",
                "10", f"{a[0]:.3f}", "20", f"{a[1]:.3f}", "30", "0.0",
                "11", f"{b[0]:.3f}", "21", f"{b[1]:.3f}", "31", "0.0",
            ])
    if all_x and all_y:
        w_mm = max(all_x) - min(all_x)
        h_mm = max(all_y) - min(all_y)
        tx = min(all_x)
        ty = min(all_y) - 8.0
        label = f"{title} | {w_mm:.1f}x{h_mm:.1f}mm | {len(circles)} HOLES"
        lines.extend([
            "0", "TEXT", "8", "ANNOTATIONS",
            "10", f"{tx:.3f}", "20", f"{ty:.3f}", "30", "0.0",
            "40", "3.0",
            "1", label,
        ])
    lines.extend(["0", "ENDSEC", "0", "EOF"])
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return output_path


def _write_project_bom_csv(bom: list[MasterBomItem], output_path: Path) -> Path:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Categoria", "Codigo", "Pieza", "Especificacion", "Cantidad", "Unit USD", "Total USD"])
        for item in bom:
            w.writerow([
                item.category_label,
                item.part_code,
                item.part_name,
                item.spec,
                item.qty,
                f"{item.unit_cost_usd:.2f}",
                f"{item.total_cost_usd:.2f}",
            ])
    return output_path


def package_project_exports(
    *,
    family_id: str,
    preset_id: str,
    name: str,
    design_hash: str,
    req: ProjectGenerateRequest,
    material: dict[str, Any],
    printer_profile: dict[str, Any],
    output_dir: Path,
    node_specs: list[tuple[str, Part | Compound, list[int], float, float]],
    printable_parts: dict[str, Part],
    explode_vectors: dict[str, list[float]],
    metrics: dict[str, Any],
    bom: list[MasterBomItem],
    notes: list[str] | None = None,
    dxf_path: Path | None = None,
) -> ProjectGenerateResponse:
    """Export GLB, STEP, STL, print-readiness plates/STLs, Goldfish DFM audit, BOM CSV, and master ZIP."""
    output_dir.mkdir(parents=True, exist_ok=True)

    # 1. Build multi-node semantic PBR GLB with crease normals, box UVs & glTF extras + keep placed meshes for DFM
    scene = trimesh.Scene()
    placed_meshes: dict[str, trimesh.Trimesh] = {}
    all_solids: list[Part | Compound] = []
    printable_set = set(printable_parts.keys())
    mat_id_hint = str(material.get("id", req.material_id))
    for node_name, solid, rgba, met, rough in node_specs:
        all_solids.append(solid)
        sem = infer_node_semantics(node_name, printable_names=printable_set, material_hint=mat_id_hint)
        raw_holder: list[trimesh.Trimesh] = []
        mesh = part_to_studio_trimesh(
            solid,
            rgba=rgba,
            metallic=met,
            roughness=rough,
            name=node_name,
            role=sem["role"],
            printable=sem["printable"],
            material_hint=sem["material_hint"],
            out_raw_holder=raw_holder,
        )
        placed_meshes[node_name] = raw_holder[0] if raw_holder else mesh
        scene.add_geometry(mesh, node_name=node_name, geom_name=node_name, metadata=sem)

    glb_path = output_dir / "arm_assembly.glb"
    step_path = output_dir / "arm_assembly.step"
    stl_path = output_dir / "arm_assembly.stl"

    scene.export(str(glb_path), file_type="glb")
    full_compound = Compound(children=all_solids)
    export_step(full_compound, str(step_path))
    export_stl(full_compound, str(stl_path), tolerance=0.14, angular_tolerance=0.22)

    # 2. Print-readiness pack (individual part_*.stl, build_plate_*.3mf, PRINT_GUIDE.md, arm_stl_parts_pack.zip)
    class _ShimReq:
        preset = preset_id
        material_id = req.material_id
        printer_id = req.printer_id
        mechatronics = None

    bom_qty_map = {b.part_name: max(1, int(b.qty)) for b in bom if b.category == "printed_cnc"}
    _, print_files = generate_print_readiness_pack(
        printable_parts=printable_parts,
        req=_ShimReq(),
        material=material,
        printer_profile=printer_profile,
        output_dir=output_dir,
        design_hash=design_hash,
        part_quantities=bom_qty_map,
        is_arm_project=False,
    )

    # 3. Goldfish Pre-Print DFM Audit + v19.0 Design Quality Score (0-100)
    printed_bom_names = [b.part_name for b in bom if b.category == "printed_cnc"]
    dfm_audit = audit_assembly_dfm(
        printable_parts=printable_parts,
        placed_meshes=placed_meshes,
        printer_profile=printer_profile,
        bom_part_names=printed_bom_names,
    )
    metrics = {**metrics, "design_quality_score": compute_design_quality_score(dfm_audit)}

    # 4. BOM CSV + v22.0 ENGINEERING_REPORT.md + v23.0/v25.0 Universal Digital Twin (URDF + MJCF + ROS 2 pkg) + Master ZIP
    from ..cad.digital_twin_export import export_ros2_package_files, export_urdf_and_mjcf

    bom_csv_path = _write_project_bom_csv(bom, output_dir / "project_bom.csv")
    total_cost = round(sum(b.total_cost_usd for b in bom), 2)
    report_md_path = _write_engineering_report_md(
        family_id=family_id,
        preset_id=preset_id,
        name=name,
        design_hash=design_hash,
        material=material,
        printer_profile=printer_profile,
        metrics=metrics,
        bom=bom,
        total_cost_usd=total_cost,
        dfm_audit=dfm_audit,
        notes=notes or [],
        out_path=output_dir / "ENGINEERING_REPORT.md",
    )
    all_ext = [tuple(m.extents) for m in placed_meshes.values()] if placed_meshes else [(200.0, 200.0, 100.0)]
    asm_ext = (
        max(e[0] for e in all_ext),
        max(e[1] for e in all_ext),
        max(e[2] for e in all_ext),
    )
    urdf_path, mjcf_path = export_urdf_and_mjcf(
        family_id=family_id,
        preset_id=preset_id,
        robot_name=name,
        metrics=metrics,
        extents_mm=asm_ext,
        output_dir=output_dir,
        stl_filename=stl_path.name,
    )
    ros2_files = export_ros2_package_files(
        family_id=family_id,
        preset_id=preset_id,
        urdf_path=urdf_path,
        stl_filename=stl_path.name,
        output_dir=output_dir,
    )
    master_zip_path = output_dir / "project_manufacturing_pack.zip"
    with zipfile.ZipFile(master_zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for p in (glb_path, step_path, stl_path, bom_csv_path, report_md_path, urdf_path, mjcf_path):
            if p.exists():
                zf.write(p, arcname=p.name)
        for rp in ros2_files:
            if rp.exists():
                zf.write(rp, arcname=str(rp.relative_to(output_dir)).replace("\\", "/"))
        if dxf_path is not None and dxf_path.exists():
            zf.write(dxf_path, arcname=dxf_path.name)
        for p in print_files.values():
            if p.exists():
                zf.write(p, arcname=p.name)

    def _url(p: Path) -> str:
        return f"/api/files/{design_hash}/{p.name}"

    files: dict[str, str] = {
        "glb": _url(glb_path),
        "step": _url(step_path),
        "stl": _url(stl_path),
        "bom_csv": _url(bom_csv_path),
        "engineering_report_md": _url(report_md_path),
        "urdf": _url(urdf_path),
        "mjcf": _url(mjcf_path),
        "zip": _url(master_zip_path),
    }
    if dxf_path is not None and dxf_path.exists():
        files["dxf"] = _url(dxf_path)
    for k, p in print_files.items():
        files[k] = _url(p)

    return ProjectGenerateResponse(
        family_id=family_id,
        preset_id=preset_id,
        design_hash=design_hash,
        name=name,
        metrics=metrics,
        bom=bom,
        total_bom_cost_usd=total_cost,
        dfm_audit=dfm_audit,
        explode_vectors=explode_vectors,
        files=files,
        notes=notes or [],
    )


def _write_engineering_report_md(
    *,
    family_id: str,
    preset_id: str,
    name: str,
    design_hash: str,
    material: dict[str, Any],
    printer_profile: dict[str, Any],
    metrics: dict[str, Any],
    bom: list[MasterBomItem],
    total_cost_usd: float,
    dfm_audit: Any,
    notes: list[str],
    out_path: Path,
) -> Path:
    """RoboForge v22.0 — Generate auditable ENGINEERING_REPORT.md Design Dossier."""
    e_xy = material.get("youngs_xy_mpa", material.get("e_mpa", "—"))
    e_z = material.get("youngs_z_mpa", "—")
    y_xy = material.get("yield_xy_mpa", material.get("yield_mpa", "—"))
    y_z = material.get("yield_z_mpa", "—")
    rho = material.get("density_g_cm3", "—")
    lines = [
        f"# RoboForge Studio Pro — Memoria Técnica de Ingeniería (`{name}`)",
        "",
        f"- **Familia / Preset:** `{family_id}` / `{preset_id}`",
        f"- **Hash de Diseño:** `{design_hash}`",
        f"- **Material:** `{material.get('name', material.get('id', 'N/D'))}` (`E_xy={e_xy} MPa`, `E_z={e_z} MPa`, `Sy_xy={y_xy} MPa`, `Sy_z={y_z} MPa`, `ρ={rho} g/cm³`)",
        f"- **Impresora Objetivo:** `{printer_profile.get('name', 'Bambu Lab X1-Carbon')}` (`{printer_profile.get('bed_x_mm', 256)}×{printer_profile.get('bed_y_mm', 256)}×{printer_profile.get('bed_z_mm', 256)} mm`)",
        f"- **Design Quality Score:** **`{metrics.get('design_quality_score', '—')}/100`**",
        f"- **Costo Total BOM:** **`${total_cost_usd:.2f} USD`**",
        "",
        "## 1. Métricas Físicas y de Rendimiento",
        "",
        "| Parámetro | Valor |",
        "| :--- | :--- |",
    ]
    for k, v in metrics.items():
        lines.append(f"| `{k}` | `{v}` |")

    lines.extend([
        "",
        f"## 2. Auditoría Pre-Impresión Goldfish DFM (`{getattr(dfm_audit, 'status', 'ok').upper()}`)",
        "",
        f"> {getattr(dfm_audit, 'summary', '')}",
        "",
        "| Control | Estado | Detalle |",
        "| :--- | :--- | :--- |",
    ])
    for chk in getattr(dfm_audit, "checks", []) or []:
        lines.append(f"| {chk.label} | **{chk.status.upper()}** | {chk.detail} |")

    lines.extend([
        "",
        "## 3. Lista de Materiales (BOM)",
        "",
        "| Código | Pieza | Especificación | Cant. | Costo Total (USD) |",
        "| :--- | :--- | :--- | ---: | ---: |",
    ])
    for item in bom:
        lines.append(
            f"| `{item.part_code}` | `{item.part_name}` | {item.spec} | {item.qty} | ${item.total_cost_usd:.2f} |"
        )

    if notes:
        lines.extend(["", "## 4. Notas de Ingeniería y Manufactura", ""])
        for n in notes:
            lines.append(f"- {n}")

    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out_path


class ProjectFamilyPlugin(ABC):
    """Protocol for a RoboForge v9.0 parametric 3D robotics project family."""

    family_id: str
    name: str
    subtitle: str
    icon: str

    @abstractmethod
    def get_presets(self) -> list[dict[str, Any]]:
        ...

    def get_info(self) -> dict[str, Any]:
        return {
            "id": self.family_id,
            "name": self.name,
            "subtitle": self.subtitle,
            "icon": self.icon,
            "presets": self.get_presets(),
        }

    @abstractmethod
    def generate(
        self,
        req: ProjectGenerateRequest,
        material: dict[str, Any],
        printer_profile: dict[str, Any],
        output_dir: Path,
        design_hash: str,
    ) -> ProjectGenerateResponse:
        ...
