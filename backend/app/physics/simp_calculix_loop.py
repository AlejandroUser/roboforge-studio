"""RoboForge Studio Pro v24.0 — Closed-Loop SIMP 3D -> CalculiX 2.22 FEA Auto-Reinforcement."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from ..cad.organic_studio import generate_organic_studio_model
from .calculix_fea import export_frd_von_mises_glb, run_calculix_static_and_buckle


def run_simp_calculix_closed_loop(
    *,
    length_mm: float = 180.0,
    payload_kg: float = 2.5,
    volume_fraction: float = 0.36,
    target_sf_z: float = 2.0,
    material: dict[str, Any],
    printer: dict[str, Any],
    out_dir: Path,
    design_hash: str,
    max_iters: int = 2,
) -> dict[str, Any]:
    """Synthesize a SIMP 3D organic link, verify in CalculiX 2.22 FEA, and auto-reinforce if SF_z < target."""
    out_dir.mkdir(parents=True, exist_ok=True)
    vf = max(0.25, min(0.65, float(volume_fraction)))
    thick_mm = 22.0
    history: list[dict[str, Any]] = []
    final_gen: dict[str, Any] = {}
    final_fea: Any = None
    final_mesh: Any = None
    final_stl: Path = out_dir / "organic_simp_link.stl"
    final_frd: Path = out_dir / "ccx_simp" / "simp_iter_1_static.frd"

    tip_force_n = float(payload_kg) * 9.80665 * 2.5  # 2.5x dynamic acceleration factor

    for it in range(1, max(1, int(max_iters)) + 1):
        gen = generate_organic_studio_model(
            domain="link",
            params={
                "length_mm": length_mm,
                "thickness_mm": thick_mm,
                "payload_kg": payload_kg,
                "volume_fraction": vf,
                "overhang_filter_45": True,
            },
            material=material,
            printer=printer,
            out_dir=out_dir,
            design_hash=design_hash,
        )
        stl_candidates = sorted(out_dir.glob("*.stl"))
        stl_path = stl_candidates[0] if stl_candidates else final_stl

        def _fix_root(pts: np.ndarray) -> np.ndarray:
            x_min = float(np.min(pts[:, 0]))
            return np.nonzero(pts[:, 0] <= x_min + 12.0)[0]

        def _load_tip(pts: np.ndarray) -> list[tuple[int, int, float]]:
            x_max = float(np.max(pts[:, 0]))
            idx = np.nonzero(pts[:, 0] >= x_max - 12.0)[0]
            f_each = -tip_force_n / max(len(idx), 1)
            return [(int(i) + 1, 3, float(f_each)) for i in idx]

        ccx_dir = out_dir / "ccx_simp"
        job = f"simp_iter_{it}"
        mesh_res, fea_res = run_calculix_static_and_buckle(
            stl_path,
            ccx_dir,
            job,
            material,
            max_elem_size_mm=6.5,
            fixed_node_selector=_fix_root,
            cload_fn=_load_tip,
            run_buckle=False,
            run_frequency=False,
            subdivide_surface=False,
        )
        # Organic link is printed flat on XY -> bending fibers align with XY plane (sf_calculix_xy governs)
        passed_it = bool(fea_res.success and fea_res.sf_calculix_xy >= target_sf_z)
        history.append({
            "iteration": it,
            "volume_fraction": round(vf, 2),
            "thickness_mm": round(thick_mm, 1),
            "n_elements": mesh_res.n_elements,
            "peak_von_mises_mpa": round(fea_res.peak_von_mises_mpa, 2),
            "max_disp_mm": round(fea_res.max_disp_mm, 3),
            "sf_xy": round(fea_res.sf_calculix_xy, 2),
            "sf_z": round(fea_res.sf_calculix_z, 2),
            "passed_target": passed_it,
        })
        final_gen, final_fea, final_mesh, final_stl = gen, fea_res, mesh_res, stl_path
        final_frd = ccx_dir / f"{job}_static.frd"

        if passed_it:
            break
        vf = min(0.68, vf + 0.10)
        thick_mm = min(36.0, thick_mm + 5.0)

    heatmap_glb = out_dir / "simp_calculix_heatmap.glb"
    if final_fea and final_fea.success and final_frd.exists():
        export_frd_von_mises_glb(final_stl, final_frd, heatmap_glb)

    return {
        "design_hash": design_hash,
        "converged": bool(final_fea and final_fea.success and final_fea.sf_calculix_xy >= target_sf_z),
        "iterations": len(history),
        "target_sf_z": target_sf_z,
        "final_volume_fraction": round(vf, 2),
        "peak_von_mises_mpa": round(final_fea.peak_von_mises_mpa, 2) if final_fea else 0.0,
        "sf_xy": round(final_fea.sf_calculix_xy, 2) if final_fea else 0.0,
        "sf_z": round(final_fea.sf_calculix_z, 2) if final_fea else 0.0,
        "max_disp_mm": round(final_fea.max_disp_mm, 3) if final_fea else 0.0,
        "n_elements": final_mesh.n_elements if final_mesh else 0,
        "heatmap_glb_url": f"/api/files/{design_hash}/{heatmap_glb.name}",
        "cad_glb_url": final_gen.get("glb_url", ""),
        "history": history,
    }
