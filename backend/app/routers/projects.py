"""Multi-project family router (v9.0–v13.0): FPV Drones, Propellers, Rovers, Gimbals & Generative Physics."""

from __future__ import annotations

import dataclasses
import hashlib
import json
from typing import Any

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field

from ..cad.exporter import get_export_dir
from ..cad.organic_sdf_builder import build_organic_sdf_link, export_organic_sdf_link_files
from ..cad.organic_studio import generate_organic_studio_model
from ..families import compute_project_hash, get_family_plugin, list_family_infos
from ..physics.mechanics import load_materials
from ..physics.profiles import load_printers
from ..physics.propeller_bemt import register_custom_airfoil_dat
from ..physics.propeller_optimizer import evolve_propeller_pareto
from ..physics.topopt_3d import run_simp_3d_link
from ..schemas import (
    DFMAuditReport,
    DFMCheckItem,
    ProjectGenerateRequest,
    ProjectGenerateResponse,
)

router = APIRouter(prefix="/api/projects", tags=["projects"])


class PropellerEvolveRequest(BaseModel):
    target_thrust_g: float = Field(default=650.0, ge=100.0, le=5000.0)
    diameter_inch: float = Field(default=5.0, ge=2.0, le=12.0)
    rpm: float = Field(default=18000.0, ge=4000.0, le=38000.0)
    blade_count: int = Field(default=3, ge=2, le=4)
    prop_style: str = Field(default="conventional")
    material_id: str = Field(default="petg_cf")


class Simp3DLinkRequest(BaseModel):
    length_mm: float = Field(default=180.0, ge=80.0, le=350.0)
    root_width_mm: float = Field(default=44.0, ge=24.0, le=80.0)
    tip_width_mm: float = Field(default=32.0, ge=18.0, le=64.0)
    thickness_mm: float = Field(default=22.0, ge=12.0, le=48.0)
    payload_kg: float = Field(default=2.0, ge=0.2, le=20.0)
    angular_accel_rad_s2: float = Field(default=8.0, ge=0.0, le=40.0)
    volume_fraction: float = Field(default=0.38, ge=0.22, le=0.60)
    overhang_filter_45: bool = Field(default=True)
    material_id: str = Field(default="petg_cf")
    printer_id: str = Field(default="bambu_x1c")


class AirfoilDatImportRequest(BaseModel):
    airfoil_id: str = Field(default="custom_dat", min_length=2, max_length=48)
    dat_text: str = Field(..., min_length=20)


class OrganicStudioRequest(BaseModel):
    domain: str = Field(default="link")
    material_id: str = Field(default="pa12_cf")
    printer_id: str = Field(default="bambu_x1c")
    params: dict[str, Any] = Field(default_factory=dict)


@router.post("/organic-studio/generate")
def generate_organic_studio_endpoint(req: OrganicStudioRequest) -> dict[str, Any]:
    """Unified RoboForge v14.0 Organic Sculpting Studio across all 6 engineering domains."""
    materials = load_materials()
    printers = load_printers()
    material = materials.get(req.material_id) or materials.get("pa12_cf") or next(iter(materials.values()))
    printer = printers.get(req.printer_id) or printers.get("bambu_x1c") or next(iter(printers.values()))

    key_blob = json.dumps(req.model_dump(), sort_keys=True)
    design_hash = hashlib.sha256(("org19:" + key_blob).encode("utf-8")).hexdigest()[:16]
    output_dir = get_export_dir(design_hash)
    cache_file = output_dir / "organic_cache.json"
    if cache_file.exists():
        try:
            cached = json.loads(cache_file.read_text(encoding="utf-8"))
            cached["cache_hit"] = True
            return cached
        except Exception:
            pass

    try:
        res = generate_organic_studio_model(
            domain=req.domain,
            params=req.params,
            material=material,
            printer=printer,
            out_dir=output_dir,
            design_hash=design_hash,
        )
        res["cache_hit"] = False
        try:
            cache_file.write_text(json.dumps(res, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass
        return res
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Error en Esculpido Orgánico ({req.domain}): {exc}") from exc


@router.get("/families")
def get_project_families() -> dict[str, Any]:
    """Return metadata and presets for all registered project families."""
    return {"families": list_family_infos()}


@router.post("/propeller/import-dat")
def import_airfoil_dat_endpoint(req: AirfoilDatImportRequest) -> dict[str, Any]:
    """Parse and register a custom UIUC (.dat Selig/Lednicer) airfoil profile in memory."""
    try:
        return register_custom_airfoil_dat(req.airfoil_id, req.dat_text)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.post("/propeller/evolve")
def evolve_propeller_endpoint(req: PropellerEvolveRequest) -> dict[str, Any]:
    """Run NSGA-II + Adkins-Liebeck multi-objective propeller evolution on local CPU."""
    materials = load_materials()
    material = materials.get(req.material_id) or materials.get("petg_cf") or next(iter(materials.values()))
    density = float(material.get("density_g_cm3", 1.25))
    yield_z = float(material.get("yield_z_mpa", material.get("yield_mpa", 45.0)))

    res = evolve_propeller_pareto(
        target_thrust_g=req.target_thrust_g,
        diameter_inch=req.diameter_inch,
        rpm=req.rpm,
        blade_count=req.blade_count,
        prop_style=req.prop_style,
        material_density_g_cm3=density,
        material_yield_z_mpa=yield_z,
    )
    raw_winners = res.winners.values() if isinstance(res.winners, dict) else res.winners
    winners_out = [
        dataclasses.asdict(w) if dataclasses.is_dataclass(w) else dict(w)
        for w in raw_winners
    ]
    return {
        "baseline_metrics": res.baseline_metrics,
        "elapsed_s": round(res.elapsed_s, 2),
        "evaluations": res.evaluations,
        "generations": res.generations,
        "pop_size": res.pop_size,
        "winners": winners_out,
        "pareto_front": res.pareto_front,
    }


@router.post("/generative/simp3d-link")
def generate_simp3d_link_endpoint(req: Simp3DLinkRequest) -> dict[str, Any]:
    """Run 3D Hex8 SIMP multi-case + Langelaar 45° + Preserve/Obstacle SDF organic link synthesis."""
    materials = load_materials()
    printers = load_printers()
    material = materials.get(req.material_id) or materials.get("petg_cf") or next(iter(materials.values()))
    printer = printers.get(req.printer_id) or printers.get("bambu_x1c") or next(iter(printers.values()))

    key_blob = json.dumps(req.model_dump(), sort_keys=True)
    design_hash = hashlib.sha256(("simp3d:" + key_blob).encode("utf-8")).hexdigest()[:16]
    output_dir = get_export_dir(design_hash)

    load_n = req.payload_kg * 9.80665
    simp = run_simp_3d_link(
        length_mm=req.length_mm,
        root_width_mm=req.root_width_mm,
        tip_width_mm=req.tip_width_mm,
        thickness_mm=req.thickness_mm,
        load_n=load_n,
        angular_accel_rad_s2=req.angular_accel_rad_s2,
        volume_fraction=req.volume_fraction,
        overhang_filter_45=req.overhang_filter_45,
    )
    mesh, stats = build_organic_sdf_link(
        rho_3d=simp.rho_3d,
        length_mm=req.length_mm,
        root_width_mm=req.root_width_mm,
        tip_width_mm=req.tip_width_mm,
        thickness_mm=req.thickness_mm,
    )

    mat_id = str(material.get("id", req.material_id))
    rgba = [48, 56, 68, 255] if "cf" in mat_id else ([188, 198, 212, 255] if "al" in mat_id else [118, 134, 152, 255])
    metallic = 0.85 if "al" in mat_id else 0.25
    roughness = 0.26 if "al" in mat_id else 0.44
    files = export_organic_sdf_link_files(
        mesh=mesh,
        material_rgba=rgba,
        metallic=metallic,
        roughness=roughness,
        out_dir=output_dir,
        stem="organic_simp3d_link",
        material_hint=mat_id,
    )

    density = float(material.get("density_g_cm3", 1.25))
    mass_g = round((float(stats["volume_mm3"]) / 1000.0) * density, 1)
    bed_x = float(printer.get("bed_x_mm", 256.0))
    bed_y = float(printer.get("bed_y_mm", 256.0))
    bed_z = float(printer.get("bed_z_mm", 256.0))
    dims = sorted([float(x) for x in mesh.extents])
    sz, sy, sx = dims[0], dims[1], dims[2]
    fits_bed = ((sx <= bed_x - 10.0 and sy <= bed_y - 10.0) or (sy <= bed_x - 10.0 and sx <= bed_y - 10.0)) and sz <= bed_z - 4.0

    checks = [
        DFMCheckItem(
            id="watertight",
            label="Malla Orgánica Watertight",
            status="pass" if stats["is_watertight"] else "fail",
            detail=f"Volumen real {stats['volume_mm3']:.0f} mm³ · {'Cerrada sin bordes abiertos' if stats['is_watertight'] else 'Bordes abiertos'}.",
        ),
        DFMCheckItem(
            id="floating_islands",
            label="Cero Islas Flotantes",
            status="pass" if stats["bodies"] == 1 else "fail",
            detail=f"{stats['bodies']} cuerpo conectado (Filtro Langelaar 45° {'ON' if req.overhang_filter_45 else 'OFF'}).",
        ),
        DFMCheckItem(
            id="fits_bed",
            label=f"Ajuste a Cama ({printer.get('name', req.printer_id)})",
            status="pass" if fits_bed else "fail",
            detail=f"Dimensiones {sx:.0f}×{sy:.0f}×{sz:.0f} mm en cama {bed_x:.0f}×{bed_y:.0f}×{bed_z:.0f} mm.",
        ),
    ]
    overall = "pass" if all(c.status == "pass" for c in checks) else "fail"
    dfm_audit = DFMAuditReport(
        status=overall,
        summary=f"Auditoría Goldfish DFM ({overall.upper()}): {sum(1 for c in checks if c.status == 'pass')}/{len(checks)} controles aprobados.",
        checks=checks,
    )

    c0 = simp.compliance_history[0] if simp.compliance_history else 1.0
    c_end = simp.compliance_history[-1] if simp.compliance_history else 1.0
    threemf_path = files.get("3mf") or files.get("threemf")
    return {
        "design_hash": design_hash,
        "name": f"Eslabón Orgánico SIMP 3D ({req.length_mm:.0f} mm · {req.payload_kg:.1f} kg)",
        "glb_url": f"/api/files/{design_hash}/{files['glb'].name}",
        "stl_url": f"/api/files/{design_hash}/{files['stl'].name}",
        "threemf_url": f"/api/files/{design_hash}/{threemf_path.name}" if threemf_path else "",
        "metrics": {
            "mass_g": mass_g,
            "volume_mm3": round(float(stats["volume_mm3"]), 1),
            "mass_reduction_pct": round(simp.mass_reduction_pct, 1),
            "final_volume_fraction": round(simp.final_volume_fraction, 3),
            "simp_elapsed_s": round(simp.elapsed_s, 2),
            "overhang_45": req.overhang_filter_45,
            "payload_kg": req.payload_kg,
            "angular_accel_rad_s2": req.angular_accel_rad_s2,
        },
        "compliance_history": [round(float(x), 4) for x in simp.compliance_history],
        "compliance_ratio": round(c_end / max(c0, 1e-9), 3),
        "dfm_audit": dfm_audit.model_dump(),
        "notes": [
            f"SIMP 3D Hex8 multi-caso ({simp.nx}×{simp.ny}×{simp.nz}, {simp.elapsed_s:.1f} s): reducción de masa {simp.mass_reduction_pct:.1f}% ({mass_g:.1f} g en {material.get('name', mat_id)}).",
            f"Interfaces Preserve/Obstacle exactas + suavizado Taubin ({'Filtro Langelaar 45° activo' if req.overhang_filter_45 else 'sin filtro 45°'}).",
        ],
    }


class AdversarialLabRequest(BaseModel):
    preset_id: str = "valkyrie_x5"
    material_id: str = "pa12_cf"
    altitude_m: float = 2500.0
    wind_gust_kmh: float = 55.0
    motor_temp_c: float = 65.0
    extra_payload_g: float = 170.0
    compliant_tpu_skids: bool = True
    n_sobol_corners: int = 128


_ADV_PRESETS: dict[str, dict[str, Any]] = {
    "valkyrie_x5": {
        "kind": "organic",
        "label": 'Valkyrie-X5 (5" Interceptor)',
        "params": {"prop_inch": 5.0, "wheelbase_mm": 215.0, "plate_thickness_mm": 5.0, "t_beam_rib_mm": 10.0, "rpm": 24500.0, "priority": "max_thrust", "prop_style": "conventional"},
    },
    "whisper_t5": {
        "kind": "organic",
        "label": 'Whisper-T5 (5" Toroidal Sigilo)',
        "params": {"prop_inch": 5.0, "wheelbase_mm": 220.0, "plate_thickness_mm": 4.5, "t_beam_rib_mm": 9.0, "rpm": 21000.0, "priority": "ultra_quiet", "prop_style": "toroidal"},
    },
    "condor_lr65": {
        "kind": "organic",
        "label": 'Condor-LR6.5 (6.5" Gran Altitud)',
        "params": {"prop_inch": 6.5, "wheelbase_mm": 248.0, "plate_thickness_mm": 5.5, "t_beam_rib_mm": 10.5, "rpm": 16500.0, "priority": "max_efficiency", "prop_style": "conventional"},
    },
    "condor_t65": {
        "kind": "organic",
        "label": 'Condor-T6.5 (6.5" Toroidal Híbrido)',
        "params": {"prop_inch": 6.5, "wheelbase_mm": 248.0, "plate_thickness_mm": 5.5, "t_beam_rib_mm": 10.5, "rpm": 16000.0, "priority": "ultra_quiet", "prop_style": "toroidal"},
    },
    "coaxial_x8_cinelifter": {
        "kind": "hexacopter_x8",
        "label": 'Coaxial X8 Cinelifter (6.2" 4p · 2 kg)',
        "params": {"preset_id": "coaxial_x8_cinelifter"},
    },
}


@router.post("/adversarial-lab/run")
def run_adversarial_lab(req: AdversarialLabRequest) -> dict[str, Any]:
    """RoboForge v17.0 — Run full Adversarial Lab (Referee 100, Extreme Gauntlet 5, Sobol 128, Tsai-Wu/Miner, MuJoCo 4.0, OrcaSlicer)."""
    from ..cad.organic_studio import generate_organic_studio_model
    from ..physics.competition_referee import (
        audit_orcaslicer_printability,
        evaluate_competitor_adversarial,
        run_extreme_drone_gauntlet,
        run_sobol_worst_case_audit,
    )
    from ..physics.mujoco_drone_sim import run_mujoco_drone_digital_twin

    spec = _ADV_PRESETS.get(req.preset_id, _ADV_PRESETS["valkyrie_x5"])
    materials = load_materials()
    printers = load_printers()
    mat = materials.get(req.material_id) or materials.get("pa12_cf") or next(iter(materials.values()))
    printer = printers.get("bambu_x1c") or next(iter(printers.values()))

    e_mpa = float(mat.get("youngs_xy_mpa", mat.get("e_mpa", 5200.0)))
    yield_z = float(mat.get("yield_xy_mpa", mat.get("yield_z_mpa", 68.0))) * 0.65
    density = float(mat.get("density_g_cm3", 1.18))

    design_hash = hashlib.sha256(
        json.dumps({"adv_lab": True, "p": req.preset_id, "m": req.material_id}, sort_keys=True).encode("utf-8")
    ).hexdigest()[:16]
    out_dir = get_export_dir(design_hash)

    if spec["kind"] == "hexacopter_x8":
        plugin = get_family_plugin("hexacopter_x8")
        assert plugin is not None
        gen = plugin.generate(
            ProjectGenerateRequest(preset_id="coaxial_x8_cinelifter", material_id=req.material_id, printer_id="bambu_x1c", params={}),
            mat, printer, out_dir, design_hash,
        )
        m = gen.metrics
        stl_path = out_dir / "part_main_frame.stl"
        glb_url = getattr(gen, "assembly_glb_url", "") or f"/api/files/{design_hash}/arm_assembly.glb"
        auw_base = float(m["auw_mass_g"])
        thrust_arm = float(m["total_thrust_g"]) / 4.0
        eff = float(m["prop_efficiency_g_per_w"])
        root_sf = float(m["prop_root_sf"])
        rpm = 19500.0
        prop_in = float(m["prop_inch"])
        wb = 236.0
        extra_g = 0.0  # X8 already carries 2.0 kg heavy payload in auw_mass_g
        batt_mah = 6000.0
        blade_count = 4
    else:
        gen_d = generate_organic_studio_model("fpv_drone", spec["params"], mat, printer, out_dir, design_hash)
        m = gen_d["metrics"]
        stl_path = out_dir / "organic_fpv_bottom_plate.stl"
        glb_url = gen_d["glb_url"]
        auw_base = float(m["auw_mass_g"]) + 180.0
        thrust_arm = float(m["total_thrust_g"]) / 4.0
        eff = float(m["prop_efficiency_g_per_w"])
        root_sf = float(m["prop_root_sf"])
        rpm = float(spec["params"]["rpm"])
        prop_in = float(spec["params"]["prop_inch"])
        wb = float(spec["params"]["wheelbase_mm"])
        extra_g = float(req.extra_payload_g)
        batt_mah = 2600.0 if prop_in >= 6.0 else 1300.0
        blade_count = 3

    power_arm = thrust_arm / max(eff, 0.5)
    std = evaluate_competitor_adversarial(
        name=spec["label"],
        frame_stl=stl_path,
        auw_g=auw_base,
        bemt_thrust_per_motor_g=thrust_arm,
        efficiency_g_per_w=eff,
        prop_root_sf=root_sf,
        motor_rpm=rpm,
        blade_count=blade_count,
        e_mpa=e_mpa,
        yield_z_mpa=yield_z,
        density_g_cm3=density,
        run_external_tools=True,
    )
    ext = run_extreme_drone_gauntlet(
        name=spec["label"],
        frame_stl=stl_path,
        auw_base_g=auw_base,
        bemt_thrust_per_motor_g=thrust_arm,
        bemt_power_per_motor_w=power_arm,
        efficiency_g_per_w=eff,
        prop_root_sf=root_sf,
        motor_rpm=rpm,
        e_mpa=e_mpa,
        yield_z_mpa=yield_z,
        density_g_cm3=density,
        extra_payload_g=extra_g,
        altitude_m=req.altitude_m,
        wind_gust_kmh=req.wind_gust_kmh,
        motor_temp_c=req.motor_temp_c,
    )
    sobol = run_sobol_worst_case_audit(
        name=spec["label"],
        auw_base_g=auw_base,
        prop_inch=prop_in,
        bemt_thrust_per_motor_g=thrust_arm,
        bemt_power_per_motor_w=power_arm,
        prop_root_sf=root_sf,
        motor_rpm=rpm,
        material_id=req.material_id,
        yield_z_mpa=yield_z,
        crash_40g_nominal_stress_mpa=float(ext["details"]["crash_40g_asym_stress_mpa"]) / 1.75,
        battery_mah=batt_mah,
        n_corners=max(32, min(256, int(req.n_sobol_corners))),
    )
    mj = run_mujoco_drone_digital_twin(
        name=spec["label"],
        auw_g=auw_base,
        wheelbase_mm=wb,
        prop_inch=prop_in,
        bemt_thrust_per_motor_g=thrust_arm,
        wind_gust_kmh=req.wind_gust_kmh,
        altitude_m=req.altitude_m,
        compliant_tpu_skids=req.compliant_tpu_skids,
    )
    orca = audit_orcaslicer_printability(stl_path, density_g_cm3=density)

    return {
        "design_hash": design_hash,
        "preset_id": req.preset_id,
        "name": spec["label"],
        "glb_url": glb_url,
        "standard": std,
        "extreme": ext,
        "sobol": sobol,
        "mujoco": mj,
        "orcaslicer": orca,
    }


class MissionDesignerRequest(BaseModel):
    prompt: str
    printer_id: str = "bambu_x1c"
    previous_design: dict[str, Any] | None = None


@router.post("/mission-designer/solve")
def solve_mission_designer(req: MissionDesignerRequest) -> dict[str, Any]:
    """RoboForge v24.0 — 100% Offline Multi-Turn 10-Family Prompt-to-Robot Autonomous Mission Designer."""
    from ..physics.mission_designer import solve_mission_prompt, validate_mission_prompt

    try:
        clean_prompt = validate_mission_prompt(req.prompt)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc

    materials = load_materials()
    printers = load_printers()
    export_root = get_export_dir("00000000").parent
    return solve_mission_prompt(
        prompt=clean_prompt,
        materials=materials,
        printers=printers,
        export_root=export_root,
        printer_id=req.printer_id,
        previous_design=req.previous_design,
    )


class SimpCalculixRequest(BaseModel):
    length_mm: float = 180.0
    payload_kg: float = 2.5
    volume_fraction: float = 0.36
    target_sf_z: float = 2.0
    material_id: str = "pa12_cf"


@router.post("/simp-calculix/verify")
def run_simp_calculix_endpoint(req: SimpCalculixRequest) -> dict[str, Any]:
    """RoboForge v24.0 — Closed-loop SIMP 3D Topology Optimization -> CalculiX 2.22 FEA auto-reinforcement."""
    from ..physics.simp_calculix_loop import run_simp_calculix_closed_loop

    materials = load_materials()
    printers = load_printers()
    mat = materials.get(req.material_id) or materials.get("pa12_cf") or next(iter(materials.values()))
    prt = printers.get("bambu_x1c") or next(iter(printers.values()))
    key = hashlib.sha256(
        f"v24_simp_ccx|{req.length_mm}|{req.payload_kg}|{req.volume_fraction}|{req.target_sf_z}|{req.material_id}".encode("utf-8")
    ).hexdigest()[:16]
    out_dir = get_export_dir(key)
    return run_simp_calculix_closed_loop(
        length_mm=req.length_mm,
        payload_kg=req.payload_kg,
        volume_fraction=req.volume_fraction,
        target_sf_z=req.target_sf_z,
        material=mat,
        printer=prt,
        out_dir=out_dir,
        design_hash=key,
    )


class ExternalAuditRequest(BaseModel):
    include_calculix: bool = False


@router.post("/external-audit/run")
def run_external_physics_audit(req: ExternalAuditRequest) -> dict[str, Any]:
    """RoboForge v21.0 — Independent External Physics Audit (NeuralFoil 0.3.3 + CalculiX 2.22 FEA)."""
    from ..physics.calculix_fea import find_calculix_binary, run_v20_calculix_destruction_suite
    from ..physics.external_aero_benchmark import run_uiuc_neuralfoil_propeller_audit

    ccx_path = find_calculix_binary()
    aero = run_uiuc_neuralfoil_propeller_audit()
    out: dict[str, Any] = {
        "calculix_available": bool(ccx_path),
        "calculix_binary": str(ccx_path) if ccx_path else None,
        "aero_summary": aero["summary"],
        "calculix_summary": None,
    }
    if req.include_calculix and ccx_path:
        ccx_res = run_v20_calculix_destruction_suite()
        out["calculix_summary"] = {
            "fpv_f1_loaded_hz": ccx_res.get("case_a_organic_fpv", {}).get("f1_loaded_hz"),
            "fpv_sf_xy": ccx_res.get("case_a_organic_fpv", {}).get("sf_xy"),
            "rov_peak_vm_mpa": ccx_res.get("case_c1_rov_pa12_cf", {}).get("peak_von_mises_mpa"),
            "rov_sf_z": ccx_res.get("case_c1_rov_pa12_cf", {}).get("sf_z"),
            "rov_buckle_lambda": ccx_res.get("case_c1_rov_pa12_cf", {}).get("buckle_lambda_cr"),
        }
    return out


class CalculiXHeatmapRequest(BaseModel):
    case_id: str = "rov_hull_200m"
    material_id: str = "pa12_cf"


@router.post("/calculix-fea/run")
def run_calculix_fea_heatmap(req: CalculiXHeatmapRequest) -> dict[str, Any]:
    """RoboForge v22.0 — Run live CalculiX 2.22 3D FEA (+ *BUCKLE / *FREQUENCY) and return Von Mises GLB heatmap."""
    import json
    from ..physics.calculix_fea import run_live_calculix_heatmap_case

    key = hashlib.sha256(f"v22_ccx|{req.case_id}|{req.material_id}".encode("utf-8")).hexdigest()[:16]
    out_dir = get_export_dir(key)
    cache_file = out_dir / "calculix_cache.json"
    if cache_file.exists():
        try:
            cached = json.loads(cache_file.read_text(encoding="utf-8"))
            glb_name = str(cached.get("glb_url", "")).rsplit("/", 1)[-1]
            if glb_name and (out_dir / glb_name).exists():
                cached["cache_hit"] = True
                return cached
        except Exception:
            pass

    res = run_live_calculix_heatmap_case(
        case_id=req.case_id,
        material_id=req.material_id,
        out_dir=out_dir,
        design_hash=key,
    )
    res["cache_hit"] = False
    try:
        cache_file.write_text(json.dumps(res, indent=2), encoding="utf-8")
    except Exception:
        pass
    return res


@router.post("/open-source-duels/run")
def run_open_source_duels_endpoint() -> dict[str, Any]:
    """RoboForge v22.0 — Run 4/4 Open-Source Hardware & Extreme Competition Duels (MuJoCo 4.0)."""
    from ..physics.real_world_duel_suite import run_all_duels

    res = run_all_duels()
    duels_raw = res.get("duels", {})
    summary_cards = []
    for k, d in duels_raw.items():
        summary_cards.append({
            "id": k,
            "title": d.get("duel", d.get("name", k)),
            "passed": bool(d.get("passed", False)),
            "failure_count": len(d.get("failures", [])),
            "headline": d.get("summary", d.get("verdict", "")),
        })
    return {
        "duels_passed": sum(1 for c in summary_cards if c["passed"]),
        "duels_total": len(summary_cards),
        "total_failures": sum(c["failure_count"] for c in summary_cards),
        "cards": summary_cards,
    }


class SlicerEstimateRequest(BaseModel):
    design_hash: str
    material_id: str = "pa12_cf"


@router.post("/slicer-estimate/run")
def run_slicer_estimate_endpoint(req: SlicerEstimateRequest) -> dict[str, Any]:
    """RoboForge v23.0 — Real OrcaSlicer CLI printability, filament mass, time & cost estimator."""
    import re
    import trimesh
    from ..physics.competition_referee import audit_orcaslicer_printability

    dh = (req.design_hash or "").strip()
    if not re.fullmatch(r"[a-zA-Z0-9_-]{6,64}", dh):
        raise HTTPException(status_code=400, detail="design_hash inválido.")
    out_dir = get_export_dir(dh)
    materials = load_materials()
    mat = materials.get(req.material_id) or materials.get("pa12_cf") or next(iter(materials.values()))
    density = float(mat.get("density_g_cm3", 1.18))
    cost_per_kg = float(mat.get("cost_usd_per_kg", 68.0))

    # Pick first printable part STL (or arm_assembly.stl fallback)
    part_stls = sorted(out_dir.glob("part_*.stl"))
    target_stl = part_stls[0] if part_stls else (out_dir / "arm_assembly.stl")
    if not target_stl.exists():
        raise HTTPException(status_code=404, detail="No se encontró malla .STL para este diseño.")

    orca = audit_orcaslicer_printability(target_stl, density_g_cm3=density)
    # Sum total volume across all printable part STLs for full-plate mass/time/cost
    total_vol_cm3 = 0.0
    stl_list = part_stls if part_stls else [target_stl]
    for p in stl_list:
        try:
            m = trimesh.load(str(p), force="mesh")
            total_vol_cm3 += max(0.0, abs(float(m.volume)) / 1000.0)
        except Exception:
            pass
    # Effective FDM infill/wall mass (~58% solid equivalent) & Bambu X1C flow (~10.5 cm^3/h -> ~0.175 cm^3/min)
    est_mass_g = round(max(float(orca.get("est_mass_g", 0.0)), total_vol_cm3 * density * 0.58), 1)
    est_time_min = round(max(12.0, (est_mass_g / max(density, 0.8)) * 1.45), 0)
    est_cost_usd = round((est_mass_g / 1000.0) * cost_per_kg, 2)

    return {
        "design_hash": dh,
        "parts_counted": len(stl_list),
        "primary_stl": target_stl.name,
        "orcaslicer_available": bool(orca.get("available", False)),
        "orcaslicer_pass": bool(orca.get("pass", True)),
        "overhang_pct": orca.get("overhang_pct", 0.0),
        "est_filament_g": est_mass_g,
        "est_print_time_min": int(est_time_min),
        "est_filament_cost_usd": est_cost_usd,
        "notes": orca.get("notes", []),
    }


@router.post("/{family}/generate", response_model=ProjectGenerateResponse)
def generate_project_for_family(
    family: str,
    req: ProjectGenerateRequest,
) -> ProjectGenerateResponse:
    """Generate 3D CAD, physics, BOM, and Goldfish DFM audit for a project family."""
    plugin = get_family_plugin(family)
    if plugin is None:
        raise HTTPException(
            status_code=404,
            detail=f"Familia de proyecto desconocida: '{family}'.",
        )

    materials = load_materials()
    printers = load_printers()
    material = materials.get(req.material_id) or materials.get("petg_cf") or next(iter(materials.values()))
    printer_profile = printers.get(req.printer_id) or printers.get("bambu_x1c") or next(iter(printers.values()))

    design_hash = compute_project_hash(family, req)
    output_dir = get_export_dir(design_hash)

    try:
        result = plugin.generate(req, material, printer_profile, output_dir, design_hash)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(
            status_code=500,
            detail=f"Error generando proyecto '{family}': {exc}",
        ) from exc

    if isinstance(result, ProjectGenerateResponse):
        return result
    return ProjectGenerateResponse.model_validate(result)
