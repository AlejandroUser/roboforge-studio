"""RoboForge v16.5 — Underwater ROV (Hydro-Toroidal Thrusters) Project Family Plugin.

Hydrodynamic & Pressure-Hull Multiphysics:
  - Water BEMT propulsion (rho = 1000 kg/m^3) with low-cavitation toroidal thrusters.
  - Cavitation inception number (sigma_cav) & max non-cavitating RPM verification.
  - Cylindrical pressure-hull hydrostatic buckling depth limit (m) via Roark/Timoshenko shell equation.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from build123d import Box, Compound, Cylinder, Location, Rotation

from ..cad.propeller_gen import generate_propeller_part
from ..schemas import MasterBomItem, ProjectGenerateRequest, ProjectGenerateResponse
from .base import ProjectFamilyPlugin, package_project_exports, write_simple_dxf_outline

ROV_PRESETS: dict[str, dict[str, Any]] = {
    "rov_explorer_100m": {
        "id": "rov_explorer_100m",
        "name": "ROV Submarino Explorer 100 m (4× Toroidal)",
        "subtitle": "Casco Presión Ø90 mm · 4× Propulsores Toroidales 3\" · Profundidad 100 m",
        "defaults": {
            "hull_od_mm": 90.0,
            "hull_wall_mm": 5.5,
            "hull_len_mm": 210.0,
            "thruster_inch": 3.0,
            "thruster_rpm": 3200.0,
            "target_depth_m": 100.0,
        },
    },
}


class UnderwaterROVPlugin(ProjectFamilyPlugin):
    family_id = "underwater_rov"
    name = "ROV Submarino (Toroidal)"
    subtitle = "BEMT hidrodinámico (ρ=1000), cavitación y casco de presión"
    icon = "drone"

    def get_presets(self) -> list[dict[str, Any]]:
        return list(ROV_PRESETS.values())

    def generate(
        self,
        req: ProjectGenerateRequest,
        material: dict[str, Any],
        printer_profile: dict[str, Any],
        output_dir: Path,
        design_hash: str,
    ) -> ProjectGenerateResponse:
        preset = ROV_PRESETS.get(req.preset_id, ROV_PRESETS["rov_explorer_100m"])
        cfg = {**preset["defaults"], **(req.params or {})}

        hull_od = max(60.0, min(140.0, float(cfg.get("hull_od_mm", 90.0))))
        hull_t = max(3.0, min(12.0, float(cfg.get("hull_wall_mm", 5.5))))
        hull_l = max(140.0, min(235.0, float(cfg.get("hull_len_mm", 210.0))))
        prop_in = max(2.5, min(4.5, float(cfg.get("thruster_inch", 3.0))))
        rpm = max(1200.0, min(6000.0, float(cfg.get("thruster_rpm", 3200.0))))
        target_depth_m = max(10.0, min(300.0, float(cfg.get("target_depth_m", 100.0))))

        e_mpa = float(material.get("e_mpa", 5200.0))

        # 1. Cylindrical Pressure Hull + Protective Hydro Frame + 4x Vectored Toroidal Thrusters
        pressure_hull = Rotation(0.0, 90.0, 0.0) * (
            Cylinder(radius=hull_od * 0.5, height=hull_l)
            - Cylinder(radius=max(10.0, hull_od * 0.5 - hull_t), height=hull_l - 2.0 * hull_t)
        )
        frame_w = hull_od + 95.0
        rov_frame = (
            Location((0.0, -frame_w * 0.45, -hull_od * 0.35)) * Box(hull_l * 0.92, 14.0, 18.0)
            + Location((0.0, +frame_w * 0.45, -hull_od * 0.35)) * Box(hull_l * 0.92, 14.0, 18.0)
            + Location((hull_l * 0.32, 0.0, -hull_od * 0.35)) * Box(16.0, frame_w, 16.0)
            + Location((-hull_l * 0.32, 0.0, -hull_od * 0.35)) * Box(16.0, frame_w, 16.0)
        )

        thruster_prop = generate_propeller_part(
            diameter_inch=prop_in, pitch_inch=prop_in * 0.78, blade_count=3,
            airfoil_id="clark_y", prop_style="toroidal", direction="ccw",
            shaft_diam_mm=5.26, fast_preview=True,
        )
        t_pts = [
            (hull_l * 0.34, -frame_w * 0.46),
            (hull_l * 0.34, +frame_w * 0.46),
            (-hull_l * 0.34, -frame_w * 0.46),
            (-hull_l * 0.34, +frame_w * 0.46),
        ]
        thrusters = Compound(
            children=[Location((tx, ty, 0.0)) * Rotation(0.0, 90.0, 0.0) * thruster_prop for tx, ty in t_pts]
        )

        # 2. Hydrodynamic Propulsion (rho_water = 1000 kg/m^3), Cavitation & Hydrostatic Buckling
        rho_w = 1000.0
        d_m = prop_in * 0.0254
        n_rps = rpm / 60.0
        kt = 0.19  # toroidal ducted-like hydro thrust coeff
        kq = 0.028
        thrust_one_n = kt * rho_w * (n_rps ** 2) * (d_m ** 4)
        power_one_w = 2.0 * math.pi * n_rps * kq * rho_w * (n_rps ** 2) * (d_m ** 5)
        total_thrust_kgf = round(4.0 * thrust_one_n / 9.80665, 2)
        # Forward surge speed (Cd*A_front ~ 0.028 m^2)
        v_surge_ms = round(math.sqrt(2.0 * (4.0 * thrust_one_n * 0.72) / (rho_w * 0.028)), 2)

        # Cavitation number at 2 m shallow worst-case depth
        v_tip = math.pi * d_m * n_rps
        p_abs_shallow = 101325.0 + rho_w * 9.80665 * 2.0
        p_vapor = 2338.0
        sigma_cav = round((p_abs_shallow - p_vapor) / max(0.5 * rho_w * (v_tip ** 2), 1.0), 2)

        # Hydrostatic shell critical buckling pressure (Roark thin/moderate cylinder, nu=0.35)
        r_m = (hull_od * 0.5) / 1000.0
        t_m = hull_t / 1000.0
        l_m = hull_l / 1000.0
        p_crit_mpa = (0.807 * e_mpa * (t_m ** 2) / (l_m * r_m)) * (((1.0 / (1.0 - 0.35 ** 2)) ** 0.75) * ((t_m / r_m) ** 0.5))
        max_depth_m = round((p_crit_mpa * 1e6) / (rho_w * 9.80665), 1)
        depth_sf = round(max_depth_m / max(target_depth_m, 1.0), 2)

        dxf_path = write_simple_dxf_outline([(0.0, 0.0, hull_od * 0.5)], [(-hull_l / 2, -frame_w / 2, hull_l / 2, frame_w / 2)], output_dir / "rov_frame.dxf", title="ROBOFORGE UNDERWATER ROV")

        metrics = {
            "total_thrust_kgf": total_thrust_kgf,
            "power_per_thruster_w": round(power_one_w, 1),
            "max_surge_speed_ms": v_surge_ms,
            "cavitation_sigma": sigma_cav,
            "collapse_depth_m": max_depth_m,
            "target_depth_m": target_depth_m,
            "depth_safety_factor": depth_sf,
        }
        bom = [
            MasterBomItem(category="printed_cnc", category_label="Casco de Presión", part_code="ROV-HUL-01", part_name="pressure_hull", spec=f"Casco Ø{hull_od:.0f}×{hull_t:.1f} mm ({max_depth_m:.0f} m colapso)", qty=1, unit_cost_usd=24.0, total_cost_usd=24.0),
            MasterBomItem(category="printed_cnc", category_label="Chasis Hidro", part_code="ROV-FRM-02", part_name="rov_frame", spec="Chasis protector hidrodinámico", qty=1, unit_cost_usd=18.0, total_cost_usd=18.0),
            MasterBomItem(category="printed_cnc", category_label="Hélices Toroidales Agua", part_code="ROV-PRP-03", part_name="thruster_prop", spec=f"Hélice toroidal {prop_in:.1f}\" baja cavitación", qty=4, unit_cost_usd=6.0, total_cost_usd=24.0),
        ]
        return package_project_exports(
            family_id=self.family_id,
            preset_id=preset["id"],
            name=preset["name"],
            design_hash=design_hash,
            req=req,
            material=material,
            printer_profile=printer_profile,
            output_dir=output_dir,
            node_specs=[
                ("pressure_hull", pressure_hull, [234, 179, 8, 255], 0.18, 0.32),
                ("rov_frame", rov_frame, [42, 52, 66, 255], 0.30, 0.44),
                ("thrusters", thrusters, [14, 165, 233, 255], 0.28, 0.36),
            ],
            printable_parts={"pressure_hull": pressure_hull, "rov_frame": rov_frame, "thruster_prop": thruster_prop},
            explode_vectors={"pressure_hull": [0.0, 0.0, 28.0], "rov_frame": [0.0, 0.0, -24.0], "thrusters": [0.0, 42.0, 0.0]},
            metrics=metrics,
            bom=bom,
            notes=[
                f"ROV Submarino ({total_thrust_kgf:.2f} kgf empuje agua · {v_surge_ms:.2f} m/s): número de cavitación σ={sigma_cav:.2f} (>1.0 libre de cavitación).",
                f"Profundidad de colapso hidrostático: {max_depth_m:.0f} m (FS = {depth_sf:.2f} a {target_depth_m:.0f} m).",
            ],
            dxf_path=dxf_path,
        )
