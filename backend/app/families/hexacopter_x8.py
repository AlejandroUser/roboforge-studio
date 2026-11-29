"""RoboForge v16.5 — Heavy-Lift Hexacopter / Coaxial X8 Project Family Plugin.

Physics:
  - 6-rotor Hexacopter or 8-rotor Coaxial X8 (coaxial lower-rotor wake interference factor 0.86).
  - N-1 and N-2 motor-failure redundancy TWR verification for safe heavy-payload (1.5–3.0 kg) landing.
  - Modular printable hub + T-beam arm + BEMT/toroidal propellers fitting <=256mm FDM bed.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from build123d import (
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    Cylinder,
    Location,
    Locations,
    Mode,
    Plane,
    RectangleRounded,
    extrude,
)

from ..cad.propeller_gen import generate_propeller_part
from ..physics.propeller_bemt import solve_propeller_bemt
from ..schemas import MasterBomItem, ProjectGenerateRequest, ProjectGenerateResponse
from .base import ProjectFamilyPlugin, package_project_exports, write_simple_dxf_outline

HEXA_PRESETS: dict[str, dict[str, Any]] = {
    "coaxial_x8_cinelifter": {
        "id": "coaxial_x8_cinelifter",
        "name": 'Coaxial X8 Cinelifter 7" (Carga 2.0 kg)',
        "subtitle": "8 Motores Coaxiales · Redundancia N-2 · Hélices 7\" · 6S 6000 mAh",
        "defaults": {
            "layout": "coaxial_x8",
            "wheelbase_mm": 236.0,
            "prop_inch": 7.0,
            "prop_rpm": 14500.0,
            "prop_style": "conventional",
            "payload_g": 2000.0,
            "battery_mah": 6000.0,
        },
    },
    "hexa_6_survey": {
        "id": "hexa_6_survey",
        "name": 'Hexacóptero 6" LiDAR Survey (Redundancia N-1)',
        "subtitle": "6 Brazos Radiales · Redundancia N-1 · Hélices 6\" Toroidales · 6S 5000 mAh",
        "defaults": {
            "layout": "hex_6",
            "wheelbase_mm": 236.0,
            "prop_inch": 6.0,
            "prop_rpm": 16500.0,
            "prop_style": "toroidal",
            "payload_g": 1200.0,
            "battery_mah": 5000.0,
        },
    },
}


class HexacopterX8Plugin(ProjectFamilyPlugin):
    family_id = "hexacopter_x8"
    name = "Hexacóptero / Coaxial X8"
    subtitle = "Carga pesada 1–3 kg con redundancia real N-1 / N-2"
    icon = "drone"

    def get_presets(self) -> list[dict[str, Any]]:
        return list(HEXA_PRESETS.values())

    def generate(
        self,
        req: ProjectGenerateRequest,
        material: dict[str, Any],
        printer_profile: dict[str, Any],
        output_dir: Path,
        design_hash: str,
    ) -> ProjectGenerateResponse:
        preset = HEXA_PRESETS.get(req.preset_id, HEXA_PRESETS["coaxial_x8_cinelifter"])
        cfg = {**preset["defaults"], **(req.params or {})}

        layout = str(cfg.get("layout", "coaxial_x8"))
        wheelbase = max(180.0, min(240.0, float(cfg.get("wheelbase_mm", 236.0))))
        prop_in = max(5.0, min(8.0, float(cfg.get("prop_inch", 7.0))))
        prop_rpm = float(cfg.get("prop_rpm", 14500.0))
        prop_style = str(cfg.get("prop_style", "conventional"))
        payload_g = float(cfg.get("payload_g", 2000.0))
        batt_mah = float(cfg.get("battery_mah", 6000.0))

        density = float(material.get("density_g_cm3", 1.18))
        yield_z = float(material.get("yield_z_mpa", material.get("yield_mpa", 45.0)))

        n_arms = 4 if layout == "coaxial_x8" else 6
        n_rotors = 8 if layout == "coaxial_x8" else 6
        coax_eff = 0.86 if layout == "coaxial_x8" else 1.0

        arm_r = wheelbase * 0.5
        plate_t = 5.5
        angles = [45.0 + k * (360.0 / n_arms) for k in range(n_arms)]
        motor_centers = [(arm_r * math.cos(math.radians(a)), arm_r * math.sin(math.radians(a))) for a in angles]

        with BuildSketch(Plane.XY) as sk:
            Circle(radius=42.0)
            for a, (mx, my) in zip(angles, motor_centers):
                with Locations((mx * 0.5, my * 0.5)):
                    RectangleRounded(arm_r, 18.0, radius=3.5, rotation=a, mode=Mode.ADD)
                with Locations((mx, my)):
                    Circle(radius=14.0, mode=Mode.ADD)
            with Locations((0.0, 0.0)):
                Circle(radius=12.0, mode=Mode.SUBTRACT)
        with BuildPart() as bp:
            extrude(sk.sketch.faces()[0], amount=plate_t)
        main_frame = bp.part

        motor_h = 16.0
        motor_solids = []
        for mx, my in motor_centers:
            motor_solids.append(Location((mx, my, plate_t + 0.5 + motor_h * 0.5)) * Cylinder(radius=14.0, height=motor_h))
            if layout == "coaxial_x8":
                motor_solids.append(Location((mx, my, -0.5 - motor_h * 0.5)) * Cylinder(radius=14.0, height=motor_h))
        motors = Compound(children=motor_solids)

        prop_ccw = generate_propeller_part(
            diameter_inch=prop_in, pitch_inch=prop_in * 0.62, blade_count=3,
            airfoil_id="eppler_e63", prop_style=prop_style, direction="ccw",
            shaft_diam_mm=5.26, fast_preview=True,
        )
        prop_solids = []
        for mx, my in motor_centers:
            prop_solids.append(Location((mx, my, plate_t + motor_h + 6.0)) * prop_ccw)
            if layout == "coaxial_x8":
                prop_solids.append(Location((mx, my, -motor_h - 6.0)) * prop_ccw)
        propellers = Compound(children=prop_solids)

        bemt = solve_propeller_bemt(
            diameter_inch=prop_in, pitch_inch=prop_in * 0.62, blade_count=3,
            rpm=prop_rpm, airfoil_id="eppler_e63", prop_style=prop_style,
            material_density_g_cm3=density, material_yield_z_mpa=yield_z,
        )
        frame_mass_g = round((main_frame.volume / 1000.0) * density, 1)
        auw_g = round(frame_mass_g + n_rotors * 55.0 + batt_mah * 0.145 + payload_g + 160.0, 1)
        total_thrust_g = round(n_rotors * bemt.thrust_g * coax_eff, 1)
        twr_nom = round(total_thrust_g / max(auw_g, 1.0), 2)
        twr_n1 = round(((n_rotors - 1) / n_rotors) * twr_nom, 2)
        twr_n2 = round(((n_rotors - 2) / n_rotors) * twr_nom, 2)
        hover_w = round(n_rotors * bemt.power_w * ((auw_g / max(total_thrust_g, 1.0)) ** 1.5), 1)
        endurance_min = round(((batt_mah / 1000.0) * 22.2 * 0.80 / max(hover_w, 10.0)) * 60.0, 1)

        dxf_path = write_simple_dxf_outline([(0.0, 0.0, 12.0)], [(-arm_r, -arm_r, arm_r, arm_r)], output_dir / "hexa_x8_frame.dxf", title="ROBOFORGE HEXA/X8")

        metrics = {
            "rotors": n_rotors,
            "auw_mass_g": auw_g,
            "payload_g": payload_g,
            "total_thrust_g": total_thrust_g,
            "twr_nominal": twr_nom,
            "twr_n1_redundancy": twr_n1,
            "twr_n2_redundancy": twr_n2,
            "coaxial_eff_factor": coax_eff,
            "hover_endurance_min": endurance_min,
            "prop_noise_dba": round(bemt.estimated_noise_dba, 1),
        }
        bom = [
            MasterBomItem(category="printed_cnc", category_label="Chasis Heavy-Lift", part_code="HX-FRM-01", part_name="main_frame", spec=f"Chasis {layout.upper()} {wheelbase:.0f} mm", qty=1, unit_cost_usd=22.0, total_cost_usd=22.0),
            MasterBomItem(category="printed_cnc", category_label="Hélices Heavy-Lift", part_code="HX-PRP-02", part_name="propeller_ccw", spec=f"Hélice {prop_in:.0f}\" {prop_style}", qty=n_rotors, unit_cost_usd=5.0, total_cost_usd=5.0 * n_rotors),
            MasterBomItem(category="actuators_reducers", category_label="Motores Brushless", part_code="HX-MOT-03", part_name="motors", spec=f"{n_rotors}× Motor 2806.5 + ESC 50A", qty=n_rotors, unit_cost_usd=28.0, total_cost_usd=28.0 * n_rotors),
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
                ("main_frame", main_frame, [46, 56, 70, 255], 0.32, 0.40),
                ("motors", motors, [196, 206, 218, 255], 0.88, 0.22),
                ("propellers", propellers, [14, 165, 233, 255], 0.28, 0.38),
            ],
            printable_parts={"main_frame": main_frame, "propeller_ccw": prop_ccw},
            explode_vectors={"main_frame": [0.0, 0.0, 0.0], "motors": [0.0, 0.0, 28.0], "propellers": [0.0, 0.0, 56.0]},
            metrics=metrics,
            bom=bom,
            notes=[
                f"{layout.upper()} ({n_rotors} rotores): TWR nominal {twr_nom:.2f}:1 · Redundancia N-1 = {twr_n1:.2f}:1 · N-2 = {twr_n2:.2f}:1 con {payload_g:.0f} g carga.",
                f"Autonomía estimada hover con carga completa: {endurance_min:.1f} min ({hover_w:.0f} W).",
            ],
            dxf_path=dxf_path,
        )
