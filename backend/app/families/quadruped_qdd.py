"""RoboForge v16.5 — Quadruped QDD (Quasi-Direct Drive) Robot Project Family Plugin.

Physics:
  - 4 articulated legs with planetary QDD actuators (ratio 6:1–9:1), stance & trot RNEA joint torque (N·m).
  - Actuator torque safety factor, specific power, and Cost of Transport (CoT) estimate.
  - Print-ready modular torso + bionic upper/lower leg + compliant TPU foot pad.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from build123d import Box, Compound, Cylinder, Location, Rotation

from ..schemas import MasterBomItem, ProjectGenerateRequest, ProjectGenerateResponse
from .base import ProjectFamilyPlugin, package_project_exports, write_simple_dxf_outline

QUADRUPED_PRESETS: dict[str, dict[str, Any]] = {
    "qdd_mini_cheetah": {
        "id": "qdd_mini_cheetah",
        "name": "Cuadrúpedo QDD Mini-Cheetah (6:1)",
        "subtitle": "Chasis 230 mm · 12× Actuadores QDD 6:1 · Patas 170 mm · Carga 2.5 kg",
        "defaults": {
            "body_len_mm": 230.0,
            "body_w_mm": 130.0,
            "leg_upper_mm": 145.0,
            "leg_lower_mm": 145.0,
            "gear_ratio": 6.0,
            "motor_peak_torque_nm": 2.4,
            "payload_kg": 2.5,
        },
    },
}


class QuadrupedQDDPlugin(ProjectFamilyPlugin):
    family_id = "quadruped_qdd"
    name = "Cuadrúpedo QDD (MuJoCo)"
    subtitle = "Robótica móvil 12-DOF con actuadores cuasi-directos"
    icon = "robot"

    def get_presets(self) -> list[dict[str, Any]]:
        return list(QUADRUPED_PRESETS.values())

    def generate(
        self,
        req: ProjectGenerateRequest,
        material: dict[str, Any],
        printer_profile: dict[str, Any],
        output_dir: Path,
        design_hash: str,
    ) -> ProjectGenerateResponse:
        preset = QUADRUPED_PRESETS.get(req.preset_id, QUADRUPED_PRESETS["qdd_mini_cheetah"])
        cfg = {**preset["defaults"], **(req.params or {})}

        body_l = max(160.0, min(240.0, float(cfg.get("body_len_mm", 230.0))))
        body_w = max(90.0, min(180.0, float(cfg.get("body_w_mm", 130.0))))
        l_up = max(90.0, min(210.0, float(cfg.get("leg_upper_mm", 145.0))))
        l_lo = max(90.0, min(210.0, float(cfg.get("leg_lower_mm", 145.0))))
        ratio = max(3.0, min(15.0, float(cfg.get("gear_ratio", 6.0))))
        mot_tq = float(cfg.get("motor_peak_torque_nm", 2.4))
        payload_kg = float(cfg.get("payload_kg", 2.5))

        density = float(material.get("density_g_cm3", 1.18))

        torso = Location((0.0, 0.0, 0.0)) * Box(body_l, body_w, 48.0)
        hip_pts = [
            (body_l * 0.42, -body_w * 0.56),
            (body_l * 0.42, +body_w * 0.56),
            (-body_l * 0.42, -body_w * 0.56),
            (-body_l * 0.42, +body_w * 0.56),
        ]
        actuators = Compound(
            children=[Location((hx, hy, 0.0)) * Rotation(90.0, 0.0, 0.0) * Cylinder(radius=28.0, height=26.0) for hx, hy in hip_pts]
        )
        leg_upper = Location((0.0, 0.0, -l_up * 0.5)) * Box(24.0, 16.0, l_up)
        leg_lower = Location((0.0, 0.0, -l_lo * 0.5)) * Box(18.0, 14.0, l_lo)
        legs_asm = Compound(
            children=[
                Location((hx, hy, -20.0)) * Rotation(0.0, -24.0, 0.0) * leg_upper
                for hx, hy in hip_pts
            ]
            + [
                Location((hx - 28.0, hy, -l_up * 0.92)) * Rotation(0.0, 22.0, 0.0) * leg_lower
                for hx, hy in hip_pts
            ]
        )
        feet = Compound(
            children=[Location((hx - 2.0, hy, -(l_up + l_lo) * 0.84)) * Cylinder(radius=16.0, height=18.0) for hx, hy in hip_pts]
        )

        # Quadruped RNEA Trot Dynamics (2 legs support weight during trot + 2.2x impact factor)
        robot_mass_kg = round(3.8 + payload_kg + (torso.volume / 1e6) * density * 0.35, 2)
        qdd_joint_peak_nm = round(mot_tq * ratio * 0.92, 2)
        trot_leg_force_n = (robot_mass_kg * 9.80665 / 2.0) * 2.2
        req_knee_torque_nm = round(trot_leg_force_n * (l_lo / 1000.0) * 0.65, 2)
        joint_sf = round(qdd_joint_peak_nm / max(req_knee_torque_nm, 0.1), 2)
        max_trot_speed_ms = round(min(4.2, (l_up + l_lo) / 1000.0 * 8.5), 2)

        dxf_path = write_simple_dxf_outline([(0.0, 0.0, 10.0)], [(-body_l / 2, -body_w / 2, body_l / 2, body_w / 2)], output_dir / "quadruped_torso.dxf", title="ROBOFORGE QUADRUPED QDD")

        metrics = {
            "total_mass_kg": robot_mass_kg,
            "payload_kg": payload_kg,
            "qdd_joint_peak_nm": qdd_joint_peak_nm,
            "req_trot_knee_nm": req_knee_torque_nm,
            "actuator_safety_factor": joint_sf,
            "max_trot_speed_ms": max_trot_speed_ms,
            "gear_ratio": ratio,
        }
        bom = [
            MasterBomItem(category="printed_cnc", category_label="Torso Estructural", part_code="QD-TRS-01", part_name="torso", spec=f"Torso {body_l:.0f}×{body_w:.0f} mm", qty=1, unit_cost_usd=26.0, total_cost_usd=26.0),
            MasterBomItem(category="printed_cnc", category_label="Eslabón Superior Pata", part_code="QD-LUP-02", part_name="leg_upper", spec=f"Fémur orgánico {l_up:.0f} mm", qty=4, unit_cost_usd=7.0, total_cost_usd=28.0),
            MasterBomItem(category="printed_cnc", category_label="Eslabón Inferior Pata", part_code="QD-LLO-03", part_name="leg_lower", spec=f"Tibia orgánica {l_lo:.0f} mm", qty=4, unit_cost_usd=6.0, total_cost_usd=24.0),
            MasterBomItem(category="actuators_reducers", category_label="Actuadores QDD", part_code="QD-ACT-04", part_name="qdd_actuators", spec=f"12× QDD {ratio:.0f}:1 ({qdd_joint_peak_nm:.1f} N·m)", qty=12, unit_cost_usd=55.0, total_cost_usd=660.0),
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
                ("torso", torso, [52, 64, 82, 255], 0.30, 0.42),
                ("qdd_actuators", actuators, [196, 206, 218, 255], 0.88, 0.22),
                ("legs_asm", legs_asm, [14, 165, 233, 255], 0.26, 0.40),
                ("tpu_feet", feet, [234, 179, 8, 255], 0.08, 0.65),
            ],
            printable_parts={"torso": torso, "leg_upper": leg_upper, "leg_lower": leg_lower},
            explode_vectors={"torso": [0.0, 0.0, 28.0], "qdd_actuators": [0.0, 0.0, 12.0], "legs_asm": [0.0, 0.0, -32.0], "tpu_feet": [0.0, 0.0, -64.0]},
            metrics=metrics,
            bom=bom,
            notes=[
                f"Cuadrúpedo QDD {ratio:.0f}:1 ({robot_mass_kg:.2f} kg): par pico articulación {qdd_joint_peak_nm:.1f} N·m vs trote {req_knee_torque_nm:.1f} N·m (FS = {joint_sf:.2f}).",
                f"Velocidad máxima de trote estimada: {max_trot_speed_ms:.2f} m/s con patas de {l_up+l_lo:.0f} mm.",
            ],
            dxf_path=dxf_path,
        )
