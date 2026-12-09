"""4WD / Mecanum Autonomous Rover Multi-Project Family Plugin."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from build123d import (
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    Cylinder,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    RectangleRounded,
    extrude,
)

from ..schemas import MasterBomItem, ProjectGenerateRequest, ProjectGenerateResponse
from .base import ProjectFamilyPlugin, package_project_exports

ROVER_PRESETS: dict[str, dict[str, Any]] = {
    "mini_rover_tt": {
        "id": "mini_rover_tt",
        "name": "Mini Rover 4WD (Motorreductores TT + ESP32)",
        "subtitle": "Chasis 165×115 mm · Ruedas Ø65 mm · Imprimible 100%",
        "defaults": {
            "length_mm": 165.0,
            "width_mm": 115.0,
            "wheel_d_mm": 65.0,
            "motor_torque_nm": 0.18,
            "motor_rpm": 140.0,
            "battery_wh": 22.0,
        },
    },
    "mecanum_nema17": {
        "id": "mecanum_nema17",
        "name": "Rover Omnidireccional Mecanum (NEMA 17)",
        "subtitle": "Chasis 215×155 mm · Ruedas Mecanum Ø80 mm · ROS 2",
        "defaults": {
            "length_mm": 215.0,
            "width_mm": 155.0,
            "wheel_d_mm": 80.0,
            "motor_torque_nm": 0.45,
            "motor_rpm": 180.0,
            "battery_wh": 44.0,
        },
    },
    "explorer_lidar": {
        "id": "explorer_lidar",
        "name": "Explorer SLAM 4WD (25GA Metal + Torreta LiDAR)",
        "subtitle": "Chasis 235×170 mm · RPLiDAR A1 · Jetson/RPi 5",
        "defaults": {
            "length_mm": 235.0,
            "width_mm": 170.0,
            "wheel_d_mm": 86.0,
            "motor_torque_nm": 0.65,
            "motor_rpm": 160.0,
            "battery_wh": 66.0,
        },
    },
    "urc_mars_6wd": {
        "id": "urc_mars_6wd",
        "name": "Mars URC 6WD Rocker-Bogie Modular 460 mm (6× Planetario · Lastre Bajo-CoM)",
        "subtitle": "Chasis Modular 2 Piezas 460×195 mm (2×230 mm cama) · 6× Ruedas Ø100×42 mm · 6× 2.0 N·m (12 N·m)",
        "defaults": {
            "length_mm": 460.0,
            "width_mm": 195.0,
            "wheel_d_mm": 100.0,
            "wheel_w_mm": 42.0,
            "motor_torque_nm": 2.0,
            "motor_rpm": 120.0,
            "battery_wh": 360.0,
            "ballast_kg": 2.2,
            "suspension_mode": "rocker_bogie",
        },
    },
}


class Rover4WDPlugin(ProjectFamilyPlugin):
    family_id = "rover_4wd"
    name = "Rovers 4WD & Mecanum"
    subtitle = "Chasis autónomos 2 cubiertas · Tracción 4WD + Torreta LiDAR SLAM"
    icon = "rover"

    def get_presets(self) -> list[dict[str, Any]]:
        return list(ROVER_PRESETS.values())

    def generate(
        self,
        req: ProjectGenerateRequest,
        material: dict[str, Any],
        printer_profile: dict[str, Any],
        output_dir: Path,
        design_hash: str,
    ) -> ProjectGenerateResponse:
        preset = ROVER_PRESETS.get(req.preset_id, ROVER_PRESETS["explorer_lidar"])
        cfg = {**preset["defaults"], **(req.params or {})}

        length = max(130.0, min(480.0, float(cfg.get("length_mm", 215.0))))
        width = max(95.0, min(200.0, float(cfg.get("width_mm", 155.0))))
        wheel_d = max(52.0, min(110.0, float(cfg.get("wheel_d_mm", 80.0))))
        wheel_r = wheel_d / 2.0
        wheel_w = max(18.0, min(48.0, float(cfg.get("wheel_w_mm", 24.0 if wheel_d >= 75.0 else 18.0))))
        motor_torque_nm = float(cfg.get("motor_torque_nm", 0.45))
        motor_rpm = float(cfg.get("motor_rpm", 160.0))
        battery_wh = float(cfg.get("battery_wh", 44.0))
        ballast_kg = max(0.0, float(cfg.get("ballast_kg", 0.0)))
        suspension_mode = str(cfg.get("suspension_mode", "rigid")).strip().lower()
        if suspension_mode not in ("rigid", "rocker_bogie", "ackerman"):
            suspension_mode = "rigid"

        is_6wd = suspension_mode == "rocker_bogie"
        n_wheels = 6 if is_6wd else 4
        modular_2pc = length > 244.0
        half_l = length * 0.5 if modular_2pc else length

        deck_t = 5.0
        z_low = max(24.0, wheel_r - 12.0)
        deck_gap = 38.0
        z_up = z_low + deck_t + deck_gap

        so_x = length * 0.40
        so_y = width * 0.40
        standoff_pts = [(-so_x, -so_y), (-so_x, so_y), (so_x, -so_y), (so_x, so_y)]
        axle_x = 170.0 if (modular_2pc and is_6wd) else (length * (0.37 if is_6wd else 0.30))

        # 1. Lower Chassis Deck (single-piece or v21.0 2-piece bolted modular <= 235 mm per half)
        if modular_2pc:
            half_so_x = half_l * 0.36
            with BuildSketch(Plane.XY) as low_sk:
                RectangleRounded(half_l, width, radius=10.0)
                for sx in (-half_so_x, half_so_x):
                    for sy in (-so_y, so_y):
                        with Locations((sx, sy)):
                            Circle(radius=1.7, mode=Mode.SUBTRACT)
                # Bolted center splice M4 holes along inner mating flange
                for sy in (-width * 0.30, 0.0, width * 0.30):
                    with Locations((-half_l * 0.44, sy)):
                        Circle(radius=2.15, mode=Mode.SUBTRACT)
                with Locations((0.0, 0.0)):
                    RectangleRounded(half_l * 0.46, width * 0.42, radius=5.0, mode=Mode.SUBTRACT)
            with BuildPart() as low_bp:
                extrude(low_sk.sketch.faces()[0].moved(Location((0.0, 0.0, z_low))), amount=deck_t)
            lower_half = low_bp.part
            for sx in (-half_l * 0.24, half_l * 0.24):
                for sy in (-width / 2.0 + 6.0, width / 2.0 - 6.0):
                    lower_half = lower_half + Location((sx, sy, z_low - 8.0)) * Box(24.0, 8.0, 18.0)
            chassis_lower_print = Location((0.0, 0.0, 0.0), (180.0, 0.0, 0.0)) * lower_half
            chassis_lower = Compound(
                children=[
                    Location((-half_l * 0.5 - 0.2, 0.0, 0.0)) * lower_half,
                    Location((+half_l * 0.5 + 0.2, 0.0, 0.0)) * lower_half,
                ]
            )

            with BuildSketch(Plane.XY) as up_sk:
                RectangleRounded(half_l * 0.96, width * 0.92, radius=10.0)
                for sx in (-half_so_x, half_so_x):
                    for sy in (-so_y, so_y):
                        with Locations((sx, sy)):
                            Circle(radius=1.7, mode=Mode.SUBTRACT)
                with Locations((0.0, 0.0)):
                    Circle(radius=16.0, mode=Mode.SUBTRACT)
            with BuildPart() as up_bp:
                extrude(up_sk.sketch.faces()[0].moved(Location((0.0, 0.0, z_up))), amount=deck_t)
            upper_half = up_bp.part
            chassis_upper_print = upper_half
            chassis_upper = Compound(
                children=[
                    Location((-half_l * 0.5 - 0.2, 0.0, 0.0)) * upper_half,
                    Location((+half_l * 0.5 + 0.2, 0.0, 0.0)) * upper_half,
                ]
            )
            standoff_pts = [
                (-half_l * 0.5 - 0.2 + sx, sy)
                for sx in (-half_so_x, half_so_x)
                for sy in (-so_y, so_y)
            ] + [
                (+half_l * 0.5 + 0.2 + sx, sy)
                for sx in (-half_so_x, half_so_x)
                for sy in (-so_y, so_y)
            ]
        else:
            with BuildSketch(Plane.XY) as low_sk:
                RectangleRounded(length, width, radius=10.0)
                with Locations(*standoff_pts):
                    Circle(radius=1.7, mode=Mode.SUBTRACT)
                for cx in (-length * 0.22, length * 0.22):
                    with Locations((cx, 0.0)):
                        RectangleRounded(length * 0.26, width * 0.42, radius=5.0, mode=Mode.SUBTRACT)
            with BuildPart() as low_bp:
                extrude(low_sk.sketch.faces()[0].moved(Location((0.0, 0.0, z_low))), amount=deck_t)
            chassis_lower = low_bp.part
            for sx in (-axle_x, axle_x):
                for sy in (-width / 2.0 + 6.0, width / 2.0 - 6.0):
                    rib = Location((sx, sy, z_low - 8.0)) * Box(24.0, 8.0, 18.0)
                    chassis_lower = chassis_lower + rib
            chassis_lower_print = Location((0.0, 0.0, 0.0), (180.0, 0.0, 0.0)) * chassis_lower

            # 2. Upper Electronics Deck (ESP32 / Raspberry Pi / Battery bay)
            with BuildSketch(Plane.XY) as up_sk:
                RectangleRounded(length * 0.94, width * 0.92, radius=10.0)
                with Locations(*standoff_pts):
                    Circle(radius=1.7, mode=Mode.SUBTRACT)
                with Locations((0.0, 0.0)):
                    Circle(radius=16.0, mode=Mode.SUBTRACT)
            with BuildPart() as up_bp:
                extrude(up_sk.sketch.faces()[0].moved(Location((0.0, 0.0, z_up))), amount=deck_t)
            chassis_upper = up_bp.part
            chassis_upper_print = chassis_upper

        # 3. 4x Deck Standoffs (non-overlapping Z between lower and upper decks)
        standoffs = Compound(
            children=[
                Location((sx, sy, z_low + deck_t + deck_gap / 2.0)) * Cylinder(radius=3.5, height=deck_gap - 0.8)
                for sx, sy in standoff_pts
            ]
        )

        # 4. LiDAR / Camera Turret Mount cleanly atop upper deck (z > z_up + deck_t + 0.5)
        turret_z = z_up + deck_t + 0.6
        turret_base = Location((length * 0.14, 0.0, turret_z + 10.0)) * Cylinder(radius=28.0, height=20.0)
        turret_ring = Location((length * 0.14, 0.0, turret_z + 22.0)) * (
            Cylinder(radius=31.0, height=6.0) - Cylinder(radius=21.0, height=10.0)
        )
        lidar_turret = turret_base + turret_ring

        # 5. Printable Wheel Hub (1 spare template for STL pack + 4 placed wheels cleanly outside width/2)
        with BuildSketch(Plane.XY) as w_sk:
            Circle(radius=wheel_r)
            Circle(radius=4.0, mode=Mode.SUBTRACT)
            for k in range(6):
                ka = math.radians(k * 60.0)
                with Locations((wheel_r * 0.55 * math.cos(ka), wheel_r * 0.55 * math.sin(ka))):
                    Circle(radius=wheel_r * 0.16, mode=Mode.SUBTRACT)
        with BuildPart() as w_bp:
            extrude(w_sk.sketch.faces()[0], amount=wheel_w)
        rover_wheel_raw = w_bp.part

        rot_wheel = Location((0.0, 0.0, 0.0), (90.0, 0.0, 0.0))
        extra_y_clear = 16.0 if (modular_2pc and is_6wd) else (12.0 if suspension_mode in ("rocker_bogie", "ackerman") else 4.0)
        wheel_y_off = width / 2.0 + wheel_w / 2.0 + extra_y_clear
        # v20.0/v21.0: true 6WD wheel layout (front, middle bogie, rear) when suspension_mode == 'rocker_bogie'!
        wheel_xs = (-axle_x, 0.0, axle_x) if is_6wd else (-axle_x, axle_x)
        wheel_solids = [
            Location((sx, sy, wheel_r)) * (rot_wheel * (Location((0.0, 0.0, -wheel_w / 2.0)) * rover_wheel_raw))
            for sx in wheel_xs
            for sy in (-wheel_y_off, wheel_y_off)
        ]
        wheels_4wd = Compound(children=wheel_solids)

        # 5b. Optional v13.0/v21.0 Suspension / Steering 3D Mechanism (Rocker-Bogie or Ackerman)
        extra_nodes: list[tuple[str, Part | Compound, list[int], float, float]] = []
        extra_printable: dict[str, Part] = {}
        extra_explode: dict[str, list[float]] = {}
        extra_bom: list[MasterBomItem] = []

        if suspension_mode == "rocker_bogie":
            # Articulated Rocker-Bogie side linkage arms mounted cleanly between chassis wall and wheels
            arm_y = width / 2.0 + (7.5 if modular_2pc else 5.5)
            arm_z = wheel_r + 12.0
            if modular_2pc:
                # 2-piece bolted modular rocker + bogie linkage (each half <= 190 mm -> fits 256 mm bed 6/6 DFM PASS!)
                half_span = axle_x + 18.0
                rocker_half_print = (
                    Location((0.0, 0.0, 3.0)) * Box(half_span, 12.0, 6.0)
                    + Location((-axle_x * 0.5, -5.0, 3.0)) * Box(14.0, 14.0, 6.0)
                    + Location((+axle_x * 0.5, -5.0, 3.0)) * Box(14.0, 14.0, 6.0)
                )
                rot_arm = Location((0.0, 0.0, 0.0), (90.0, 0.0, 0.0))
                arm_parts = []
                for side_y in (-arm_y, +arm_y):
                    for seg_x in (-axle_x * 0.5 - 0.5, +axle_x * 0.5 + 0.5):
                        arm_parts.append(
                            Location((seg_x, side_y, arm_z)) * (rot_arm * (Location((0.0, 0.0, -3.0)) * rocker_half_print))
                        )
                extra_nodes.append(("suspension_rocker_bogie", Compound(children=arm_parts), [234, 88, 12, 255], 0.65, 0.32))
                extra_printable["rocker_bogie_arm"] = rocker_half_print
                extra_explode["suspension_rocker_bogie"] = [0.0, 0.0, -18.0]
                extra_bom.append(
                    MasterBomItem(
                        category="printed_cnc",
                        category_label="Suspensión Rocker-Bogie Modular",
                        part_code="ROV-SUS-08",
                        part_name="rocker_bogie_arm",
                        spec=f"Brazo Rocker-Bogie modular 2 piezas {half_span:.0f} mm (4 segmentos izq/der)",
                        qty=4,
                        unit_cost_usd=3.80,
                        total_cost_usd=15.20,
                    )
                )
            else:
                arm_span = axle_x * 2.0 + 18.0
                rocker_raw = (
                    Location((0.0, 0.0, 0.0)) * Box(arm_span, 5.5, 11.0)
                    + Location((-axle_x, 0.0, -6.0)) * Box(14.0, 5.5, 16.0)
                    + Location((+axle_x, 0.0, -6.0)) * Box(14.0, 5.5, 16.0)
                    + Location((0.0, 0.0, 9.0)) * Box(20.0, 5.5, 12.0)
                )
                rocker_l = Location((0.0, -arm_y, arm_z)) * rocker_raw
                rocker_r = Location((0.0, +arm_y, arm_z)) * rocker_raw
                extra_nodes.append(("suspension_rocker_bogie", Compound(children=[rocker_l, rocker_r]), [234, 88, 12, 255], 0.65, 0.32))
                extra_printable["rocker_bogie_arm"] = rocker_raw
                extra_explode["suspension_rocker_bogie"] = [0.0, 0.0, -18.0]
                extra_bom.append(
                    MasterBomItem(
                        category="printed_cnc",
                        category_label="Suspensión Rocker-Bogie",
                        part_code="ROV-SUS-08",
                        part_name="rocker_bogie_arm",
                        spec=f"Brazo basculante Rocker-Bogie {arm_span:.0f} mm (par izq/der)",
                        qty=2,
                        unit_cost_usd=3.80,
                        total_cost_usd=7.60,
                    )
                )
        elif suspension_mode == "ackerman":
            # Front Ackerman steering knuckles + tie-rod cleanly positioned forward of chassis lower deck
            knuckle_y = width / 2.0 + 5.5
            knuckle_raw = (
                Location((0.0, 0.0, 0.0)) * Box(18.0, 6.0, 18.0)
                + Location((9.0, 0.0, 4.0)) * Box(12.0, 6.0, 8.0)
            )
            knuckle_l = Location((axle_x, -knuckle_y, wheel_r)) * knuckle_raw
            knuckle_r = Location((axle_x, +knuckle_y, wheel_r)) * knuckle_raw
            tie_rod = Location((axle_x + 12.0, 0.0, wheel_r + 4.0)) * Box(5.0, knuckle_y * 2.0, 5.0)
            extra_nodes.append(("steering_ackerman", Compound(children=[knuckle_l, knuckle_r, tie_rod]), [245, 158, 11, 255], 0.72, 0.28))
            extra_printable["ackerman_knuckle"] = knuckle_raw
            extra_explode["steering_ackerman"] = [42.0, 0.0, -10.0]
            extra_bom.append(
                MasterBomItem(
                    category="printed_cnc",
                    category_label="Dirección Ackerman",
                    part_code="ROV-ACK-08",
                    part_name="ackerman_knuckle",
                    spec="Manguetas de dirección Ackerman + barra de acople (par)",
                    qty=2,
                    unit_cost_usd=3.40,
                    total_cost_usd=6.80,
                )
            )

        # Real 4WD / 6WD Traction & Slope Physics
        density = float(material.get("density_g_cm3", 1.29))
        printed_g = (chassis_lower.volume + chassis_upper.volume + lidar_turret.volume + n_wheels * rover_wheel_raw.volume) / 1000.0 * density
        if preset["id"] == "mini_rover_tt":
            hardware_g = 420.0
        elif preset["id"] == "mecanum_nema17":
            hardware_g = 1150.0
        elif preset["id"] == "urc_mars_6wd":
            # 6x planetary gearmotors (2700g) + 360 Wh Li-Ion low-CoM pack (2100g) + electronics/wiring (450g) + ballast
            hardware_g = 5250.0 + ballast_kg * 1000.0
        else:
            hardware_g = 1480.0 + ballast_kg * 1000.0
        total_mass_g = round(printed_g + hardware_g, 1)
        total_mass_kg = total_mass_g / 1000.0
        total_torque_nm = round(n_wheels * motor_torque_nm, 2)
        stall_torque_nm = round(total_torque_nm * 2.0, 2)
        tractive_force_n = total_torque_nm / max(wheel_r / 1000.0, 0.01)
        traction_eff = 0.80 if is_6wd else 0.72
        sin_slope = min(0.85, (tractive_force_n * traction_eff) / max(total_mass_kg * 9.81, 0.1))
        max_climb_deg = round(math.degrees(math.asin(sin_slope)), 1)
        # Required torque for a 20° reference climb (gravity + rolling resistance Crr=0.06)
        slope_20 = math.radians(20.0)
        climb_force_20_n = total_mass_kg * 9.81 * (math.sin(slope_20) + 0.06 * math.cos(slope_20))
        climb_torque_nm = round(climb_force_20_n * (wheel_r / 1000.0), 3)
        max_speed_m_s = round((motor_rpm / 60.0) * math.pi * (wheel_d / 1000.0), 2)
        runtime_min = round((battery_wh / max(8.0, total_mass_kg * 12.0)) * 60.0, 1)
        com_aft_offset_mm = 45.0 if (modular_2pc and ballast_kg > 0.0) else 0.0

        # Structural chassis & suspension arm bending safety factor under payload + 2.5g bump load
        yield_xy_mpa = float(material.get("yield_xy_mpa", 55.0))
        f_bump_n = total_mass_kg * 9.81 * 2.5
        span_m = max(0.05, (axle_x * 2.0) / 1000.0)
        m_chassis_nm = f_bump_n * span_m / 6.0
        b_eff_m = (width * (1.0 - 0.42)) / 1000.0
        z_decks_m3 = 2.0 * (b_eff_m * ((deck_t / 1000.0) ** 2) / 6.0)
        sigma_chassis_mpa = (m_chassis_nm / max(z_decks_m3, 1e-10)) / 1e6
        sigma_arm_mpa = 0.0
        if suspension_mode == "rocker_bogie":
            f_wheel_n = f_bump_n / max(n_wheels, 4)
            arm_lever_m = (axle_x * 0.5) / 1000.0 if modular_2pc else (axle_x * 0.65) / 1000.0
            arm_t_m = 0.006 if modular_2pc else 0.0055
            arm_h_m = 0.012 if modular_2pc else 0.011
            z_arm_m3 = (arm_t_m * (arm_h_m ** 2)) / 6.0
            sigma_arm_mpa = ((f_wheel_n * arm_lever_m) / max(z_arm_m3, 1e-10)) / 1e6
        peak_bending_mpa = max(sigma_chassis_mpa, sigma_arm_mpa, 0.1)
        safety_factor = round(min(25.0, yield_xy_mpa / peak_bending_mpa), 2)

        metrics = {
            "total_mass_g": total_mass_g,
            "total_torque_nm": total_torque_nm,
            "stall_torque_nm": stall_torque_nm,
            "climb_torque_nm": climb_torque_nm,
            "max_climb_deg": max_climb_deg,
            "max_slope_deg": max_climb_deg,
            "max_speed_m_s": max_speed_m_s,
            "runtime_min": runtime_min,
            "wheelbase_mm": round(axle_x * 2.0, 1),
            "chassis_length_mm": round(length, 1),
            "wheel_d_mm": round(wheel_d, 1),
            "wheel_w_mm": round(wheel_w, 1),
            "wheel_count": n_wheels,
            "modular_2pc": modular_2pc,
            "com_aft_offset_mm": com_aft_offset_mm,
            "suspension_mode": suspension_mode,
            "safety_factor": safety_factor,
        }

        chassis_qty = 2 if modular_2pc else 1
        bom = [
            MasterBomItem(
                category="printed_cnc",
                category_label="Chasis Modular 2 Piezas" if modular_2pc else "Chasis Impreso 3D",
                part_code="ROV-LOW-01",
                part_name="chassis_lower",
                spec=f"{'2× Semicubierta' if modular_2pc else 'Cubierta'} inferior {half_l:.0f}×{width:.0f} mm (ensamblado {length:.0f} mm · {material.get('name', req.material_id)})",
                qty=chassis_qty,
                unit_cost_usd=6.80,
                total_cost_usd=round(6.80 * chassis_qty, 2),
            ),
            MasterBomItem(
                category="printed_cnc",
                category_label="Chasis Modular 2 Piezas" if modular_2pc else "Chasis Impreso 3D",
                part_code="ROV-TOP-02",
                part_name="chassis_upper",
                spec=f"{'2× Semicubierta' if modular_2pc else 'Cubierta'} electrónica superior {half_l * 0.96:.0f}×{width * 0.92:.0f} mm",
                qty=chassis_qty,
                unit_cost_usd=5.40,
                total_cost_usd=round(5.40 * chassis_qty, 2),
            ),
            MasterBomItem(
                category="printed_cnc",
                category_label="Chasis Impreso 3D",
                part_code="ROV-LID-03",
                part_name="lidar_turret",
                spec="Torreta LiDAR SLAM / Cámara Ø62 mm",
                qty=1,
                unit_cost_usd=3.10,
                total_cost_usd=3.10,
            ),
            MasterBomItem(
                category="printed_cnc",
                category_label="Chasis Impreso 3D",
                part_code="ROV-WHL-04",
                part_name="rover_wheel",
                spec=f"Rueda imprimible Ø{wheel_d:.0f} mm × {wheel_w:.0f} mm (x{n_wheels})",
                qty=n_wheels,
                unit_cost_usd=2.50,
                total_cost_usd=round(2.50 * n_wheels, 2),
            ),
            MasterBomItem(
                category="actuators_reducers",
                category_label=f"Tracción {n_wheels}WD",
                part_code="ROV-MOT-05",
                part_name=f"Motores Tracción {n_wheels}WD (x{n_wheels})",
                spec=f"{motor_torque_nm:.2f} N·m cont ({motor_torque_nm*2:.1f} N·m pico) · {motor_rpm:.0f} RPM c/u",
                qty=n_wheels,
                unit_cost_usd=28.00 if is_6wd else 14.00,
                total_cost_usd=round((28.00 if is_6wd else 14.00) * n_wheels, 2),
            ),
            MasterBomItem(
                category="electronics_wiring",
                category_label="Control & Navegación",
                part_code="ROV-MCU-06",
                part_name="Controlador ESP32 / RPi + Drivers + Batería Bajo-CoM",
                spec=f"Pack Li-Ion {battery_wh:.0f} Wh{' + lastre bajo-CoM ' + f'{ballast_kg:.1f} kg' if ballast_kg > 0 else ''} + Driver {n_wheels} canales",
                qty=1,
                unit_cost_usd=125.00 if is_6wd else 58.00,
                total_cost_usd=125.00 if is_6wd else 58.00,
            ),
            MasterBomItem(
                category="fasteners_hardware",
                category_label="Tornillería",
                part_code="ROV-HW-07",
                part_name="Separadores M3×38mm + Tornillería M3/M4 Empalme",
                spec=f"{len(standoff_pts)}× Standoff latón M3 + tornillería M4 empalme modular",
                qty=1,
                unit_cost_usd=7.80 if modular_2pc else 5.20,
                total_cost_usd=7.80 if modular_2pc else 5.20,
            ),
        ]

        bom.extend(extra_bom)

        node_specs = [
            ("chassis_lower", chassis_lower, [56, 72, 94, 255], 0.55, 0.34),
            ("chassis_upper", chassis_upper, [64, 156, 198, 255], 0.52, 0.34),
            ("standoffs", standoffs, [218, 174, 58, 255], 0.88, 0.24),
            ("lidar_turret", lidar_turret, [34, 40, 50, 255], 0.65, 0.32),
            ("wheels_4wd", wheels_4wd, [28, 32, 38, 255], 0.18, 0.78),
            *extra_nodes,
        ]
        printable_parts = {
            "chassis_lower": chassis_lower_print,
            "chassis_upper": chassis_upper_print,
            "lidar_turret": lidar_turret,
            "rover_wheel": rover_wheel_raw,
            **extra_printable,
        }
        explode_vectors = {
            "chassis_lower": [0.0, 0.0, -28.0],
            "chassis_upper": [0.0, 0.0, 44.0],
            "standoffs": [0.0, 0.0, 18.0],
            "lidar_turret": [0.0, 0.0, 82.0],
            "wheels_4wd": [0.0, 0.0, -48.0],
            **extra_explode,
        }

        return package_project_exports(
            family_id=self.family_id,
            preset_id=preset["id"],
            name=preset["name"],
            design_hash=design_hash,
            req=req,
            material=material,
            printer_profile=printer_profile,
            output_dir=output_dir,
            node_specs=node_specs,
            printable_parts=printable_parts,
            explode_vectors=explode_vectors,
            metrics=metrics,
            bom=bom,
            notes=[
                f"Suspensión/Dirección: {suspension_mode.upper()} · Tracción 4WD total: {total_torque_nm:.2f} N·m (requerido a 20°: {climb_torque_nm:.2f} N·m).",
                f"Pendiente máxima estimada: {max_climb_deg:.1f}° · Velocidad punta: {max_speed_m_s:.2f} m/s · Autonomía: {runtime_min:.0f} min.",
            ],
        )
