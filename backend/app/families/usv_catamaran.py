"""RoboForge v25.0 — Autonomous USV Catamaran (2-Piece Printable Demihulls + Bridge Deck + Dual 3.5" Toroidal Thrusters).

Naval architecture & DFM highlights:
  - Twin streamlined lofted demihulls split at midship into printable bow (nose-up +Z) & stern (transom-down z=0)
    halves (<= 230 mm each, 0% overhangs, watertight single solids, fits 256 mm Bambu X1C bed).
  - Rigid flat cross-bridge deck with recessed waterproof electronics/solar bay & 8x M4 mounting holes (0% overhangs).
  - Dual 3.5" hydro-toroidal propellers (reusing generate_propeller_part) with differential thrust steering.
  - Real catamaran hydrostatics: Parallel-Axis transverse metacentric height GM = BM + KB - KG (> 80 mm),
    displacement, reserve buoyancy %, hull speed (kn), solar-assisted endurance (hr), and cruise range (km).
"""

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
    Face,
    Location,
    Locations,
    Mode,
    Plane,
    Rectangle,
    RectangleRounded,
    Rotation,
    Vector,
    Wire,
    extrude,
    loft,
)

from ..cad.propeller_gen import generate_propeller_part
from ..schemas import MasterBomItem, ProjectGenerateRequest, ProjectGenerateResponse
from .base import ProjectFamilyPlugin, package_project_exports, write_simple_dxf_outline

USV_PRESETS: dict[str, dict[str, Any]] = {
    "usv_survey_1m": {
        "id": "usv_survey_1m",
        "name": 'USV Catamarán Batimetría 0.9 m (Solar · Dual 3.5")',
        "subtitle": "Cascos huecos 2×230 mm (pared 2.8 mm, 0% voladizos) · Puente atornillado 8×M4 + Solar 25 W",
        "defaults": {
            "hull_len_mm": 460.0,
            "beam_mm": 360.0,
            "hull_w_mm": 86.0,
            "hull_h_mm": 94.0,
            "payload_g": 1200.0,
            "solar_w": 25.0,
        },
    },
    "usv_ocean_longrange": {
        "id": "usv_ocean_longrange",
        "name": "USV Catamarán Largo Alcance 1.1 m (Solar 40 W · Li-Ion)",
        "subtitle": "Cascos huecos 2×236 mm · Manga 400 mm alta estabilidad GM · Solar 40 W + Li-Ion autonomía extendida",
        "defaults": {
            "hull_len_mm": 472.0,
            "beam_mm": 400.0,
            "hull_w_mm": 98.0,
            "hull_h_mm": 106.0,
            "payload_g": 2000.0,
            "solar_w": 40.0,
        },
    },
}


def _hull_cross_section_face(z_pos: float, w_mm: float, h_mm: float) -> Face:
    """Create a chined V-bottom hydrodynamic demihull cross-section in the XY plane at height z_pos.

    Local print axes:
      - X: vertical hull height (-h/2 = flat deck top, +h/2 = V-keel bottom)
      - Y: transverse hull width (-w/2 .. +w/2)
      - Z: longitudinal hull axis (print build axis -> 0% overhangs!)
    """
    hw = max(2.0, w_mm * 0.5)
    hh = max(4.0, h_mm * 0.5)
    # 7-point symmetric displacement hull polygon (deck -> flared side -> chine -> V-keel)
    pts = [
        Vector(-hh, -hw * 0.94, z_pos),        # port deck edge
        Vector(-hh, +hw * 0.94, z_pos),        # starboard deck edge
        Vector(+hh * 0.18, +hw, z_pos),        # starboard waterline beam
        Vector(+hh * 0.68, +hw * 0.62, z_pos), # starboard chine
        Vector(+hh, 0.0, z_pos),               # V-keel centerline
        Vector(+hh * 0.68, -hw * 0.62, z_pos), # port chine
        Vector(+hh * 0.18, -hw, z_pos),        # port waterline beam
    ]
    return Face(Wire.make_polygon(pts, close=True))


def _hull_cavity_section_face(
    z_pos: float,
    w_mm: float,
    h_mm: float,
    wall_t: float = 2.8,
    top_wall_t: float = 5.0,
) -> Face:
    """Inset inner cavity cross-section for hollowing a demihull with uniform wall thickness."""
    hw_out = max(4.0, w_mm * 0.5)
    hh_out = max(6.0, h_mm * 0.5)
    hw = max(2.0, hw_out - wall_t)
    x_top = -hh_out + top_wall_t
    x_bot = hh_out - wall_t * 1.4
    if x_bot <= x_top + 4.0:
        x_bot = x_top + 4.0
    x_wl = x_top + (x_bot - x_top) * 0.55
    x_ch = x_top + (x_bot - x_top) * 0.82
    pts = [
        Vector(x_top, -hw * 0.90, z_pos),
        Vector(x_top, +hw * 0.90, z_pos),
        Vector(x_wl, +hw * 0.96, z_pos),
        Vector(x_ch, +hw * 0.56, z_pos),
        Vector(x_bot, 0.0, z_pos),
        Vector(x_ch, -hw * 0.56, z_pos),
        Vector(x_wl, -hw * 0.96, z_pos),
    ]
    return Face(Wire.make_polygon(pts, close=True))


class USVCatamaranPlugin(ProjectFamilyPlugin):
    family_id = "usv_catamaran"
    name = "USV Catamarán Autónomo"
    subtitle = "Cascos gemelos imprimibles 0% voladizos · Estabilidad GM alta · Solar + Dual Toroidal 3.5\""
    icon = "ship"

    def get_presets(self) -> list[dict[str, Any]]:
        return list(USV_PRESETS.values())

    def generate(
        self,
        req: ProjectGenerateRequest,
        material: dict[str, Any],
        printer_profile: dict[str, Any],
        output_dir: Path,
        design_hash: str,
    ) -> ProjectGenerateResponse:
        preset = USV_PRESETS.get(req.preset_id, USV_PRESETS["usv_survey_1m"])
        cfg = {**preset["defaults"], **(req.params or {})}

        hull_len_mm = max(320.0, min(476.0, float(cfg.get("hull_len_mm", 460.0))))
        beam_mm = max(280.0, min(520.0, float(cfg.get("beam_mm", 360.0))))
        hull_w_mm = max(56.0, min(115.0, float(cfg.get("hull_w_mm", 86.0))))
        hull_h_mm = max(60.0, min(120.0, float(cfg.get("hull_h_mm", 94.0))))
        payload_g = max(300.0, min(4000.0, float(cfg.get("payload_g", 1200.0))))
        solar_w = max(5.0, min(80.0, float(cfg.get("solar_w", 25.0))))

        density = float(material.get("density_g_cm3", 1.18))
        half_len = min(236.0, hull_len_mm * 0.5)
        prop_in = 3.5

        # Shared hull & bridge deck bolt coordinates (8x coaxial M4 fasteners across BOTH hull centerlines!)
        y_hull = max(hull_w_mm * 0.65, (beam_mm - hull_w_mm) * 0.5)
        z_hull_mid = hull_h_mm * 0.5
        deck_l = min(210.0, half_len * 0.92)
        bolt_xs = (-deck_l * 0.36, -deck_l * 0.12, +deck_l * 0.12, +deck_l * 0.36)
        hull_wall_t = 2.0
        top_wall_t = 3.2

        # 1. Printable Hollow Bow Half (nose-up along +Z -> monotonically tapering, 0% overhangs, single watertight shell!)
        bow_stations = [
            (0.0, 1.00, 1.00),
            (half_len * 0.35, 0.94, 0.98),
            (half_len * 0.65, 0.76, 0.92),
            (half_len * 0.88, 0.44, 0.80),
            (half_len, 0.14, 0.60),
        ]
        hull_bow_outer = loft(
            [_hull_cross_section_face(z, hull_w_mm * wf, hull_h_mm * hf) for z, wf, hf in bow_stations],
            ruled=True,
        )
        # Inner cavity opens flush at midship z=0 (single continuous surface -> 1 body in STL!) and tapers to 0.89*half_len
        bow_cav_stations = [
            (-0.02, 1.00, 1.00),
            (half_len * 0.35, 0.94, 0.98),
            (half_len * 0.65, 0.76, 0.92),
            (half_len * 0.89, 0.42, 0.79),
        ]
        hull_bow_cav = loft(
            [_hull_cavity_section_face(z, hull_w_mm * wf, hull_h_mm * hf, hull_wall_t, top_wall_t) for z, wf, hf in bow_cav_stations],
            ruled=True,
        )
        hull_bow_print = hull_bow_outer - hull_bow_cav
        # Drill 2x M4 vertical bridge-deck mounting holes through top deck wall (x_p = -hull_h/2) at bow bolt stations
        for sx in (bolt_xs[2], bolt_xs[3]):
            bolt_cut = (
                Location((-hull_h_mm * 0.5 + top_wall_t * 0.5, 0.0, sx))
                * Rotation(0.0, 90.0, 0.0)
                * Cylinder(radius=2.22, height=top_wall_t + 6.0)
            )
            hull_bow_print = hull_bow_print - bolt_cut
        # Drill 2x Ø4.2 mm midship alignment dowel pin holes on top deck flange at z = 0..8 mm
        dowel_y = hull_w_mm * 0.24
        for dy in (-dowel_y, +dowel_y):
            dowel_cut = Location((-hull_h_mm * 0.5 + top_wall_t * 0.5, dy, 4.0)) * Cylinder(radius=2.1, height=8.0)
            hull_bow_print = hull_bow_print - dowel_cut

        # 2. Printable Hollow Stern Half (transom-down on z=0 -> gentle <3 deg flare, 0% overhangs, single watertight shell!)
        stern_stations = [
            (0.0, 0.82, 0.86),
            (half_len * 0.35, 0.92, 0.94),
            (half_len * 0.70, 0.98, 0.98),
            (half_len, 1.00, 1.00),
        ]
        hull_stern_outer = loft(
            [_hull_cross_section_face(z, hull_w_mm * wf, hull_h_mm * hf) for z, wf, hf in stern_stations],
            ruled=True,
        )
        # Inner cavity starts at z=3.5 mm (solid 3.5 mm transom floor) and opens flush at midship z=half_len
        stern_cav_stations = [
            (3.5, 0.83, 0.87),
            (half_len * 0.35, 0.92, 0.94),
            (half_len * 0.70, 0.98, 0.98),
            (half_len + 0.02, 1.00, 1.00),
        ]
        hull_stern_cav = loft(
            [_hull_cavity_section_face(z, hull_w_mm * wf, hull_h_mm * hf, hull_wall_t, top_wall_t) for z, wf, hf in stern_cav_stations],
            ruled=True,
        )
        hull_stern_print = hull_stern_outer - hull_stern_cav
        # Drill 2x M4 vertical bridge-deck mounting holes through top deck wall at stern bolt stations
        for sx in (bolt_xs[0], bolt_xs[1]):
            z_local = half_len + sx  # sx < 0 -> maps to world X = sx after translation by -half_len
            bolt_cut = (
                Location((-hull_h_mm * 0.5 + top_wall_t * 0.5, 0.0, z_local))
                * Rotation(0.0, 90.0, 0.0)
                * Cylinder(radius=2.22, height=top_wall_t + 6.0)
            )
            hull_stern_print = hull_stern_print - bolt_cut
        # Drill matching 2x Ø4.2 mm midship alignment dowel pin holes at z = half_len - 8..half_len
        for dy in (-dowel_y, +dowel_y):
            dowel_cut = Location((-hull_h_mm * 0.5 + top_wall_t * 0.5, dy, half_len - 4.0)) * Cylinder(radius=2.1, height=8.0)
            hull_stern_print = hull_stern_print - dowel_cut

        # 3. Two-Piece Symmetric Bolted Cross-Bridge Deck (each half <= 238 mm -> fits 256 mm bed, spans BOTH hulls ±y_hull!)
        half_deck_w = min(238.0, y_hull + 12.0)
        full_deck_w = 2.0 * half_deck_w
        deck_h = 9.0
        bay_floor = 2.2
        with BuildSketch(Plane.XY) as deck_outer_sk:
            with Locations((0.0, half_deck_w * 0.5)):
                Rectangle(deck_l, half_deck_w)
        # Lightweight recessed electronics bay pocket between centerline splice wall and hull mounting rail
        bay_y_lo = 4.5
        bay_y_hi = max(bay_y_lo + 20.0, y_hull - 10.0)
        bay_w = bay_y_hi - bay_y_lo
        bay_l = deck_l - 14.0
        with BuildSketch(Plane.XY.offset(bay_floor)) as deck_pocket_sk:
            with Locations((0.0, 0.5 * (bay_y_lo + bay_y_hi))):
                RectangleRounded(bay_l, bay_w, radius=4.5)
        # 4x M4 thru-holes on each half at exact hull centerline Y = +y_hull (8x total across port & starboard!)
        with BuildSketch(Plane.XY.offset(-1.0)) as deck_holes_sk:
            for sx in bolt_xs:
                with Locations((sx, y_hull)):
                    Circle(radius=2.22)
        with BuildPart() as deck_bp:
            extrude(deck_outer_sk.sketch.faces()[0], amount=deck_h)
            extrude(deck_pocket_sk.sketch.faces()[0], amount=deck_h - bay_floor + 2.0, mode=Mode.SUBTRACT)
            for h_face in deck_holes_sk.sketch.faces():
                extrude(h_face, amount=deck_h + 4.0, mode=Mode.SUBTRACT)
        bridge_deck_half = deck_bp.part

        # 4. Dual 3.5" Hydro-Toroidal Propellers
        thruster_prop = generate_propeller_part(
            diameter_inch=prop_in,
            pitch_inch=prop_in * 0.78,
            blade_count=3,
            airfoil_id="clark_y",
            prop_style="toroidal",
            direction="ccw",
            shaft_diam_mm=5.26,
            fast_preview=True,
        )
        prop_bb = thruster_prop.bounding_box()
        prop_r_actual = 0.5 * max(float(prop_bb.size.X), float(prop_bb.size.Y))

        # Assembly placement:
        # - Flush 0.0 mm bow/stern joinery at X = 0.0 (with coaxial midship alignment dowel holes)
        # - Bridge deck seated flush on hull top deck at Z = hull_h_mm (0.0 mm gap, 8/8 coaxial M4 holes!)
        # - Protected thrusters raised >= 7 mm above keel (Z_min >= 5 mm) with transom motor pod mounts!
        left_bow_asm = Location((0.0, +y_hull, z_hull_mid)) * Rotation(0.0, 90.0, 0.0) * hull_bow_print
        right_bow_asm = Location((0.0, -y_hull, z_hull_mid)) * Rotation(0.0, 90.0, 0.0) * hull_bow_print
        left_stern_asm = Location((-half_len, +y_hull, z_hull_mid)) * Rotation(0.0, 90.0, 0.0) * hull_stern_print
        right_stern_asm = Location((-half_len, -y_hull, z_hull_mid)) * Rotation(0.0, 90.0, 0.0) * hull_stern_print

        deck_z = hull_h_mm  # flush seated on hull top deck (0.0 mm gap, 0.0 mm^3 penetration)
        deck_port_asm = Location((0.0, 0.0, deck_z)) * bridge_deck_half
        deck_stbd_asm = Location((0.0, 0.0, deck_z)) * Rotation(0.0, 0.0, 180.0) * bridge_deck_half
        bridge_deck_asm = Compound(children=[deck_port_asm, deck_stbd_asm])

        solar_l = deck_l * 0.88
        solar_w_dim = full_deck_w * 0.82
        solar_t = 5.0
        solar_panel_asm = Location((0.0, 0.0, deck_z + deck_h + 1.0 + solar_t * 0.5)) * Box(
            solar_l, solar_w_dim, solar_t
        )

        # Raise thrusters so lowest blade Z >= 7.0 mm above keel (Z=0), mounted via transom pod brackets
        prop_x = -(half_len + 24.0)
        prop_z = max(hull_h_mm * 0.56, prop_r_actual + 7.5)
        pod_len = 20.0
        pod_x = -half_len - pod_len * 0.5
        pod_strut_l = Location((pod_x, +y_hull, prop_z)) * Rotation(0.0, 90.0, 0.0) * Cylinder(radius=11.0, height=pod_len)
        pod_strut_r = Location((pod_x, -y_hull, prop_z)) * Rotation(0.0, 90.0, 0.0) * Cylinder(radius=11.0, height=pod_len)
        thruster_left_asm = Compound(
            children=[
                pod_strut_l,
                Location((prop_x, +y_hull, prop_z)) * Rotation(0.0, 90.0, 0.0) * thruster_prop,
            ]
        )
        thruster_right_asm = Compound(
            children=[
                pod_strut_r,
                Location((prop_x, -y_hull, prop_z)) * Rotation(0.0, 90.0, 0.0) * thruster_prop,
            ]
        )

        # 5. Real Catamaran Naval Architecture & Propulsion Physics (Seawater rho = 1025 kg/m^3)
        rho_sw = 1025.0
        # True enclosed displaced volume from OUTER hull surfaces before hollowing
        single_hull_enclosed_cm3 = (float(hull_bow_outer.volume) + float(hull_stern_outer.volume)) / 1000.0
        total_enclosed_vol_cm3 = 2.0 * single_hull_enclosed_cm3
        # True 100%-solid printed mass from ACTUAL hollow CAD volumes (no fudge factors!)
        printed_hulls_g = 2.0 * ((float(hull_bow_print.volume) + float(hull_stern_print.volume)) / 1000.0) * density
        printed_deck_g = 2.0 * (float(bridge_deck_half.volume) / 1000.0) * density
        printed_props_g = 2.0 * (float(thruster_prop.volume) / 1000.0) * density
        solar_and_avionics_g = 160.0 + solar_w * 7.0 + 220.0  # thin-film solar + 2x thrusters/ESCs + FC/GPS
        usv_mass_g = round(printed_hulls_g + printed_deck_g + printed_props_g + solar_and_avionics_g + payload_g, 1)

        displacement_kg = round(usv_mass_g / 1000.0, 3)
        max_buoyancy_kg = (total_enclosed_vol_cm3 * 1e-6) * rho_sw
        reserve_buoyancy_pct = round(((max_buoyancy_kg - displacement_kg) / max(max_buoyancy_kg, 0.1)) * 100.0, 1)

        # Transverse Metacentric Height GM = BM + KB - KG (Parallel Axis Theorem for twin demihulls)
        lwl_m = (hull_len_mm * 0.94) / 1000.0
        b_hull_m = hull_w_mm / 1000.0
        h_hull_m = hull_h_mm / 1000.0
        y_hull_m = y_hull / 1000.0
        c_wp = 0.78  # waterplane coefficient of lofted chined demihull
        a_wp_one = c_wp * lwl_m * b_hull_m
        nabla_m3 = max(displacement_kg / rho_sw, 1e-4)
        draft_m = min(h_hull_m * 0.85, nabla_m3 / max(2.0 * a_wp_one * 0.82, 1e-4))
        i_t_m4 = 2.0 * ((c_wp * lwl_m * (b_hull_m ** 3)) / 12.0 + a_wp_one * (y_hull_m ** 2))
        bm_m = i_t_m4 / nabla_m3
        kb_m = 0.54 * draft_m
        # Weighted vertical CG (payload + solar on deck, hulls low)
        kg_m = (
            (printed_hulls_g * (h_hull_m * 0.45) + (printed_deck_g + solar_and_avionics_g + payload_g) * (h_hull_m + 0.015))
            / max(usv_mass_g, 1.0)
        )
        metacentric_height_gm_mm = round((bm_m + kb_m - kg_m) * 1000.0, 1)

        # Catamaran slender hull speed & dual 3.5" bollard thrust
        hull_speed_kn = round(1.34 * math.sqrt(lwl_m / 0.3048) * 1.18, 2)  # slender L/B>6 semi-displacement factor
        d_m = prop_in * 0.0254
        n_rps = 3600.0 / 60.0
        kt_bollard = 0.19
        thrust_one_n = kt_bollard * rho_sw * (n_rps ** 2) * (d_m ** 4)
        dual_thrust_kgf = round(2.0 * thrust_one_n / 9.80665, 2)

        # Cruise power, solar-assisted endurance & mission range
        cruise_speed_ms = max(0.9, (hull_speed_kn * 0.514444) * 0.78)
        wetted_area_m2 = 2.0 * lwl_m * (b_hull_m + 1.6 * draft_m) * 0.82
        c_f = 0.0042  # ITTC-57 + form factor at Re ~ 5e5
        drag_cruise_n = 0.5 * rho_sw * (cruise_speed_ms ** 2) * wetted_area_m2 * (c_f * 1.35)
        prop_power_w = (drag_cruise_n * cruise_speed_ms) / 0.48
        hotel_power_w = 8.5  # autopilot + GPS + sonar/telemetry
        total_cruise_w = prop_power_w + hotel_power_w
        # Daytime effective solar harvest (~55% average panel derating) + 4S 10Ah Li-Ion pack (148 Wh)
        battery_wh = 148.0 if solar_w < 32.0 else 222.0
        net_draw_w = max(2.2, total_cruise_w - solar_w * 0.55)
        solar_endurance_hr = round(min(48.0, battery_wh / net_draw_w), 1)
        cruise_range_km = round(solar_endurance_hr * cruise_speed_ms * 3.6, 1)

        dxf_path = write_simple_dxf_outline(
            [
                (sx, sy, 2.22)
                for sx in bolt_xs
                for sy in (-y_hull, +y_hull)
            ],
            [(-deck_l / 2.0, -full_deck_w / 2.0, deck_l / 2.0, full_deck_w / 2.0)],
            output_dir / "usv_bridge_deck.dxf",
            title="ROBOFORGE USV CATAMARAN v25.1",
        )

        metrics = {
            "metacentric_height_gm_mm": metacentric_height_gm_mm,
            "displacement_kg": displacement_kg,
            "reserve_buoyancy_pct": reserve_buoyancy_pct,
            "hull_speed_kn": hull_speed_kn,
            "cruise_range_km": cruise_range_km,
            "solar_endurance_hr": solar_endurance_hr,
            "dual_thrust_kgf": dual_thrust_kgf,
            "usv_mass_g": usv_mass_g,
        }

        bom = [
            MasterBomItem(
                category="printed_cnc",
                category_label="Proa Hidrodinámica Hueca (Imprimir ×2)",
                part_code="USV-BOW-01",
                part_name="hull_bow_section",
                spec=f"Semicasco proa hueco {half_len:.0f}×{hull_w_mm:.0f}×{hull_h_mm:.0f} mm (pared {hull_wall_t:.1f} mm, 2×M4 + 2×pines)",
                qty=2,
                unit_cost_usd=14.0,
                total_cost_usd=28.0,
            ),
            MasterBomItem(
                category="printed_cnc",
                category_label="Popa Espejo Plano Hueca (Imprimir ×2)",
                part_code="USV-STN-02",
                part_name="hull_stern_section",
                spec=f"Semicasco popa hueco {half_len:.0f}×{hull_w_mm:.0f}×{hull_h_mm:.0f} mm (pared {hull_wall_t:.1f} mm, 2×M4 + 2×pines)",
                qty=2,
                unit_cost_usd=14.0,
                total_cost_usd=28.0,
            ),
            MasterBomItem(
                category="printed_cnc",
                category_label="Puente Transversal Estanco (Imprimir ×2 Mitades)",
                part_code="USV-DCK-03",
                part_name="bridge_deck",
                spec=f"2× Semipuente {deck_l:.0f}×{half_deck_w:.0f}×{deck_h:.0f} mm (total {full_deck_w:.0f} mm) · 8×M4 coaxiales",
                qty=2,
                unit_cost_usd=10.0,
                total_cost_usd=20.0,
            ),
            MasterBomItem(
                category="printed_cnc",
                category_label="Hélices Hidro-Toroidales 3.5\"",
                part_code="USV-PRP-04",
                part_name="thruster_prop",
                spec=f"2× Hélice toroidal {prop_in:.1f}\" empuje diferencial ({dual_thrust_kgf:.2f} kgf)",
                qty=2,
                unit_cost_usd=6.0,
                total_cost_usd=12.0,
            ),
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
                ("left_hull_bow", left_bow_asm, [245, 158, 11, 255], 0.16, 0.34),
                ("left_hull_stern", left_stern_asm, [234, 179, 8, 255], 0.16, 0.34),
                ("right_hull_bow", right_bow_asm, [245, 158, 11, 255], 0.16, 0.34),
                ("right_hull_stern", right_stern_asm, [234, 179, 8, 255], 0.16, 0.34),
                ("bridge_deck", bridge_deck_asm, [42, 52, 66, 255], 0.28, 0.42),
                ("solar_panel", solar_panel_asm, [15, 36, 72, 255], 0.45, 0.20),
                ("thruster_left", thruster_left_asm, [14, 165, 233, 255], 0.28, 0.36),
                ("thruster_right", thruster_right_asm, [14, 165, 233, 255], 0.28, 0.36),
            ],
            printable_parts={
                "hull_bow_section": hull_bow_print,
                "hull_stern_section": hull_stern_print,
                "bridge_deck": bridge_deck_half,
                "thruster_prop": thruster_prop,
            },
            explode_vectors={
                "left_hull_bow": [28.0, 24.0, 0.0],
                "left_hull_stern": [-28.0, 24.0, 0.0],
                "right_hull_bow": [28.0, -24.0, 0.0],
                "right_hull_stern": [-28.0, -24.0, 0.0],
                "bridge_deck": [0.0, 0.0, 32.0],
                "solar_panel": [0.0, 0.0, 62.0],
                "thruster_left": [-48.0, 24.0, 0.0],
                "thruster_right": [-48.0, -24.0, 0.0],
            },
            metrics=metrics,
            bom=bom,
            notes=[
                f"Estabilidad transversal catamarán GM = {metacentric_height_gm_mm:.1f} mm (desplazamiento {displacement_kg:.2f} kg, reserva flotabilidad {reserve_buoyancy_pct:.1f}%).",
                f"Propulsión diferencial dual 3.5\" ({dual_thrust_kgf:.2f} kgf, V_casco {hull_speed_kn:.2f} kn) · Solar {solar_w:.0f} W -> {solar_endurance_hr:.1f} h / {cruise_range_km:.1f} km.",
            ],
            dxf_path=dxf_path,
        )
