"""RoboForge Studio Pro v31.0 — Canonical Specs for the 2025–2026 Industry Frontier Arena.

Defines single-source-of-truth dimensions (mm), kinematics, load envelopes, and PBR materials
for replicating 3 cutting-edge industry robotics subsystems across 4 local CAD engines
(build123d 0.13, FreeCAD 1.1.4, OpenSCAD, Blender 5.1) + MuJoCo 4.0.1 & CalculiX 2.22 FEA:

  - F1: Tesla Optimus-class Planetary Roller-Screw Linear Actuator (8,000 N)
  - F2: Franka Research 3-class 7-DOF Redundant Torque-Sensing Cobot Arm (855 mm, 3 kg)
  - F3: ETH ORCA / CMU LEAP-class 16-DOF Tendon-Driven Dexterous Hand
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def compute_industry_frontier_specs() -> dict[str, Any]:
    materials = {
        "steel_hardened": {"rgba": [0.58, 0.61, 0.65, 1.0], "metallic": 0.90, "roughness": 0.22},
        "alu_anodized": {"rgba": [0.80, 0.83, 0.86, 1.0], "metallic": 0.68, "roughness": 0.28},
        "housing_white": {"rgba": [0.92, 0.93, 0.95, 1.0], "metallic": 0.12, "roughness": 0.34},
        "motor_dark": {"rgba": [0.13, 0.15, 0.18, 1.0], "metallic": 0.42, "roughness": 0.44},
        "copper_winding": {"rgba": [0.78, 0.42, 0.18, 1.0], "metallic": 0.88, "roughness": 0.26},
        "roller_brass": {"rgba": [0.84, 0.65, 0.24, 1.0], "metallic": 0.86, "roughness": 0.24},
        "flexure_titanium": {"rgba": [0.48, 0.54, 0.62, 1.0], "metallic": 0.85, "roughness": 0.30},
        "polymer_pa12": {"rgba": [0.20, 0.22, 0.26, 1.0], "metallic": 0.08, "roughness": 0.56},
        "tactile_silicone": {"rgba": [0.10, 0.58, 0.72, 1.0], "metallic": 0.02, "roughness": 0.65},
        "tendon_dyneema": {"rgba": [0.95, 0.72, 0.08, 1.0], "metallic": 0.05, "roughness": 0.45},
    }

    # F1: Tesla Optimus-class Planetary Roller-Screw Linear Actuator (8,000 N peak)
    f1_optimus_linear = {
        "id": "F1_optimus_linear",
        "name": "Planetary Roller-Screw Linear Actuator (8 kN)",
        "reference": "Tesla Optimus Gen 2/3 Knee/Hip Linear Actuator",
        "units": "mm",
        "peak_force_n": 8000.0,
        "continuous_force_n": 3200.0,
        "stroke_mm": 110.0,
        "dims_mm": {
            "housing_od": 64.0,
            "housing_id": 54.0,
            "housing_len": 165.0,
            "stator_od": 53.0,
            "stator_id": 36.0,
            "stator_len": 58.0,
            "screw_od": 16.0,
            "screw_len": 150.0,
            "screw_pitch": 2.0,
            "n_rollers": 5,
            "roller_od": 7.2,
            "roller_len": 38.0,
            "roller_orbit_r": 11.75,
            "nut_od": 34.0,
            "nut_len": 46.0,
            "pushrod_od": 22.0,
            "pushrod_id": 14.0,
            "pushrod_len": 125.0,
            "clevis_eye_id": 12.0,
            "clevis_w": 28.0,
            "bearing_od": 47.0,
            "bearing_id": 25.0,
            "bearing_h": 12.0,
            "clearance_mm": 0.12,
        },
    }

    # F2: Franka Research 3-class 7-DOF Redundant Cobot Arm + Strain-Gauge Torque Sensor Flexure
    f2_franka_7dof = {
        "id": "F2_franka_7dof",
        "name": "7-DOF Redundant Cobot Arm & Joint Torque Flexure",
        "reference": "Franka Research 3 (FR3) — 855 mm reach, 3 kg, 1 kHz torque sensing",
        "units": "mm",
        "dof": 7,
        "payload_kg": 3.0,
        "reach_mm": 855.0,
        "q_demo_deg": [0.0, -25.0, 0.0, -110.0, 0.0, 95.0, 45.0],
        "joint_torque_limits_nm": [87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0],
        "dims_mm": {
            "base_r": 76.0,
            "d1": 333.0,   # base -> shoulder pitch J2
            "d3": 316.0,   # shoulder -> elbow pitch J4 (with J3 redundant upper-arm roll!)
            "a4": 82.5,    # Franka signature elbow offset
            "d5": 384.0,   # elbow -> wrist pitch J6 (with J5 forearm roll!)
            "a7": 88.0,    # wrist flange offset
            "d_flange": 107.0,
            "link_r_upper": 44.0,
            "link_r_fore": 36.0,
            "link_r_wrist": 28.0,
            "hollow_cable_bore_d": 20.0,
            # Integrated link-side torque sensor flexure (placed as cutaway showcase at base/J2)
            "flexure_od": 72.0,
            "flexure_id": 24.0,
            "flexure_h": 12.0,
            "flexure_spokes": 4,
            "flexure_spoke_w": 2.4,
            "flexure_bolt_pcd": 60.0,
        },
    }

    # F3: ETH ORCA / CMU LEAP-class 16-DOF Tendon-Driven Dexterous Hand
    f3_orca_hand = {
        "id": "F3_orca_hand",
        "name": "16-DOF Tendon-Driven Anthropomorphic Hand",
        "reference": "ETH Zurich ORCA Hand / CMU LEAP Hand / Figure 02",
        "units": "mm",
        "dof": 16,
        "n_fingers": 5,
        "pinch_force_n": 18.0,
        "dims_mm": {
            "palm_w": 84.0,
            "palm_h": 92.0,
            "palm_t": 26.0,
            "forearm_hub_r": 36.0,
            "forearm_hub_len": 65.0,
            "phalanx_w": 17.0,
            "phalanx_t": 15.0,
            "hinge_pin_d": 2.2,
            "tendon_channel_d": 1.8,
            "wall_min_mm": 1.4,
            # (name, x_offset, y_offset, z_base, [L_prox, L_mid, L_dist], abduction_deg)
            "fingers": [
                {"name": "index", "x": -28.0, "y": 0.0, "z": 92.0, "lengths": [42.0, 26.0, 22.0], "curl_deg": [22.0, 32.0, 25.0]},
                {"name": "middle", "x": -9.0, "y": 0.0, "z": 96.0, "lengths": [46.0, 28.0, 23.0], "curl_deg": [26.0, 36.0, 28.0]},
                {"name": "ring", "x": 10.0, "y": 0.0, "z": 93.0, "lengths": [43.0, 26.0, 22.0], "curl_deg": [30.0, 40.0, 30.0]},
                {"name": "pinky", "x": 28.0, "y": 0.0, "z": 86.0, "lengths": [35.0, 21.0, 19.0], "curl_deg": [34.0, 42.0, 32.0]},
                {"name": "thumb", "x": -44.0, "y": 12.0, "z": 36.0, "lengths": [36.0, 28.0, 24.0], "curl_deg": [28.0, 34.0, 24.0], "thumb_yaw_deg": 48.0},
            ],
        },
    }

    return {
        "arena_version": "31.0",
        "materials": materials,
        "projects": {
            "F1": f1_optimus_linear,
            "F2": f2_franka_7dof,
            "F3": f3_orca_hand,
        },
    }


def export_frontier_specs_json(out_path: Path | None = None) -> Path:
    specs = compute_industry_frontier_specs()
    target = out_path or (
        Path(__file__).resolve().parents[3] / "exports" / "frontier_arena" / "specs.json"
    )
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(specs, indent=2), encoding="utf-8")
    return target


if __name__ == "__main__":
    p = export_frontier_specs_json()
    print(f"Wrote canonical frontier specs -> {p}")
