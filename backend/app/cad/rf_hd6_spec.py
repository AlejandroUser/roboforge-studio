"""RoboForge Studio Pro v27.0 — Canonical Mechanical Specification for RF-HD6.

Shared single source of truth for the 4-Engine Multi-CAD Arena:
  1. build123d 0.13 (OpenCASCADE B-Rep)
  2. FreeCAD 1.1.4 (Part Python B-Rep)
  3. OpenSCAD (Parametric CSG)
  4. Blender 5.1 (bpy Hard-Surface + PBR + Shaded With Edges)

All dimensions are in millimeters (mm), right-handed Z-up coordinate system.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


def _rot_z(deg: float) -> list[list[float]]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _rot_y(deg: float) -> list[list[float]]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _mat4(R: list[list[float]], t: tuple[float, float, float]) -> list[list[float]]:
    return [
        [R[0][0], R[0][1], R[0][2], t[0]],
        [R[1][0], R[1][1], R[1][2], t[1]],
        [R[2][0], R[2][1], R[2][2], t[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mm4(A: list[list[float]], B: list[list[float]]) -> list[list[float]]:
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            out[i][j] = sum(A[i][k] * B[k][j] for k in range(4))
    return out


def _transform_pt(T: list[list[float]], p: tuple[float, float, float]) -> list[float]:
    return [
        round(T[0][0] * p[0] + T[0][1] * p[1] + T[0][2] * p[2] + T[0][3], 3),
        round(T[1][0] * p[0] + T[1][1] * p[1] + T[1][2] * p[2] + T[1][3], 3),
        round(T[2][0] * p[0] + T[2][1] * p[1] + T[2][2] * p[2] + T[2][3], 3),
    ]


def compute_rf_hd6_spec(q_deg: list[float] | None = None) -> dict[str, Any]:
    """Compute full canonical geometry, joint frames, and cable path for RF-HD6."""
    # Reference demo pose matching the SOLIDWORKS Short inspection posture:
    # q1 + q2 + q4 = 180° -> wrist vertical down, fingertips grasping workpiece at z ≈ 69 mm
    q = list(q_deg) if q_deg is not None else [0.0, 22.0, 120.0, 0.0, 38.0, 0.0]

    dims = {
        "units": "mm",
        "base_plate_w": 220.0,
        "base_plate_d": 220.0,
        "base_plate_h": 22.0,
        "base_chamfer": 18.0,
        "base_bolt_offset": 86.0,
        "pedestal_r_bottom": 88.0,
        "pedestal_r_top": 72.0,
        "pedestal_h": 88.0,  # total base + pedestal = 110 mm
        "slew_ring_r": 76.0,
        "slew_ring_h": 18.0,
        "turret_h": 120.0,  # J0 -> J1 center height = 110 + 120 = 230 mm
        "L1": 340.0,  # J1 -> J2 upper arm length
        "L2": 300.0,  # J2 -> J4 forearm length (split L2a=160, L2b=140 at J3)
        "L2a": 160.0,
        "L2b": 140.0,
        "L3": 105.0,  # J4 -> J5 wrist flange
        "gripper_len": 135.0,  # J5 flange -> fingertip TCP
        "nema23_size": 57.0,
        "nema23_len": 76.0,
        "encoder_cap_len": 22.0,
        "link1_width_y": 78.0,
        "link1_depth_x": 64.0,
        "link1_pocket_depth": 12.0,
        "link2_width_y": 60.0,
        "link2_depth_x": 54.0,
        "joint1_r": 50.0,
        "joint2_r": 42.0,
        "joint4_r": 32.0,
        "wrist_r": 30.0,
        "cable_r": 6.5,
        "workpiece_r": 24.0,
        "workpiece_h": 54.0,
        "workpiece_bore_r": 10.0,
        "fixture_w": 120.0,
        "fixture_d": 84.0,
        "fixture_h": 18.0,
    }

    z_j0 = dims["base_plate_h"] + dims["pedestal_h"]  # 110.0
    I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]

    T_base = _mat4(I3, (0.0, 0.0, 0.0))
    T_j0 = _mm4(T_base, _mat4(_rot_z(q[0]), (0.0, 0.0, z_j0)))
    T_j1 = _mm4(T_j0, _mat4(_rot_y(q[1]), (0.0, 0.0, dims["turret_h"])))
    T_j2 = _mm4(T_j1, _mat4(_rot_y(q[2]), (0.0, 0.0, dims["L1"])))
    T_j3 = _mm4(T_j2, _mat4(_rot_z(q[3]), (0.0, 0.0, dims["L2a"])))
    T_j4 = _mm4(T_j3, _mat4(_rot_y(q[4]), (0.0, 0.0, dims["L2b"])))
    T_j5 = _mm4(T_j4, _mat4(_rot_z(q[5]), (0.0, 0.0, dims["L3"])))
    T_tcp = _mm4(T_j5, _mat4(I3, (0.0, 0.0, dims["gripper_len"])))

    tcp_pos = _transform_pt(T_tcp, (0.0, 0.0, 0.0))
    # Place fixture & cylindrical workpiece directly underneath TCP on Z=0
    fixture_center = [round(tcp_pos[0], 2), round(tcp_pos[1], 2), 0.0]

    # 3D world waypoints for the twin external black cable conduits along the arm spine
    cable_pts_left = [
        _transform_pt(T_j0, (-62.0, -34.0, 26.0)),
        _transform_pt(T_j0, (-56.0, -44.0, 88.0)),
        _transform_pt(T_j1, (-42.0, -46.0, 45.0)),
        _transform_pt(T_j1, (-40.0, -42.0, 170.0)),
        _transform_pt(T_j1, (-44.0, -38.0, 310.0)),
        _transform_pt(T_j2, (-38.0, -34.0, 38.0)),
        _transform_pt(T_j2, (-34.0, -30.0, 150.0)),
        _transform_pt(T_j3, (-28.0, -24.0, 95.0)),
    ]
    cable_pts_right = [
        _transform_pt(T_j0, (-62.0, 34.0, 26.0)),
        _transform_pt(T_j0, (-56.0, 44.0, 88.0)),
        _transform_pt(T_j1, (-42.0, 46.0, 45.0)),
        _transform_pt(T_j1, (-40.0, 42.0, 170.0)),
        _transform_pt(T_j1, (-44.0, 38.0, 310.0)),
        _transform_pt(T_j2, (-38.0, 34.0, 38.0)),
        _transform_pt(T_j2, (-34.0, 30.0, 150.0)),
        _transform_pt(T_j3, (-28.0, 24.0, 95.0)),
    ]

    materials = {
        "alu_satin": {"rgba": [0.74, 0.77, 0.81, 1.0], "metallic": 0.65, "roughness": 0.32},
        "alu_dark": {"rgba": [0.46, 0.50, 0.56, 1.0], "metallic": 0.62, "roughness": 0.36},
        "motor_black": {"rgba": [0.12, 0.14, 0.17, 1.0], "metallic": 0.35, "roughness": 0.48},
        "bolt_gunmetal": {"rgba": [0.18, 0.20, 0.24, 1.0], "metallic": 0.82, "roughness": 0.28},
        "cable_rubber": {"rgba": [0.08, 0.09, 0.11, 1.0], "metallic": 0.05, "roughness": 0.72},
        "connector_yellow": {"rgba": [0.92, 0.70, 0.06, 1.0], "metallic": 0.10, "roughness": 0.42},
        "gear_brass": {"rgba": [0.83, 0.64, 0.23, 1.0], "metallic": 0.88, "roughness": 0.24},
    }

    return {
        "model_id": "RF-HD6",
        "version": "27.0",
        "q_demo_deg": q,
        "dims_mm": dims,
        "frames": {
            "base": T_base,
            "j0": T_j0,
            "j1": T_j1,
            "j2": T_j2,
            "j3": T_j3,
            "j4": T_j4,
            "j5": T_j5,
            "tcp": T_tcp,
        },
        "tcp_pos_mm": tcp_pos,
        "fixture_center_mm": fixture_center,
        "cable_paths_mm": {
            "left": cable_pts_left,
            "right": cable_pts_right,
        },
        "materials": materials,
    }


def export_rf_hd6_spec_json(out_path: Path | None = None) -> Path:
    spec = compute_rf_hd6_spec()
    target = out_path or (
        Path(__file__).resolve().parents[3] / "exports" / "multi_cad_arena" / "rf_hd6_spec.json"
    )
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(spec, indent=2), encoding="utf-8")
    return target


if __name__ == "__main__":
    p = export_rf_hd6_spec_json()
    spec = json.loads(p.read_text(encoding="utf-8"))
    print(f"Wrote {p} | TCP = {spec['tcp_pos_mm']} mm | Fixture = {spec['fixture_center_mm']} mm")
