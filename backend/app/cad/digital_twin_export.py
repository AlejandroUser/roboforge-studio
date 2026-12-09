"""RoboForge Studio Pro v26.1 — Universal Digital Twin Exporter (URDF + MuJoCo MJCF + ROS 2)."""

from __future__ import annotations

import math
import re
import shutil
import tempfile
import zipfile
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

_PROJECT_ROOT = Path(__file__).resolve().parents[3]


def _resolve_safe_export_dir(output_dir: Path) -> Path:
    """Resolve and validate an export directory within allowed workspace/temp roots."""
    raw = Path(output_dir)
    if ".." in raw.parts or "\x00" in str(raw):
        raise ValueError(f"Unsafe export directory path: {output_dir!r}")
    cwd_root = Path.cwd().resolve()
    project_root = _PROJECT_ROOT.resolve()
    temp_root = Path(tempfile.gettempdir()).resolve()
    resolved = raw.resolve() if raw.is_absolute() else (cwd_root / raw).resolve()
    if not (
        resolved.is_relative_to(cwd_root)
        or resolved.is_relative_to(project_root)
        or resolved.is_relative_to(temp_root)
    ):
        raise ValueError(f"Export directory outside allowed workspace roots: {resolved}")
    return resolved


def _box_inertia(mass_kg: float, lx_m: float, ly_m: float, lz_m: float) -> tuple[float, float, float]:
    """Compute principal diagonal moments of inertia (ixx, iyy, izz) for a solid box."""
    m = max(1e-4, float(mass_kg))
    ixx = (m / 12.0) * (ly_m * ly_m + lz_m * lz_m)
    iyy = (m / 12.0) * (lx_m * lx_m + lz_m * lz_m)
    izz = (m / 12.0) * (lx_m * lx_m + ly_m * ly_m)
    return max(ixx, 1e-9), max(iyy, 1e-9), max(izz, 1e-9)


def _estimate_mass_kg(
    family_id_or_metrics: str | dict[str, Any],
    metrics: dict[str, Any] | None = None,
) -> float:
    """Estimate total assembly mass (kg) from family metrics before falling back to 1.25 kg."""
    if isinstance(family_id_or_metrics, dict) and metrics is None:
        m = family_id_or_metrics
    else:
        m = metrics or {}
    for key in ("total_mass_kg", "robot_mass_kg"):
        if isinstance(m.get(key), (int, float)) and float(m[key]) > 0:
            return float(m[key])
    for key in (
        "auw_mass_g",
        "auw_g",
        "total_mass_g",
        "total_prop_mass_g",
        "cad_mass_g",
        "prop_mass_g",
        "rov_mass_g",
        "usv_mass_g",
        "actuator_mass_g",
        "gripper_mass_g",
        "frame_mass_g",
        "airframe_mass_g",
        "mass_g",
    ):
        if isinstance(m.get(key), (int, float)) and float(m[key]) > 0:
            return float(m[key]) / 1000.0
    return 1.25


def _infer_joints_for_family(family_id: str, metrics: dict[str, Any]) -> list[dict[str, Any]]:
    """Build domain-accurate kinematic joints for URDF & MuJoCo MJCF export."""
    fid = (family_id or "").lower()
    if fid == "quadruped_qdd":
        joints = []
        for _idx, (lbl, sx, sy) in enumerate([("fl", 0.15, 0.10), ("fr", 0.15, -0.10), ("rl", -0.15, 0.10), ("rr", -0.15, -0.10)]):
            joints.append({"name": f"{lbl}_hip_pitch", "parent": "base_link", "child": f"{lbl}_thigh", "xyz": (sx, sy, 0.0), "axis": (0, 1, 0), "limit": (-1.4, 1.4), "size": (0.03, 0.02, 0.15), "mass": 0.18})
            joints.append({"name": f"{lbl}_knee_pitch", "parent": f"{lbl}_thigh", "child": f"{lbl}_shin", "xyz": (0.0, 0.0, -0.15), "axis": (0, 1, 0), "limit": (-2.2, 0.2), "size": (0.025, 0.018, 0.15), "mass": 0.12})
        return joints
    if fid == "rover_4wd":
        is_6wd = str(metrics.get("suspension_mode", "")).lower() == "rocker_bogie"
        xs = (-0.17, 0.0, 0.17) if is_6wd else (-0.09, 0.09)
        joints = []
        for i, sx in enumerate(xs):
            for side, sy in (("l", 0.12), ("r", -0.12)):
                joints.append({"name": f"wheel_{i}_{side}_joint", "parent": "base_link", "child": f"wheel_{i}_{side}", "xyz": (sx, sy, -0.04), "axis": (0, 1, 0), "type": "continuous", "size": (0.09, 0.035, 0.09), "mass": 0.14})
        return joints
    if fid in ("fpv_drone", "hexacopter_x8", "vtol_tiltrotor"):
        n_rot = 3 if fid == "vtol_tiltrotor" else (8 if fid == "hexacopter_x8" else 4)
        joints = []
        for i in range(n_rot):
            ang = math.radians(45.0 + i * (360.0 / n_rot))
            r = 0.18 if fid == "vtol_tiltrotor" else 0.11
            joints.append({"name": f"rotor_{i+1}_joint", "parent": "base_link", "child": f"rotor_{i+1}", "xyz": (round(r * math.cos(ang), 4), round(r * math.sin(ang), 4), 0.03), "axis": (0, 0, 1), "type": "continuous", "size": (0.12, 0.02, 0.008), "mass": 0.035})
        return joints
    if fid == "underwater_rov":
        pts = [(0.11, 0.12, 0.0), (0.11, -0.12, 0.0), (-0.11, 0.12, 0.0), (-0.11, -0.12, 0.0), (0.0, 0.12, 0.02), (0.0, -0.12, 0.02)]
        return [
            {"name": f"thruster_{i+1}_joint", "parent": "base_link", "child": f"thruster_{i+1}", "xyz": p, "axis": (1, 0, 0) if i < 4 else (0, 0, 1), "type": "continuous", "size": (0.07, 0.07, 0.025), "mass": 0.08}
            for i, p in enumerate(pts)
        ]
    if fid == "usv_catamaran":
        return [
            {"name": "port_thruster_joint", "parent": "base_link", "child": "port_thruster", "xyz": (-0.25, 0.15, 0.025), "axis": (1, 0, 0), "type": "continuous", "size": (0.04, 0.089, 0.089), "mass": 0.09},
            {"name": "starboard_thruster_joint", "parent": "base_link", "child": "starboard_thruster", "xyz": (-0.25, -0.15, 0.025), "axis": (1, 0, 0), "type": "continuous", "size": (0.04, 0.089, 0.089), "mass": 0.09},
        ]
    if fid == "actuator_qdd":
        return [{"name": "qdd_output_joint", "parent": "base_link", "child": "output_flange", "xyz": (0.0, 0.0, 0.025), "axis": (0, 0, 1), "type": "continuous", "size": (0.07, 0.07, 0.015), "mass": 0.12}]
    if fid == "robotic_gripper":
        return [
            {"name": "left_finger_joint", "parent": "base_link", "child": "left_finger", "xyz": (-0.025, 0.0, 0.045), "axis": (-1, 0, 0), "type": "prismatic", "limit": (0.0, 0.042), "size": (0.018, 0.014, 0.068), "mass": 0.045},
            {"name": "right_finger_joint", "parent": "base_link", "child": "right_finger", "xyz": (0.025, 0.0, 0.045), "axis": (1, 0, 0), "type": "prismatic", "limit": (0.0, 0.042), "size": (0.018, 0.014, 0.068), "mass": 0.045},
        ]
    if fid == "propeller":
        return [
            {
                "name": "prop_spin_joint",
                "parent": "base_link",
                "child": "prop_blades",
                "xyz": (0.0, 0.0, 0.010),
                "axis": (0, 0, 1),
                "type": "continuous",
                "size": (0.12, 0.02, 0.008),
                "mass": 0.004,
            }
        ]
    if fid == "camera_gimbal":
        return [
            {
                "name": "gimbal_pitch_joint",
                "parent": "base_link",
                "child": "gimbal_pitch_frame",
                "xyz": (0.0, 0.0, 0.032),
                "axis": (0, 1, 0),
                "type": "revolute",
                "limit": (-1.57, 1.57),
                "size": (0.055, 0.055, 0.025),
                "mass": 0.032,
            },
            {
                "name": "gimbal_roll_joint",
                "parent": "gimbal_pitch_frame",
                "child": "camera_cradle",
                "xyz": (0.0, 0.0, 0.024),
                "axis": (1, 0, 0),
                "type": "revolute",
                "limit": (-0.85, 0.85),
                "size": (0.050, 0.050, 0.035),
                "mass": 0.038,
            },
        ]
    return [{"name": "gimbal_pitch_joint", "parent": "base_link", "child": "payload_cradle", "xyz": (0.0, 0.0, 0.04), "axis": (0, 1, 0), "limit": (-1.57, 1.57), "size": (0.06, 0.06, 0.04), "mass": 0.15}]


def export_urdf_and_mjcf(
    *,
    family_id: str,
    preset_id: str,
    robot_name: str,
    metrics: dict[str, Any],
    extents_mm: tuple[float, float, float],
    output_dir: Path,
    stl_filename: str = "arm_assembly.stl",
) -> tuple[Path, Path]:
    """Export ROS 2 compatible URDF and MuJoCo 4.0 validated MJCF XML for any RoboForge project."""
    safe_name = "".join(c if c.isalnum() or c == "_" else "_" for c in f"roboforge_{family_id}_{preset_id}").lower()
    mass_kg = _estimate_mass_kg(family_id, metrics)
    lx = max(0.05, float(extents_mm[0]) / 1000.0)
    ly = max(0.05, float(extents_mm[1]) / 1000.0)
    lz = max(0.03, float(extents_mm[2]) / 1000.0)
    joints = [dict(j) for j in _infer_joints_for_family(family_id, metrics)]
    child_mass_sum = sum(float(j["mass"]) for j in joints)
    min_floor = min(0.002, max(0.0005, mass_kg * 0.20))
    if child_mass_sum > mass_kg * 0.80 and child_mass_sum > 0.0:
        mass_scale = (mass_kg * 0.75) / child_mass_sum
        for j in joints:
            j["mass"] = max(0.0005, float(j["mass"]) * mass_scale)
        child_mass_sum = sum(float(j["mass"]) for j in joints)
    base_mass = max(min_floor, mass_kg - child_mass_sum)
    ixx, iyy, izz = _box_inertia(base_mass, lx, ly, lz)

    # 1. Build ROS 2 / Gazebo URDF
    robot_el = ET.Element("robot", name=safe_name)
    base_link = ET.SubElement(robot_el, "link", name="base_link")
    bi = ET.SubElement(base_link, "inertial")
    ET.SubElement(bi, "mass", value=f"{base_mass:.4f}")
    ET.SubElement(bi, "inertia", ixx=f"{ixx:.6f}", ixy="0", ixz="0", iyy=f"{iyy:.6f}", iyz="0", izz=f"{izz:.6f}")
    bv = ET.SubElement(base_link, "visual")
    bvg = ET.SubElement(bv, "geometry")
    ET.SubElement(bvg, "mesh", filename=f"package://{safe_name}/meshes/{stl_filename}", scale="0.001 0.001 0.001")
    bc = ET.SubElement(base_link, "collision")
    bcg = ET.SubElement(bc, "geometry")
    ET.SubElement(bcg, "box", size=f"{lx:.4f} {ly:.4f} {lz:.4f}")

    for j in joints:
        clink = ET.SubElement(robot_el, "link", name=j["child"])
        cm = float(j["mass"])
        sx, sy, sz = j["size"]
        cix, ciy, ciz = _box_inertia(cm, sx, sy, sz)
        ci = ET.SubElement(clink, "inertial")
        ET.SubElement(ci, "mass", value=f"{cm:.4f}")
        ET.SubElement(ci, "inertia", ixx=f"{cix:.6f}", ixy="0", ixz="0", iyy=f"{ciy:.6f}", iyz="0", izz=f"{ciz:.6f}")
        cv = ET.SubElement(clink, "visual")
        ET.SubElement(ET.SubElement(cv, "geometry"), "box", size=f"{sx:.4f} {sy:.4f} {sz:.4f}")
        cc = ET.SubElement(clink, "collision")
        ET.SubElement(ET.SubElement(cc, "geometry"), "box", size=f"{sx:.4f} {sy:.4f} {sz:.4f}")

        jtype = j.get("type", "revolute")
        jel = ET.SubElement(robot_el, "joint", name=j["name"], type=jtype)
        ET.SubElement(jel, "parent", link=j["parent"])
        ET.SubElement(jel, "child", link=j["child"])
        ET.SubElement(jel, "origin", xyz=f"{j['xyz'][0]:.4f} {j['xyz'][1]:.4f} {j['xyz'][2]:.4f}", rpy="0 0 0")
        ET.SubElement(jel, "axis", xyz=f"{j['axis'][0]} {j['axis'][1]} {j['axis'][2]}")
        if jtype in ("revolute", "prismatic"):
            lo, hi = j.get("limit", (-1.57, 1.57))
            ET.SubElement(jel, "limit", lower=f"{lo:.4f}", upper=f"{hi:.4f}", effort="35.0", velocity="12.0")

    urdf_path = output_dir / "robot_model.urdf"
    ET.indent(robot_el, space="  ")
    urdf_path.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(robot_el, encoding="unicode") + "\n", encoding="utf-8")

    # 2. Build MuJoCo 4.0 MJCF XML (valid self-contained simulation scene!)
    mj_lines = [
        f'<mujoco model="{safe_name}">',
        '  <compiler angle="radian" inertiafromgeom="true"/>',
        '  <option timestep="0.002" gravity="0 0 -9.80665"/>',
        '  <worldbody>',
        '    <light pos="0 0 3" dir="0 0 -1"/>',
        '    <geom name="floor" type="plane" size="5 5 0.05" rgba="0.18 0.22 0.28 1"/>',
        f'    <body name="base_link" pos="0 0 {max(0.20, lz * 1.6):.4f}">',
        '      <freejoint name="root_free"/>',
        f'      <geom name="base_geom" type="box" size="{lx*0.5:.4f} {ly*0.5:.4f} {lz*0.5:.4f}" mass="{base_mass:.4f}" rgba="0.22 0.30 0.42 1"/>',
    ]
    act_lines: list[str] = []
    # Nest direct children of base_link (and 2nd-level children like quadruped shins)
    by_parent: dict[str, list[dict[str, Any]]] = {}
    for j in joints:
        by_parent.setdefault(j["parent"], []).append(j)

    def _emit_children(parent_name: str, indent: str) -> None:
        for j in by_parent.get(parent_name, []):
            jx, jy, jz = j["xyz"]
            sx, sy, sz = j["size"]
            jtype = j.get("type", "revolute")
            mj_type = "slide" if jtype == "prismatic" else "hinge"
            lim_attr = ""
            if jtype in ("revolute", "prismatic"):
                lo, hi = j.get("limit", (-1.57, 1.57))
                lim_attr = f' limited="true" range="{lo:.4f} {hi:.4f}"'
            mj_lines.append(f'{indent}<body name="{j["child"]}" pos="{jx:.4f} {jy:.4f} {jz:.4f}">')
            mj_lines.append(f'{indent}  <joint name="{j["name"]}" type="{mj_type}" axis="{j["axis"][0]} {j["axis"][1]} {j["axis"][2]}"{lim_attr} damping="0.15"/>')
            mj_lines.append(f'{indent}  <geom name="{j["child"]}_geom" type="box" size="{sx*0.5:.4f} {sy*0.5:.4f} {sz*0.5:.4f}" mass="{float(j["mass"]):.4f}" rgba="0.06 0.65 0.91 1"/>')
            _emit_children(j["child"], indent + "  ")
            mj_lines.append(f'{indent}</body>')
            act_lines.append(f'    <motor name="act_{j["name"]}" joint="{j["name"]}" ctrlrange="-25 25"/>')

    _emit_children("base_link", "      ")
    mj_lines.extend([
        '    </body>',
        '  </worldbody>',
        '  <actuator>',
        *act_lines,
        '  </actuator>',
        '</mujoco>',
        '',
    ])
    mjcf_path = output_dir / "robot_model.mjcf.xml"
    mjcf_path.write_text("\n".join(mj_lines), encoding="utf-8")

    return urdf_path, mjcf_path


def export_ros2_package_files(
    *,
    family_id: str,
    preset_id: str,
    urdf_path: Path,
    stl_filename: str,
    output_dir: Path,
) -> list[Path]:
    """Generate a ready-to-build ROS 2 ament_cmake description package under `output_dir/ros2_pkg/`."""
    base_dir = _resolve_safe_export_dir(output_dir)
    pkg_name = re.sub(r"[^a-zA-Z0-9_-]", "_", f"roboforge_{family_id}_{preset_id}").lower()
    pkg_root = (base_dir / "ros2_pkg").resolve()
    if not pkg_root.is_relative_to(base_dir):
        raise ValueError(f"ROS 2 package root escaped output directory: {pkg_root}")
    launch_dir = (pkg_root / "launch").resolve()
    urdf_dir = (pkg_root / "urdf").resolve()
    meshes_dir = (pkg_root / "meshes").resolve()
    pkg_root.mkdir(parents=True, exist_ok=True)
    launch_dir.mkdir(parents=True, exist_ok=True)
    urdf_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir.mkdir(parents=True, exist_ok=True)

    urdf_name = Path(urdf_path).name if urdf_path else "robot_model.urdf"
    copied_urdf_path = (urdf_dir / urdf_name).resolve()
    if not copied_urdf_path.is_relative_to(urdf_dir):
        raise ValueError(f"Unsafe URDF filename: {urdf_name!r}")
    if urdf_path and Path(urdf_path).exists():
        shutil.copy2(Path(urdf_path), copied_urdf_path)

    safe_stl_name = Path(stl_filename).name
    src_mesh_path = (base_dir / safe_stl_name).resolve()
    copied_mesh_path = (meshes_dir / safe_stl_name).resolve()
    if not (src_mesh_path.is_relative_to(base_dir) and copied_mesh_path.is_relative_to(meshes_dir)):
        raise ValueError(f"Unsafe mesh filename: {stl_filename!r}")
    if src_mesh_path.exists():
        shutil.copy2(src_mesh_path, copied_mesh_path)

    package_xml_path = pkg_root / "package.xml"
    package_xml = f"""<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{pkg_name}</name>
  <version>1.0.0</version>
  <description>RoboForge Studio Pro v25.1 ROS 2 robot description package ({family_id}/{preset_id}, mesh {stl_filename}).</description>
  <maintainer email="engineering@roboforge.local">RoboForge Studio Pro</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>xacro</exec_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""
    package_xml_path.write_text(package_xml, encoding="utf-8")

    cmake_path = pkg_root / "CMakeLists.txt"
    cmake_txt = f"""cmake_minimum_required(VERSION 3.8)
project({pkg_name})

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes launch
  DESTINATION share/${{PROJECT_NAME}}
)

ament_package()
"""
    cmake_path.write_text(cmake_txt, encoding="utf-8")

    launch_path = launch_dir / "display.launch.py"
    launch_py = f'''"""ROS 2 launch file for {pkg_name} (robot_state_publisher + rviz2)."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(get_package_share_directory("{pkg_name}"))
    urdf_file = pkg_share / "urdf" / "{urdf_name}"
    robot_description = urdf_file.read_text(encoding="utf-8") if urdf_file.exists() else ""

    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true", description="Launch RViz2 visualization"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{{"robot_description": robot_description}}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            condition=IfCondition(use_rviz),
        ),
    ])
'''
    launch_path.write_text(launch_py, encoding="utf-8")

    exported = [package_xml_path, cmake_path, launch_path]
    if copied_urdf_path.exists():
        exported.append(copied_urdf_path)
    if copied_mesh_path.exists():
        exported.append(copied_mesh_path)
    return exported


def _build_workcell_arm_urdf_xml(
    *,
    pkg_name: str,
    pedestal_h: float,
    base_h: float,
    L1: float,
    L2: float,
    l3a: float,
    l3b: float,
    ee_offset: float,
    payload_kg: float,
    rated_torque_nm: float,
) -> str:
    """Build a valid 6-DOF articulated URDF matching the workcell arm's exact kinematics."""
    scale = max(0.75, min(2.40, (L1 + L2) / 0.72))
    r_base = 0.068 * scale
    r_upper = 0.036 * scale
    r_fore = 0.028 * scale
    r_wrist = 0.022 * scale
    r_ee = r_wrist * 0.95

    m_ped = max(2.0, 4.5 * scale)
    m_shoulder = 1.6 * scale + 0.12 * payload_kg
    m_upper = 1.4 * scale + 0.18 * payload_kg
    m_fore = 1.1 * scale + 0.14 * payload_kg
    m_wrist_a = 0.225 * scale + 0.03 * payload_kg
    m_wrist_b = 0.225 * scale + 0.03 * payload_kg
    m_ee = max(0.35, 0.30 * scale + payload_kg)

    robot_el = ET.Element("robot", name="roboforge_workcell_arm")

    def _add_cylinder_link(
        link_name: str,
        mass: float,
        radius: float,
        length: float,
        *,
        rgba: str = "0.75 0.80 0.86 1.0",
        com_z: float | None = None,
        diag_inertia: tuple[float, float, float] | None = None,
    ) -> None:
        link_el = ET.SubElement(robot_el, "link", name=link_name)
        if diag_inertia is not None:
            ixx, iyy, izz = diag_inertia
        else:
            ixx, iyy, izz = _box_inertia(mass, radius * 2.0, radius * 2.0, max(0.02, length))
        cz = length * 0.5 if com_z is None else com_z
        inert = ET.SubElement(link_el, "inertial")
        ET.SubElement(inert, "origin", xyz=f"0 0 {cz:.4f}", rpy="0 0 0")
        ET.SubElement(inert, "mass", value=f"{mass:.4f}")
        ET.SubElement(
            inert,
            "inertia",
            ixx=f"{ixx:.6f}",
            ixy="0",
            ixz="0",
            iyy=f"{iyy:.6f}",
            iyz="0",
            izz=f"{izz:.6f}",
        )
        vis = ET.SubElement(link_el, "visual")
        ET.SubElement(vis, "origin", xyz=f"0 0 {length * 0.5:.4f}", rpy="0 0 0")
        vg = ET.SubElement(vis, "geometry")
        ET.SubElement(vg, "cylinder", radius=f"{radius:.4f}", length=f"{max(0.01, length):.4f}")
        vmat = ET.SubElement(vis, "material", name=f"{link_name}_mat")
        ET.SubElement(vmat, "color", rgba=rgba)

        col = ET.SubElement(link_el, "collision")
        ET.SubElement(col, "origin", xyz=f"0 0 {length * 0.5:.4f}", rpy="0 0 0")
        cg = ET.SubElement(col, "geometry")
        ET.SubElement(cg, "cylinder", radius=f"{radius:.4f}", length=f"{max(0.01, length):.4f}")

    # Exact inertial parameters matching MuJoCo workcell MJCF (`arm_workcell_sim.build_workcell_mjcf`)
    i_upper_xy = max(0.008, m_upper * L1 * L1 / 12.0)
    i_fore_xy = max(0.005, m_fore * L2 * L2 / 12.0)

    # Clean articulated per-link visual + collision geometry on all 7 links (no static GLB dump on base_link)
    _add_cylinder_link("base_link", m_ped, r_base, pedestal_h, rgba="0.18 0.22 0.28 1.0")
    _add_cylinder_link(
        "shoulder_link",
        m_shoulder,
        r_base * 0.82,
        base_h,
        rgba="0.22 0.68 0.94 1.0",
        com_z=0.04,
        diag_inertia=(0.012, 0.012, 0.014),
    )
    _add_cylinder_link(
        "upper_arm_link",
        m_upper,
        r_upper,
        L1,
        rgba="0.84 0.88 0.92 1.0",
        com_z=L1 * 0.5,
        diag_inertia=(i_upper_xy, i_upper_xy, 0.006),
    )
    _add_cylinder_link(
        "forearm_link",
        m_fore,
        r_fore,
        L2,
        rgba="0.76 0.82 0.88 1.0",
        com_z=L2 * 0.5,
        diag_inertia=(i_fore_xy, i_fore_xy, 0.004),
    )
    _add_cylinder_link(
        "wrist_roll_link",
        m_wrist_a,
        r_wrist,
        l3a,
        rgba="0.26 0.34 0.44 1.0",
        com_z=l3a * 0.5,
        diag_inertia=(0.002, 0.002, 0.002),
    )
    _add_cylinder_link(
        "wrist_pitch_link",
        m_wrist_b,
        r_wrist * 0.9,
        l3b,
        rgba="0.52 0.60 0.70 1.0",
        com_z=l3b * 0.5,
        diag_inertia=(0.002, 0.002, 0.002),
    )
    _add_cylinder_link(
        "ee_link",
        m_ee,
        r_ee,
        ee_offset,
        rgba="0.88 0.42 0.30 1.0",
        com_z=0.025,
        diag_inertia=(0.003, 0.003, 0.003),
    )

    # Massless TCP frame link (matches MuJoCo `<site name="tcp_i"/>`)
    ET.SubElement(robot_el, "link", name="tcp_link")

    effort_big = max(20.0, rated_torque_nm)
    effort_small = max(12.0, rated_torque_nm * 0.45)
    joint_specs = [
        ("j0", "revolute", "base_link", "shoulder_link", (0.0, 0.0, pedestal_h), (0, 0, 1), (-3.1416, 3.1416), effort_big, 3.14),
        ("j1", "revolute", "shoulder_link", "upper_arm_link", (0.0, 0.0, base_h), (0, 1, 0), (-2.35, 2.35), effort_big, 3.14),
        ("j2", "revolute", "upper_arm_link", "forearm_link", (0.0, 0.0, L1), (0, 1, 0), (-2.60, 2.60), effort_big * 0.85, 3.50),
        ("j3", "revolute", "forearm_link", "wrist_roll_link", (0.0, 0.0, L2), (0, 0, 1), (-3.1416, 3.1416), effort_small, 5.00),
        ("j4", "revolute", "wrist_roll_link", "wrist_pitch_link", (0.0, 0.0, l3a), (0, 1, 0), (-2.40, 2.40), effort_small, 5.00),
        ("j5", "revolute", "wrist_pitch_link", "ee_link", (0.0, 0.0, l3b), (0, 0, 1), (-3.1416, 3.1416), effort_small * 0.7, 6.28),
        ("tcp_fixed_joint", "fixed", "ee_link", "tcp_link", (0.0, 0.0, ee_offset), None, None, None, None),
    ]

    for jname, jtype, parent, child, xyz, axis, lim, eff, vel in joint_specs:
        jel = ET.SubElement(robot_el, "joint", name=jname, type=jtype)
        ET.SubElement(jel, "parent", link=parent)
        ET.SubElement(jel, "child", link=child)
        ET.SubElement(jel, "origin", xyz=f"{xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}", rpy="0 0 0")
        if axis is not None:
            ET.SubElement(jel, "axis", xyz=f"{axis[0]} {axis[1]} {axis[2]}")
        if lim is not None and eff is not None and vel is not None:
            ET.SubElement(
                jel,
                "limit",
                lower=f"{lim[0]:.4f}",
                upper=f"{lim[1]:.4f}",
                effort=f"{eff:.2f}",
                velocity=f"{vel:.2f}",
            )

    ET.indent(robot_el, space="  ")
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(robot_el, encoding="unicode") + "\n"


def _build_workcell_scene_xacro(
    *,
    pkg_name: str,
    arms_meta: list[dict[str, Any]],
    conveyor: dict[str, Any],
    pedestal_h: float,
    base_h: float,
    L1: float,
    L2: float,
    l3a: float,
    l3b: float,
    ee_offset: float,
    rated_torque_nm: float,
    payload_kg: float = 2.0,
) -> str:
    """Build a multi-arm Xacro scene instantiating arm_0..arm_{N-1} and the conveyor box."""
    scale = max(0.75, min(2.40, (L1 + L2) / 0.72))
    r_base = 0.068 * scale
    r_upper = 0.036 * scale
    r_fore = 0.028 * scale
    r_wrist = 0.022 * scale
    r_ee = r_wrist * 0.95
    eff_big = max(20.0, rated_torque_nm)
    eff_small = max(12.0, rated_torque_nm * 0.45)

    m_ped = max(2.0, 4.5 * scale)
    m_shoulder = 1.6 * scale + 0.12 * payload_kg
    m_upper = 1.4 * scale + 0.18 * payload_kg
    m_fore = 1.1 * scale + 0.14 * payload_kg
    m_wrist_a = 0.225 * scale + 0.03 * payload_kg
    m_wrist_b = 0.225 * scale + 0.03 * payload_kg
    m_ee = max(0.35, 0.30 * scale + payload_kg)

    def _xacro_link_block(
        suffix: str,
        mass: float,
        radius: float,
        length: float,
        rgba: str,
        *,
        com_z: float | None = None,
        diag_inertia: tuple[float, float, float] | None = None,
    ) -> str:
        if diag_inertia is not None:
            ixx, iyy, izz = diag_inertia
        else:
            ixx, iyy, izz = _box_inertia(mass, radius * 2.0, radius * 2.0, max(0.02, length))
        clen = max(0.01, length)
        half_z = length * 0.5
        cz = half_z if com_z is None else com_z
        return (
            f'    <link name="${{prefix}}_{suffix}">\n'
            f'      <inertial>\n'
            f'        <origin xyz="0 0 {cz:.4f}" rpy="0 0 0"/>\n'
            f'        <mass value="{mass:.4f}"/>\n'
            f'        <inertia ixx="{ixx:.6f}" ixy="0" ixz="0" iyy="{iyy:.6f}" iyz="0" izz="{izz:.6f}"/>\n'
            f'      </inertial>\n'
            f'      <visual>\n'
            f'        <origin xyz="0 0 {half_z:.4f}" rpy="0 0 0"/>\n'
            f'        <geometry>\n'
            f'          <cylinder radius="{radius:.4f}" length="{clen:.4f}"/>\n'
            f'        </geometry>\n'
            f'        <material name="${{prefix}}_{suffix}_mat">\n'
            f'          <color rgba="{rgba}"/>\n'
            f'        </material>\n'
            f'      </visual>\n'
            f'      <collision>\n'
            f'        <origin xyz="0 0 {half_z:.4f}" rpy="0 0 0"/>\n'
            f'        <geometry>\n'
            f'          <cylinder radius="{radius:.4f}" length="{clen:.4f}"/>\n'
            f'        </geometry>\n'
            f'      </collision>\n'
            f'    </link>'
        )

    i_upper_xy = max(0.008, m_upper * L1 * L1 / 12.0)
    i_fore_xy = max(0.005, m_fore * L2 * L2 / 12.0)

    base_link_xml = _xacro_link_block("base_link", m_ped, r_base, pedestal_h, "0.18 0.22 0.28 1.0")
    shoulder_link_xml = _xacro_link_block(
        "shoulder_link", m_shoulder, r_base * 0.82, base_h, "0.22 0.68 0.94 1.0",
        com_z=0.04, diag_inertia=(0.012, 0.012, 0.014),
    )
    upper_arm_link_xml = _xacro_link_block(
        "upper_arm_link", m_upper, r_upper, L1, "0.84 0.88 0.92 1.0",
        com_z=L1 * 0.5, diag_inertia=(i_upper_xy, i_upper_xy, 0.006),
    )
    forearm_link_xml = _xacro_link_block(
        "forearm_link", m_fore, r_fore, L2, "0.76 0.82 0.88 1.0",
        com_z=L2 * 0.5, diag_inertia=(i_fore_xy, i_fore_xy, 0.004),
    )
    wrist_roll_link_xml = _xacro_link_block(
        "wrist_roll_link", m_wrist_a, r_wrist, l3a, "0.26 0.34 0.44 1.0",
        com_z=l3a * 0.5, diag_inertia=(0.002, 0.002, 0.002),
    )
    wrist_pitch_link_xml = _xacro_link_block(
        "wrist_pitch_link", m_wrist_b, r_wrist * 0.9, l3b, "0.52 0.60 0.70 1.0",
        com_z=l3b * 0.5, diag_inertia=(0.002, 0.002, 0.002),
    )
    ee_link_xml = _xacro_link_block(
        "ee_link", m_ee, r_ee, ee_offset, "0.88 0.42 0.30 1.0",
        com_z=0.025, diag_inertia=(0.003, 0.003, 0.003),
    )

    cx = float(conveyor.get("x", 0.0))
    cy = float(conveyor.get("y", conveyor.get("y_offset_m", 0.35)))
    cz = float(conveyor.get("z", max(0.20, float(conveyor.get("height_m", 0.42)) - 0.02)))
    c_sx = max(0.2, 2.0 * float(conveyor.get("hx", 0.85)))
    c_sy = max(0.15, 2.0 * float(conveyor.get("hy", float(conveyor.get("width_m", 0.36)) * 0.5)))
    c_sz = max(0.02, 2.0 * float(conveyor.get("hz", 0.02)))

    arm_instances: list[str] = []
    for idx, arm in enumerate(arms_meta):
        prefix = str(arm.get("id", f"arm_{idx}"))
        bx = float(arm.get("base_x", 0.0))
        by = float(arm.get("base_y", 0.0))
        bz = float(arm.get("base_z", 0.0))
        yaw = float(arm.get("yaw", 0.0))
        arm_instances.append(
            f'  <xacro:workcell_arm prefix="{prefix}" parent="world" x="{bx:.4f}" y="{by:.4f}" z="{bz:.4f}" yaw="{yaw:.4f}"/>'
        )

    instances_block = "\n".join(arm_instances)

    return f"""<?xml version="1.0" encoding="utf-8"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="roboforge_workcell_scene">
  <link name="world"/>

  <!-- Shared Workcell Conveyor -->
  <link name="conveyor_belt">
    <inertial>
      <mass value="45.0"/>
      <inertia ixx="2.5" ixy="0" ixz="0" iyy="4.5" iyz="0" izz="6.0"/>
    </inertial>
    <visual>
      <geometry>
        <box size="{c_sx:.4f} {c_sy:.4f} {c_sz:.4f}"/>
      </geometry>
      <material name="conveyor_dark">
        <color rgba="0.16 0.20 0.26 1.0"/>
      </material>
    </visual>
    <collision>
      <geometry>
        <box size="{c_sx:.4f} {c_sy:.4f} {c_sz:.4f}"/>
      </geometry>
    </collision>
  </link>
  <joint name="world_to_conveyor" type="fixed">
    <parent link="world"/>
    <child link="conveyor_belt"/>
    <origin xyz="{cx:.4f} {cy:.4f} {cz:.4f}" rpy="0 0 0"/>
  </joint>

  <!-- Reusable 6-DOF Articulated Workcell Arm Macro -->
  <xacro:macro name="workcell_arm" params="prefix parent x y z yaw">
    <joint name="${{prefix}}_world_mount" type="fixed">
      <parent link="${{parent}}"/>
      <child link="${{prefix}}_base_link"/>
      <origin xyz="${{x}} ${{y}} ${{z}}" rpy="0 0 ${{yaw}}"/>
    </joint>

{base_link_xml}

{shoulder_link_xml}
    <joint name="${{prefix}}_j0" type="revolute">
      <parent link="${{prefix}}_base_link"/>
      <child link="${{prefix}}_shoulder_link"/>
      <origin xyz="0 0 {pedestal_h:.4f}" rpy="0 0 0"/>
      <axis xyz="0 0 1"/>
      <limit lower="-3.1416" upper="3.1416" effort="{eff_big:.2f}" velocity="3.14"/>
    </joint>

{upper_arm_link_xml}
    <joint name="${{prefix}}_j1" type="revolute">
      <parent link="${{prefix}}_shoulder_link"/>
      <child link="${{prefix}}_upper_arm_link"/>
      <origin xyz="0 0 {base_h:.4f}" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
      <limit lower="-2.35" upper="2.35" effort="{eff_big:.2f}" velocity="3.14"/>
    </joint>

{forearm_link_xml}
    <joint name="${{prefix}}_j2" type="revolute">
      <parent link="${{prefix}}_upper_arm_link"/>
      <child link="${{prefix}}_forearm_link"/>
      <origin xyz="0 0 {L1:.4f}" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
      <limit lower="-2.60" upper="2.60" effort="{eff_big * 0.85:.2f}" velocity="3.50"/>
    </joint>

{wrist_roll_link_xml}
    <joint name="${{prefix}}_j3" type="revolute">
      <parent link="${{prefix}}_forearm_link"/>
      <child link="${{prefix}}_wrist_roll_link"/>
      <origin xyz="0 0 {L2:.4f}" rpy="0 0 0"/>
      <axis xyz="0 0 1"/>
      <limit lower="-3.1416" upper="3.1416" effort="{eff_small:.2f}" velocity="5.00"/>
    </joint>

{wrist_pitch_link_xml}
    <joint name="${{prefix}}_j4" type="revolute">
      <parent link="${{prefix}}_wrist_roll_link"/>
      <child link="${{prefix}}_wrist_pitch_link"/>
      <origin xyz="0 0 {l3a:.4f}" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
      <limit lower="-2.40" upper="2.40" effort="{eff_small:.2f}" velocity="5.00"/>
    </joint>

{ee_link_xml}
    <joint name="${{prefix}}_j5" type="revolute">
      <parent link="${{prefix}}_wrist_pitch_link"/>
      <child link="${{prefix}}_ee_link"/>
      <origin xyz="0 0 {l3b:.4f}" rpy="0 0 0"/>
      <axis xyz="0 0 1"/>
      <limit lower="-3.1416" upper="3.1416" effort="{eff_small * 0.7:.2f}" velocity="6.28"/>
    </joint>

    <link name="${{prefix}}_tcp_link"/>
    <joint name="${{prefix}}_tcp_joint" type="fixed">
      <parent link="${{prefix}}_ee_link"/>
      <child link="${{prefix}}_tcp_link"/>
      <origin xyz="0 0 {ee_offset:.4f}" rpy="0 0 0"/>
    </joint>
  </xacro:macro>

  <!-- Instantiate all N Workcell Arms -->
{instances_block}
</robot>
"""


def _build_fallback_workcell_mjcf(
    arms_meta: list[dict[str, Any]],
    conveyor: dict[str, Any],
    obstacles: list[dict[str, Any]] | None = None,
) -> str:
    """Generate a valid fallback MuJoCo MJCF scene if no simulated MJCF file is present on disk."""
    cx = float(conveyor.get("x", 0.0))
    cy = float(conveyor.get("y", conveyor.get("y_offset_m", 0.35)))
    cz = float(conveyor.get("z", 0.40))
    chx = float(conveyor.get("hx", 0.85))
    chy = float(conveyor.get("hy", 0.18))
    chz = float(conveyor.get("hz", 0.02))

    arm_bodies: list[str] = []
    for i, a in enumerate(arms_meta):
        bx = float(a.get("base_x", 0.0))
        by = float(a.get("base_y", 0.0))
        bz = float(a.get("base_z", 0.0))
        ped_h = float(a.get("pedestal_h", 0.22))
        arm_bodies.append(
            f'    <body name="arm_{i}_base" pos="{bx:.4f} {by:.4f} {bz:.4f}">\n'
            f'      <geom name="arm_{i}_pedestal" type="cylinder" fromto="0 0 0 0 0 {ped_h:.4f}" size="0.068" rgba="0.18 0.22 0.28 1"/>\n'
            f'    </body>'
        )
    obs_geoms: list[str] = []
    for k, obs in enumerate(obstacles or []):
        kind = str(obs.get("kind", "box")).strip().lower()
        pos = obs.get("pos", (0.0, 0.0, 0.0))
        size = obs.get("size", (0.12, 0.12, 0.25))
        px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
        sx, sy, sz = max(0.02, float(size[0])), max(0.02, float(size[1])), max(0.02, float(size[2]))
        if kind in ("cylinder", "pillar"):
            obs_geoms.append(
                f'    <geom name="obstacle_{k}" type="cylinder" pos="{px:.4f} {py:.4f} {pz:.4f}" size="{0.5 * sx:.4f} {0.5 * sz:.4f}" rgba="0.96 0.62 0.04 0.92"/>'
            )
        else:
            obs_geoms.append(
                f'    <geom name="obstacle_{k}" type="box" pos="{px:.4f} {py:.4f} {pz:.4f}" size="{0.5 * sx:.4f} {0.5 * sy:.4f} {0.5 * sz:.4f}" rgba="0.96 0.62 0.04 0.92"/>'
            )
    bodies_xml = "\n".join(arm_bodies)
    obs_xml = ("\n" + "\n".join(obs_geoms)) if obs_geoms else ""
    return (
        '<mujoco model="roboforge_workcell_ros2">\n'
        '  <compiler angle="radian"/>\n'
        '  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>\n'
        '  <worldbody>\n'
        '    <geom name="floor" type="plane" size="8 8 0.1" rgba="0.10 0.13 0.18 1"/>\n'
        f'    <geom name="conveyor_belt" type="box" pos="{cx:.4f} {cy:.4f} {cz:.4f}" size="{chx:.4f} {chy:.4f} {chz:.4f}" rgba="0.16 0.20 0.26 1"/>{obs_xml}\n'
        f'{bodies_xml}\n'
        '  </worldbody>\n'
        '</mujoco>\n'
    )


def export_workcell_ros2_package(
    sim_result: dict[str, Any],
    out_dir: Path,
    arm_glb_path: Path | None = None,
    obstacles: list[dict[str, Any]] | None = None,
) -> Path:
    """Build a complete `colcon build`-ready multi-arm ROS 2 / MoveIt 2 / Gazebo package and zip it.

    Produces `out_dir/roboforge_workcell_ros2/` and `out_dir/roboforge_workcell_ros2.zip` containing:
      - `package.xml` (ROS 2 format="3")
      - `CMakeLists.txt`
      - `urdf/workcell_arm.urdf`
      - `urdf/workcell_scene.urdf.xacro`
      - `launch/workcell_bringup.launch.py`
      - `config/moveit_collision_scene.yaml`
      - `mujoco/workcell.xml`
      - `meshes/arm_visual.glb`
    """
    pkg_name = "roboforge_workcell_ros2"
    out_root = Path(out_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    pkg_root = out_root / pkg_name
    if pkg_root.exists():
        shutil.rmtree(pkg_root, ignore_errors=True)

    urdf_dir = pkg_root / "urdf"
    launch_dir = pkg_root / "launch"
    config_dir = pkg_root / "config"
    meshes_dir = pkg_root / "meshes"
    mujoco_dir = pkg_root / "mujoco"
    for d in (urdf_dir, launch_dir, config_dir, meshes_dir, mujoco_dir):
        d.mkdir(parents=True, exist_ok=True)

    domain_id = str(sim_result.get("domain_id", "pick_and_place"))
    domain_name = str(sim_result.get("domain_name", domain_id))
    arms_meta: list[dict[str, Any]] = list(sim_result.get("arms_meta") or [])
    if not arms_meta:
        arms_meta = [
            {
                "id": "arm_0",
                "arm_index": 0,
                "base_x": 0.0,
                "base_y": 0.0,
                "base_z": 0.0,
                "yaw": 0.0,
                "pedestal_h": 0.22,
                "base_h": 0.08,
                "L1": 0.34,
                "L2": 0.30,
                "L3": 0.12,
                "l3a": 0.054,
                "l3b": 0.066,
                "ee_offset": 0.065,
            }
        ]
    n_arms = len(arms_meta)
    m0 = arms_meta[0]
    L1 = float(m0.get("L1", 0.34))
    L2 = float(m0.get("L2", 0.30))
    L3 = float(m0.get("L3", 0.12))
    scale = max(0.75, min(2.40, (L1 + L2) / 0.72))
    pedestal_h = float(m0.get("pedestal_h", 0.22 * scale))
    base_h = float(m0.get("base_h", 0.08))
    l3a = float(m0.get("l3a", L3 * 0.45))
    l3b = float(m0.get("l3b", L3 * 0.55))
    ee_offset = float(m0.get("ee_offset", 0.065))
    payload_kg = float(sim_result.get("payload_kg", 2.0))
    rated_torque_nm = float(sim_result.get("rated_torque_nm", 80.0))
    conveyor: dict[str, Any] = dict(sim_result.get("conveyor") or {})

    # 1. package.xml (ROS 2 format="3")
    package_xml = f"""<?xml version="1.0" encoding="utf-8"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{pkg_name}</name>
  <version>26.1.0</version>
  <description>RoboForge Studio Pro v26.1 multi-arm ROS 2 / MoveIt 2 / Gazebo workcell package ({domain_id}, {n_arms} arms).</description>
  <maintainer email="engineering@roboforge.local">RoboForge Studio Pro</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>tf2_ros</exec_depend>
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>xacro</exec_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""
    (pkg_root / "package.xml").write_text(package_xml, encoding="utf-8")

    # 2. CMakeLists.txt
    cmake_txt = f"""cmake_minimum_required(VERSION 3.8)
project({pkg_name})

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch config meshes mujoco
  DESTINATION share/${{PROJECT_NAME}}
)

ament_package()
"""
    (pkg_root / "CMakeLists.txt").write_text(cmake_txt, encoding="utf-8")

    # 3. urdf/workcell_arm.urdf
    arm_urdf_xml = _build_workcell_arm_urdf_xml(
        pkg_name=pkg_name,
        pedestal_h=pedestal_h,
        base_h=base_h,
        L1=L1,
        L2=L2,
        l3a=l3a,
        l3b=l3b,
        ee_offset=ee_offset,
        payload_kg=payload_kg,
        rated_torque_nm=rated_torque_nm,
    )
    (urdf_dir / "workcell_arm.urdf").write_text(arm_urdf_xml, encoding="utf-8")

    # 4. urdf/workcell_scene.urdf.xacro
    scene_xacro = _build_workcell_scene_xacro(
        pkg_name=pkg_name,
        arms_meta=arms_meta,
        conveyor=conveyor,
        pedestal_h=pedestal_h,
        base_h=base_h,
        L1=L1,
        L2=L2,
        l3a=l3a,
        l3b=l3b,
        ee_offset=ee_offset,
        rated_torque_nm=rated_torque_nm,
        payload_kg=payload_kg,
    )
    (urdf_dir / "workcell_scene.urdf.xacro").write_text(scene_xacro, encoding="utf-8")

    # 5. launch/workcell_bringup.launch.py
    arm_pose_entries = [
        {
            "ns": str(a.get("id", f"arm_{idx}")),
            "x": round(float(a.get("base_x", 0.0)), 4),
            "y": round(float(a.get("base_y", 0.0)), 4),
            "z": round(float(a.get("base_z", 0.0)), 4),
            "yaw": round(float(a.get("yaw", 0.0)), 4),
        }
        for idx, a in enumerate(arms_meta)
    ]
    arm_poses_literal = repr(arm_pose_entries)
    bringup_py = f'''"""ROS 2 multi-arm workcell bringup launch file ({pkg_name}, {domain_id}, {n_arms} arms)."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARM_POSES = {arm_poses_literal}


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(get_package_share_directory("{pkg_name}"))
    urdf_file = pkg_share / "urdf" / "workcell_arm.urdf"
    robot_description = urdf_file.read_text(encoding="utf-8") if urdf_file.exists() else ""

    use_rviz = LaunchConfiguration("use_rviz")
    nodes = [
        DeclareLaunchArgument("use_rviz", default_value="true", description="Launch RViz2 visualization"),
    ]

    for arm in ARM_POSES:
        ns = arm["ns"]
        nodes.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace=ns,
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {{
                        "robot_description": robot_description,
                        "frame_prefix": f"{{ns}}/",
                    }}
                ],
            )
        )
        nodes.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                namespace=ns,
                name="joint_state_publisher",
                output="screen",
            )
        )
        nodes.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name=f"world_to_{{ns}}_tf",
                output="screen",
                arguments=[
                    "--x", str(arm["x"]),
                    "--y", str(arm["y"]),
                    "--z", str(arm["z"]),
                    "--yaw", str(arm["yaw"]),
                    "--pitch", "0.0",
                    "--roll", "0.0",
                    "--frame-id", "world",
                    "--child-frame-id", f"{{ns}}/base_link",
                ],
            )
        )

    nodes.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            condition=IfCondition(use_rviz),
        )
    )

    return LaunchDescription(nodes)
'''
    (launch_dir / "workcell_bringup.launch.py").write_text(bringup_py, encoding="utf-8")

    # 6. config/moveit_collision_scene.yaml
    cx = float(conveyor.get("x", 0.0))
    cy = float(conveyor.get("y", conveyor.get("y_offset_m", 0.35)))
    cz = float(conveyor.get("z", max(0.20, float(conveyor.get("height_m", 0.42)) - 0.02)))
    c_sx = max(0.2, 2.0 * float(conveyor.get("hx", 0.85)))
    c_sy = max(0.15, 2.0 * float(conveyor.get("hy", float(conveyor.get("width_m", 0.36)) * 0.5)))
    c_sz = max(0.02, 2.0 * float(conveyor.get("hz", 0.02)))
    min_clr_req = float(sim_result.get("min_clearance_req_mm", sim_result.get("min_clearance_required_mm", 40.0)))
    min_interarm = float(sim_result.get("min_interarm_dist_mm", 0.0))
    min_env_clr = float(sim_result.get("min_env_clearance_mm", 0.0))
    col_events = int(sim_result.get("collision_events", 0))
    iso_req = bool(sim_result.get("iso15066_required", False))
    iso_ok = bool(sim_result.get("iso15066_ok", False))
    peak_v = float(sim_result.get("peak_tcp_speed_ms", sim_result.get("peak_tcp_speed_m_s", 0.0)))
    max_v = float(sim_result.get("max_tcp_speed_ms", 1.5))
    m_eff = float(sim_result.get("effective_mass_kg", payload_kg))
    peak_ke = float(sim_result.get("peak_kinetic_energy_j", 0.0))
    r_ped = 0.068 * scale

    pedestal_yaml_lines: list[str] = []
    for idx, a in enumerate(arms_meta):
        ns = str(a.get("id", f"arm_{idx}"))
        bx = float(a.get("base_x", 0.0))
        by = float(a.get("base_y", 0.0))
        bz = float(a.get("base_z", 0.0))
        ph = float(a.get("pedestal_h", pedestal_h))
        pedestal_yaml_lines.append(
            f"  - id: {ns}_pedestal\n"
            f"    header:\n"
            f"      frame_id: world\n"
            f"    primitives:\n"
            f"      - type: cylinder\n"
            f"        dimensions: [{ph:.4f}, {r_ped:.4f}]\n"
            f"    primitive_poses:\n"
            f"      - position: [{bx:.4f}, {by:.4f}, {bz + ph * 0.5:.4f}]\n"
            f"        orientation: [0.0, 0.0, 0.0, 1.0]"
        )

    pedestals_block = "\n".join(pedestal_yaml_lines)

    effective_obstacles = list(obstacles) if obstacles is not None else list(sim_result.get("obstacles") or [])
    obstacle_yaml_lines: list[str] = []
    for idx, obs in enumerate(effective_obstacles):
        raw_id = str(obs.get("id") or f"obstacle_{idx}")
        safe_obs_id = "".join(c if c.isalnum() or c in ("_", "-") else "_" for c in raw_id).strip("_") or f"obstacle_{idx}"
        kind = str(obs.get("kind", "box")).strip().lower()
        pos = obs.get("pos", (0.0, 0.0, 0.0))
        size = obs.get("size", (0.12, 0.12, 0.25))
        ox, oy, oz = float(pos[0]), float(pos[1]), float(pos[2])
        sx, sy, sz = max(0.02, float(size[0])), max(0.02, float(size[1])), max(0.02, float(size[2]))
        if kind in ("cylinder", "pillar"):
            prim_type = "CYLINDER"
            dims_str = f"[{sz:.4f}, {0.5 * sx:.4f}]"
        else:
            prim_type = "BOX"
            dims_str = f"[{sx:.4f}, {sy:.4f}, {sz:.4f}]"
        obstacle_yaml_lines.append(
            f"  - id: {safe_obs_id}\n"
            f"    header:\n"
            f"      frame_id: world\n"
            f"    primitives:\n"
            f"      - type: {prim_type}\n"
            f"        dimensions: {dims_str}\n"
            f"    primitive_poses:\n"
            f"      - position: [{ox:.4f}, {oy:.4f}, {oz:.4f}]\n"
            f"        orientation: [0.0, 0.0, 0.0, 1.0]"
        )
    obstacles_block = ("\n" + "\n".join(obstacle_yaml_lines)) if obstacle_yaml_lines else ""

    moveit_yaml = f"""# RoboForge Studio Pro v30.0 — MoveIt 2 Planning Scene & ISO/TS 15066 Safety Metadata
workcell:
  domain_id: "{domain_id}"
  domain_name: "{domain_name}"
  n_arms: {n_arms}
  mode: "{sim_result.get('mode', 'chain_sequential')}"

safety_constraints:
  min_clearance_req_mm: {min_clr_req:.2f}
  min_interarm_dist_mm: {min_interarm:.2f}
  min_env_clearance_mm: {min_env_clr:.2f}
  collision_events: {col_events}

iso_ts_15066:
  required: {'true' if iso_req else 'false'}
  compliant: {'true' if iso_ok else 'false'}
  collaborative_speed_limit_ms: 0.25
  transient_contact_energy_limit_j: 0.49
  max_tcp_speed_ms: {max_v:.4f}
  peak_tcp_speed_ms: {peak_v:.4f}
  effective_mass_kg: {m_eff:.4f}
  peak_kinetic_energy_j: {peak_ke:.4f}

collision_objects:
  - id: conveyor_belt
    header:
      frame_id: world
    primitives:
      - type: BOX
        dimensions: [{c_sx:.4f}, {c_sy:.4f}, {c_sz:.4f}]
    primitive_poses:
      - position: [{cx:.4f}, {cy:.4f}, {cz:.4f}]
        orientation: [0.0, 0.0, 0.0, 1.0]
{pedestals_block}{obstacles_block}
"""
    (config_dir / "moveit_collision_scene.yaml").write_text(moveit_yaml, encoding="utf-8")

    # 7. mujoco/workcell.xml (copy from disk if present, else fallback)
    mjcf_dest = mujoco_dir / "workcell.xml"
    mjcf_candidates: list[Path] = [
        out_root / "workcell_model.mjcf.xml",
        out_root / "workcell_model_mjcf.xml",
    ]
    mjcf_url = sim_result.get("mjcf_url")
    if isinstance(mjcf_url, str) and mjcf_url:
        p_url = Path(mjcf_url)
        if p_url.exists():
            mjcf_candidates.insert(0, p_url)
        elif mjcf_url.startswith("/api/files/"):
            from .exporter import EXPORTS_ROOT

            rel = mjcf_url[len("/api/files/") :]
            mjcf_candidates.insert(0, EXPORTS_ROOT / rel)

    copied_mjcf = False
    for cand in mjcf_candidates:
        if cand.exists() and cand.is_file():
            shutil.copy2(cand, mjcf_dest)
            copied_mjcf = True
            break
    if not copied_mjcf:
        mjcf_dest.write_text(
            _build_fallback_workcell_mjcf(arms_meta, conveyor, obstacles=effective_obstacles),
            encoding="utf-8",
        )

    # 8. meshes/arm_visual.glb (copy real build123d CAD .glb)
    glb_dest = meshes_dir / "arm_visual.glb"
    resolved_glb: Path | None = Path(arm_glb_path) if arm_glb_path is not None else None
    if resolved_glb is None or not resolved_glb.exists():
        from .workcell_arm_mesh import build_workcell_arm_glb

        resolved_glb = build_workcell_arm_glb(
            domain_id=domain_id,
            L1=L1,
            L2=L2,
            L3=L3,
            pedestal_h=pedestal_h,
            base_h=base_h,
            l3a=l3a,
            l3b=l3b,
            ee_offset=ee_offset,
            link_style="auto",
        )
    shutil.copy2(resolved_glb, glb_dest)

    # Zip the complete colcon-ready package into out_dir/roboforge_workcell_ros2.zip
    zip_path = out_root / f"{pkg_name}.zip"
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for file_path in sorted(pkg_root.rglob("*")):
            if file_path.is_file():
                arcname = f"{pkg_name}/{file_path.relative_to(pkg_root).as_posix()}"
                zf.write(file_path, arcname=arcname)

    return zip_path
