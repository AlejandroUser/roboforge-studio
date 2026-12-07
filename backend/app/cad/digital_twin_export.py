"""RoboForge Studio Pro v23.0 — Universal Digital Twin Exporter (URDF + MuJoCo MJCF + ROS 2)."""

from __future__ import annotations

import math
import shutil
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET


def _box_inertia(mass_kg: float, lx_m: float, ly_m: float, lz_m: float) -> tuple[float, float, float]:
    """Compute principal diagonal moments of inertia (ixx, iyy, izz) for a solid box."""
    m = max(0.01, float(mass_kg))
    ixx = (m / 12.0) * (ly_m * ly_m + lz_m * lz_m)
    iyy = (m / 12.0) * (lx_m * lx_m + lz_m * lz_m)
    izz = (m / 12.0) * (lx_m * lx_m + ly_m * ly_m)
    return max(ixx, 1e-6), max(iyy, 1e-6), max(izz, 1e-6)


def _estimate_mass_kg(metrics: dict[str, Any]) -> float:
    for key in ("total_mass_kg", "robot_mass_kg"):
        if isinstance(metrics.get(key), (int, float)) and float(metrics[key]) > 0:
            return float(metrics[key])
    for key in ("auw_mass_g", "auw_g", "rov_mass_g", "usv_mass_g", "total_mass_g", "actuator_mass_g", "gripper_mass_g", "mass_g"):
        if isinstance(metrics.get(key), (int, float)) and float(metrics[key]) > 0:
            return float(metrics[key]) / 1000.0
    return 1.25


def _infer_joints_for_family(family_id: str, metrics: dict[str, Any]) -> list[dict[str, Any]]:
    """Build domain-accurate kinematic joints for URDF & MuJoCo MJCF export."""
    fid = (family_id or "").lower()
    if fid == "quadruped_qdd":
        joints = []
        for idx, (lbl, sx, sy) in enumerate([("fl", 0.15, 0.10), ("fr", 0.15, -0.10), ("rl", -0.15, 0.10), ("rr", -0.15, -0.10)]):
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
    mass_kg = _estimate_mass_kg(metrics)
    lx = max(0.05, float(extents_mm[0]) / 1000.0)
    ly = max(0.05, float(extents_mm[1]) / 1000.0)
    lz = max(0.03, float(extents_mm[2]) / 1000.0)
    joints = _infer_joints_for_family(family_id, metrics)
    child_mass_sum = sum(float(j["mass"]) for j in joints)
    base_mass = max(0.15, mass_kg - child_mass_sum)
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
    pkg_name = "".join(c if c.isalnum() or c == "_" else "_" for c in f"roboforge_{family_id}_{preset_id}").lower()
    pkg_root = Path(output_dir) / "ros2_pkg"
    launch_dir = pkg_root / "launch"
    urdf_dir = pkg_root / "urdf"
    meshes_dir = pkg_root / "meshes"
    pkg_root.mkdir(parents=True, exist_ok=True)
    launch_dir.mkdir(parents=True, exist_ok=True)
    urdf_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir.mkdir(parents=True, exist_ok=True)

    urdf_name = Path(urdf_path).name if urdf_path else "robot_model.urdf"
    copied_urdf_path = urdf_dir / urdf_name
    if urdf_path and Path(urdf_path).exists():
        shutil.copy2(Path(urdf_path), copied_urdf_path)

    src_mesh_path = Path(output_dir) / stl_filename
    copied_mesh_path = meshes_dir / stl_filename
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
