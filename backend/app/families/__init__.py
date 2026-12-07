"""Registry of RoboForge v9.0 Multi-Project Families (FPV Drones, Rovers 4WD, Camera Gimbals)."""

from __future__ import annotations

from typing import Any

from .actuator_qdd import ActuatorQDDPlugin
from .base import ProjectFamilyPlugin, compute_project_hash
from .camera_gimbal import CameraGimbalPlugin
from .fpv_drone import FpvDronePlugin
from .hexacopter_x8 import HexacopterX8Plugin
from .propeller import PropellerPlugin
from .quadruped_qdd import QuadrupedQDDPlugin
from .robotic_gripper import RoboticGripperPlugin
from .rover_4wd import Rover4WDPlugin
from .underwater_rov import UnderwaterROVPlugin
from .usv_catamaran import USVCatamaranPlugin
from .vtol_tiltrotor import VtolTiltRotorPlugin

FAMILY_REGISTRY: dict[str, ProjectFamilyPlugin] = {
    "fpv_drone": FpvDronePlugin(),
    "propeller": PropellerPlugin(),
    "rover_4wd": Rover4WDPlugin(),
    "camera_gimbal": CameraGimbalPlugin(),
    "vtol_tiltrotor": VtolTiltRotorPlugin(),
    "hexacopter_x8": HexacopterX8Plugin(),
    "quadruped_qdd": QuadrupedQDDPlugin(),
    "underwater_rov": UnderwaterROVPlugin(),
    "actuator_qdd": ActuatorQDDPlugin(),
    "robotic_gripper": RoboticGripperPlugin(),
    "usv_catamaran": USVCatamaranPlugin(),
}


def get_family_plugin(family_id: str) -> ProjectFamilyPlugin | None:
    """Return the registered ProjectFamilyPlugin for family_id, or None."""
    return FAMILY_REGISTRY.get((family_id or "").strip().lower())


def list_family_infos() -> list[dict[str, Any]]:
    """Return serialized family metadata + presets for GET /api/projects/families."""
    return [plugin.get_info() for plugin in FAMILY_REGISTRY.values()]


__all__ = [
    "FAMILY_REGISTRY",
    "ProjectFamilyPlugin",
    "compute_project_hash",
    "get_family_plugin",
    "list_family_infos",
]
