"""RoboForge Studio Pro v27.0 — FastAPI Router for Solo & Multi-Arm Workcell Simulation & Optimization."""

from __future__ import annotations

from collections import OrderedDict
import hashlib
import json
from typing import Any, Literal
from urllib.parse import urlencode

from fastapi import APIRouter, HTTPException, Query
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from ..cad.digital_twin_export import export_workcell_ros2_package
from ..cad.exporter import get_export_dir
from ..cad.workcell_arm_mesh import build_workcell_arm_glb
from ..physics.arm_workcell_domains import WORKCELL_DOMAINS
from ..physics.arm_workcell_optimizer import optimize_workcell
from ..physics.arm_workcell_sim import run_workcell_mujoco_sim

router = APIRouter(prefix="/api/workcell", tags=["workcell"])


WorkcellMode = Literal[
    "solo",
    "chain_sequential",
    "chain_parallel",
    "chain_synchronized",
    "chain_sync",
    "chain_opposing",
    "cooperative",
]
WorkcellLinkStyle = Literal[
    "auto",
    "hollow_cobot",
    "organic_ibeam",
    "rounded_truss",
    "tapered_solid",
    "cnc_industrial",
]
WorkcellTrajectoryProfile = Literal[
    "min_jerk",
    "ruckig_scurve",
]
WorkcellObstacleKind = Literal[
    "box",
    "cylinder",
    "safety_fence",
    "pallet",
    "pillar",
]
WorkcellPlanner = Literal[
    "direct",
    "rrt_star",
]


class WorkcellObstacle(BaseModel):
    id: str = Field(default="obs_1", min_length=1, max_length=64)
    kind: WorkcellObstacleKind = Field(default="box")
    label: str = Field(default="Obstacle", max_length=120)
    pos: tuple[float, float, float]
    size: tuple[float, float, float]
    color: str = Field(default="#f59e0b", max_length=32)


class WorkcellSimulateRequest(BaseModel):
    domain_id: str = Field(default="pick_and_place")
    n_arms: int = Field(default=3, ge=1, le=4)
    mode: WorkcellMode = Field(default="chain_sequential")
    payload_kg: float | None = Field(default=None, ge=0.05, le=300.0)
    base_spacing_m: float | None = Field(default=None, ge=0.25, le=5.0)
    cycle_time_s: float | None = Field(default=None, ge=0.8, le=30.0)
    phase_offsets: list[float] | None = Field(default=None)
    base_y_offsets: list[float] | None = Field(default=None)
    speed_scale: float = Field(default=1.0, ge=0.25, le=2.5)
    link_style: WorkcellLinkStyle = Field(default="auto")
    trajectory_profile: WorkcellTrajectoryProfile = Field(default="min_jerk")
    obstacles: list[WorkcellObstacle] = Field(default_factory=list, max_length=12)
    planner: WorkcellPlanner = Field(default="direct")


class WorkcellOptimizeRequest(BaseModel):
    domain_id: str = Field(default="pick_and_place")
    n_arms: int = Field(default=3, ge=1, le=4)
    mode: WorkcellMode = Field(default="chain_sequential")
    payload_kg: float | None = Field(default=None, ge=0.05, le=300.0)
    base_spacing_m: float | None = Field(default=None, ge=0.25, le=5.0)
    cycle_time_s: float | None = Field(default=None, ge=0.8, le=30.0)
    phase_offsets: list[float] | None = Field(default=None)
    link_style: WorkcellLinkStyle = Field(default="auto")
    trajectory_profile: WorkcellTrajectoryProfile = Field(default="min_jerk")
    obstacles: list[WorkcellObstacle] = Field(default_factory=list, max_length=12)
    planner: WorkcellPlanner = Field(default="direct")


_WORKCELL_SIM_CACHE_MAX = 16
_WORKCELL_SIM_CACHE: OrderedDict[str, dict[str, Any]] = OrderedDict()

_WORKCELL_SIM_KEY_FIELDS = (
    "domain_id",
    "n_arms",
    "mode",
    "payload_kg",
    "base_spacing_m",
    "cycle_time_s",
    "phase_offsets",
    "base_y_offsets",
    "speed_scale",
    "link_style",
    "trajectory_profile",
    "obstacles",
    "planner",
)


def _workcell_hash(prefix: str, payload: dict[str, Any]) -> str:
    blob = json.dumps(payload, sort_keys=True, ensure_ascii=False)
    return hashlib.sha256(f"wc25:{prefix}:{blob}".encode("utf-8")).hexdigest()[:16]


def _sim_cache_key(req: WorkcellSimulateRequest) -> str:
    raw = req.model_dump()
    normalized = {k: raw.get(k) for k in _WORKCELL_SIM_KEY_FIELDS}
    return _workcell_hash("sim", normalized)


def _sim_cache_get(key: str) -> dict[str, Any] | None:
    cached = _WORKCELL_SIM_CACHE.get(key)
    if cached is not None:
        _WORKCELL_SIM_CACHE.move_to_end(key)
    return cached


def _sim_cache_put(key: str, value: dict[str, Any]) -> None:
    _WORKCELL_SIM_CACHE[key] = value
    _WORKCELL_SIM_CACHE.move_to_end(key)
    while len(_WORKCELL_SIM_CACHE) > _WORKCELL_SIM_CACHE_MAX:
        _WORKCELL_SIM_CACHE.popitem(last=False)


def _prewarm_and_build_arm_mesh_url(
    domain_id: str,
    arms_meta: list[dict[str, Any]],
    link_style: str = "auto",
) -> str | None:
    if not arms_meta:
        return None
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
    style = link_style or "auto"

    try:
        build_workcell_arm_glb(
            domain_id=domain_id,
            L1=L1,
            L2=L2,
            L3=L3,
            pedestal_h=pedestal_h,
            base_h=base_h,
            l3a=l3a,
            l3b=l3b,
            ee_offset=ee_offset,
            link_style=style,
        )
    except Exception:
        return None

    qs = urlencode(
        {
            "domain_id": domain_id,
            "L1": f"{L1:.4f}",
            "L2": f"{L2:.4f}",
            "L3": f"{L3:.4f}",
            "pedestal_h": f"{pedestal_h:.4f}",
            "base_h": f"{base_h:.4f}",
            "l3a": f"{l3a:.4f}",
            "l3b": f"{l3b:.4f}",
            "ee_offset": f"{ee_offset:.4f}",
            "link_style": style,
        }
    )
    return f"/api/workcell/arm-mesh?{qs}"


@router.get("/domains")
def list_workcell_domains() -> dict[str, Any]:
    """Return metadata and physics presets for all 10 robotic workcell application domains."""
    return {"domains": list(WORKCELL_DOMAINS.values())}


@router.get("/arm-mesh")
def get_workcell_arm_mesh(
    domain_id: str = Query(default="pick_and_place"),
    L1: float = Query(default=0.34, ge=0.12, le=2.5),
    L2: float = Query(default=0.30, ge=0.10, le=2.5),
    L3: float = Query(default=0.12, ge=0.05, le=1.0),
    pedestal_h: float = Query(default=0.22, ge=0.08, le=1.5),
    base_h: float = Query(default=0.08, ge=0.04, le=0.8),
    l3a: float = Query(default=0.054, ge=0.02, le=0.6),
    l3b: float = Query(default=0.066, ge=0.02, le=0.6),
    ee_offset: float = Query(default=0.065, ge=0.03, le=0.6),
    link_style: str = Query(default="auto"),
) -> FileResponse:
    """Return cached build123d multi-node CAD `.glb` for the workcell articulated arm."""
    try:
        glb_path = build_workcell_arm_glb(
            domain_id=domain_id,
            L1=L1,
            L2=L2,
            L3=L3,
            pedestal_h=pedestal_h,
            base_h=base_h,
            l3a=l3a,
            l3b=l3b,
            ee_offset=ee_offset,
            link_style=link_style,
        )
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Error generando malla CAD del brazo: {exc}") from exc
    return FileResponse(
        path=str(glb_path),
        media_type="model/gltf-binary",
        filename=glb_path.name,
        headers={"Cache-Control": "public, max-age=86400"},
    )


@router.post("/simulate")
def simulate_workcell_endpoint(req: WorkcellSimulateRequest) -> dict[str, Any]:
    """Run a closed-loop MuJoCo 4.0 solo or multi-arm chain workcell simulation."""
    design_hash = _sim_cache_key(req)
    cached = _sim_cache_get(design_hash)
    if cached is not None:
        return dict(cached)

    export_dir = get_export_dir(design_hash)
    try:
        res = run_workcell_mujoco_sim(
            domain_id=req.domain_id,
            n_arms=req.n_arms,
            mode=req.mode,
            payload_kg=req.payload_kg,
            base_spacing_m=req.base_spacing_m,
            cycle_time_s=req.cycle_time_s,
            phase_offsets=req.phase_offsets,
            base_y_offsets=req.base_y_offsets,
            speed_scale=req.speed_scale,
            export_dir=export_dir,
            design_hash=design_hash,
            trajectory_profile=req.trajectory_profile,
            obstacles=[o.model_dump() for o in req.obstacles],
            planner=req.planner,
        )
        res["arm_mesh_url"] = _prewarm_and_build_arm_mesh_url(
            domain_id=res.get("domain_id", req.domain_id),
            arms_meta=res.get("arms_meta", []),
            link_style=req.link_style,
        )
        _sim_cache_put(design_hash, res)
        return dict(res)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Error en simulación MuJoCo de celda: {exc}") from exc


@router.post("/optimize")
def optimize_workcell_endpoint(req: WorkcellOptimizeRequest) -> dict[str, Any]:
    """Optimize workcell spacing, inter-arm phase offsets, and cycle time with MuJoCo 4.0 verification."""
    design_hash = _workcell_hash("opt", req.model_dump())
    export_dir = get_export_dir(design_hash)
    try:
        res = optimize_workcell(
            domain_id=req.domain_id,
            n_arms=req.n_arms,
            mode=req.mode,
            payload_kg=req.payload_kg,
            base_spacing_m=req.base_spacing_m,
            cycle_time_s=req.cycle_time_s,
            phase_offsets=req.phase_offsets,
            export_dir=export_dir,
            design_hash=design_hash,
            trajectory_profile=req.trajectory_profile,
            obstacles=[o.model_dump() for o in req.obstacles],
            planner=req.planner,
        )
        after_meta = (res.get("after") or {}).get("arms_meta", [])
        domain_key = (res.get("after") or {}).get("domain_id", req.domain_id)
        arm_mesh_url = _prewarm_and_build_arm_mesh_url(
            domain_id=domain_key,
            arms_meta=after_meta,
            link_style=req.link_style,
        )
        res["arm_mesh_url"] = arm_mesh_url
        if isinstance(res.get("after"), dict):
            res["after"]["arm_mesh_url"] = arm_mesh_url
        return res
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Error en optimización MuJoCo de celda: {exc}") from exc


@router.post("/export-ros2")
def export_workcell_ros2_endpoint(req: WorkcellSimulateRequest) -> FileResponse:
    """Export a complete colcon-ready multi-arm ROS 2 / MoveIt 2 / Gazebo package ZIP for the workcell."""
    sim_key = _sim_cache_key(req)
    design_hash = _workcell_hash("ros2", req.model_dump())
    export_dir = get_export_dir(design_hash)
    try:
        res = _sim_cache_get(sim_key)
        if res is None:
            sim_export_dir = get_export_dir(sim_key)
            res = run_workcell_mujoco_sim(
                domain_id=req.domain_id,
                n_arms=req.n_arms,
                mode=req.mode,
                payload_kg=req.payload_kg,
                base_spacing_m=req.base_spacing_m,
                cycle_time_s=req.cycle_time_s,
                phase_offsets=req.phase_offsets,
                base_y_offsets=req.base_y_offsets,
                speed_scale=req.speed_scale,
                export_dir=sim_export_dir,
                design_hash=sim_key,
                trajectory_profile=req.trajectory_profile,
                obstacles=[o.model_dump() for o in req.obstacles],
                planner=req.planner,
            )
            res["arm_mesh_url"] = _prewarm_and_build_arm_mesh_url(
                domain_id=res.get("domain_id", req.domain_id),
                arms_meta=res.get("arms_meta", []),
                link_style=req.link_style,
            )
            _sim_cache_put(sim_key, res)
        arms_meta = res.get("arms_meta", [])
        domain_key = str(res.get("domain_id", req.domain_id))
        arm_glb_path = None
        if arms_meta:
            m0 = arms_meta[0]
            L1 = float(m0.get("L1", 0.34))
            L2 = float(m0.get("L2", 0.30))
            L3 = float(m0.get("L3", 0.12))
            scale = max(0.75, min(2.40, (L1 + L2) / 0.72))
            arm_glb_path = build_workcell_arm_glb(
                domain_id=domain_key,
                L1=L1,
                L2=L2,
                L3=L3,
                pedestal_h=float(m0.get("pedestal_h", 0.22 * scale)),
                base_h=float(m0.get("base_h", 0.08)),
                l3a=float(m0.get("l3a", L3 * 0.45)),
                l3b=float(m0.get("l3b", L3 * 0.55)),
                ee_offset=float(m0.get("ee_offset", 0.065)),
                link_style=req.link_style or "auto",
            )
        zip_path = export_workcell_ros2_package(
            sim_result=res,
            out_dir=export_dir,
            arm_glb_path=arm_glb_path,
            obstacles=[o.model_dump() for o in req.obstacles],
        )
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Error exportando paquete ROS 2 de celda: {exc}") from exc

    return FileResponse(
        path=str(zip_path),
        media_type="application/zip",
        filename=f"roboforge_workcell_{req.domain_id}_{req.n_arms}arms_ros2.zip",
    )
