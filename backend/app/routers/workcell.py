"""RoboForge Studio Pro v25.0 — FastAPI Router for Solo & Multi-Arm Workcell Simulation & Optimization."""

from __future__ import annotations

import hashlib
import json
from typing import Any

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field

from ..cad.exporter import get_export_dir
from ..physics.arm_workcell_domains import WORKCELL_DOMAINS
from ..physics.arm_workcell_optimizer import optimize_workcell
from ..physics.arm_workcell_sim import run_workcell_mujoco_sim

router = APIRouter(prefix="/api/workcell", tags=["workcell"])


class WorkcellSimulateRequest(BaseModel):
    domain_id: str = Field(default="pick_and_place")
    n_arms: int = Field(default=3, ge=1, le=4)
    mode: str = Field(default="chain_sequential")
    payload_kg: float | None = Field(default=None, ge=0.05, le=80.0)
    base_spacing_m: float | None = Field(default=None, ge=0.25, le=2.5)
    cycle_time_s: float | None = Field(default=None, ge=0.8, le=12.0)
    phase_offsets: list[float] | None = Field(default=None)
    base_y_offsets: list[float] | None = Field(default=None)
    speed_scale: float = Field(default=1.0, ge=0.25, le=2.5)


class WorkcellOptimizeRequest(BaseModel):
    domain_id: str = Field(default="pick_and_place")
    n_arms: int = Field(default=3, ge=1, le=4)
    mode: str = Field(default="chain_sequential")
    payload_kg: float | None = Field(default=None, ge=0.05, le=80.0)
    base_spacing_m: float | None = Field(default=None, ge=0.25, le=2.5)
    cycle_time_s: float | None = Field(default=None, ge=0.8, le=12.0)
    phase_offsets: list[float] | None = Field(default=None)


def _workcell_hash(prefix: str, payload: dict[str, Any]) -> str:
    blob = json.dumps(payload, sort_keys=True, ensure_ascii=False)
    return hashlib.sha256(f"wc25:{prefix}:{blob}".encode("utf-8")).hexdigest()[:16]


@router.get("/domains")
def list_workcell_domains() -> dict[str, Any]:
    """Return metadata and physics presets for all 6 robotic workcell application domains."""
    return {"domains": list(WORKCELL_DOMAINS.values())}


@router.post("/simulate")
def simulate_workcell_endpoint(req: WorkcellSimulateRequest) -> dict[str, Any]:
    """Run a closed-loop MuJoCo 4.0 solo or multi-arm chain workcell simulation."""
    design_hash = _workcell_hash("sim", req.model_dump())
    export_dir = get_export_dir(design_hash)
    try:
        return run_workcell_mujoco_sim(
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
        )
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
        return optimize_workcell(
            domain_id=req.domain_id,
            n_arms=req.n_arms,
            mode=req.mode,
            payload_kg=req.payload_kg,
            base_spacing_m=req.base_spacing_m,
            cycle_time_s=req.cycle_time_s,
            phase_offsets=req.phase_offsets,
            export_dir=export_dir,
            design_hash=design_hash,
        )
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Error en optimización MuJoCo de celda: {exc}") from exc
