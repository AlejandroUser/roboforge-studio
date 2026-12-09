"""RoboForge Studio Pro v24.0 — Official CLI (`python -m backend.cli`)."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path

from .app.families import FAMILY_REGISTRY, compute_project_hash, get_family_plugin
from .app.schemas import ProjectGenerateRequest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DATA_DIR = Path(__file__).resolve().parent / "app" / "data"


def _resolve_safe_output_dir(raw_path: str) -> Path:
    """Resolve and validate a CLI output directory within allowed workspace/temp roots."""
    if not raw_path or "\x00" in raw_path:
        raise ValueError("Invalid output directory path.")
    raw = Path(raw_path)
    if ".." in raw.parts:
        raise ValueError(f"Path traversal ('..') is not permitted in output path: {raw_path!r}")
    cwd_root = Path.cwd().resolve()
    project_root = PROJECT_ROOT.resolve()
    temp_root = Path(tempfile.gettempdir()).resolve()
    resolved = raw.resolve() if raw.is_absolute() else (cwd_root / raw).resolve()
    if not (
        resolved.is_relative_to(cwd_root)
        or resolved.is_relative_to(project_root)
        or resolved.is_relative_to(temp_root)
    ):
        raise ValueError(f"Output directory outside allowed workspace roots: {resolved}")
    return resolved


def _load_catalog() -> tuple[dict, dict]:
    mats_raw = json.loads((DATA_DIR / "materials.json").read_text(encoding="utf-8"))
    prts_raw = json.loads((DATA_DIR / "printers.json").read_text(encoding="utf-8"))
    mats = {m["id"]: m for m in mats_raw} if isinstance(mats_raw, list) else mats_raw
    prts = {p["id"]: p for p in prts_raw} if isinstance(prts_raw, list) else prts_raw
    return mats, prts


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="roboforge-cli",
        description="RoboForge Studio Pro v24.0 — Local-First Computational Robotics CAD, FEA & DFM CLI",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list-families", help="List all 10 certified robotics project families and presets")

    p_gen = sub.add_parser("generate", help="Generate 3D CAD, STEP, STL, 3MF, URDF, MJCF & DFM report")
    p_gen.add_argument("family", help="Family ID (e.g. actuator_qdd, robotic_gripper, vtol_tiltrotor)")
    p_gen.add_argument("--preset", default="", help="Preset ID")
    p_gen.add_argument("--material", default="pa12_cf", help="Material ID (default: pa12_cf)")
    p_gen.add_argument("--printer", default="bambu_x1c", help="Printer ID (default: bambu_x1c)")
    p_gen.add_argument("--out", default="exports/cli_out", help="Output directory")

    p_mis = sub.add_parser("mission", help="Run 100%-offline Prompt-to-Robot Mission Designer")
    p_mis.add_argument("prompt", help="Natural-language mission description (ES/EN)")
    p_mis.add_argument("--out", default="exports", help="Export root directory")

    p_aud = sub.add_parser("audit-external", help="Run independent external physics benchmarks")
    p_aud.add_argument("--suite", choices=["aero", "calculix", "duels"], default="aero")

    args = parser.parse_args(argv)
    mats, prts = _load_catalog()

    if args.command == "list-families":
        out = [
            {"id": fid, "name": p.name, "presets": [pr["id"] for pr in p.get_presets()]}
            for fid, p in FAMILY_REGISTRY.items()
        ]
        print(json.dumps({"count": len(out), "families": out}, indent=2, ensure_ascii=False))
        return 0

    if args.command == "generate":
        plugin = get_family_plugin(args.family)
        if plugin is None:
            print(f"Error: unknown family '{args.family}'", file=sys.stderr)
            return 2
        preset_id = args.preset or plugin.get_presets()[0]["id"]
        req = ProjectGenerateRequest(
            preset_id=preset_id, material_id=args.material, printer_id=args.printer, params={}
        )
        dh = compute_project_hash(args.family, req)
        try:
            base_out = _resolve_safe_output_dir(args.out)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2
        safe_dh = Path(dh).name
        out_dir = (base_out / safe_dh).resolve()
        if not out_dir.is_relative_to(base_out):
            print(f"Error: invalid design output directory '{out_dir}'", file=sys.stderr)
            return 2
        out_dir.mkdir(parents=True, exist_ok=True)
        res = plugin.generate(req, mats.get(args.material, mats["pa12_cf"]), prts.get(args.printer, prts["bambu_x1c"]), out_dir, dh)
        print(json.dumps({
            "family": res.family_id,
            "preset": res.preset_id,
            "name": res.name,
            "dfm_status": res.dfm_audit.status,
            "design_quality_score": res.metrics.get("design_quality_score"),
            "bom_cost_usd": res.total_bom_cost_usd,
            "output_dir": str(out_dir.resolve()),
            "files": sorted(res.files.keys()),
        }, indent=2, ensure_ascii=False))
        return 0

    if args.command == "mission":
        from .app.physics.mission_designer import solve_mission_prompt

        try:
            safe_out = _resolve_safe_output_dir(args.out)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2
        res = solve_mission_prompt(prompt=args.prompt, materials=mats, printers=prts, export_root=safe_out)
        print(json.dumps({
            "selected_family": res["selected_family"],
            "selected_preset": res["selected_preset"],
            "name": res["name"],
            "material_id": res["material_id"],
            "dfm_status": res["dfm_status"],
            "rationale": res["rationale"],
        }, indent=2, ensure_ascii=False))
        return 0

    if args.command == "audit-external":
        if args.suite == "aero":
            from .app.physics.external_aero_benchmark import run_uiuc_neuralfoil_propeller_audit
            print(json.dumps(run_uiuc_neuralfoil_propeller_audit()["summary"], indent=2))
        elif args.suite == "calculix":
            from .app.physics.calculix_fea import find_calculix_binary
            print(json.dumps({"calculix_binary": str(find_calculix_binary())}, indent=2))
        else:
            from .app.physics.real_world_duel_suite import run_all_duels
            r = run_all_duels()
            print(json.dumps({k: v.get("passed") for k, v in r.get("duels", {}).items()}, indent=2))
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
