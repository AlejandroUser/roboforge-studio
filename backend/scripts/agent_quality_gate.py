"""RoboForge Studio Pro v28.1 — Deterministic Enterprise Agent Quality Gate.

Inspired by Stripe's Minions Pipeline and Anthropic's Harness Engineering:
runs fast, deterministic computational sensors (Ruff, Bandit SAST, custom AST
prohibitions, backend/frontend version-sync contract, TypeScript check, and
optional pytest suites) before any commit or PR.

Usage:
    python backend/scripts/agent_quality_gate.py --ast-only
    python backend/scripts/agent_quality_gate.py --fast
    python backend/scripts/agent_quality_gate.py --full
"""

from __future__ import annotations

import argparse
import ast
import re
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
BACKEND_APP = REPO_ROOT / "backend" / "app"
FRONTEND_DIR = REPO_ROOT / "frontend-react"

FORBIDDEN_CALLS = {"eval", "exec"}
SECRET_PATTERNS = [
    re.compile(r"AIza[0-9A-Za-z\-_]{35}"),
    re.compile(r"sk-[A-Za-z0-9]{20,}"),
    re.compile(r"ghp_[A-Za-z0-9]{36}"),
    re.compile(r"AKIA[0-9A-Z]{16}"),
]


def _resolve_tool(name: str) -> str:
    """Resolve executable inside .venv/Scripts (Windows) or .venv/bin (Linux/macOS), falling back to PATH."""
    for sub in (".venv/Scripts", ".venv/bin"):
        for suffix in ("", ".exe"):
            cand = REPO_ROOT / sub / f"{name}{suffix}"
            if cand.exists():
                return str(cand)
    return name


def check_custom_ast_and_policies() -> tuple[bool, list[str]]:
    """Run RoboForge custom AST prohibitions and version-sync policy checks."""
    violations: list[str] = []

    for py_file in sorted(BACKEND_APP.rglob("*.py")):
        rel = py_file.relative_to(REPO_ROOT).as_posix()
        src = py_file.read_text(encoding="utf-8", errors="replace")

        # 1. Secret leak scan
        for pat in SECRET_PATTERNS:
            if pat.search(src):
                violations.append(f"[SECRET] Potential hardcoded credential in {rel}")

        # 2. AST forbidden sinks scan
        try:
            tree = ast.parse(src, filename=rel)
        except SyntaxError as exc:
            violations.append(f"[SYNTAX] {rel}:{exc.lineno}: {exc.msg}")
            continue

        for node in ast.walk(tree):
            if isinstance(node, ast.Call):
                # Forbid eval() / exec()
                if isinstance(node.func, ast.Name) and node.func.id in FORBIDDEN_CALLS:
                    violations.append(f"[AST-FORBIDDEN] {rel}:{node.lineno}: call to {node.func.id}() is prohibited")
                # Forbid os.system()
                if (
                    isinstance(node.func, ast.Attribute)
                    and isinstance(node.func.value, ast.Name)
                    and node.func.value.id == "os"
                    and node.func.attr == "system"
                ):
                    violations.append(f"[AST-FORBIDDEN] {rel}:{node.lineno}: os.system() is prohibited")
                # Forbid pickle.loads()
                if (
                    isinstance(node.func, ast.Attribute)
                    and isinstance(node.func.value, ast.Name)
                    and node.func.value.id == "pickle"
                    and node.func.attr in {"load", "loads"}
                ):
                    violations.append(f"[AST-FORBIDDEN] {rel}:{node.lineno}: pickle.{node.func.attr}() is prohibited")
                # Forbid subprocess(..., shell=True)
                for kw in node.keywords:
                    if kw.arg == "shell" and isinstance(kw.value, ast.Constant) and kw.value.value is True:
                        violations.append(f"[AST-FORBIDDEN] {rel}:{node.lineno}: shell=True is prohibited")

    # 3. Backend <-> Frontend version sync policy
    main_py = (BACKEND_APP / "main.py").read_text(encoding="utf-8")
    m = re.search(r'version\s*=\s*"(\d+\.\d+)\.\d+"', main_py)
    if not m:
        violations.append("[VERSION] Could not parse FastAPI version in backend/app/main.py")
    else:
        mm = m.group(1)
        idx_html = (FRONTEND_DIR / "index.html").read_text(encoding="utf-8")
        app_tsx = (FRONTEND_DIR / "src" / "App.tsx").read_text(encoding="utf-8")
        if f"v{mm}" not in idx_html:
            violations.append(f"[VERSION] frontend-react/index.html missing v{mm} (backend is {mm}.x)")
        if f"PRO v{mm}" not in app_tsx:
            violations.append(f"[VERSION] frontend-react/src/App.tsx missing 'PRO v{mm}' (backend is {mm}.x)")

    return len(violations) == 0, violations


def _run_step(label: str, cmd: list[str], cwd: Path = REPO_ROOT) -> bool:
    t0 = time.perf_counter()
    print(f"\n==> [{label}] {' '.join(cmd)}")
    proc = subprocess.run(cmd, cwd=str(cwd), capture_output=True, text=True)
    dt = time.perf_counter() - t0
    if proc.stdout.strip():
        print(proc.stdout.strip()[:2000])
    if proc.stderr.strip() and proc.returncode != 0:
        print(proc.stderr.strip()[:2000], file=sys.stderr)
    status = "PASS" if proc.returncode == 0 else f"FAIL (exit {proc.returncode})"
    print(f"<== [{label}] {status} in {dt:.2f}s")
    return proc.returncode == 0


def main() -> int:
    parser = argparse.ArgumentParser(description="RoboForge Deterministic Enterprise Agent Quality Gate")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--ast-only", action="store_true", help="Only run custom AST prohibitions & version sync")
    group.add_argument("--fast", action="store_true", help="Run AST + Ruff + Bandit SAST + TypeScript check")
    group.add_argument("--full", action="store_true", help="Run --fast + core pytest contract & physics gates")
    args = parser.parse_args()

    mode = "ast-only" if args.ast_only else ("full" if args.full else "fast")
    t_start = time.perf_counter()
    all_ok = True

    # Step 1: Custom AST & Policy Gate
    ast_ok, violations = check_custom_ast_and_policies()
    if ast_ok:
        print("==> [AST & Policy Gate] PASS (0 violations across backend/app + version sync OK)")
    else:
        print(f"==> [AST & Policy Gate] FAIL ({len(violations)} violations):")
        for v in violations:
            print(f"    - {v}")
        all_ok = False

    if mode == "ast-only":
        return 0 if all_ok else 1

    # Step 2: Ruff (Bugs + Security)
    ruff_bin = _resolve_tool("ruff")
    all_ok &= _run_step("Ruff Lint & Security", [ruff_bin, "check", "backend/app"])

    # Step 3: Bandit SAST (Medium/High severity)
    bandit_bin = _resolve_tool("bandit")
    all_ok &= _run_step(
        "Bandit SAST (Medium/High)",
        [bandit_bin, "-c", "pyproject.toml", "-r", "backend/app", "-ll", "-q"],
    )

    # Step 4: Frontend TypeScript strict check
    if (FRONTEND_DIR / "node_modules").exists():
        npx_cmd = "npx.cmd" if sys.platform == "win32" else "npx"
        all_ok &= _run_step("TypeScript tsc --noEmit", [npx_cmd, "tsc", "--noEmit"], cwd=FRONTEND_DIR)

    # Step 5: Core Pytest Contract & Physics Gates (--full)
    if mode == "full":
        pytest_bin = _resolve_tool("pytest")
        all_ok &= _run_step(
            "Pytest Contract & Deep Physics Gates",
            [
                pytest_bin,
                "backend/tests/test_v26_1_security_and_contract_gates.py",
                "backend/tests/test_v26_2_deep_physics_and_pinocchio.py",
                "-q",
            ],
        )

    total_s = time.perf_counter() - t_start
    print(f"\n=== AGENT QUALITY GATE ({mode.upper()}): {'ALL PASSED' if all_ok else 'FAILED'} ({total_s:.2f}s) ===")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
