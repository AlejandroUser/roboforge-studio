## Summary
Briefly describe what this Pull Request adds, fixes, or refactors.

## Change Type
- [ ] Bug fix (non-breaking)
- [ ] Feature (CAD, physics, topology, UI, or 3D printing)
- [ ] Refactor / Performance
- [ ] Security / CI / Agent Harness / Docs

## Enterprise Multi-Agent Verification Checklist
- [ ] **SI Units & Physics Invariants:** Verified all physical quantities, formulas, and thresholds use consistent SI units (N, N·m, Pa/MPa, kg, m, rad/s) with no unvalidated magic constants.
- [ ] **Deterministic Quality Gate:** Passed `python backend/scripts/agent_quality_gate.py --fast` (`0` Ruff errors / `0` Bandit Medium+ findings / `0` TypeScript errors).
- [ ] **Independent Evaluation:**
  - [ ] **UI / 3D Viewport changes:** Verified via independent evaluator / live browser check (console & visual check).
  - [ ] **CAD / Geometry changes:** Verified via FreeCAD B-Rep / watertight manifold check (no self-intersections or non-manifold shells).
  - [ ] **Not applicable** (pure docs / CI / config change).

## Evidence (optional)
Attach gate output, screenshots, or generated artifact metrics if applicable.
