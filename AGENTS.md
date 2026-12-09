# RoboForge Studio Pro — Enterprise Multi-Agent Governance (`AGENTS.md` v28.1)

> **Mapa arquitectónico, prohibiciones y protocolo de verificación** para cualquier agente de IA o ingeniero que colabore en **RoboForge Studio Pro**. Inspirado en prácticas de *Harness Engineering* (Anthropic *Planner–Generator–Evaluator*, Stripe *Minions* y OpenAI *Agent-Legible Repos*).

---

## 1. Mapa Arquitectónico del Repositorio

| Ruta | Responsabilidad |
| :--- | :--- |
| `backend/app/cad/` | Generadores paramétricos B-Rep (`build123d` / OpenCASCADE), `workcell_arm_mesh.py`, `rf_hd6_spec.py`, `arm_assembly.py`, `digital_twin_export.py` (URDF / MJCF / ROS 2). |
| `backend/app/physics/` | Motores físicos: MuJoCo 4.0 (`arm_workcell_sim.py`), optimizador (`arm_workcell_optimizer.py`), ODE térmica LPTN 2 nodos (`actuator_thermal_ode.py`), auditoría cruzada Featherstone RNEA/CRBA (`cross_solver_audit.py`), CalculiX 2.22 FEA (`calculix_fea.py`), BEMT/NeuralFoil (`propeller_bemt.py`). |
| `backend/app/families/` | Las 11 familias certificadas de robots (`fpv_drone`, `vtol_tiltrotor`, `underwater_rov`, `usv_catamaran`, `quadruped_qdd`, `actuator_qdd`, `robotic_gripper`, etc.). |
| `backend/app/routers/` | Endpoints FastAPI (`workcell.py`, `projects.py`). |
| `backend/app/main.py` | Aplicación principal FastAPI, versión canónica (`28.x.x`) y montaje del frontend compilado. |
| `backend/scripts/` | Utilidades de auditoría: **`agent_quality_gate.py`** (gate determinista pre-push) y `audit_multi_cad_arena.py`. |
| `backend/tests/` | Suites `pytest` (contratos de seguridad, física profunda, Hypothesis fuzzing, paridad URDF↔MJCF, FEA). |
| `frontend-react/src/` | UI React 19 + TypeScript + `@react-three/fiber` / `@react-three/drei`: `App.tsx`, `StudioSceneRig.tsx`, `ViewportR3F.tsx`, `WorkcellViewport.tsx`, `TelemetryCharts.tsx`, `ViewportTimelineBar.tsx`, `WorkcellStudioPanel.tsx`. |
| `.agents/skills/` | Skills especializados de dominio (`cad-build123d`, `dfm-3dprint`, `mechanics-math`). |

---

## 2. Prohibiciones Estrictas (Fail-Closed)

1. **Prohibidos sumideros inseguros:** nunca usar `eval()`, `exec()`, `subprocess.*(..., shell=True)`, `pickle.loads()` sobre datos no confiables, ni `os.system()`.
2. **Prohibido *Path Traversal*:** todo parámetro de ruta/archivo recibido por API debe validarse contra listas blancas (`Literal` / regex estricta) o `Path.resolve().is_relative_to(...)`.
3. **Prohibidos secretos en código:** nunca hardcodear API keys, tokens, contraseñas ni credenciales reales (ni en tests ni en comentarios).
4. **Prohibido *Slopsquatting*:** no instalar dependencias Python/npm sin verificar que son paquetes oficiales y necesarios.
5. **Prohibido auto-aprobar cambios críticos:** el agente que implementa una funcionalidad no debe ser el único verificador; cambios de física, CAD o UI deben validarse con tests deterministas, evaluador independiente o navegador live.
6. **Prohibido maquillar fallos físicos o CAD:** nunca inflar `SF`, ocultar interferencias B-Rep (`> 0.000 mm³`) ni relajar tolerancias de paridad URDF↔MJCF para "pasar" un test; se corrige la geometría o física real.
7. **Propiedad exclusiva de archivos en paralelo (*Zero-Overlap Ownership*):** cuando trabajen múltiples agentes a la vez, cada agente **solo** edita sus archivos asignados explícitamente.

---

## 3. Reglas de Ingeniería y Unidades SI

- **Unidades estrictas:** longitudes CAD en **`mm`** (y **`m`** en MuJoCo/URDF/glTF), fuerzas en **`N`**, pares en **`N·m`**, esfuerzos/módulos en **`MPa` (`N/mm²`)**, masa en **`g`** (UI) / **`kg`** (dinámica), densidad en **`g/cm³`**.
- **Integridad B-Rep (`build123d`):** sólidos válidos (`is_valid`, `volume > 0`), `fillet`/booleanos con fallback seguro, micro-holguras (`0.05 mm`) en caras coplanares para evitar aristas no-manifold, `0.000 mm³` de interferencia en ensamblajes.
- **DFM Real:** usar siempre `yield_xy_mpa` / `yield_z_mpa` según orientación de impresión y nunca puntuar `100/100` si `SF < 1.0`.
- **Sincronía de versión:** `backend/app/main.py` (`app.version`), `frontend-react/index.html` y `frontend-react/src/App.tsx` deben mantenerse siempre sincronizados (validado por `test_v26_1_version_sync_contract`).

---

## 4. Protocolo Multi-Agente (*Planner → Generator → Evaluator*)

1. **Planner:** redacta `/plan` con alcance, archivos por agente y criterios de verificación; espera aprobación humana (*Human-in-the-Loop*) antes de cambios mayores.
2. **Generator(s):** ejecutan olas en paralelo con propiedad exclusiva de archivos.
3. **Deterministic Gate (obligatorio antes de commit/push):**
   ```powershell
   # Gate rápido (< 15 s): Ruff + Bandit SAST + AST RoboForge + TypeScript
   .\.venv\Scripts\python.exe backend\scripts\agent_quality_gate.py --fast

   # Gate completo (añade pytest de contratos, física profunda y paridad Featherstone/MuJoCo)
   .\.venv\Scripts\python.exe backend\scripts\agent_quality_gate.py --full
   ```
4. **Evaluator Independiente:** verifica el resultado en navegador real (`http://127.0.0.1:8000`) o mediante solver externo (FreeCAD 1.1.4 / CalculiX 2.22 / MuJoCo 4.0.1) antes de cerrar el hito.
