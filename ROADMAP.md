# RoboForge Studio Pro — Roadmap (`v1.0 → v25.0`)

## Hitos Completados (`v1.0 – v24.0`)

- **`v1.0 – v12.0` — Núcleo CAD B-Rep, Brazo Modular, IK 3D, Mecatrónica & Render Studio R3F:**
  - `build123d` (OpenCASCADE), `8+` topologías cinemáticas (articulado, SCARA, Delta, Gantry, Continuum PCC, Bimanual, Stewart), IK híbrido 60 FPS, esquemáticos WireViz, firmware `.INO` ESP32/Arduino, calibración por pie de rey y visor PBR Dark/KeyShot/Blueprint.
- **`v13.0 – v16.6` — Diseño Generativo Multifísico y Certificación de Flota:**
  - `SIMP 3D Hex8 + Langelaar 45°`, celosías `TPMS Gyroid/Schwarz-D`, evolución genética `NSGA-II + BEMT`, `Tsai-Wu 3D + Palmgren-Miner`, modelo `ECM Batería + Térmica + VRS`, buscador `Sobol 128`, gemelo digital `MuJoCo 4.0` y auditoría `OrcaSlicer 2.5`.
- **`v17.0 – v18.1` — Laboratorio Adversarial, `Prompt-to-Robot` y Auditoría Forense Multi-Software:**
  - Pestaña interactiva `⚔️ Lab Adversarial`, `🧠 Prompt-to-Robot` 100 % offline, y corrección de las 8 fallas forenses detectadas con `FreeCAD 1.1.4 + OpenSCAD + OrcaSlicer 2.5.2`.
- **`v19.0` — Calidad CAD Industrial y Pipeline de Manufactura:**
  - Ala VTOL `NACA 4412` lofted con winglets + ojiva, costillas `T-Beam` cónicas + alojamientos hexagonales cautivos M3, platos `.3MF` multi-instancia según BOM, `Design Quality Score (0–100)` y caché en disco (`< 0.2 s`).
- **`v20.0 – v21.0` — Campañas Destructivas Externas y Remediación Profunda (`0` Fallos):**
  - Integración de **`NeuralFoil 0.3.3`** en `propeller_bemt.py` (`CT MAE 5.83 %`, `CP MAE 9.11 %`), ala hueca `NACA 4412` (`-43.2 %` masa) + cola `NACA 0009`, FEA 3D y pandeo `*BUCKLE` real en **`CalculiX 2.22 (ccx.exe)`** (FPV `f1 = 297.85 Hz`, ROV `14.71 MPa` / `SF_z = 2.45` / `*BUCKLE = 1,168 m` + placa térmica 3D Al6061-T6) y **`4/4` Duelos Open-Source PASS** (`Solo12`, `Source One V5 + SUAS`, `BlueROV2 + RoboSub`, `NASA JPL OSR + URC`).
- **`v22.0` — Mapa de Calor 3D CalculiX en R3F y Memoria Técnica Automática:**
  - Proyección `.frd → .glb` con colores de vértice Von Mises en `ViewportR3F`, validación `*BUCKLE` del ala hueca VTOL, botón de `4/4` Duelos Open-Source en la UI y generación automática de `ENGINEERING_REPORT.md` en cada `.ZIP`.
- **`v23.0` — Gemelo Digital Universal (`URDF/MJCF`), Slicing `OrcaSlicer CLI` y 10 Familias:**
  - Exportador universal `robot_model.urdf` (ROS 2) + `robot_model.mjcf.xml` (validado con `MuJoCo 4.0`), estimación real de filamento/tiempo/costo con `OrcaSlicer` en UI y 2 nuevas familias certificadas (`actuator_qdd` + `robotic_gripper` = **10 familias** `6/6 DFM PASS`).
- **`v24.0` — `Prompt-to-Robot` Multi-Turno, Bucle `SIMP → CalculiX`, `roboforge-cli` y `.exe` Portable:**
  - Refinamiento conversacional multi-turno sobre las 10 familias, bucle cerrado `SIMP 3D → CalculiX 2.22` con auto-refuerzo, CLI oficial (`python -m backend.cli`) y paquete Windows portable `RoboForgeStudio_v24.0_Windows_Portable.zip`.

---

## Próximo Horizonte (`v25.0+`)

- [ ] **Familia #11 (`usv_catamaran`):** Catamarán autónomo con cascos gemelos lofted, estabilidad transversal (`GM`) y cubierta solar estanca.
- [ ] **Aeroelasticidad Acoplada (`AeroSandbox VLM 3D → CalculiX *DLOAD`):** transferencia automática de presión aerodinámica 3D al modelo FEA del ala VTOL.
- [ ] **Paquete `ROS 2` Completo en `.ZIP`:** generación de `package.xml`, `CMakeLists.txt` y `launch/display.launch.py` listos para `colcon build`.
- [ ] **Jobs Asíncronos SSE en UI:** barra de progreso por etapa para corridas largas de `CalculiX` / `SIMP 3D` / `MuJoCo`.
