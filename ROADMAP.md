# RoboForge Studio — Roadmap & Gestión de Proyecto

> Estrategia de arquitectura: [`docs/ARCHITECTURE_V2.md`](docs/ARCHITECTURE_V2.md) | Ingeniería de brazos robóticos avanzados: [`docs/ROBOTIC_ARMS_REFERENCE.md`](docs/ROBOTIC_ARMS_REFERENCE.md).

## Hito 1 — MVP Funcional (Completado ✅)
- [x] Infraestructura de proyecto + Agent Factory (`AGENTS.md`, `.agents/skills/`).
- [x] Base de datos de 7 materiales reales con anisotropía $XY/Z$.
- [x] 4 arquitecturas de brazo (`Articulado 6-DOF`, `SCARA`, `Biela Delta`, `Pata Robótica`) e interfaces (`NEMA 17/23`, `608/6805`).
- [x] Generador CAD `build123d` con 4 variantes orgánicas y exportación `.STEP`, `.STL`, `.GLB`.
- [x] Estudio web 3D (Three.js) con comparador de métricas y corte de sección en tiempo real.

## Hito 2 — Referencia `.STEP` + Topología Biónica SIMP + Mapa de Esfuerzos (Completado ✅)
- [x] Analizador de `.STEP` de referencia (`POST /api/analyze-step`) con cálculo de ahorro `% vs Ref. .STEP`.
- [x] 5ª Variante — Optimización Topológica SIMP (`organic_topopt`) en NumPy/SciPy + `build123d`.
- [x] Mapa de Calor de Esfuerzos 3D con leyenda en MPa.

## Hito 3A — Validación FEA 3D Real + Pulido FEA (Completado ✅)
- [x] Mallado tetraédrico 3D desde `.STEP` con `Gmsh` (`gmsh 4.15.2`) thread-safe.
- [x] Solver FEM 3D Tet4 de Elasticidad Lineal vectorizado (`scipy.sparse.linalg.spsolve`), Von Mises P95/Pico y Factor de Seguridad FEA.
- [x] Exportación de Malla FEA coloreada por vértice (`COLOR_0` `.glb`), selector `Carga Y / Carga Z` y deformación amplificada `0× / 10× / 25×`.

## Hito 3B — Familia 2: Monturas Mecatrónicas + UI Multi-Familia (Completado ✅)
- [x] 4 presets reales de actuadores (`NEMA 17 + 2020`, `NEMA 23 Heavy`, `Servo MG996R`, `Escuadra 2020`) y 3 bases (`2020`, `2040`, `Placa Plana`).
- [x] 3 variantes B-Rep en `build123d` + física de escuadra 90° + FEA 3D real (`POST /api/mounts/fea`).

## Hito 3C — Familia 3: Transmisión (Engranajes Involuta y Poleas GT2) (Completado ✅)
- [x] 4 presets reales (`Piñón NEMA 17`, `Engranaje Alto Torque`, `Polea GT2 20T`, `Polea GT2 40T`).
- [x] Perfil matemático real de engranaje involuta con compensación de *backlash* FDM y poleas GT2 con pestañas + cubo M3 + D-shaft.
- [x] 3 variantes B-Rep en `build123d` + ecuación de Lewis + FEA 3D real (`POST /api/gears/fea`).

## Hito 4 — Perfiles de Impresora/Material + `.3MF` Inteligente + Ghost Overlay `.STEP` (Completado ✅)
- [x] Estudio de ingeniería de brazos robóticos avanzados ([`docs/ROBOTIC_ARMS_REFERENCE.md`](docs/ROBOTIC_ARMS_REFERENCE.md)).
- [x] 5 perfiles reales de impresoras 3D + CRUD persistente de impresoras y materiales personalizados (`user_profiles.json`) + alertas DFM de cama y cámara cerrada.
- [x] Exportador `.3MF` Inteligente (OPC ZIP multi-objeto con malla modificadora de relleno 100% en zona crítica FEA).
- [x] Ghost Overlay `.STEP` holográfico translúcido en el visor 3D.

## Hito 5 — Brazo Completo Multi-Eslabón (4–6 DOF) + URDF/MuJoCo + BOM + Copiloto IA (Completado ✅)
- [x] **4ª Pestaña `Brazo Completo`:** 4 presets inspirados en referentes reales (`PAROL6 6-DOF`, `AR4-MK5 Industrial`, `SO-ARM LeRobot`, `Cobot Hueco UR`).
- [x] **Cinemática Directa Interactiva (FK)** y **Cargas / Torques en Cascada** (`J1 Hombro`, `J2 Codo`, `J3 Muñeca`) con recomendación de actuadores y deflexión acumulada en el TCP.
- [x] **Ensamblaje 3D articulado en `build123d`** + exportación directa **`.STEP`**, **`.STL`**, **`.URDF` (ROS 2 / Gazebo)**, **`.XML` (MuJoCo)** y **`BOM .CSV`**.
- [x] **Copiloto IA en Bucle Cerrado (`POST /api/copilot/optimize`):** interpreta requisitos en español/inglés y converge automáticamente a la geometría más ligera que cumple FS y deflexión objetivo.

## Hito 6 — Esculpido Orgánico, Multifísica v15–v17 & 8 Familias Certificadas (Completado ✅)
- [x] **Estudio de Esculpido Orgánico (`v14.0–v14.8`):** 6 dominios dedicados (`link`, `mount`, `transmission`, `full_arm`, `propeller`, `fpv_drone`), chasis `T-Beam`, patines flexibles `TPU-95A`, chasis híbrido tubo de carbono `Ø8 mm` + insertos `M3` y holgura radial FDM global `+0.22 mm` (`Pf_jam = 0.11%`).
- [x] **Motor Multifísico & Red-Teaming (`v15.0–v15.5`):** Tsai-Wu 3D anisotrópico + Palmgren-Miner 100 vuelos, Batería ECM (*voltage sag*) + red térmica estator + VRS/Efecto Suelo, Buscador Sobol 128 esquinas, Circuito Extremo 5 pruebas y Gemelo Digital `MuJoCo 4.0` (`100/100`, `3/3 PASS`).
- [x] **8 Familias Certificadas (`v16.0–v17.1`):** `vtol_tiltrotor` (`DFM 5/5`, `NSGA-II`, `94.9 km`), `hexacopter_x8` (`Coaxial X8 6.2" 4p`, `98.4/100` estándar, `5/5` Extremo, `+9.4 mm` holgura), `quadruped_qdd` (torso hueco `-80%`, patas I-Beam XY `0%` voladizos, QDD `9:1`, `DFM 5/5`) y `underwater_rov` (casco anillado abierto `1,737 m` colapso, tapa `12 mm`, `6` propulsores `4H+2V`, flotabilidad `+130 g`, `DFM 5/5`).
- [x] **Panel Interactivo `⚔️ Lab Adversarial` (`v17.0`):** pestaña dedicada en React + R3F conectada a `POST /api/projects/adversarial-lab/run` con verificación en navegador (`0` errores).
