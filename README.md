# RoboForge Studio Pro v24.0

[![Version v24.0](https://img.shields.io/badge/Release-v24.0-0EA5E9?style=flat-square)](https://github.com/AlejandroUser/roboforge-studio/releases)
[![Python 3.12+](https://img.shields.io/badge/Python-3.12%2B-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![React 19 + R3F](https://img.shields.io/badge/React_19-R3F_%2F_Three.js-61DAFB?style=flat-square&logo=react&logoColor=000)](https://react.dev/)
[![build123d / OCCT](https://img.shields.io/badge/CAD-build123d_%2F_OpenCASCADE-0284C7?style=flat-square)](https://github.com/gumyr/build123d)
[![CalculiX 2.22 FEA](https://img.shields.io/badge/FEA_3D-CalculiX_2.22_%2B_Gmsh-F97316?style=flat-square)](http://www.calculix.de/)
[![NeuralFoil + AeroSandbox](https://img.shields.io/badge/Aero-NeuralFoil_0.3.3_%2B_VLM-6366F1?style=flat-square)](https://github.com/peterdsharpe/NeuralFoil)
[![MuJoCo 4.0](https://img.shields.io/badge/Twin-MuJoCo_4.0_(4%2F4_Duels_PASS)-10B981?style=flat-square)](https://mujoco.org/)
[![10 Families Certified](https://img.shields.io/badge/10_Families-Goldfish_DFM_6%2F6_PASS-8B5CF6?style=flat-square)](ROADMAP.md)
[![100% Offline](https://img.shields.io/badge/Mode-100%25_Offline_Local--First-14B8A6?style=flat-square)](#)
[![License: MIT](https://img.shields.io/badge/License-MIT-10B981?style=flat-square)](LICENSE)

**RoboForge Studio Pro v24.0** es una plataforma integral **100 % local-first (offline)** de ingeniería robótica computacional: combina **CAD B-Rep paramétrico (`build123d`)**, **diseño generativo multifísico (`SIMP 3D + Langelaar 45°`, `TPMS Gyroid/Schwarz-D`, `NSGA-II + NeuralFoil BEMT`)**, **verificación destructiva por solvers externos reales (`CalculiX 2.22 FEA 3D + *BUCKLE + *FREQUENCY`, `Gmsh 4.15`, `AeroSandbox VLM 3D`, `MuJoCo 4.0`, `OrcaSlicer 2.5`)**, **`🧠 Prompt-to-Robot` multi-turno** y **10 familias robóticas certificadas (`6/6 Goldfish DFM PASS`, `100/100`)**.

Cada diseño genera en segundos un paquete completo listo para taller y simulación: **`.STEP`**, **`.STL`**, **`.GLB`** (PBR + mapas 3D Von Mises de CalculiX), **`.DXF`**, platos **`.3MF` multi-instancia según BOM**, **`.URDF` (ROS 2)**, **`.MJCF` (MuJoCo 4.0)**, **`ENGINEERING_REPORT.md`**, **`PRINT_GUIDE.md`**, BOM `.CSV` y firmware **Arduino / ESP32 `.INO`**.

---

## Galería Visual (`v19.0 – v24.0`)

| Mapa 3D Von Mises `CalculiX 2.22` en R3F (`23,558` tets) | Actuador QDD 12:1 + `10` Familias + `URDF/MJCF` + `OrcaSlicer` |
| :---: | :---: |
| ![CalculiX 2.22 3D Von Mises Heatmap in R3F](docs/images/v22_calculix_heatmap_3d.png) | ![Actuador QDD 12:1 Heavy-Duty & OrcaSlicer](docs/images/v23_qdd_actuator_orcaslicer.png) |

| VTOL Stealth 1.3 m (`NACA 4412` Hueca + Winglets + Ojiva) | `🧠 Prompt-to-Robot` Multi-Turno (`v24.0`, 10 Familias) |
| :---: | :---: |
| ![VTOL NACA 4412 Tapered Wing & Winglets](docs/images/v19_vtol_naca4412_winglets.png) | ![Prompt-to-Robot Multi-Turn v24.0](docs/images/v24_prompt_to_robot_multiturn.png) |

| Validación Aerodinámica Independiente (`UIUC` + `NeuralFoil 0.3.3` + `AeroSandbox VLM 3D`) |
| :---: |
| ![UIUC + NeuralFoil + VLM Benchmark](docs/images/v20_aero_benchmark_uiuc_neuralfoil.png) |

---

## 10 Familias Robóticas Certificadas (`6/6 Goldfish DFM PASS · 100/100`)

| # | Familia (`family_id`) | Ingeniería CAD y Física Verificada | Exportables Clave |
| :-: | :--- | :--- | :--- |
| 1 | **`fpv_drone`** | Chasis True-X con costillas verticales `T-Beam +6 mm` (`f1 = 137.5 Hz`, fuera del PID `30–80 Hz`), ranuras de enfriamiento ESC + preset **`suas_endurance_7in`** (`22.1 min` en viento `25 kt` con arrastre H-force). | `.STEP`, `.3MF`, `.DXF`, `.URDF`, `.MJCF`, `ENGINEERING_REPORT.md` |
| 2 | **`propeller`** | Evolución genética **`NSGA-II`** con polares viscosas reales **`NeuralFoil 0.3.3`** (`CT MAE 5.83 %`, `CP MAE 9.11 %`), pares CCW+CW watertight y perfiles importables UIUC `.dat`. | `.STEP`, `.STL`, `.3MF`, `.MJCF` |
| 3 | **`rover_4wd`** | Rovers 4WD/Mecanum + preset **`urc_mars_6wd`**: chasis modular atornillado `460 mm` (`2×230 mm` cama `256 mm`), 6 ruedas reales Rocker-Bogie `Ø100×42 mm`, `12 N·m` (`35°` arena `SF 2.14`, `Tip-Over SF 2.16`). | `.STEP`, `.3MF`, `.URDF`, `.MJCF`, BOM |
| 4 | **`camera_gimbal`** | Gimbals estabilizados 2–3 ejes con equilibrado automático de centro de masa (CoM) para MSLA/FDM. | `.STEP`, `.3MF`, `.URDF`, `.MJCF` |
| 5 | **`vtol_tiltrotor`** | Ala lofted **`NACA 4412` hueca** (`-43.2 %` masa) + canal **`Ø8.22 mm`** para larguero de carbono + 6 segmentos imprimibles (`0 %` voladizos) + winglets + ojiva + cola en V lofted **`NACA 0009`**. Verificada `+4G` y `*BUCKLE` en **CalculiX 2.22**. | `.STEP`, `.3MF` (`6×` ala), `.DXF`, `.URDF`, `.MJCF` |
| 6 | **`hexacopter_x8`** | Coaxial X8 Cinelifter (`8×` rotores `6.2" 4p`, `2.0 kg` payload, redundancia `N-1/N-2`: `0.0 °/s` yaw y aterrizaje `1.2 m/s` en fallo de motor en MuJoCo 4.0). | `.STEP`, `.3MF`, `.URDF`, `.MJCF` |
| 7 | **`quadruped_qdd`** | Torso modular 2 piezas `360 mm` (`2×180 mm` cama `256 mm`), tibias `I-Beam XY 28×16 mm`, `12×` QDD `12:1` (`31.24 N·m`). Vence en MuJoCo 4.0: caída `0.6 m` (`9.03 G`, `0 %` sat), empuje `30 N`, escalón `12 cm` (`23.4°`). | `.STEP`, `.3MF`, `.URDF`, `.MJCF` |
| 8 | **`underwater_rov`** | Casco vertical anillado con chaflanes internos 45° (`CalculiX 2.22`: `14.71 MPa` compresión pura a `200 m`, `SF_z = 2.45`, `*BUCKLE = 1,167.6 m`) + placa térmica 3D **Al6061-T6** (`LiPo 40.9 °C` @ 45 min) + `6×` propulsores `3.5"` (`75.7 %` reserva a `2.5 kt`). | `.STEP`, `.3MF`, `.DXF`, `.URDF`, `.MJCF` |
| 9 | **`actuator_qdd`** *(v23)* | Actuador Planetario QDD imprimible/híbrido (`9:1` `21.5 N·m` y `12:1 Heavy-Duty` `31.24 N·m`, `FS Lewis 2.09×`, carcasa aleteada + 3 satélites en `.3MF` + rodamientos `6704/6805`). | `.STEP`, `.3MF` (`3×` satélites), `.DXF`, `.URDF`, `.MJCF` |
| 10 | **`robotic_gripper`** *(v23)* | Efector final con brida **ISO 9409-1-50-4-M6**: garra paralela servo `25 kg` (`34.3 N`, `85 mm`) y garra flexible monobloque `compliant` (`19.9 N`, `FS 25.76×`). | `.STEP`, `.3MF` (`2×` dedos), `.DXF`, `.URDF`, `.MJCF` |

---

## Validación Externa Independiente (Solvers Reales Sin Sesgo)

RoboForge somete sus diseños a **10 herramientas externas independientes** (`CalculiX 2.22`, `Gmsh 4.15`, `NeuralFoil 0.3.3`, `AeroSandbox VLM 3D`, `MuJoCo 4.0`, `FreeCAD 1.1`, `OpenSCAD`, `OrcaSlicer 2.5`, `Arduino CLI` y base de túnel de viento `UIUC`):

| Benchmark / Competencia Externa | Solver Independiente | Resultado Verificado (`v24.0`) |
| :--- | :--- | :--- |
| **Validación BEMT vs Polares Viscosas y Túnel UIUC** | `NeuralFoil 0.3.3` + UIUC Wind-Tunnel | **`CT MAE 5.83 %` · `CP MAE 9.11 %` · UIUC `η MAE 10.94 %`** (`NSGA-II` en `1.95 s`) |
| **FEA 3D Volumétrico + Pandeo `*BUCKLE` + Modal `*FREQUENCY`** | `Gmsh 4.15` + **`CalculiX 2.22 (ccx.exe)`** | FPV 5" (`4×35 g` motores): **`f1 = 297.85 Hz`**, `SF_xy = 13.03`; ROV `200 m`: **`14.71 MPa`**, **`SF_z = 2.45`**, **`λ_cr = 5.87` (`1,168 m`)**; Ala Hueca VTOL `+4G`: **PASS + `.glb` mapa 3D** |
| **Bucle Cerrado `SIMP 3D → CalculiX 2.22`** | `SIMP Hex8 + Langelaar 45°` + `CalculiX 2.22` | Auto-refuerzo de espesor y fracción de volumen hasta converger `SF_xy >= objetivo` con mapa 3D `.glb` |
| **Duelo 1: Cuadrúpedo QDD vs `ODRI Solo12`** | `MuJoCo 4.0.1` (`0.6 m` drop, `30 N`, `12 cm` step) | **PASS** (`9.03 G` drop, `0 %` sat, `leg SF 14.44`, recuperación `15.4°`, escalón `23.4°`) |
| **Duelo 2: FPV 5" + SUAS 7" + X8 vs `TBS Source One V5` + SUAS** | `MuJoCo 4.0.1` + Térmica ESC + H-force | **PASS** (`f1 = 137.5 Hz`, `25 kt` tilt `30.8°`, `22.1 min`, ESC `62.3 °C`, X8 `0 °/s` yaw motor-out) |
| **Duelo 3: ROV Submarino vs `BlueROV2 Heavy` + RoboSub** | Hidrodinámica + Soak Térmico 45 min + CalculiX | **PASS** (`75.7 %` reserva `2.5 kt`, flotabilidad `+2.02 %`, `200 m SF 2.12`, LiPo `40.9 °C`) |
| **Duelo 4: Rover 6WD + Brazo vs `NASA JPL OSR` + Mars URC** | Terramecánica arena `35°` + Volcamiento | **PASS** (`35°` arena `SF 2.14`, roca `1.5×R` `SF 1.87`, muñeca `20:1` `9.35 N·m`, `Tip-Over SF 2.16`) |

---

## Instalación y Uso Rápido

### Opción 1 — App Portable Windows (1 Clic, Sin Instalar Python)
Descarga **`RoboForgeStudio_v24.0_Windows_Portable.zip`** desde [GitHub Releases](https://github.com/AlejandroUser/roboforge-studio/releases), descomprime y ejecuta `RoboForgeStudio.exe`.

Para compilarlo tú mismo desde código fuente:
```powershell
.\desktop\build_windows_exe.ps1
```

### Opción 2 — Docker (Local o HuggingFace Spaces)
```bash
docker build -t roboforge .
docker run -p 7860:7860 roboforge
```
Abre `http://127.0.0.1:7860`.

### Opción 3 — Desarrollo Local (Backend FastAPI + Frontend React/R3F)
```powershell
python -m venv .venv
.\.venv\Scripts\pip install -r backend\requirements.txt
cd frontend-react; npm install; npm run build; cd ..
.\.venv\Scripts\uvicorn app.main:app --app-dir backend --host 127.0.0.1 --port 8000
```
Abre `http://127.0.0.1:8000`.

### Opción 4 — CLI Oficial (`roboforge-cli` para Automatización y CI)
```powershell
# Listar las 10 familias certificadas
python -m backend.cli list-families

# Generar Actuador QDD 12:1 completo (STEP, STL, 3MF, URDF, MJCF, ENGINEERING_REPORT.md)
python -m backend.cli generate actuator_qdd --preset qdd_heavy_12to1 --material pa12_cf

# Diseñar desde lenguaje natural (100% offline)
python -m backend.cli mission "Garra robótica flexible monobloque en PETG-CF"

# Correr auditoría aerodinámica o duelos MuJoCo en terminal
python -m backend.cli audit-external --suite aero
python -m backend.cli audit-external --suite duels
```

---

## Pruebas Automatizadas (`pytest`)
```powershell
.\.venv\Scripts\pytest backend/tests/test_v18_mission_designer.py `
  backend/tests/test_v19_design_and_generation_quality.py `
  backend/tests/test_v20_external_destruction_benchmarks.py `
  backend/tests/test_v22_calculix_heatmap_and_dossier.py `
  backend/tests/test_v23_urdf_mjcf_slicer_and_families.py `
  backend/tests/test_v24_multiturn_simp_calculix_and_cli.py -v
```

---

## Licencia
MIT — Consulta [LICENSE](LICENSE) y el [ROADMAP.md](ROADMAP.md) para el historial completo y próximas metas (`v25.0`).
