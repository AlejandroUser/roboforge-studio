import type {
  ArmAssemblyResponse,
  ArmDatabaseResponse,
  ArmIkRequest,
  ArmIkResponse,
  BlueprintAnalysisResponse,
  CaliperCalibrateRequest,
  CaliperCalibrateResponse,
  CopilotResponse,
  FEAResult,
  GenerateResponse,
  GyroidResult,
  HardwarePortInfo,
  HardwarePoseRequest,
  HardwarePoseResponse,
  MechatronicsCatalog,
  ModularArmRequest,
  ModularArmResponse,
  ProjectFamilyInfo,
  ProjectGenerateRequest,
  ProjectGenerateResponse,
  PropellerEvolveRequest,
  PropellerEvolveResponse,
  Simp3DLinkRequest,
  Simp3DLinkResponse,
} from "./types";

async function reqJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await fetch(url, {
    headers: { "Content-Type": "application/json", ...(init?.headers || {}) },
    ...init,
  });
  if (!res.ok) {
    let msg = `HTTP ${res.status}`;
    try {
      const data = await res.json();
      msg = data.detail || msg;
    } catch {
      /* ignore */
    }
    throw new Error(msg);
  }
  return res.json();
}

export type {
  WorkcellDomain,
  WorkcellDomainInfo,
  WorkcellObstacle,
  WorkcellObstacleKind,
  WorkcellPerArmMetric,
  WorkcellPlanner,
  WorkcellPlannerMetrics,
  WorkcellResult,
  WorkcellSimResult,
  WorkcellThermal600s,
  WorkcellThermalStatus,
  WorkcellTrajectoryProfile,
} from "./components/WorkcellStudioPanel";
export type { WorkcellFrame } from "./components/WorkcellViewport";
import type { WorkcellObstacle, WorkcellPlanner, WorkcellTrajectoryProfile } from "./types";

export interface WorkcellSimulatePayload {
  domain_id: string;
  n_arms: number;
  mode: string;
  payload_kg?: number;
  base_spacing_m?: number;
  cycle_time_s?: number;
  link_style?: string;
  trajectory_profile?: WorkcellTrajectoryProfile;
  obstacles?: WorkcellObstacle[];
  planner?: WorkcellPlanner;
}

export async function exportWorkcellRos2Zip(payload: WorkcellSimulatePayload): Promise<Blob> {
  const res = await fetch("/api/workcell/export-ros2", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) {
    let msg = `HTTP ${res.status}`;
    try {
      const data = await res.json();
      msg = data.detail || msg;
    } catch {
      /* ignore */
    }
    throw new Error(msg);
  }
  return res.blob();
}

export const api = {
  health: () => reqJson<{ status: string }>("/api/health"),
  materials: () => reqJson<Record<string, any>>("/api/materials"),
  printers: () => reqJson<Record<string, any>>("/api/printers"),
  linkPresets: () => reqJson<Record<string, any>>("/api/presets"),
  mountPresets: () => reqJson<Record<string, any>>("/api/mounts/presets"),
  gearPresets: () => reqJson<Record<string, any>>("/api/gears/presets"),
  armPresets: () => reqJson<Record<string, any>>("/api/arm/presets"),

  generateLinks: (body: any) =>
    reqJson<GenerateResponse>("/api/generate", { method: "POST", body: JSON.stringify(body) }),
  generateMounts: (body: any) =>
    reqJson<GenerateResponse>("/api/mounts/generate", { method: "POST", body: JSON.stringify(body) }),
  generateGears: (body: any) =>
    reqJson<GenerateResponse>("/api/gears/generate", { method: "POST", body: JSON.stringify(body) }),
  generateArm: (body: any) =>
    reqJson<ArmAssemblyResponse>("/api/arm/generate", { method: "POST", body: JSON.stringify(body) }),
  autoMatchArm: (body: ModularArmRequest) =>
    reqJson<ModularArmResponse>("/api/arm/auto-match", { method: "POST", body: JSON.stringify(body) }),
  assembleModularArm: (body: ModularArmRequest) =>
    reqJson<ModularArmResponse>("/api/arm/assemble", { method: "POST", body: JSON.stringify(body) }),
  getMechatronicsCatalog: () =>
    reqJson<MechatronicsCatalog>("/api/mechatronics/catalog"),
  getArmDatabase: () =>
    reqJson<ArmDatabaseResponse>("/api/arm/database"),
  exportFirmwareIno: async (body: {
    arm_name: string;
    poses: Array<{
      j0_base: number;
      j1_shoulder: number;
      j2_elbow: number;
      j3_wrist: number;
      gripper_pct: number;
    }>;
    speed_ms?: number;
  }): Promise<string> => {
    const res = await fetch("/api/arm/firmware-ino", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.text();
  },

  downloadEsp32FirmwareIno: async (body: {
    arm_name: string;
    poses: Array<{
      j0_base: number;
      j1_shoulder: number;
      j2_elbow: number;
      j3_wrist: number;
      gripper_pct: number;
    }>;
    speed_ms?: number;
  }): Promise<string> => {
    const res = await fetch("/api/arm/firmware-esp32-ino", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.text();
  },

  runFea: (family: "links" | "mounts" | "gears", body: any) => {
    const endpoint =
      family === "mounts" ? "/api/mounts/fea" : family === "gears" ? "/api/gears/fea" : "/api/fea";
    return reqJson<FEAResult>(endpoint, { method: "POST", body: JSON.stringify(body) });
  },

  generateGyroid: (body: any) =>
    reqJson<GyroidResult>("/api/sdf/gyroid", { method: "POST", body: JSON.stringify(body) }),

  copilotOptimize: (body: any) =>
    reqJson<CopilotResponse>("/api/copilot/optimize", { method: "POST", body: JSON.stringify(body) }),

  analyzeBlueprint: async (file: File, prompt: string, verifyWithFea: boolean): Promise<BlueprintAnalysisResponse> => {
    const fd = new FormData();
    fd.append("file", file);
    fd.append("prompt", prompt);
    fd.append("verify_with_fea", String(verifyWithFea));
    const res = await fetch("/api/copilot/blueprint", { method: "POST", body: fd });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json();
  },

  analyzeStep: async (file: File): Promise<any> => {
    const fd = new FormData();
    fd.append("file", file);
    const res = await fetch("/api/analyze-step", { method: "POST", body: fd });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json();
  },

  // v8.0: IK 3D, Calibración Pie de Rey y Puente USB Serial
  solveArmIk: (body: ArmIkRequest) =>
    reqJson<ArmIkResponse>("/api/arm/ik", { method: "POST", body: JSON.stringify(body) }),

  calibrateCaliper: (body: CaliperCalibrateRequest) =>
    reqJson<CaliperCalibrateResponse>("/api/print/calibrate", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  getHardwarePorts: () =>
    reqJson<{ ports: HardwarePortInfo[] } | HardwarePortInfo[]>("/api/hardware/ports"),

  sendHardwarePose: (body: HardwarePoseRequest) =>
    reqJson<HardwarePoseResponse>("/api/hardware/send-pose", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  // v9.0: Multi-Proyecto (Drones FPV, Rovers 4WD, Gimbals 2-3 Ejes)
  getProjectFamilies: () =>
    reqJson<{ families: ProjectFamilyInfo[] }>("/api/projects/families"),

  generateProject: (familyId: string, body: ProjectGenerateRequest) =>
    reqJson<ProjectGenerateResponse>(`/api/projects/${familyId}/generate`, {
      method: "POST",
      body: JSON.stringify(body),
    }),

  // v13.0: Diseño Generativo por Física (NSGA-II Hélices + SIMP 3D Orgánico)
  evolvePropeller: (body: PropellerEvolveRequest) =>
    reqJson<PropellerEvolveResponse>("/api/projects/propeller/evolve", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  generateSimp3DLink: (body: Simp3DLinkRequest) =>
    reqJson<Simp3DLinkResponse>("/api/projects/generative/simp3d-link", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  importAirfoilDat: (airfoil_id: string, dat_text: string) =>
    reqJson<{
      id: string;
      name: string;
      thickness_pct: number;
      camber_pct: number;
      cl0: number;
      points: number;
    }>("/api/projects/propeller/import-dat", {
      method: "POST",
      body: JSON.stringify({ airfoil_id, dat_text }),
    }),

  generateOrganicStudio: (body: import("./types").OrganicStudioRequest) =>
    reqJson<import("./types").OrganicStudioResponse>("/api/projects/organic-studio/generate", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  runAdversarialLab: (body: import("./types").AdversarialLabRequest) =>
    reqJson<import("./types").AdversarialLabResponse>("/api/projects/adversarial-lab/run", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  solveMissionDesigner: (body: { prompt: string; printer_id?: string; previous_design?: any }) =>
    reqJson<import("./types").MissionDesignerResponse>("/api/projects/mission-designer/solve", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  runExternalAudit: (include_calculix = false) =>
    reqJson<{
      calculix_available: boolean;
      calculix_binary: string | null;
      aero_summary: {
        nf_bemt_ct_mae_pct: number;
        nf_bemt_cp_mae_pct: number;
        uiuc_cp_mae_pct: number;
        uiuc_eta_mae_pct: number;
      };
      calculix_summary: {
        fpv_f1_loaded_hz?: number;
        fpv_sf_xy?: number;
        rov_peak_vm_mpa?: number;
        rov_sf_z?: number;
        rov_buckle_lambda?: number;
      } | null;
    }>("/api/projects/external-audit/run", {
      method: "POST",
      body: JSON.stringify({ include_calculix }),
    }),

  runCalculixFeaHeatmap: (case_id: string, material_id = "pa12_cf") =>
    reqJson<{
      case_id: string;
      label: string;
      material_id: string;
      design_hash: string;
      load_case: string;
      solver: string;
      glb_url: string;
      success: boolean;
      n_nodes: number;
      n_elements: number;
      solve_time_s: number;
      peak_von_mises_mpa: number;
      p99_von_mises_mpa: number;
      max_disp_mm: number;
      sf_xy: number;
      sf_z: number;
      buckle_lambda_cr: number | null;
      f1_hz: number | null;
      cache_hit?: boolean;
    }>("/api/projects/calculix-fea/run", {
      method: "POST",
      body: JSON.stringify({ case_id, material_id }),
    }),

  runOpenSourceDuels: () =>
    reqJson<{
      duels_passed: number;
      duels_total: number;
      total_failures: number;
      cards: Array<{ id: string; title: string; passed: boolean; failure_count: number; headline: string }>;
    }>("/api/projects/open-source-duels/run", {
      method: "POST",
    }),

  runSlicerEstimate: (design_hash: string, material_id = "pa12_cf") =>
    reqJson<{
      design_hash: string;
      parts_counted: number;
      primary_stl: string;
      orcaslicer_available: boolean;
      orcaslicer_pass: boolean;
      overhang_pct: number;
      est_filament_g: number;
      est_print_time_min: number;
      est_filament_cost_usd: number;
      notes: string[];
    }>("/api/projects/slicer-estimate/run", {
      method: "POST",
      body: JSON.stringify({ design_hash, material_id }),
    }),

  getWorkcellDomains: () =>
    reqJson<{ domains: import("./components/WorkcellStudioPanel").WorkcellDomainInfo[] }>("/api/workcell/domains"),

  simulateWorkcell: (body: WorkcellSimulatePayload) =>
    reqJson<import("./components/WorkcellStudioPanel").WorkcellSimResult>("/api/workcell/simulate", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  optimizeWorkcell: (body: WorkcellSimulatePayload) =>
    reqJson<{
      before: import("./components/WorkcellStudioPanel").WorkcellSimResult;
      after: import("./components/WorkcellStudioPanel").WorkcellSimResult;
      improvements: { throughput_gain_pct: number; clearance_gain_mm: number; energy_change_pct: number };
      optimized_params: Record<string, any>;
      mjcf_url?: string | null;
      arm_mesh_url?: string | null;
    }>("/api/workcell/optimize", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  exportWorkcellRos2Zip,
};
