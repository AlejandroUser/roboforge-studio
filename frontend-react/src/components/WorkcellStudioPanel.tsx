import React, { useEffect, useState } from "react";
import { api } from "../api";
import { ClearanceTimelineChart, ThermalOdeChart } from "./TelemetryCharts";
import type {
  WorkcellObstacle,
  WorkcellObstacleKind,
  WorkcellPerArmMetric,
  WorkcellPlanner,
  WorkcellPlannerMetrics,
  WorkcellSimResult,
  WorkcellThermal600s,
  WorkcellThermalStatus,
  WorkcellTrajectoryProfile,
} from "../types";

export type {
  WorkcellObstacle,
  WorkcellObstacleKind,
  WorkcellPerArmMetric,
  WorkcellPlanner,
  WorkcellPlannerMetrics,
  WorkcellSimResult,
  WorkcellThermal600s,
  WorkcellThermalStatus,
  WorkcellTrajectoryProfile,
};

export interface WorkcellDomainInfo {
  id: string;
  name: string;
  subtitle: string;
  icon: string;
  default_n_arms: number;
  default_payload_kg: number;
  payload_kg?: number;
  default_spacing_m: number;
  default_cycle_s: number;
  min_clearance_mm: number;
  iso15066_required: boolean;
  is_oem_plant?: boolean;
  oem_robot?: string;
  oem_target_pph?: string;
  oem_safety_std?: string;
  oem_bottleneck?: string;
  link_style?: string;
}

export type WorkcellDomain = WorkcellDomainInfo;

export type WorkcellResult = WorkcellSimResult;

export interface DesignArmFromWorkcellPayload {
  L1_mm: number;
  L2_mm: number;
  L3_mm: number;
  payload_kg: number;
  link_style: string;
  peak_torque_nm: number;
  thermal_duty_pct?: number;
  domain_name: string;
  scaledNote?: string;
}

const ICON_MAP: Record<string, string> = {
  factory: "🏭",
  cpu: "⚡",
  boxes: "📦",
  flame: "🔥",
  flask: "🧪",
  satellite: "🛰️",
  orbit: "🛰️",
};

function formatDomainIcon(icon: string): string {
  if (!icon) return "🤖";
  return ICON_MAP[icon.toLowerCase()] ?? icon;
}

const VALID_LINK_STYLES = new Set([
  "hollow_cobot",
  "organic_ibeam",
  "rounded_truss",
  "tapered_solid",
  "cnc_industrial",
]);

const FALLBACK_DOMAINS: WorkcellDomainInfo[] = [
  {
    id: "plant_biw_fanuc_r2000",
    name: "Automotriz BIW — FANUC R-2000iC/210F",
    subtitle: "Soldadura por puntos en carrocería BIW (4 robots coordinados)",
    icon: "🏭",
    is_oem_plant: true,
    oem_robot: "FANUC R-2000iC/210F",
    oem_target_pph: "45–60 JPH",
    oem_safety_std: "ISO 10218-1/2 + DCS",
    link_style: "tapered_solid",
    default_n_arms: 4,
    default_payload_kg: 120.0,
    payload_kg: 120.0,
    default_spacing_m: 2.6,
    default_cycle_s: 3.2,
    min_clearance_mm: 120,
    iso15066_required: false,
  },
  {
    id: "plant_smt_abb_irb1200",
    name: "Electrónica SMT — ABB IRB 1200-5/0.9",
    subtitle: "Ensamble SMT de alta cadencia + ESD",
    icon: "⚡",
    is_oem_plant: true,
    oem_robot: "ABB IRB 1200-5/0.9",
    oem_target_pph: "600–1,200 PPH",
    oem_safety_std: "ISO 10218-1/2 + ESD",
    link_style: "organic_ibeam",
    default_n_arms: 3,
    default_payload_kg: 2.0,
    payload_kg: 2.0,
    default_spacing_m: 0.95,
    default_cycle_s: 3.2,
    min_clearance_mm: 60,
    iso15066_required: false,
  },
  {
    id: "plant_pallet_kuka_kr210",
    name: "Paletizado Pesado — KUKA KR 210 R2700-2",
    subtitle: "Paletizado 2.7 m alcance + SafeOperation",
    icon: "📦",
    is_oem_plant: true,
    oem_robot: "KUKA KR 210 R2700-2",
    oem_target_pph: "720–900 CPH",
    oem_safety_std: "ISO 10218-1/2 + SafeOperation",
    link_style: "tapered_solid",
    default_n_arms: 2,
    default_payload_kg: 40.0,
    payload_kg: 40.0,
    default_spacing_m: 3.1,
    default_cycle_s: 4.5,
    min_clearance_mm: 150,
    iso15066_required: false,
  },
  {
    id: "plant_pharma_ur5e",
    name: "Farmacéutica Cobot — UR5e (ISO/TS 15066)",
    subtitle: "Línea aséptica ISO Class 5 colaborativa",
    icon: "🧪",
    is_oem_plant: true,
    oem_robot: "Universal Robots UR5e",
    oem_target_pph: "1,440–3,000 PPH",
    oem_safety_std: "ISO/TS 15066 + ISO Class 5",
    link_style: "hollow_cobot",
    default_n_arms: 3,
    default_payload_kg: 1.5,
    payload_kg: 1.5,
    default_spacing_m: 1.05,
    default_cycle_s: 4.8,
    min_clearance_mm: 80,
    iso15066_required: true,
  },
  { id: "pick_and_place", name: "Pick-and-Place / Electrónica", subtitle: "Alta velocidad · Banda sincronizada", icon: "⚡", default_n_arms: 3, default_payload_kg: 0.8, payload_kg: 0.8, default_spacing_m: 0.48, default_cycle_s: 2.4, min_clearance_mm: 40, iso15066_required: false },
  { id: "palletizing", name: "Paletizado / Logística", subtitle: "Carga pesada 12 kg · Zona compartida", icon: "📦", default_n_arms: 3, default_payload_kg: 12.0, payload_kg: 12.0, default_spacing_m: 0.86, default_cycle_s: 3.4, min_clearance_mm: 80, iso15066_required: false },
  { id: "welding", name: "Soldadura / Sellado Sincronizado", subtitle: "Velocidad TCP constante ±2%", icon: "🔥", default_n_arms: 3, default_payload_kg: 3.5, payload_kg: 3.5, default_spacing_m: 0.78, default_cycle_s: 3.4, min_clearance_mm: 50, iso15066_required: false },
  { id: "lab_medical", name: "Laboratorio / Médico (Cobot)", subtitle: "Mínimo jerk · ISO/TS 15066", icon: "🧪", default_n_arms: 2, default_payload_kg: 0.5, payload_kg: 0.5, default_spacing_m: 0.56, default_cycle_s: 3.6, min_clearance_mm: 50, iso15066_required: true },
  { id: "heavy_industrial", name: "Industrial Pesado / CNC", subtitle: "20 kg · Machine Tending", icon: "🏭", default_n_arms: 3, default_payload_kg: 20.0, payload_kg: 20.0, default_spacing_m: 0.98, default_cycle_s: 3.8, min_clearance_mm: 90, iso15066_required: false },
  { id: "harsh_env", name: "Submarino / 0-G Espacial", subtitle: "Cero gravedad / Arrastre hidro", icon: "🛰️", default_n_arms: 2, default_payload_kg: 5.0, payload_kg: 5.0, default_spacing_m: 0.76, default_cycle_s: 3.5, min_clearance_mm: 60, iso15066_required: false },
];

const OBSTACLE_KIND_ICON: Record<WorkcellObstacleKind, string> = {
  pillar: "🟡",
  safety_fence: "🚧",
  pallet: "📦",
  box: "🧱",
  cylinder: "🛢️",
};

export interface WorkcellSidebarProps {
  onResult: (res: WorkcellSimResult) => void;
  playing: boolean;
  speed: number;
  onTogglePlay: () => void;
  onSpeedChange: (s: number) => void;
  onStatus?: (msg: string) => void;
  obstacles?: WorkcellObstacle[];
  onObstaclesChange?: (obs: WorkcellObstacle[]) => void;
  selectedObstacleId?: string | null;
  onSelectObstacle?: (id: string | null) => void;
  planner?: WorkcellPlanner;
  onPlannerChange?: (p: WorkcellPlanner) => void;
}

export const WorkcellSidebar: React.FC<WorkcellSidebarProps> = ({
  onResult,
  playing,
  speed,
  onTogglePlay,
  onSpeedChange,
  onStatus,
  obstacles,
  onObstaclesChange,
  selectedObstacleId,
  onSelectObstacle,
  planner,
  onPlannerChange,
}) => {
  const [domains, setDomains] = useState<WorkcellDomainInfo[]>(FALLBACK_DOMAINS);
  const [domainId, setDomainId] = useState("pick_and_place");
  const [nArms, setNArms] = useState(3);
  const [payloadKg, setPayloadKg] = useState(0.8);
  const [spacingM, setSpacingM] = useState(0.56);
  const [cycleS, setCycleS] = useState(2.6);
  const [linkStyle, setLinkStyle] = useState<string>("auto");
  const [trajectoryProfile, setTrajectoryProfile] = useState<WorkcellTrajectoryProfile>("min_jerk");
  const [internalObstacles, setInternalObstacles] = useState<WorkcellObstacle[]>([]);
  const [internalSelectedObstacleId, setInternalSelectedObstacleId] = useState<string | null>(null);
  const [internalPlanner, setInternalPlanner] = useState<WorkcellPlanner>("direct");
  const [busy, setBusy] = useState<string | null>(null);

  const activeObstacles = obstacles ?? internalObstacles;
  const setObstacles = onObstaclesChange ?? setInternalObstacles;
  const activeSelectedObstacleId = selectedObstacleId === undefined ? internalSelectedObstacleId : selectedObstacleId;
  const setSelectedObstacleId = onSelectObstacle ?? setInternalSelectedObstacleId;
  const activePlanner = planner ?? internalPlanner;
  const setPlanner = onPlannerChange ?? setInternalPlanner;

  useEffect(() => {
    void api
      .getWorkcellDomains()
      .then((res) => {
        if (res?.domains?.length) setDomains(res.domains);
      })
      .catch(() => {});
  }, []);

  const oemDomains = domains.filter((d) => Boolean(d.is_oem_plant));
  const genericDomains = domains.filter((d) => !d.is_oem_plant);
  const activeDomain = domains.find((d) => d.id === domainId);
  const isOemSelected = Boolean(activeDomain?.is_oem_plant);

  const maxPayloadKg = Math.max(30, isOemSelected ? 210 : 30, Math.ceil(payloadKg));
  const payloadStep = maxPayloadKg > 50 ? 1.0 : 0.2;
  const maxSpacingM = Math.max(1.25, isOemSelected ? 4.0 : 1.25, Number((spacingM + 0.2).toFixed(2)));
  const spacingStep = maxSpacingM > 2.0 ? 0.05 : 0.02;
  const maxCycleS = Math.max(5.0, isOemSelected ? 8.0 : 5.0, Number((cycleS + 0.5).toFixed(1)));

  const selectDomain = (d: WorkcellDomainInfo) => {
    setDomainId(d.id);
    setNArms(d.default_n_arms ?? 3);
    setPayloadKg(d.default_payload_kg ?? d.payload_kg ?? 1.0);
    setSpacingM(d.default_spacing_m ?? 0.56);
    setCycleS(d.default_cycle_s ?? 2.6);
    setLinkStyle(d.link_style && VALID_LINK_STYLES.has(d.link_style) ? d.link_style : "auto");
  };

  const arm0BaseX = nArms === 1 ? 0 : Number((-((nArms - 1) * spacingM) / 2).toFixed(2));

  const addDemoBlockingPillar = () => {
    const demoPillar: WorkcellObstacle = {
      id: "demo_pillar",
      kind: "pillar",
      label: "Pilar Bloqueando",
      pos: [0.0, 0.34, 0.47],
      size: [0.065, 0.065, 0.16],
      color: "#facc15",
    };
    const next = [...activeObstacles.filter((o) => o.id !== "demo_pillar"), demoPillar];
    setObstacles(next);
    setSelectedObstacleId(demoPillar.id);
    onStatus?.(
      `🚧 Pilar bloqueando colocado en (${demoPillar.pos[0].toFixed(2)}, ${demoPillar.pos[1].toFixed(2)}, ${demoPillar.pos[2].toFixed(2)}) m.`
    );
  };

  const addObstaclePreset = (kind: "pillar" | "safety_fence" | "pallet") => {
    const count = activeObstacles.length;
    const offsetX = Number((arm0BaseX + (count % 3) * 0.28).toFixed(2));
    const id = `obs_${kind}_${Date.now().toString(36).slice(-4)}_${count + 1}`;
    let obs: WorkcellObstacle;
    if (kind === "pillar") {
      obs = {
        id,
        kind: "pillar",
        label: `Pilar #${count + 1}`,
        pos: [offsetX, 0.24, 0.45],
        size: [0.1, 0.1, 0.9],
        color: "#facc15",
      };
    } else if (kind === "safety_fence") {
      obs = {
        id,
        kind: "safety_fence",
        label: `Valla #${count + 1}`,
        pos: [offsetX, 0.48, 0.48],
        size: [0.65, 0.05, 0.96],
        color: "#ef4444",
      };
    } else {
      obs = {
        id,
        kind: "pallet",
        label: `Palet #${count + 1}`,
        pos: [offsetX, -0.32, 0.08],
        size: [0.44, 0.34, 0.16],
        color: "#d97706",
      };
    }
    setObstacles([...activeObstacles, obs]);
    setSelectedObstacleId(obs.id);
  };

  const removeObstacle = (id: string) => {
    setObstacles(activeObstacles.filter((o) => o.id !== id));
    if (activeSelectedObstacleId === id) {
      setSelectedObstacleId(null);
    }
  };

  const updateSelectedObstacleAxis = (axisIdx: 0 | 1 | 2, val: number) => {
    if (!activeSelectedObstacleId) return;
    setObstacles(
      activeObstacles.map((o) => {
        if (o.id !== activeSelectedObstacleId) return o;
        const nextPos: [number, number, number] = [...o.pos];
        nextPos[axisIdx] = Number(val.toFixed(2));
        return { ...o, pos: nextPos };
      })
    );
  };

  const selectedObstacle = activeObstacles.find((o) => o.id === activeSelectedObstacleId) ?? null;

  const runSim = async () => {
    setBusy("sim");
    onStatus?.(
      `Simulando célula ${nArms === 1 ? "Solitario (1 brazo)" : `Cadena (${nArms} brazos)`} (${activePlanner === "rrt_star" ? "RRT*" : "Directo"}) en MuJoCo 4.0...`
    );
    try {
      const res = await api.simulateWorkcell({
        domain_id: domainId,
        n_arms: nArms,
        mode: nArms === 1 ? "solo" : "chain_sequential",
        payload_kg: payloadKg,
        base_spacing_m: spacingM,
        cycle_time_s: cycleS,
        link_style: linkStyle,
        trajectory_profile: trajectoryProfile,
        obstacles: activeObstacles,
        planner: activePlanner,
      });
      onResult(res);
      onStatus?.(
        `MuJoCo 4.0 listo (${res.sim_elapsed_ms} ms): ${res.parts_per_hour} pzs/hr · d_min ${res.min_interarm_dist_mm} mm · FS ${res.torque_sf}×.`
      );
    } catch (err) {
      onStatus?.(`Error en simulación de célula: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setBusy(null);
    }
  };

  const runOpt = async () => {
    setBusy("opt");
    onStatus?.(`Optimizando layout (x,y) + desfases + ciclo en MuJoCo 4.0 (${nArms} brazos)...`);
    try {
      const res = await api.optimizeWorkcell({
        domain_id: domainId,
        n_arms: nArms,
        mode: nArms === 1 ? "solo" : "chain_sequential",
        payload_kg: payloadKg,
        base_spacing_m: spacingM,
        cycle_time_s: cycleS,
        link_style: linkStyle,
        trajectory_profile: trajectoryProfile,
        obstacles: activeObstacles,
        planner: activePlanner,
      });
      const merged: WorkcellSimResult = {
        ...res.after,
        improvements: res.improvements,
        mjcf_url: res.mjcf_url || res.after.mjcf_url,
        arm_mesh_url: res.arm_mesh_url || res.after.arm_mesh_url,
      };
      onResult(merged);
      setSpacingM(Number(res.optimized_params?.base_spacing_m ?? spacingM));
      setCycleS(Number(res.optimized_params?.cycle_time_s ?? cycleS));
      onStatus?.(
        `Optimización lista: ${merged.parts_per_hour} pzs/hr (${res.improvements.throughput_gain_pct >= 0 ? "+" : ""}${res.improvements.throughput_gain_pct}%) · d_min ${merged.min_interarm_dist_mm} mm.`
      );
    } catch (err) {
      onStatus?.(`Error optimizando célula: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setBusy(null);
    }
  };

  return (
    <div className="section-card">
      <div className="section-title">
        <span>🏭 Célula / Cadena de Brazos</span>
        <span className="badge-tag">v30.0</span>
      </div>

      <div className="field-row">
        <div className="field-head"><span>Modalidad</span><span>{nArms === 1 ? "Solitario (1)" : `Cadena (${nArms} brazos)`}</span></div>
        <div style={{ display: "grid", gridTemplateColumns: "repeat(4, 1fr)", gap: 4 }}>
          {[1, 2, 3, 4].map((n) => (
            <button
              key={n}
              type="button"
              className={`btn-tool ${nArms === n ? "active" : ""}`}
              style={{ padding: "6px 4px", fontSize: 11, fontWeight: 700 }}
              onClick={() => setNArms(n)}
            >
              {n === 1 ? "1 Solo" : `${n} Cad.`}
            </button>
          ))}
        </div>
      </div>

      {oemDomains.length > 0 && (
        <div style={{ marginBottom: 10 }}>
          <div className="field-head" style={{ marginBottom: 4 }}>
            <span style={{ color: "#facc15", fontWeight: 700 }}>🏭 Plantas Industriales Reales (OEM)</span>
          </div>
          <div style={{ display: "grid", gridTemplateColumns: "1fr", gap: 4 }}>
            {oemDomains.map((d) => (
              <button
                key={d.id}
                type="button"
                className={`btn-tool ${domainId === d.id ? "active" : ""}`}
                style={{
                  padding: "6px 8px",
                  textAlign: "left",
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  borderColor: domainId === d.id ? "rgba(250, 204, 21, 0.65)" : undefined,
                }}
                onClick={() => selectDomain(d)}
                title={d.oem_bottleneck || d.subtitle}
              >
                <strong style={{ fontSize: 11 }}>
                  {formatDomainIcon(d.icon)} {d.name}
                </strong>
                {(d.oem_target_pph || d.oem_safety_std) && (
                  <small style={{ fontSize: 9.5, opacity: 0.78 }}>
                    {[d.oem_target_pph, d.oem_safety_std].filter(Boolean).join(" · ")}
                  </small>
                )}
              </button>
            ))}
          </div>
        </div>
      )}

      <div style={{ marginBottom: 10 }}>
        <div className="field-head" style={{ marginBottom: 4 }}>
          <span>Dominios Genéricos</span>
        </div>
        <div style={{ display: "grid", gridTemplateColumns: "1fr", gap: 4 }}>
          {genericDomains.map((d) => (
            <button
              key={d.id}
              type="button"
              className={`btn-tool ${domainId === d.id ? "active" : ""}`}
              style={{ padding: "6px 8px", textAlign: "left", display: "flex", justifyContent: "space-between", alignItems: "center" }}
              onClick={() => selectDomain(d)}
            >
              <strong style={{ fontSize: 11 }}>
                {formatDomainIcon(d.icon)} {d.name}
              </strong>
            </button>
          ))}
        </div>
      </div>

      <div className="field-row">
        <div className="field-head"><span>Carga Útil</span><span>{payloadKg.toFixed(1)} kg</span></div>
        <input
          type="range"
          min={0.2}
          max={maxPayloadKg}
          step={payloadStep}
          value={payloadKg}
          onChange={(e) => setPayloadKg(Number(e.target.value))}
        />
      </div>

      {nArms > 1 && (
        <div className="field-row">
          <div className="field-head"><span>Separación entre Bases</span><span>{(spacingM * 1000).toFixed(0)} mm</span></div>
          <input
            type="range"
            min={0.35}
            max={maxSpacingM}
            step={spacingStep}
            value={spacingM}
            onChange={(e) => setSpacingM(Number(e.target.value))}
          />
        </div>
      )}

      <div className="field-row">
        <div className="field-head"><span>Tiempo de Ciclo Objetivo</span><span>{cycleS.toFixed(1)} s</span></div>
        <input
          type="range"
          min={1.4}
          max={maxCycleS}
          step={0.1}
          value={cycleS}
          onChange={(e) => setCycleS(Number(e.target.value))}
        />
      </div>

      <div className="field-row">
        <div className="field-head"><span>Arquitectura CAD del Brazo</span></div>
        <select
          className="input-select"
          style={{ width: "100%", padding: "6px 8px", fontSize: 11 }}
          value={linkStyle}
          onChange={(e) => setLinkStyle(e.target.value)}
        >
          <option value="auto">Auto (Dominio)</option>
          <option value="cnc_industrial">Industrial CNC (RF-HD6)</option>
          <option value="hollow_cobot">Cobot Hueco</option>
          <option value="organic_ibeam">Viga I Orgánica</option>
          <option value="rounded_truss">Celosía Biónica</option>
          <option value="tapered_solid">Sólido Industrial</option>
        </select>
      </div>

      <div className="field-row">
        <div className="field-head"><span>Perfil de Trayectoria</span></div>
        <select
          className="input-select"
          style={{ width: "100%", padding: "6px 8px", fontSize: 11 }}
          value={trajectoryProfile}
          onChange={(e) => setTrajectoryProfile(e.target.value as WorkcellTrajectoryProfile)}
        >
          <option value="min_jerk">Min-Jerk (Quintic)</option>
          <option value="ruckig_scurve">Ruckig S-Curve (Jerk-Limited)</option>
        </select>
      </div>

      <div className="field-row">
        <div className="field-head"><span>Planificador de Trayectoria</span></div>
        <select
          className="input-select"
          style={{ width: "100%", padding: "6px 8px", fontSize: 11 }}
          value={activePlanner}
          onChange={(e) => setPlanner(e.target.value as WorkcellPlanner)}
        >
          <option value="direct">Directo (4 waypoints)</option>
          <option value="rrt_star">RRT* Libre de Colisiones</option>
        </select>
      </div>

      <div
        className="field-row"
        style={{
          padding: "8px",
          borderRadius: 7,
          background: "rgba(15, 23, 42, 0.35)",
          border: "1px solid rgba(148, 163, 184, 0.18)",
          marginBottom: 10,
        }}
      >
        <div className="field-head" style={{ marginBottom: 6 }}>
          <span style={{ fontWeight: 700 }}>🚧 Obstáculos 3D de Planta</span>
          <span style={{ fontSize: 10, opacity: 0.78 }}>{activeObstacles.length}</span>
        </div>

        <button
          type="button"
          className="btn-tool"
          style={{
            width: "100%",
            padding: "6px 8px",
            fontSize: 11,
            fontWeight: 700,
            marginBottom: 5,
            borderColor: "rgba(250, 204, 21, 0.55)",
            color: "#facc15",
          }}
          onClick={addDemoBlockingPillar}
        >
          ⚡ Demo: Pilar Bloqueando
        </button>

        <div style={{ display: "grid", gridTemplateColumns: "repeat(4, 1fr)", gap: 4, marginBottom: 6 }}>
          <button
            type="button"
            className="btn-tool"
            style={{ padding: "5px 4px", fontSize: 10 }}
            onClick={() => addObstaclePreset("pillar")}
          >
            + Pilar
          </button>
          <button
            type="button"
            className="btn-tool"
            style={{ padding: "5px 4px", fontSize: 10 }}
            onClick={() => addObstaclePreset("safety_fence")}
          >
            + Valla
          </button>
          <button
            type="button"
            className="btn-tool"
            style={{ padding: "5px 4px", fontSize: 10 }}
            onClick={() => addObstaclePreset("pallet")}
          >
            + Palet
          </button>
          <button
            type="button"
            className="btn-tool"
            disabled={activeObstacles.length === 0}
            style={{ padding: "5px 4px", fontSize: 10 }}
            onClick={() => {
              setObstacles([]);
              setSelectedObstacleId(null);
            }}
          >
            Limpiar
          </button>
        </div>

        {activeObstacles.length > 0 && (
          <div style={{ display: "flex", flexDirection: "column", gap: 4 }}>
            {activeObstacles.map((obs) => {
              const isSelected = obs.id === activeSelectedObstacleId;
              return (
                <div
                  key={obs.id}
                  style={{
                    display: "flex",
                    alignItems: "center",
                    gap: 4,
                  }}
                >
                  <button
                    type="button"
                    className={`btn-tool ${isSelected ? "active" : ""}`}
                    style={{
                      flex: 1,
                      padding: "4px 6px",
                      fontSize: 10.5,
                      textAlign: "left",
                      display: "flex",
                      justifyContent: "space-between",
                      alignItems: "center",
                    }}
                    onClick={() => setSelectedObstacleId(isSelected ? null : obs.id)}
                  >
                    <span>
                      {OBSTACLE_KIND_ICON[obs.kind] ?? "🧱"} {obs.label}
                    </span>
                    <span style={{ fontSize: 9.5, opacity: 0.72 }}>
                      {obs.pos[0].toFixed(2)},{obs.pos[1].toFixed(2)}
                    </span>
                  </button>
                  <button
                    type="button"
                    className="btn-tool"
                    style={{ padding: "4px 6px", fontSize: 10, color: "#f87171" }}
                    title={`Eliminar ${obs.label}`}
                    onClick={() => removeObstacle(obs.id)}
                  >
                    ✕
                  </button>
                </div>
              );
            })}
          </div>
        )}

        {selectedObstacle && (
          <div
            style={{
              marginTop: 6,
              paddingTop: 6,
              borderTop: "1px solid rgba(148, 163, 184, 0.16)",
              display: "flex",
              flexDirection: "column",
              gap: 4,
            }}
          >
            {(
              [
                ["X", 0, -2.5, 2.5],
                ["Y", 1, -1.5, 1.5],
                ["Z", 2, 0.05, 1.5],
              ] as Array<[string, 0 | 1 | 2, number, number]>
            ).map(([axisLabel, axisIdx, minV, maxV]) => (
              <div key={axisLabel} style={{ display: "flex", alignItems: "center", gap: 6, fontSize: 10 }}>
                <span style={{ width: 12, fontWeight: 700 }}>{axisLabel}</span>
                <input
                  type="range"
                  min={minV}
                  max={maxV}
                  step={0.02}
                  style={{ flex: 1 }}
                  value={selectedObstacle.pos[axisIdx]}
                  onChange={(e) => updateSelectedObstacleAxis(axisIdx, Number(e.target.value))}
                />
                <span style={{ width: 40, textAlign: "right", fontVariantNumeric: "tabular-nums" }}>
                  {selectedObstacle.pos[axisIdx].toFixed(2)}m
                </span>
              </div>
            ))}
          </div>
        )}
      </div>

      <button
        type="button"
        className="btn-primary"
        disabled={Boolean(busy)}
        style={{ width: "100%", padding: "9px 12px", fontWeight: 700, marginBottom: 6 }}
        onClick={() => {
          void runSim();
        }}
      >
        {busy === "sim" ? "⚙️ Simulando en MuJoCo 4.0..." : "▶ Simular Célula (MuJoCo 4.0)"}
      </button>

      <button
        type="button"
        className="btn-tool"
        disabled={Boolean(busy)}
        style={{ width: "100%", padding: "8px 10px", fontWeight: 700, borderColor: "rgba(56, 189, 248, 0.45)", color: "#38bdf8" }}
        onClick={() => {
          void runOpt();
        }}
      >
        {busy === "opt" ? "⚡ Optimizando Layout + Ciclo..." : "⚡ Auto-Optimizar Layout y Ciclo"}
      </button>

      <div style={{ display: "flex", gap: 6, marginTop: 10 }}>
        <button type="button" className="btn-tool" style={{ flex: 1 }} onClick={onTogglePlay}>
          {playing ? "⏸ Pausar 3D" : "▶ Reproducir 3D"}
        </button>
        {[0.5, 1, 2].map((s) => (
          <button key={s} type="button" className={`btn-tool ${speed === s ? "active" : ""}`} onClick={() => onSpeedChange(s)}>
            {s}×
          </button>
        ))}
      </div>
    </div>
  );
};

export interface WorkcellInspectorProps {
  result: WorkcellSimResult | null;
  currentFrameIdx?: number;
  onSeekFrame?: (idx: number) => void;
  onDesignArmFromWorkcell?: (payload: DesignArmFromWorkcellPayload) => void;
  onStatus?: (msg: string, err?: boolean) => void;
}

export const WorkcellInspector: React.FC<WorkcellInspectorProps> = ({
  result,
  currentFrameIdx,
  onSeekFrame,
  onDesignArmFromWorkcell,
  onStatus,
}) => {
  const [exportingRos2, setExportingRos2] = useState(false);

  if (!result) {
    return (
      <div className="fea-card">
        <div className="pareto-head">
          <strong>🏭 Simulador Multi-Brazo v30.0</strong>
          <span className="badge neutral">MuJoCo 4.0</span>
        </div>
        <div className="mech-empty">
          Elige <strong>Solitario (1)</strong> o <strong>Cadena (2–4 brazos)</strong>, selecciona una{" "}
          <strong>Planta Industrial OEM</strong> (FANUC, ABB, KUKA, UR5e) o un dominio genérico y pulsa{" "}
          <strong>▶ Simular Célula</strong> o <strong>⚡ Auto-Optimizar</strong> para calcular productividad (`parts/hr`),
          térmico RMS 24/7, manipulabilidad `w(q)`, colisiones exactas (`mj_geomDistance`) y seguridad **ISO/TS 15066**.
        </div>
      </div>
    );
  }

  const reqClearanceMm = result.min_clearance_req_mm ?? result.min_clearance_required_mm ?? 40;
  const clearanceOk = result.collision_events === 0 && result.min_interarm_dist_mm >= reqClearanceMm;

  const thermalPct = result.max_thermal_duty_pct;
  const thermalCls =
    thermalPct === undefined ? "" : thermalPct <= 85 ? "good" : thermalPct <= 100 ? "warn" : "bad";

  const minManip = result.min_manipulability;
  const manipCls = result.singularity_warning ? "bad" : "good";

  const minMarginDeg = result.min_joint_limit_margin_deg;
  const marginCls =
    minMarginDeg === undefined ? "" : minMarginDeg >= 10 ? "good" : minMarginDeg >= 3 ? "warn" : "bad";

  const perArmThermal = result.thermal_600s?.per_arm;
  const hottestArmThermal =
    perArmThermal && perArmThermal.length > 0
      ? perArmThermal.reduce(
          (best, cur) =>
            (cur.winding_temp_600s_c ?? -Infinity) > (best.winding_temp_600s_c ?? -Infinity) ? cur : best,
          perArmThermal[0]
        )
      : null;
  const thermalCurveS: number[] = Array.isArray(hottestArmThermal?.temp_curve_s)
    ? hottestArmThermal.temp_curve_s
    : [];
  const thermalCurveC: number[] = Array.isArray(hottestArmThermal?.temp_curve_c)
    ? hottestArmThermal.temp_curve_c
    : [];
  const housingCurveC: number[] | undefined = Array.isArray(hottestArmThermal?.housing_curve_c)
    ? hottestArmThermal.housing_curve_c
    : undefined;

  const handleDesignArm = () => {
    if (!onDesignArmFromWorkcell) return;
    const bnIdx = Math.max(0, result.bottleneck_arm_idx ?? 0);
    const armMetric = result.per_arm_metrics?.[bnIdx] ?? result.per_arm_metrics?.[0];
    const armMeta = result.arms_meta?.[bnIdx] ?? result.arms_meta?.[0];

    const rawL1 = Math.round(((armMetric?.L1 ?? armMeta?.L1 ?? 0.34) as number) * 1000);
    const rawL2 = Math.round(((armMetric?.L2 ?? armMeta?.L2 ?? 0.30) as number) * 1000);
    const rawL3 = Math.round(((armMetric?.L3 ?? armMeta?.L3 ?? 0.12) as number) * 1000);

    const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));
    let L1_mm = rawL1;
    let L2_mm = rawL2;
    let L3_mm = rawL3;
    let scaledNote: string | undefined;

    const maxSeg = Math.max(rawL1, rawL2);
    if (maxSeg > 450) {
      const ratio = 450 / maxSeg;
      L1_mm = clamp(Math.round(rawL1 * ratio), 120, 450);
      L2_mm = clamp(Math.round(rawL2 * ratio), 120, 450);
      L3_mm = clamp(Math.round(rawL3 * ratio), 55, 140);
      scaledNote = `escala proporcional 1:${(1 / ratio).toFixed(2)} desde ${rawL1}/${rawL2} mm`;
    } else {
      L1_mm = clamp(rawL1, 120, 450);
      L2_mm = clamp(rawL2, 120, 450);
      L3_mm = clamp(rawL3, 55, 140);
    }

    const payload_kg = armMetric?.payload_kg ?? result.payload_kg ?? 1.0;
    const rawStyle = result.link_style || "tapered_solid";
    const link_style = VALID_LINK_STYLES.has(rawStyle) ? rawStyle : "tapered_solid";

    onDesignArmFromWorkcell({
      L1_mm,
      L2_mm,
      L3_mm,
      payload_kg,
      link_style,
      peak_torque_nm: armMetric?.peak_torque_nm ?? result.peak_torque_nm,
      thermal_duty_pct: armMetric?.thermal_duty_pct ?? result.max_thermal_duty_pct,
      domain_name: result.domain_name,
      scaledNote,
    });
  };

  const handleExportRos2 = async () => {
    setExportingRos2(true);
    onStatus?.(`Empaquetando célula ROS 2 / MoveIt 2 (${result.n_arms} brazos)...`);
    try {
      const blob = await api.exportWorkcellRos2Zip({
        domain_id: result.domain_id,
        n_arms: result.n_arms,
        mode: result.mode,
        payload_kg: result.payload_kg,
        base_spacing_m: result.base_spacing_m,
        cycle_time_s: result.cycle_time_s,
        link_style: result.link_style || "auto",
        trajectory_profile: result.trajectory_profile,
        obstacles: result.obstacles,
        planner: result.planner,
      });
      const filename = `roboforge_workcell_${result.domain_id}_${result.n_arms}arms_ros2.zip`;
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = filename;
      document.body.appendChild(a);
      a.click();
      a.remove();
      URL.revokeObjectURL(url);
      onStatus?.(`📦 Paquete ROS 2 exportado: ${filename}`);
    } catch (err) {
      onStatus?.(`Error exportando ROS 2 ZIP: ${err instanceof Error ? err.message : String(err)}`, true);
    } finally {
      setExportingRos2(false);
    }
  };

  return (
    <>
      <div className="fea-card">
        <div className="pareto-head">
          <strong>{result.domain_name}</strong>
          <span className={`badge ${clearanceOk ? "good" : "bad"}`}>
            {clearanceOk ? "✓ 0 Colisiones" : `⚠ ${result.collision_events} Col.`}
          </span>
        </div>

        <div className="metrics-grid" style={{ marginTop: 8 }}>
          <div className="metric-box">
            <span>Productividad</span>
            <strong className="good">{result.parts_per_hour.toFixed(0)} pzs/hr</strong>
          </div>
          <div className="metric-box">
            <span>Balanceo Línea</span>
            <strong>{result.line_balance_pct.toFixed(1)}%</strong>
          </div>
          <div className="metric-box">
            <span>Holgura Mín.</span>
            <strong className={clearanceOk ? "good" : "bad"}>{result.min_interarm_dist_mm.toFixed(1)} mm</strong>
          </div>
          <div className="metric-box">
            <span>FS Torque Pico</span>
            <strong className={result.torque_sf >= 1.35 ? "good" : "bad"}>{result.torque_sf.toFixed(2)}×</strong>
          </div>
          <div className="metric-box">
            <span>Energía / Ciclo</span>
            <strong>{result.energy_wh_cycle.toFixed(3)} Wh</strong>
          </div>
          <div className="metric-box">
            <span>ISO/TS 15066</span>
            <strong className={result.iso15066_ok ? "good" : "warn"}>{result.iso15066_ok ? "CUMPLE" : "Cerca/Fenced"}</strong>
          </div>
          <div className="metric-box">
            <span>Térmico RMS 24/7</span>
            <strong className={thermalCls}>
              {thermalPct !== undefined ? `${thermalPct.toFixed(1)}%` : "—"}
            </strong>
          </div>
          <div className="metric-box">
            <span>Manipulabilidad w(q)</span>
            <strong className={manipCls}>
              {minManip !== undefined
                ? result.singularity_warning
                  ? `⚠ ${minManip.toFixed(3)}`
                  : minManip.toFixed(3)
                : "—"}
            </strong>
          </div>
          <div className="metric-box">
            <span>Margen Articular</span>
            <strong className={marginCls}>
              {minMarginDeg !== undefined ? `${minMarginDeg.toFixed(1)}°` : "—"}
            </strong>
          </div>
          {result.max_winding_temp_600s_c !== undefined && (
            <div
              className="metric-box"
              style={{
                gridColumn: "1 / -1",
                display: "flex",
                flexDirection: "column",
                gap: 4,
              }}
            >
              <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 6 }}>
                <span>Térmica ODE 600 s</span>
                {result.thermal_status_600s && (
                  <span
                    style={{
                      fontSize: 10,
                      fontWeight: 700,
                      padding: "1px 6px",
                      borderRadius: 999,
                      color:
                        result.thermal_status_600s === "OK"
                          ? "#4ade80"
                          : result.thermal_status_600s === "WARNING"
                            ? "#fbbf24"
                            : "#f87171",
                      background:
                        result.thermal_status_600s === "OK"
                          ? "rgba(34, 197, 94, 0.16)"
                          : result.thermal_status_600s === "WARNING"
                            ? "rgba(245, 158, 11, 0.16)"
                            : "rgba(239, 68, 68, 0.16)",
                      border:
                        result.thermal_status_600s === "OK"
                          ? "1px solid rgba(74, 222, 128, 0.45)"
                          : result.thermal_status_600s === "WARNING"
                            ? "1px solid rgba(251, 191, 36, 0.45)"
                            : "1px solid rgba(248, 113, 113, 0.45)",
                    }}
                  >
                    {result.thermal_status_600s}
                  </span>
                )}
              </div>
              <div style={{ display: "flex", flexWrap: "wrap", gap: "4px 10px", fontSize: 11, alignItems: "baseline" }}>
                <strong>
                  T<sub>w</sub> {result.max_winding_temp_600s_c.toFixed(1)} °C
                </strong>
                {result.max_housing_temp_600s_c !== undefined && (
                  <strong>
                    T<sub>h</sub> {result.max_housing_temp_600s_c.toFixed(1)} °C
                  </strong>
                )}
                {result.time_to_130c_s !== undefined && result.time_to_130c_s !== null && (
                  <span style={{ color: "#f87171", fontWeight: 600 }}>
                    t→130°C: {result.time_to_130c_s.toFixed(0)} s
                  </span>
                )}
                {result.friction_energy_wh_cycle !== undefined && (
                  <span style={{ opacity: 0.8 }}>
                    Fricción Stribeck: <strong>{result.friction_energy_wh_cycle.toFixed(4)} Wh</strong>
                  </span>
                )}
              </div>
            </div>
          )}
        </div>

        {result.planner_metrics && result.planner_metrics.obstacles_count > 0 && (
          <div
            style={{
              marginTop: 8,
              padding: "8px 9px",
              borderRadius: 7,
              background: "rgba(15, 23, 42, 0.45)",
              border: result.planner_metrics.all_segments_collision_free
                ? "1px solid rgba(74, 222, 128, 0.4)"
                : "1px solid rgba(248, 113, 113, 0.45)",
            }}
          >
            <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 6 }}>
              <strong style={{ fontSize: 11.5 }}>🧭 Planificador RRT*</strong>
              <span
                className={`badge ${result.planner_metrics.all_segments_collision_free ? "good" : "bad"}`}
              >
                {result.planner_metrics.all_segments_collision_free ? "LIBRE" : "COLISIÓN"}
              </span>
            </div>
            <div className="metrics-grid">
              <div className="metric-box">
                <span>Tramos Replanificados</span>
                <strong>{result.planner_metrics.segments_replanned}</strong>
              </div>
              <div className="metric-box">
                <span>Tiempo RRT* (ms)</span>
                <strong>{result.planner_metrics.rrt_elapsed_ms.toFixed(1)} ms</strong>
              </div>
              <div className="metric-box">
                <span>Holgura Obstáculo (mm)</span>
                <strong className={result.planner_metrics.all_segments_collision_free ? "good" : "bad"}>
                  {result.planner_metrics.min_obstacle_clearance_mm.toFixed(1)} mm
                </strong>
              </div>
            </div>
          </div>
        )}

        {thermalCurveS.length > 0 && thermalCurveC.length > 0 && (
          <div style={{ marginTop: 8 }}>
            <ThermalOdeChart
              tempCurveS={thermalCurveS}
              tempCurveC={thermalCurveC}
              housingCurveC={housingCurveC}
              status={hottestArmThermal?.thermal_status ?? result.thermal_status_600s}
              timeTo130cS={hottestArmThermal?.time_to_130c_s ?? result.time_to_130c_s}
              limitClassFC={result.thermal_600s?.limit_class_f_c ?? 130}
              limitClassHC={result.thermal_600s?.limit_class_h_c ?? 155}
            />
          </div>
        )}

        {result.frames && result.frames.length > 1 && (
          <div style={{ marginTop: 8 }}>
            <ClearanceTimelineChart
              frames={result.frames}
              minClearanceReqMm={reqClearanceMm}
              currentFrameIdx={currentFrameIdx}
              onSeekFrame={onSeekFrame}
            />
          </div>
        )}

        {result.improvements && (
          <div
            style={{
              marginTop: 8,
              padding: "7px 9px",
              borderRadius: 7,
              background: "rgba(16, 185, 129, 0.12)",
              border: "1px solid rgba(16, 185, 129, 0.38)",
              fontSize: 11,
            }}
          >
            <strong style={{ color: "#4ade80" }}>⚡ Ganancia del Optimizador v30.0:</strong>{" "}
            Productividad <strong>{result.improvements.throughput_gain_pct >= 0 ? "+" : ""}{result.improvements.throughput_gain_pct}%</strong> ·{" "}
            Holgura <strong>{result.improvements.clearance_gain_mm >= 0 ? "+" : ""}{result.improvements.clearance_gain_mm} mm</strong> ·{" "}
            Energía <strong>{result.improvements.energy_change_pct >= 0 ? "+" : ""}{result.improvements.energy_change_pct}%</strong>
          </div>
        )}

        <div className="dl-row modular-dl-row" style={{ marginTop: 8, display: "flex", flexDirection: "column", gap: 6 }}>
          {onDesignArmFromWorkcell && (
            <button
              type="button"
              className="btn-primary"
              style={{ width: "100%", padding: "8px 10px", fontSize: 11, fontWeight: 700 }}
              onClick={handleDesignArm}
            >
              🔧 Diseñar Brazo CAD con estas Cargas
            </button>
          )}
          {result.mjcf_url && (
            <a className="dl-link dl-zip" href={result.mjcf_url} download>
              ★ Descargar Escena MuJoCo (.MJCF)
            </a>
          )}
          <button
            type="button"
            className="btn-tool"
            disabled={exportingRos2}
            style={{
              width: "100%",
              padding: "8px 10px",
              fontSize: 11,
              fontWeight: 700,
              borderColor: "rgba(168, 85, 247, 0.5)",
              color: "#c084fc",
            }}
            onClick={() => {
              void handleExportRos2();
            }}
          >
            {exportingRos2 ? "📦 Generando Paquete ROS 2 (.ZIP)..." : "📦 Exportar Célula ROS 2 (.ZIP)"}
          </button>
        </div>
      </div>
    </>
  );
};
