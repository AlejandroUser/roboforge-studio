import React, { useEffect, useState } from "react";
import { api } from "../api";
import type { WorkcellArmMeta, WorkcellConveyorMeta, WorkcellFrame } from "./WorkcellViewport";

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
}

export interface WorkcellSimResult {
  domain_id: string;
  domain_name: string;
  n_arms: number;
  mode: string;
  parts_per_hour: number;
  cycle_time_s: number;
  line_balance_pct: number;
  bottleneck_arm_idx: number;
  peak_torque_nm: number;
  rated_torque_nm: number;
  torque_sf: number;
  energy_wh_cycle: number;
  min_interarm_dist_mm: number;
  min_env_clearance_mm?: number;
  min_clearance_req_mm: number;
  min_clearance_required_mm?: number;
  collision_events: number;
  peak_tcp_speed_ms: number;
  peak_kinetic_energy_j: number;
  iso15066_ok: boolean;
  sim_elapsed_ms: number;
  conveyor?: WorkcellConveyorMeta | null;
  arms_meta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  mjcf_url?: string | null;
  arm_mesh_url?: string | null;
  improvements?: {
    throughput_gain_pct: number;
    clearance_gain_mm: number;
    energy_change_pct: number;
  } | null;
}

const FALLBACK_DOMAINS: WorkcellDomainInfo[] = [
  { id: "pick_and_place", name: "Pick-and-Place / Electrónica", subtitle: "Alta velocidad · Banda sincronizada", icon: "⚡", default_n_arms: 3, default_payload_kg: 0.8, payload_kg: 0.8, default_spacing_m: 0.48, default_cycle_s: 2.4, min_clearance_mm: 40, iso15066_required: false },
  { id: "palletizing", name: "Paletizado / Logística", subtitle: "Carga pesada 12 kg · Zona compartida", icon: "📦", default_n_arms: 3, default_payload_kg: 12.0, payload_kg: 12.0, default_spacing_m: 0.86, default_cycle_s: 3.4, min_clearance_mm: 80, iso15066_required: false },
  { id: "welding", name: "Soldadura / Sellado Sincronizado", subtitle: "Velocidad TCP constante ±2%", icon: "🔥", default_n_arms: 3, default_payload_kg: 3.5, payload_kg: 3.5, default_spacing_m: 0.78, default_cycle_s: 3.4, min_clearance_mm: 50, iso15066_required: false },
  { id: "lab_medical", name: "Laboratorio / Médico (Cobot)", subtitle: "Mínimo jerk · ISO/TS 15066", icon: "🧪", default_n_arms: 2, default_payload_kg: 0.5, payload_kg: 0.5, default_spacing_m: 0.56, default_cycle_s: 3.6, min_clearance_mm: 50, iso15066_required: true },
  { id: "heavy_industrial", name: "Industrial Pesado / CNC", subtitle: "20 kg · Machine Tending", icon: "🏭", default_n_arms: 3, default_payload_kg: 20.0, payload_kg: 20.0, default_spacing_m: 0.98, default_cycle_s: 3.8, min_clearance_mm: 90, iso15066_required: false },
  { id: "harsh_env", name: "Submarino / 0-G Espacial", subtitle: "Cero gravedad / Arrastre hidro", icon: "🛰️", default_n_arms: 2, default_payload_kg: 5.0, payload_kg: 5.0, default_spacing_m: 0.76, default_cycle_s: 3.5, min_clearance_mm: 60, iso15066_required: false },
];

export interface WorkcellSidebarProps {
  onResult: (res: WorkcellSimResult) => void;
  playing: boolean;
  speed: number;
  onTogglePlay: () => void;
  onSpeedChange: (s: number) => void;
  onStatus?: (msg: string) => void;
}

export const WorkcellSidebar: React.FC<WorkcellSidebarProps> = ({
  onResult,
  playing,
  speed,
  onTogglePlay,
  onSpeedChange,
  onStatus,
}) => {
  const [domains, setDomains] = useState<WorkcellDomainInfo[]>(FALLBACK_DOMAINS);
  const [domainId, setDomainId] = useState("pick_and_place");
  const [nArms, setNArms] = useState(3);
  const [payloadKg, setPayloadKg] = useState(0.8);
  const [spacingM, setSpacingM] = useState(0.56);
  const [cycleS, setCycleS] = useState(2.6);
  const [linkStyle, setLinkStyle] = useState<string>("auto");
  const [busy, setBusy] = useState<string | null>(null);

  useEffect(() => {
    api
      .getWorkcellDomains()
      .then((res) => {
        if (res?.domains?.length) setDomains(res.domains);
      })
      .catch(() => {});
  }, []);

  const selectDomain = (d: WorkcellDomainInfo) => {
    setDomainId(d.id);
    setNArms(d.default_n_arms ?? 3);
    setPayloadKg(d.default_payload_kg ?? d.payload_kg ?? 1.0);
    setSpacingM(d.default_spacing_m ?? 0.56);
    setCycleS(d.default_cycle_s ?? 2.6);
  };

  const runSim = async () => {
    setBusy("sim");
    onStatus?.(`Simulando célula ${nArms === 1 ? "Solitario (1 brazo)" : `Cadena (${nArms} brazos)`} en MuJoCo 4.0...`);
    try {
      const res = await api.simulateWorkcell({
        domain_id: domainId,
        n_arms: nArms,
        mode: nArms === 1 ? "solo" : "chain_sequential",
        payload_kg: payloadKg,
        base_spacing_m: spacingM,
        cycle_time_s: cycleS,
        link_style: linkStyle,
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
      const res = await (api.optimizeWorkcell as (body: Record<string, unknown>) => ReturnType<typeof api.optimizeWorkcell>)({
        domain_id: domainId,
        n_arms: nArms,
        mode: nArms === 1 ? "solo" : "chain_sequential",
        payload_kg: payloadKg,
        base_spacing_m: spacingM,
        cycle_time_s: cycleS,
        link_style: linkStyle,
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
        <span className="badge-tag">v25.0</span>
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

      <div style={{ display: "grid", gridTemplateColumns: "1fr", gap: 4, marginBottom: 10 }}>
        {domains.map((d) => (
          <button
            key={d.id}
            type="button"
            className={`btn-tool ${domainId === d.id ? "active" : ""}`}
            style={{ padding: "6px 8px", textAlign: "left", display: "flex", justifyContent: "space-between", alignItems: "center" }}
            onClick={() => selectDomain(d)}
          >
            <strong style={{ fontSize: 11 }}>{d.icon} {d.name}</strong>
          </button>
        ))}
      </div>

      <div className="field-row">
        <div className="field-head"><span>Carga Útil</span><span>{payloadKg.toFixed(1)} kg</span></div>
        <input type="range" min={0.2} max={30} step={0.2} value={payloadKg} onChange={(e) => setPayloadKg(Number(e.target.value))} />
      </div>

      {nArms > 1 && (
        <div className="field-row">
          <div className="field-head"><span>Separación entre Bases</span><span>{(spacingM * 1000).toFixed(0)} mm</span></div>
          <input type="range" min={0.35} max={1.25} step={0.02} value={spacingM} onChange={(e) => setSpacingM(Number(e.target.value))} />
        </div>
      )}

      <div className="field-row">
        <div className="field-head"><span>Tiempo de Ciclo Objetivo</span><span>{cycleS.toFixed(1)} s</span></div>
        <input type="range" min={1.4} max={5.0} step={0.1} value={cycleS} onChange={(e) => setCycleS(Number(e.target.value))} />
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
          <option value="hollow_cobot">Cobot Hueco</option>
          <option value="organic_ibeam">Viga I Orgánica</option>
          <option value="rounded_truss">Celosía Biónica</option>
          <option value="tapered_solid">Sólido Industrial</option>
        </select>
      </div>

      <button
        type="button"
        className="btn-primary"
        disabled={Boolean(busy)}
        style={{ width: "100%", padding: "9px 12px", fontWeight: 700, marginBottom: 6 }}
        onClick={runSim}
      >
        {busy === "sim" ? "⚙️ Simulando en MuJoCo 4.0..." : "▶ Simular Célula (MuJoCo 4.0)"}
      </button>

      <button
        type="button"
        className="btn-tool"
        disabled={Boolean(busy)}
        style={{ width: "100%", padding: "8px 10px", fontWeight: 700, borderColor: "rgba(56, 189, 248, 0.45)", color: "#38bdf8" }}
        onClick={runOpt}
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

export const WorkcellInspector: React.FC<{ result: WorkcellSimResult | null }> = ({ result }) => {
  if (!result) {
    return (
      <div className="fea-card">
        <div className="pareto-head">
          <strong>🏭 Simulador Multi-Brazo v25.0</strong>
          <span className="badge neutral">MuJoCo 4.0</span>
        </div>
        <div className="mech-empty">
          Elige <strong>Solitario (1)</strong> o <strong>Cadena (2–4 brazos)</strong>, selecciona cualquiera de las{" "}
          <strong>6 áreas industriales</strong> y pulsa <strong>▶ Simular Célula</strong> o{" "}
          <strong>⚡ Auto-Optimizar</strong> para calcular productividad (`parts/hr`), colisiones exactas (`mj_geomDistance`),
          torque real y seguridad **ISO/TS 15066**.
        </div>
      </div>
    );
  }

  const reqClearanceMm = result.min_clearance_req_mm ?? result.min_clearance_required_mm ?? 40;
  const clearanceOk = result.collision_events === 0 && result.min_interarm_dist_mm >= reqClearanceMm;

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
        </div>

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
            <strong style={{ color: "#4ade80" }}>⚡ Ganancia del Optimizador v25.0:</strong>{" "}
            Productividad <strong>{result.improvements.throughput_gain_pct >= 0 ? "+" : ""}{result.improvements.throughput_gain_pct}%</strong> ·{" "}
            Holgura <strong>{result.improvements.clearance_gain_mm >= 0 ? "+" : ""}{result.improvements.clearance_gain_mm} mm</strong> ·{" "}
            Energía <strong>{result.improvements.energy_change_pct >= 0 ? "+" : ""}{result.improvements.energy_change_pct}%</strong>
          </div>
        )}

        <div className="dl-row modular-dl-row" style={{ marginTop: 8 }}>
          {result.mjcf_url && (
            <a className="dl-link dl-zip" href={result.mjcf_url} download>
              ★ Descargar Escena MuJoCo (.MJCF)
            </a>
          )}
        </div>
      </div>
    </>
  );
};
