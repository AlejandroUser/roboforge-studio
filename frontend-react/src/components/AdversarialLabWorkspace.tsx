import React, { useState } from "react";
import { api } from "../api";
import type { AdversarialLabResponse } from "../types";

const LAB_PRESETS = [
  { id: "valkyrie_x5", icon: "⚡", title: "Valkyrie-X5", sub: '5" Interceptor · 24.5k RPM' },
  { id: "whisper_t5", icon: "🤫", title: "Whisper-T5", sub: '5" Toroidal Sigilo · 65 dBA' },
  { id: "condor_lr65", icon: "🦅", title: "Condor-LR6.5", sub: '6.5" Gran Altitud · +10 mm' },
  { id: "condor_t65", icon: "🌀", title: "Condor-T6.5", sub: '6.5" Toroidal Híbrido' },
  { id: "coaxial_x8_cinelifter", icon: "🛸", title: "Coaxial X8", sub: '6.2" 4p · 2.0 kg Payload' },
];

interface AdversarialLabSidebarProps {
  materials: Record<string, { id?: string; name?: string }>;
  onResult: (res: AdversarialLabResponse) => void;
  onCalculixHeatmap?: (res: {
    label: string;
    glb_url: string;
    peak_von_mises_mpa: number;
    sf_xy: number;
    sf_z: number;
    max_disp_mm: number;
    buckle_lambda_cr: number | null;
    f1_hz: number | null;
  }) => void;
  onStatus?: (msg: string) => void;
}

export const AdversarialLabSidebar: React.FC<AdversarialLabSidebarProps> = ({
  materials,
  onResult,
  onCalculixHeatmap,
  onStatus,
}) => {
  const [presetId, setPresetId] = useState("valkyrie_x5");
  const [materialId, setMaterialId] = useState("pa12_cf");
  const [altitudeM, setAltitudeM] = useState(2500);
  const [windKmh, setWindKmh] = useState(55);
  const [motorTempC, setMotorTempC] = useState(65);
  const [extraPayloadG, setExtraPayloadG] = useState(170);
  const [tpuSkids, setTpuSkids] = useState(true);
  const [busy, setBusy] = useState(false);
  const [extBusy, setExtBusy] = useState(false);
  const [ccxCaseId, setCcxCaseId] = useState("rov_hull_200m");
  const [ccxBusy, setCcxBusy] = useState(false);
  const [ccxRes, setCcxRes] = useState<{
    label: string;
    peak_von_mises_mpa: number;
    max_disp_mm: number;
    sf_xy: number;
    sf_z: number;
    buckle_lambda_cr: number | null;
    f1_hz: number | null;
    n_elements: number;
    solve_time_s: number;
  } | null>(null);
  const [duelsBusy, setDuelsBusy] = useState(false);
  const [duelsRes, setDuelsRes] = useState<{
    duels_passed: number;
    duels_total: number;
    total_failures: number;
    cards: Array<{ id: string; title: string; passed: boolean; failure_count: number; headline: string }>;
  } | null>(null);
  const [extAudit, setExtAudit] = useState<{
    calculix_available: boolean;
    aero_summary: { nf_bemt_ct_mae_pct: number; nf_bemt_cp_mae_pct: number; uiuc_eta_mae_pct: number };
    calculix_summary: { fpv_f1_loaded_hz?: number; rov_sf_z?: number; rov_buckle_lambda?: number } | null;
  } | null>(null);

  const runCalculixHeatmap = async () => {
    setCcxBusy(true);
    onStatus?.(`Ejecutando CalculiX 2.22 FEA 3D + Mapa Von Mises (${ccxCaseId})...`);
    try {
      const res = await api.runCalculixFeaHeatmap(ccxCaseId, materialId);
      setCcxRes(res);
      onCalculixHeatmap?.(res);
      onStatus?.(
        `CalculiX 2.22 OK (${res.n_elements.toLocaleString("es")} tets): Von Mises ${res.peak_von_mises_mpa} MPa · SF_z ${res.sf_z}×${res.buckle_lambda_cr ? ` · *BUCKLE λ=${res.buckle_lambda_cr}` : ""}.`
      );
    } catch (err) {
      onStatus?.(`Error en CalculiX 2.22: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setCcxBusy(false);
    }
  };

  const runDuels = async () => {
    setDuelsBusy(true);
    onStatus?.("Ejecutando 4 Duelos Open-Source en MuJoCo 4.0 (Solo12, Source One, BlueROV2, JPL OSR)...");
    try {
      const res = await api.runOpenSourceDuels();
      setDuelsRes(res);
      onStatus?.(`Duelos Open-Source: ${res.duels_passed}/${res.duels_total} PASS (${res.total_failures} fallos).`);
    } catch (err) {
      onStatus?.(`Error en Duelos Open-Source: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setDuelsBusy(false);
    }
  };

  const runExtAudit = async () => {
    setExtBusy(true);
    onStatus?.("Ejecutando Auditoría Externa v21.0 (NeuralFoil 0.3.3 + CalculiX 2.22 FEA)...");
    try {
      const res = await api.runExternalAudit(false);
      setExtAudit(res);
      onStatus?.(
        `Auditoría Externa OK: NeuralFoil CT MAE ${res.aero_summary.nf_bemt_ct_mae_pct}% · CP MAE ${res.aero_summary.nf_bemt_cp_mae_pct}% · CalculiX ${res.calculix_available ? "v2.22 LISTO" : "N/D"}.`
      );
    } catch (err) {
      onStatus?.(`Error en Auditoría Externa: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setExtBusy(false);
    }
  };

  const runLab = async () => {
    setBusy(true);
    onStatus?.(`Ejecutando Laboratorio Adversarial v17.0 (Extremo + Sobol 128 + MuJoCo 4.0 + OrcaSlicer)...`);
    try {
      const res = await api.runAdversarialLab({
        preset_id: presetId,
        material_id: materialId,
        altitude_m: altitudeM,
        wind_gust_kmh: windKmh,
        motor_temp_c: motorTempC,
        extra_payload_g: extraPayloadG,
        compliant_tpu_skids: tpuSkids,
        n_sobol_corners: 128,
      });
      onResult(res);
      onStatus?.(
        `Lab Adversarial listo: Estándar ${res.standard.total_score_100}/100 · Extremo ${res.extreme.tests_passed}/5 · Sobol ${res.sobol.survival_rate_pct}% · MuJoCo ${res.mujoco.mujoco_score_100}/100.`
      );
    } catch (err) {
      onStatus?.(`Error en Lab Adversarial: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="section-card">
      <div className="section-title">
        <span>⚔️ Laboratorio Adversarial</span>
        <span className="badge-tag">v22.0</span>
      </div>

      <div style={{ display: "grid", gridTemplateColumns: "1fr", gap: 5, marginBottom: 10 }}>
        {LAB_PRESETS.map((p) => (
          <button
            key={p.id}
            type="button"
            className={`btn-tool ${presetId === p.id ? "active" : ""}`}
            style={{ padding: "7px 8px", textAlign: "left", display: "flex", justifyContent: "space-between", alignItems: "center" }}
            onClick={() => setPresetId(p.id)}
          >
            <strong style={{ fontSize: 11.5 }}>{p.icon} {p.title}</strong>
            <small style={{ fontSize: 9.5, opacity: 0.72 }}>{p.sub}</small>
          </button>
        ))}
      </div>

      <div className="field-row">
        <div className="field-head"><span>Material FDM / Compuesto</span></div>
        <select value={materialId} onChange={(e) => setMaterialId(e.target.value)}>
          {Object.entries(materials).map(([id, m]) => (
            <option key={id} value={id}>{m.name || id}</option>
          ))}
        </select>
      </div>

      <div className="field-row">
        <div className="field-head"><span>Altitud Prueba</span><span>{altitudeM} m</span></div>
        <input type="range" min={0} max={3500} step={250} value={altitudeM} onChange={(e) => setAltitudeM(Number(e.target.value))} />
      </div>

      <div className="field-row">
        <div className="field-head"><span>Ráfaga Lateral</span><span>{windKmh} km/h</span></div>
        <input type="range" min={10} max={75} step={5} value={windKmh} onChange={(e) => setWindKmh(Number(e.target.value))} />
      </div>

      <div className="field-row">
        <div className="field-head"><span>Temp. Motor Caliente</span><span>{motorTempC} °C</span></div>
        <input type="range" min={25} max={85} step={5} value={motorTempC} onChange={(e) => setMotorTempC(Number(e.target.value))} />
      </div>

      {presetId !== "coaxial_x8_cinelifter" && (
        <div className="field-row">
          <div className="field-head"><span>Carga Extra (+180g base)</span><span>+{extraPayloadG} g</span></div>
          <input type="range" min={0} max={250} step={10} value={extraPayloadG} onChange={(e) => setExtraPayloadG(Number(e.target.value))} />
        </div>
      )}

      <label style={{ display: "flex", alignItems: "center", gap: 6, fontSize: 11, marginBottom: 10 }}>
        <input type="checkbox" checked={tpuSkids} onChange={(e) => setTpuSkids(e.target.checked)} />
        Patines Flexibles TPU-95A (MuJoCo Drop-Test)
      </label>

      <button
        type="button"
        className="btn-primary"
        disabled={busy}
        style={{ width: "100%", padding: "10px 12px", fontWeight: 700 }}
        onClick={runLab}
      >
        {busy ? "⚔️ Ejecutando 5 Motores Físicos..." : "⚔️ Ejecutar Auditoría Completa"}
      </button>

      <button
        type="button"
        className="btn-tool"
        disabled={extBusy}
        style={{ width: "100%", marginTop: 8, padding: "8px 10px", fontWeight: 600 }}
        onClick={runExtAudit}
      >
        {extBusy ? "🔬 Validando NeuralFoil + CalculiX..." : "🔬 Auditoría Externa (NeuralFoil + CalculiX)"}
      </button>

      {extAudit && (
        <div
          style={{
            marginTop: 8,
            padding: "8px 10px",
            borderRadius: 8,
            background: "rgba(15, 23, 42, 0.7)",
            border: "1px solid rgba(56, 189, 248, 0.35)",
            fontSize: 11,
            lineHeight: 1.45,
          }}
        >
          <div style={{ fontWeight: 700, color: "#38bdf8", marginBottom: 4 }}>
            ✓ Validación Independiente v21.0
          </div>
          <div>
            NeuralFoil BEMT: <strong>CT MAE {extAudit.aero_summary.nf_bemt_ct_mae_pct}%</strong> ·{" "}
            <strong>CP MAE {extAudit.aero_summary.nf_bemt_cp_mae_pct}%</strong>
          </div>
          <div>
            UIUC Túnel de Viento: <strong>η MAE {extAudit.aero_summary.uiuc_eta_mae_pct}%</strong>
          </div>
          <div>
            CalculiX 2.22 FEA 3D:{" "}
            <strong style={{ color: extAudit.calculix_available ? "#4ade80" : "#fbbf24" }}>
              {extAudit.calculix_available ? "ccx.exe DISPONIBLE" : "No instalado"}
            </strong>
          </div>
        </div>
      )}

      <div style={{ marginTop: 10, paddingTop: 8, borderTop: "1px solid rgba(148,163,184,0.18)" }}>
        <div className="field-row" style={{ marginBottom: 6 }}>
          <div className="field-head"><span>🔥 Mapa 3D CalculiX 2.22 (Von Mises)</span></div>
          <select value={ccxCaseId} onChange={(e) => setCcxCaseId(e.target.value)}>
            <option value="rov_hull_200m">Casco ROV 200 m (2.0 MPa + *BUCKLE)</option>
            <option value="fpv_tbeam_5in">Dron 5" T-Beam (25G + Modal)</option>
            <option value="vtol_hollow_wing">Ala Hueca VTOL NACA 4412 (+4G + *BUCKLE)</option>
          </select>
        </div>
        <button
          type="button"
          className="btn-tool"
          disabled={ccxBusy}
          style={{ width: "100%", padding: "8px 10px", fontWeight: 600 }}
          onClick={runCalculixHeatmap}
        >
          {ccxBusy ? "🔥 Mallando Gmsh + CalculiX 2.22..." : "🔥 Renderizar Mapa 3D CalculiX"}
        </button>

        {ccxRes && (
          <div
            style={{
              marginTop: 7,
              padding: "8px 10px",
              borderRadius: 8,
              background: "rgba(15, 23, 42, 0.72)",
              border: "1px solid rgba(251, 146, 60, 0.42)",
              fontSize: 11,
              lineHeight: 1.45,
            }}
          >
            <div style={{ fontWeight: 700, color: "#fb923c", marginBottom: 3 }}>
              🔥 CalculiX 2.22 ({ccxRes.n_elements.toLocaleString("es")} tets · {ccxRes.solve_time_s}s)
            </div>
            <div>
              Von Mises Pico: <strong>{ccxRes.peak_von_mises_mpa} MPa</strong> · Desp.: <strong>{ccxRes.max_disp_mm} mm</strong>
            </div>
            <div>
              SF XY: <strong>{ccxRes.sf_xy}×</strong> · SF Z: <strong style={{ color: ccxRes.sf_z >= 1.5 ? "#4ade80" : "#f87171" }}>{ccxRes.sf_z}×</strong>
              {ccxRes.buckle_lambda_cr != null && <> · <strong>λ_cr {ccxRes.buckle_lambda_cr}</strong></>}
              {ccxRes.f1_hz != null && <> · <strong>f1 {ccxRes.f1_hz} Hz</strong></>}
            </div>
          </div>
        )}

        <button
          type="button"
          className="btn-tool"
          disabled={duelsBusy}
          style={{ width: "100%", marginTop: 8, padding: "8px 10px", fontWeight: 600 }}
          onClick={runDuels}
        >
          {duelsBusy ? "🏆 Corriendo MuJoCo 4.0 (4 Duelos)..." : "🏆 Duelos Open-Source (4/4 MuJoCo)"}
        </button>

        {duelsRes && (
          <div
            style={{
              marginTop: 7,
              padding: "8px 10px",
              borderRadius: 8,
              background: "rgba(15, 23, 42, 0.72)",
              border: `1px solid ${duelsRes.duels_passed === duelsRes.duels_total ? "rgba(74, 222, 128, 0.45)" : "rgba(248, 113, 113, 0.45)"}`,
              fontSize: 11,
              lineHeight: 1.45,
            }}
          >
            <div style={{ fontWeight: 700, color: duelsRes.duels_passed === duelsRes.duels_total ? "#4ade80" : "#fbbf24", marginBottom: 4 }}>
              🏆 Duelos Open-Source: {duelsRes.duels_passed}/{duelsRes.duels_total} PASS ({duelsRes.total_failures} fallos)
            </div>
            {duelsRes.cards.map((c) => (
              <div key={c.id} style={{ display: "flex", justifyContent: "space-between", gap: 6 }}>
                <span style={{ opacity: 0.85 }}>{c.title.slice(0, 34)}</span>
                <strong style={{ color: c.passed ? "#4ade80" : "#f87171" }}>{c.passed ? "PASS" : "FAIL"}</strong>
              </div>
            ))}
          </div>
        )}
      </div>
    </div>
  );
};

const ScoreBadge: React.FC<{ label: string; value: string; sub: string; ok: boolean }> = ({ label, value, sub, ok }) => (
  <div
    style={{
      background: "rgba(15, 23, 42, 0.65)",
      border: `1px solid ${ok ? "rgba(34,197,94,0.4)" : "rgba(239,68,68,0.45)"}`,
      borderRadius: 8,
      padding: "7px 8px",
    }}
  >
    <div style={{ fontSize: 9.5, color: "var(--muted)", textTransform: "uppercase" }}>{label}</div>
    <div style={{ fontSize: 16, fontWeight: 800, color: ok ? "#4ade80" : "#f87171", marginTop: 2 }}>{value}</div>
    <div style={{ fontSize: 9.5, opacity: 0.78 }}>{sub}</div>
  </div>
);

export const AdversarialLabInspector: React.FC<{ result: AdversarialLabResponse | null }> = ({ result }) => {
  if (!result) {
    return (
      <div className="section-card">
        <div className="section-title"><span>⚔️ Laboratorio Adversarial v17.0</span></div>
        <p style={{ fontSize: 12, color: "var(--muted)", lineHeight: 1.5 }}>
          Selecciona cualquier dron certificado a la izquierda y pulsa <strong>Ejecutar Auditoría Completa</strong> para
          correr en vivo: <strong>Árbitro 100 pts</strong>, <strong>Circuito Extremo (5 pruebas)</strong>,{" "}
          <strong>Sobol 128 esquinas + Tsai-Wu 3D + Miner</strong>, <strong>MuJoCo 4.0</strong> y{" "}
          <strong>OrcaSlicer 2.5</strong>.
        </p>
      </div>
    );
  }

  const { standard, extreme, sobol, mujoco, orcaslicer } = result;
  const wc = sobol.worst_case_corner;

  return (
    <>
      <div className="section-card">
        <div className="section-title">
          <span>{result.name}</span>
          <span className="badge-tag">{extreme.tests_passed}/5 EXT</span>
        </div>

        <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 6, marginBottom: 10 }}>
          <ScoreBadge
            label="Árbitro Estándar"
            value={`${standard.total_score_100} / 100`}
            sub={`Modal ${standard.modal.f1_hz} Hz · Pf ${standard.monte_carlo.pf_structural_pct}%`}
            ok={standard.total_score_100 >= 85}
          />
          <ScoreBadge
            label="Circuito Extremo"
            value={`${extreme.extreme_score_100} / 100`}
            sub={`${extreme.tests_passed}/5 pruebas aprobadas`}
            ok={extreme.tests_passed === 5}
          />
          <ScoreBadge
            label="Sobol 128 Esquinas"
            value={`${sobol.survival_rate_pct}%`}
            sub={`Tsai-Wu FI ${sobol.envelope_extremes.max_tsai_wu_fi} · Miner D ${sobol.envelope_extremes.max_miner_damage_100}`}
            ok={sobol.survival_rate_pct >= 95}
          />
          <ScoreBadge
            label="MuJoCo 4.0 Twin"
            value={`${mujoco.mujoco_score_100} / 100`}
            sub={`${mujoco.scenarios_passed}/3 · Drop ${mujoco.drop_test.peak_impact_g}G`}
            ok={mujoco.scenarios_passed === 3}
          />
        </div>

        {/* 5 Extreme Gauntlet Tests */}
        <div style={{ fontSize: 10.5, fontWeight: 700, marginBottom: 5, textTransform: "uppercase", color: "var(--muted)" }}>
          Desglose Circuito Extremo (20 pts c/u)
        </div>
        {[
          ["T1 · Altitud + Viento", extreme.breakdown.t1_altitude_wind_20, `TWR ${extreme.details.twr_2500m} · Hover ${extreme.details.hover_throttle_2500m_pct}%`],
          ["T2 · Choque 40G Asim.", extreme.breakdown.t2_crash_40g_asym_20, `σ=${extreme.details.crash_40g_asym_stress_mpa} MPa · FS ${extreme.details.crash_40g_asym_sf}`],
          ["T3 · Modal Caliente", extreme.breakdown.t3_hot_modal_sweep_20, `f1=${extreme.details.hot_modes_hz[0]} Hz`],
          ["T4 · Fatiga 10⁶ + MC", extreme.breakdown.t4_hot_fatigue_mc_20, `FS ${extreme.details.fatigue_1e6_sf} · Pf ${extreme.details.hot_mc_pf_pct}%`],
          ["T5 · RTH 20% Bat.", extreme.breakdown.t5_low_batt_rth_20, `TWR 20%=${extreme.details.twr_low_batt_20pct}`],
        ].map(([label, pts, detail]) => {
          const pct = Math.min(100, (Number(pts) / 20) * 100);
          return (
            <div key={String(label)} style={{ marginBottom: 6 }}>
              <div style={{ display: "flex", justifyContent: "space-between", fontSize: 10.5 }}>
                <span>{label}</span>
                <strong>{pts}/20 <span style={{ opacity: 0.7, fontWeight: 400 }}>({detail})</span></strong>
              </div>
              <div style={{ height: 5, background: "rgba(255,255,255,0.08)", borderRadius: 4, overflow: "hidden", marginTop: 2 }}>
                <div style={{ width: `${pct}%`, height: "100%", background: pct >= 60 ? "#38bdf8" : "#f87171" }} />
              </div>
            </div>
          );
        })}
      </div>

      {/* Sobol Worst-Case + Tsai-Wu + OrcaSlicer */}
      <div className="section-card">
        <div className="section-title"><span>🔬 Peor Caso Sobol, Tsai-Wu &amp; OrcaSlicer</span></div>
        <div style={{ fontSize: 11, lineHeight: 1.5, color: "var(--muted)" }}>
          <div><strong>Peor Esquina Sobol:</strong> {wc.altitude_m} m · {wc.wind_kmh} km/h · {wc.ambient_temp_c} °C · +{wc.extra_payload_g} g</div>
          <div><strong>Tsai-Wu 3D:</strong> SR {wc.tsai_wu_sf} (FI {wc.tsai_wu_fi}, modo <code>{wc.tsai_wu_dominant_mode}</code>)</div>
          <div><strong>Palmgren-Miner:</strong> D₁₀₀ = {wc.miner_damage_100_flights} (vida {wc.miner_est_life_flights} vuelos)</div>
          <div><strong>Margen HDT / VRS:</strong> +{wc.hdt_margin_c} °C HDT · Descenso VRS ≤ {wc.vrs_max_safe_descent_ms} m/s</div>
          <div style={{ marginTop: 6, paddingTop: 6, borderTop: "1px solid rgba(255,255,255,0.08)" }}>
            <strong>OrcaSlicer 2.5:</strong> {orcaslicer.orcaslicer_3mf_ok ? "✅ .3MF OK" : "❌ FAIL"} · {orcaslicer.filament_mass_g} g · {orcaslicer.estimated_print_time_min} min · Voladizos {orcaslicer.overhang_gt45_pct}%
          </div>
        </div>

        {(extreme.discovered_failures.length > 0 || sobol.recommendations.length > 0) && (
          <div style={{ marginTop: 8, padding: 8, borderRadius: 6, background: "rgba(239,68,68,0.12)", fontSize: 10.5 }}>
            <strong>Hallazgos / Alertas:</strong>
            <ul style={{ margin: "4px 0 0 14px", padding: 0 }}>
              {[...extreme.discovered_failures, ...sobol.recommendations].map((w, i) => (
                <li key={i}>{w}</li>
              ))}
            </ul>
          </div>
        )}
      </div>
    </>
  );
};
