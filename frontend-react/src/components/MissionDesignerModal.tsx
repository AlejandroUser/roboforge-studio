import React, { useState } from "react";
import { api } from "../api";
import type { MissionDesignerResponse } from "../types";

const EXAMPLE_MISSIONS = [
  {
    label: "⚙️ Actuador QDD 31 N·m",
    prompt: "Actuador planetario QDD heavy-duty de alto par 31 Nm en PA12-CF para cuadrúpedo",
  },
  {
    label: "🦾 Garra Robótica ISO",
    prompt: "Garra robótica paralela con brida ISO 50 mm en PA12-CF para brazo manipulador",
  },
  {
    label: "🚗 Rover URC 6WD",
    prompt: "Rover URC 6WD Rocker-Bogie para Marte y arena con pendiente extrema",
  },
  {
    label: "✈️ VTOL 85 km sigilo",
    prompt: "Aeronave VTOL silenciosa de largo alcance de 85 km y 90 minutos de autonomía a 2500 m",
  },
  {
    label: "🌊 ROV Submarino 100 m",
    prompt: "ROV submarino para exploración a 100 metros de profundidad con propulsores toroidales",
  },
  {
    label: "🤫 Dron sigilo 3,000 m",
    prompt: "Dron silencioso con hélices toroidales para volar a 3000 metros con 350g de cámara",
  },
];

interface MissionDesignerModalProps {
  open: boolean;
  onClose: () => void;
  onSolved: (res: MissionDesignerResponse) => void;
  onStatus?: (msg: string) => void;
}

export const MissionDesignerModal: React.FC<MissionDesignerModalProps> = ({
  open,
  onClose,
  onSolved,
  onStatus,
}) => {
  const [prompt, setPrompt] = useState(EXAMPLE_MISSIONS[0].prompt);
  const [busy, setBusy] = useState(false);
  const [result, setResult] = useState<MissionDesignerResponse | null>(null);
  const [error, setError] = useState<string | null>(null);

  if (!open) return null;

  const handleSolve = async (overridePrompt?: string, refineCurrent = false) => {
    const p = (overridePrompt ?? prompt).trim();
    if (!p) return;
    setBusy(true);
    setError(null);
    onStatus?.(
      refineCurrent
        ? "🧠 Prompt-to-Robot refinando diseño actual (multi-turno)..."
        : "🧠 Prompt-to-Robot analizando misión en 10 familias y diseñando en bucle cerrado..."
    );
    try {
      const res = await api.solveMissionDesigner({
        prompt: p,
        printer_id: "bambu_x1c",
        previous_design: refineCurrent && result ? result : undefined,
      });
      setResult(res);
      onSolved(res);
      onStatus?.(`🧠 ${res.name} diseñado y verificado (DFM ${res.dfm_status.toUpperCase()}).`);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setError(msg);
      onStatus?.(`Error en Prompt-to-Robot: ${msg}`);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div
      role="dialog"
      aria-modal="true"
      aria-label="Prompt-to-Robot"
      style={{
        position: "fixed",
        inset: 0,
        zIndex: 90,
        background: "rgba(2, 6, 23, 0.72)",
        backdropFilter: "blur(6px)",
        display: "flex",
        alignItems: "center",
        justifyContent: "center",
        padding: 16,
      }}
      onClick={(e) => {
        if (e.target === e.currentTarget) onClose();
      }}
    >
      <div
        style={{
          width: "min(720px, 95vw)",
          maxHeight: "88vh",
          overflowY: "auto",
          background: "#0f172a",
          border: "1px solid rgba(56, 189, 248, 0.35)",
          borderRadius: 12,
          padding: 18,
          boxShadow: "0 24px 60px rgba(0,0,0,0.55)",
          color: "#f8fafc",
        }}
      >
        <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 10 }}>
          <div>
            <strong style={{ fontSize: 16 }}>🧠 Prompt-to-Robot · Multi-Turno v24.0</strong>
            <div style={{ fontSize: 11.5, color: "#94a3b8" }}>
              100% offline · 10 familias certificadas + refinamiento iterativo multi-turno en bucle cerrado
            </div>
          </div>
          <button type="button" className="btn-tool" onClick={onClose}>✕</button>
        </div>

        <div style={{ display: "flex", flexWrap: "wrap", gap: 6, marginBottom: 10 }}>
          {EXAMPLE_MISSIONS.map((ex) => (
            <button
              key={ex.label}
              type="button"
              className="btn-tool"
              style={{ fontSize: 11, padding: "5px 8px" }}
              onClick={() => setPrompt(ex.prompt)}
            >
              {ex.label}
            </button>
          ))}
        </div>

        <textarea
          value={prompt}
          onChange={(e) => setPrompt(e.target.value)}
          rows={3}
          placeholder="Describe tu misión (ej. dron silencioso para 1.5 kg a 2500 m durante 60 minutos...)"
          style={{
            width: "100%",
            background: "rgba(15, 23, 42, 0.9)",
            border: "1px solid rgba(148, 163, 184, 0.3)",
            borderRadius: 8,
            color: "#f8fafc",
            padding: 10,
            fontSize: 12.5,
            resize: "vertical",
            marginBottom: 10,
          }}
        />

        <div style={{ display: "flex", gap: 8, marginBottom: 12 }}>
          <button
            type="button"
            className="btn-primary"
            disabled={busy}
            style={{ flex: 1, padding: "10px 14px", fontWeight: 700 }}
            onClick={() => handleSolve(undefined, false)}
          >
            {busy ? "🧠 Diseñando CAD 3D + Auditando Física..." : "🧠 Diseñar Robot / Dron Autónomamente"}
          </button>
          {result && (
            <button
              type="button"
              className="btn-tool"
              disabled={busy}
              style={{ padding: "10px 12px", fontWeight: 600 }}
              onClick={() => handleSolve(undefined, true)}
            >
              🔄 Refinar Actual
            </button>
          )}
          {result && (
            <button type="button" className="btn-tool" onClick={onClose}>
              Ver en Visor 3D →
            </button>
          )}
        </div>

        {error && (
          <div style={{ padding: 10, borderRadius: 8, background: "rgba(239,68,68,0.16)", color: "#fca5a5", fontSize: 12, marginBottom: 10 }}>
            {error}
          </div>
        )}

        {result && (
          <div style={{ background: "rgba(30, 41, 59, 0.55)", border: "1px solid rgba(255,255,255,0.08)", borderRadius: 10, padding: 12 }}>
            <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 8 }}>
              <strong style={{ fontSize: 14 }}>{result.name}</strong>
              <span className="badge-tag" style={{ background: result.dfm_status === "pass" ? "rgba(34,197,94,0.22)" : "rgba(245,158,11,0.22)", color: result.dfm_status === "pass" ? "#4ade80" : "#fbbf24" }}>
                DFM {result.dfm_status.toUpperCase()} · {result.selected_family}
              </span>
            </div>

            <div style={{ fontSize: 11.5, color: "#cbd5e1", marginBottom: 8 }}>{result.rationale}</div>

            <div style={{ fontSize: 10.5, color: "#94a3b8", marginBottom: 8 }}>
              <strong>Historial de Auto-Corrección:</strong>
              <ul style={{ margin: "4px 0 0 16px", padding: 0 }}>
                {result.iteration_log.map((step, i) => (
                  <li key={i}>{step}</li>
                ))}
              </ul>
            </div>

            <div style={{ display: "grid", gridTemplateColumns: "repeat(4, 1fr)", gap: 6, marginBottom: 10 }}>
              {Object.entries(result.metrics).slice(0, 8).map(([k, v]) => (
                <div key={k} style={{ background: "rgba(15,23,42,0.7)", borderRadius: 6, padding: "5px 7px" }}>
                  <div style={{ fontSize: 9, color: "#94a3b8", textTransform: "uppercase" }}>{k.replace(/_/g, " ")}</div>
                  <div style={{ fontSize: 12.5, fontWeight: 700 }}>{String(v)}</div>
                </div>
              ))}
            </div>

            <div style={{ display: "flex", flexWrap: "wrap", gap: 6 }}>
              {Object.entries(result.downloads).map(([k, url]) =>
                url ? (
                  <a key={k} href={url} download className="btn-tool" style={{ fontSize: 11, textDecoration: "none" }}>
                    ⬇ Descargar .{k.toUpperCase()}
                  </a>
                ) : null
              )}
            </div>
          </div>
        )}
      </div>
    </div>
  );
};
