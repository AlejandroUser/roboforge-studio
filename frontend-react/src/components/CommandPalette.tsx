import React, { useEffect, useMemo, useRef, useState } from "react";
import type { ViewportTheme } from "./StudioSceneRig";

export interface CommandItem {
  id: string;
  label: string;
  category: string;
  keywords?: string;
  shortcut?: string;
  action: () => void;
}

export interface CommandPaletteProps {
  open: boolean;
  items: CommandItem[];
  onClose: () => void;
  onSetViewportTheme?: (theme: ViewportTheme) => void;
  onToggleZen?: () => void;
  onToggleXray?: () => void;
  onToggleSectionClip?: () => void;
  onToggleMeasure?: () => void;
  onToggleCadEdges?: () => void;
  onGoToWorkcell?: () => void;
}

function fuzzyMatch(query: string, text: string): boolean {
  const q = query.trim().toLowerCase();
  if (!q) return true;
  const hay = text.toLowerCase();
  if (hay.includes(q)) return true;
  // Token match
  const tokens = q.split(/\s+/).filter(Boolean);
  if (tokens.every((t) => hay.includes(t))) return true;
  // Subsequence fuzzy match
  let qi = 0;
  for (let i = 0; i < hay.length && qi < q.length; i++) {
    if (hay[i] === q[qi]) qi++;
  }
  return qi === q.length;
}

export const CommandPalette: React.FC<CommandPaletteProps> = ({
  open,
  items,
  onClose,
  onSetViewportTheme,
  onToggleZen,
  onToggleXray,
  onToggleSectionClip,
  onToggleMeasure,
  onToggleCadEdges,
  onGoToWorkcell,
}) => {
  const [query, setQuery] = useState("");
  const [activeIdx, setActiveIdx] = useState(0);
  const inputRef = useRef<HTMLInputElement | null>(null);

  const allItems = useMemo<CommandItem[]>(() => {
    const studioActions: CommandItem[] = [];
    if (onSetViewportTheme) {
      studioActions.push(
        {
          id: "studio-theme-solidworks",
          label: "Entorno: Estudio SOLIDWORKS",
          category: "Estudio",
          keywords: "solidworks claro light entorno tema estudio",
          action: () => onSetViewportTheme("solidworks"),
        },
        {
          id: "studio-theme-dark",
          label: "Entorno: Oscuro Industrial",
          category: "Estudio",
          keywords: "oscuro dark industrial entorno tema estudio",
          action: () => onSetViewportTheme("dark"),
        },
        {
          id: "studio-theme-fea",
          label: "Entorno: Inspección FEA",
          category: "Estudio",
          keywords: "fea blueprint analisis entorno tema",
          action: () => onSetViewportTheme("fea"),
        }
      );
    }
    if (onToggleZen) {
      studioActions.push({
        id: "studio-toggle-zen",
        label: "Alternar Modo Zen (Tab)",
        category: "Layout",
        keywords: "zen pantalla completa ocultar paneles",
        shortcut: "Tab",
        action: onToggleZen,
      });
    }
    if (onToggleXray) {
      studioActions.push({
        id: "studio-toggle-xray",
        label: "Alternar Rayos X (X)",
        category: "Vista",
        keywords: "rayos x xray transparente inspeccion",
        shortcut: "X",
        action: onToggleXray,
      });
    }
    if (onToggleSectionClip) {
      studioActions.push({
        id: "studio-toggle-section",
        label: "Alternar Plano de Corte",
        category: "Vista",
        keywords: "corte seccion clipping slice plano",
        action: onToggleSectionClip,
      });
    }
    if (onToggleMeasure) {
      studioActions.push({
        id: "studio-toggle-measure",
        label: "Alternar Medición 3D (M)",
        category: "Herramienta",
        keywords: "medir distancia caliper regla mm",
        shortcut: "M",
        action: onToggleMeasure,
      });
    }
    if (onToggleCadEdges) {
      studioActions.push({
        id: "studio-toggle-edges",
        label: "Alternar Aristas CAD (E)",
        category: "Vista",
        keywords: "aristas cad edges solidworks bordes",
        shortcut: "E",
        action: onToggleCadEdges,
      });
    }
    if (onGoToWorkcell) {
      studioActions.push({
        id: "studio-go-workcell",
        label: "Ir a Célula / Cadena Multi-Brazo",
        category: "Módulo",
        keywords: "workcell celula cadena mujoco brazos planta oem",
        action: onGoToWorkcell,
      });
    }

    const existingIds = new Set(studioActions.map((s) => s.id));
    return [...studioActions, ...items.filter((i) => !existingIds.has(i.id))];
  }, [
    items,
    onSetViewportTheme,
    onToggleZen,
    onToggleXray,
    onToggleSectionClip,
    onToggleMeasure,
    onToggleCadEdges,
    onGoToWorkcell,
  ]);

  const filtered = useMemo(() => {
    return allItems.filter((item) =>
      fuzzyMatch(query, `${item.label} ${item.category} ${item.keywords || ""}`)
    );
  }, [allItems, query]);

  useEffect(() => {
    if (open) {
      setQuery("");
      setActiveIdx(0);
      setTimeout(() => inputRef.current?.focus(), 10);
    }
  }, [open]);

  useEffect(() => {
    setActiveIdx(0);
  }, [query]);

  if (!open) return null;

  const runItem = (item: CommandItem) => {
    onClose();
    item.action();
  };

  return (
    <div
      className="cmdk-backdrop"
      onClick={(e) => {
        if (e.target === e.currentTarget) onClose();
      }}
      role="dialog"
      aria-modal="true"
      aria-label="Paleta de Comandos RoboForge"
    >
      <div className="cmdk-modal">
        <div className="cmdk-search-row">
          <span className="cmdk-icon">⌘</span>
          <input
            ref={inputRef}
            type="text"
            className="cmdk-input"
            placeholder="Buscar brazos (Mars-Mini, Franka Panda...), familias (FPV, Rover, Hélice), vistas o exportar..."
            value={query}
            onChange={(e) => setQuery(e.target.value)}
            onKeyDown={(e) => {
              if (e.key === "Escape") {
                e.preventDefault();
                onClose();
              } else if (e.key === "ArrowDown") {
                e.preventDefault();
                setActiveIdx((i) => (filtered.length ? (i + 1) % filtered.length : 0));
              } else if (e.key === "ArrowUp") {
                e.preventDefault();
                setActiveIdx((i) => (filtered.length ? (i - 1 + filtered.length) % filtered.length : 0));
              } else if (e.key === "Enter" && filtered[activeIdx]) {
                e.preventDefault();
                runItem(filtered[activeIdx]);
              }
            }}
          />
          <kbd className="cmdk-kbd">ESC</kbd>
        </div>

        <div className="cmdk-list">
          {filtered.length === 0 ? (
            <div className="cmdk-empty">Sin coincidencias para «{query}».</div>
          ) : (
            filtered.slice(0, 18).map((item, idx) => (
              <button
                key={item.id}
                type="button"
                className={`cmdk-item ${idx === activeIdx ? "active" : ""}`}
                onMouseEnter={() => setActiveIdx(idx)}
                onClick={() => runItem(item)}
              >
                <div className="cmdk-item-main">
                  <span className="cmdk-cat">{item.category}</span>
                  <span className="cmdk-label">{item.label}</span>
                </div>
                {item.shortcut && <kbd className="cmdk-kbd">{item.shortcut}</kbd>}
              </button>
            ))
          )}
        </div>

        <div className="cmdk-foot">
          <span>↑↓ Navegar</span>
          <span>↵ Ejecutar</span>
          <span>Tab Zen · X Rayos X · M Medir · E Aristas · 1/3/7/0/F Vistas</span>
        </div>
      </div>
    </div>
  );
};
