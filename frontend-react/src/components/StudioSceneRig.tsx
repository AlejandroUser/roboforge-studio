import React, { useMemo } from "react";
import {
  ContactShadows,
  Environment,
  GizmoHelper,
  GizmoViewcube,
  Grid,
  Html,
  Lightformer,
  Line,
} from "@react-three/drei";

export type ViewportTheme = "solidworks" | "dark" | "fea";

export interface SectionClipConfig {
  enabled: boolean;
  axis: "x" | "y" | "z";
  position: number;
}

export interface MeasurePair {
  p1: [number, number, number] | null;
  p2: [number, number, number] | null;
}

export const VIEWPORT_THEME_BG: Record<ViewportTheme, string> = {
  solidworks: "#e2e8f0",
  dark: "#0b101b",
  fea: "#151b26",
};

export interface StudioSceneRigProps {
  theme?: ViewportTheme;
  floorY?: number;
  gridSize?: number;
  gridCellSize?: number;
  gridSectionSize?: number;
  gridFadeDistance?: number;
  lightScale?: number;
  shadowScale?: number;
  showGrid?: boolean;
  showViewcube?: boolean;
}

export const StudioSceneRig: React.FC<StudioSceneRigProps> = ({
  theme = "solidworks",
  floorY = 0,
  gridSize = 10,
  gridCellSize,
  gridSectionSize,
  gridFadeDistance,
  lightScale = 1,
  shadowScale,
  showGrid = true,
  showViewcube = true,
}) => {
  const isLight = theme === "solidworks";
  const bgColor = VIEWPORT_THEME_BG[theme];

  const gridColors = useMemo(() => {
    if (theme === "solidworks") {
      return { cell: "#cbd5e1", section: "#94a3b8" };
    }
    if (theme === "fea") {
      return { cell: "#243044", section: "#475569" };
    }
    return { cell: "#1e293b", section: "#334155" };
  }, [theme]);

  const resolvedCellSize = gridCellSize ?? (gridSize > 14 ? 0.5 : 0.25);
  const resolvedSectionSize = gridSectionSize ?? (gridSize > 14 ? 2.0 : 1.0);
  const resolvedFadeDistance = gridFadeDistance ?? Math.max(8, gridSize * 1.15);
  const resolvedShadowScale = shadowScale ?? Math.max(6, gridSize * 0.85);
  const ls = Math.max(0.6, lightScale);

  return (
    <>
      <color attach="background" args={[bgColor]} />

      {/* Procedural Studio Softbox IBL for crisp metallic PBR reflections */}
      <Environment resolution={256} frames={1}>
        {/* Overhead warm-white key softbox */}
        <Lightformer
          form="rect"
          intensity={isLight ? 2.3 : 1.85}
          color="#fff9f0"
          position={[0, 6, 1]}
          rotation={[Math.PI / 2, 0, 0]}
          scale={[10, 10, 1]}
        />
        {/* Left cool fill softbox */}
        <Lightformer
          form="rect"
          intensity={isLight ? 1.45 : 1.2}
          color="#dbeafe"
          position={[-6, 2.5, 2]}
          rotation={[0, Math.PI / 2, 0]}
          scale={[8, 4.5, 1]}
        />
        {/* Right crisp rim softbox */}
        <Lightformer
          form="rect"
          intensity={isLight ? 1.8 : 1.55}
          color="#f0f9ff"
          position={[6, 3.5, -3]}
          rotation={[0, -Math.PI / 2.4, 0]}
          scale={[6.5, 4, 1]}
        />
      </Environment>

      {/* Balanced studio key + cool fill + soft hemisphere */}
      <hemisphereLight
        args={[
          isLight ? "#f8fafc" : "#cbd5e1",
          isLight ? "#94a3b8" : "#1e293b",
          isLight ? 0.65 : 0.38,
        ]}
      />
      <directionalLight
        position={[2.8 * ls, 4.4 * ls, 2.6 * ls]}
        intensity={isLight ? 1.4 : 1.25}
        color="#fffcf5"
        castShadow
        shadow-mapSize={[1024, 1024]}
        shadow-bias={-0.0004}
      />
      <directionalLight
        position={[-2.6 * ls, 2.6 * ls, -2.2 * ls]}
        intensity={isLight ? 0.5 : 0.45}
        color="#7dd3fc"
      />

      {showGrid && (
        <Grid
          position={[0, floorY, 0]}
          args={[gridSize, gridSize]}
          cellSize={resolvedCellSize}
          sectionSize={resolvedSectionSize}
          fadeDistance={resolvedFadeDistance}
          cellColor={gridColors.cell}
          sectionColor={gridColors.section}
        />
      )}

      {/* Baked once (frames=1) for crisp grounding at 60 FPS */}
      <ContactShadows
        position={[0, floorY + 0.001, 0]}
        opacity={isLight ? 0.36 : 0.45}
        scale={resolvedShadowScale}
        blur={2.1}
        far={2.5}
        frames={1}
      />

      {showViewcube && (
        <GizmoHelper alignment="top-right" margin={[68, 68]}>
          <GizmoViewcube
            color={isLight ? "#f1f5f9" : "#1e293b"}
            textColor={isLight ? "#0f172a" : "#e2e8f0"}
            strokeColor={isLight ? "#94a3b8" : "#475569"}
            hoverColor="#38bdf8"
          />
        </GizmoHelper>
      )}
    </>
  );
};

export interface MeasureOverlayProps {
  pair: MeasurePair;
  unitScaleToMm?: number;
  theme?: ViewportTheme;
  onClear?: () => void;
}

export const MeasureOverlay: React.FC<MeasureOverlayProps> = ({
  pair,
  unitScaleToMm = 1000,
  theme = "solidworks",
  onClear,
}) => {
  const { p1, p2 } = pair;
  const isLight = theme === "solidworks";

  const metrics = useMemo(() => {
    if (!p1 || !p2) return null;
    const dx = (p2[0] - p1[0]) * unitScaleToMm;
    const dy = (p2[1] - p1[1]) * unitScaleToMm;
    const dz = (p2[2] - p1[2]) * unitScaleToMm;
    const dist = Math.hypot(dx, dy, dz);
    const mid: [number, number, number] = [
      (p1[0] + p2[0]) * 0.5,
      (p1[1] + p2[1]) * 0.5,
      (p1[2] + p2[2]) * 0.5,
    ];
    return { dx, dy, dz, dist, mid };
  }, [p1, p2, unitScaleToMm]);

  if (!p1 && !p2) return null;

  return (
    <group userData={{ skipCadEdges: true, skipMeasure: true }}>
      {p1 && (
        <mesh position={p1} userData={{ skipCadEdges: true, skipMeasure: true }}>
          <sphereGeometry args={[0.014, 16, 16]} />
          <meshStandardMaterial
            color="#06b6d4"
            emissive="#22d3ee"
            emissiveIntensity={0.65}
            roughness={0.25}
          />
        </mesh>
      )}

      {p2 && (
        <mesh position={p2} userData={{ skipCadEdges: true, skipMeasure: true }}>
          <sphereGeometry args={[0.014, 16, 16]} />
          <meshStandardMaterial
            color="#f59e0b"
            emissive="#fbbf24"
            emissiveIntensity={0.65}
            roughness={0.25}
          />
        </mesh>
      )}

      {p1 && p2 && metrics && (
        <>
          <Line
            points={[p1, p2]}
            color={isLight ? "#0284c7" : "#38bdf8"}
            lineWidth={2.5}
          />
          <Html position={metrics.mid} center zIndexRange={[30, 0]}>
            <div
              style={{
                background: isLight ? "rgba(15, 23, 42, 0.92)" : "rgba(15, 23, 42, 0.94)",
                color: "#f8fafc",
                border: "1px solid rgba(56, 189, 248, 0.7)",
                borderRadius: 8,
                padding: "5px 9px",
                fontSize: 11,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace",
                lineHeight: 1.35,
                whiteSpace: "nowrap",
                boxShadow: "0 6px 18px rgba(0, 0, 0, 0.32)",
                pointerEvents: "auto",
                display: "flex",
                alignItems: "center",
                gap: 8,
              }}
            >
              <div>
                <div style={{ fontWeight: 700, color: "#38bdf8", fontSize: 12 }}>
                  {metrics.dist.toFixed(1)} mm
                </div>
                <div style={{ color: "#cbd5e1", fontSize: 10 }}>
                  ΔX {metrics.dx.toFixed(1)} · ΔY {metrics.dy.toFixed(1)} · ΔZ {metrics.dz.toFixed(1)} mm
                </div>
              </div>
              {onClear && (
                <button
                  type="button"
                  onClick={(e) => {
                    e.stopPropagation();
                    onClear();
                  }}
                  title="Limpiar medición (Esc)"
                  style={{
                    background: "rgba(51, 65, 85, 0.85)",
                    color: "#e2e8f0",
                    border: "1px solid rgba(148, 163, 184, 0.45)",
                    borderRadius: 4,
                    width: 18,
                    height: 18,
                    lineHeight: "14px",
                    padding: 0,
                    cursor: "pointer",
                    fontSize: 11,
                    fontWeight: 700,
                  }}
                >
                  ×
                </button>
              )}
            </div>
          </Html>
        </>
      )}
    </group>
  );
};
