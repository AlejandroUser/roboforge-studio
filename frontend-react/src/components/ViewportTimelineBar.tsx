import React from "react";
import type { ViewportTheme } from "./StudioSceneRig";

export interface ViewportTimelineBarProps {
  framesCount: number;
  currentFrameIdx: number;
  currentTimeS: number;
  totalTimeS: number;
  playing: boolean;
  speed: number;
  dMinMm: number;
  minClearanceMm: number;
  onTogglePlay?: () => void;
  onSeekFrame: (idx: number) => void;
  onSpeedChange?: (speed: number) => void;
  theme?: ViewportTheme;
}

const SPEED_OPTIONS = [0.25, 0.5, 1, 2] as const;

export const ViewportTimelineBar: React.FC<ViewportTimelineBarProps> = ({
  framesCount,
  currentFrameIdx,
  currentTimeS,
  totalTimeS,
  playing,
  speed,
  dMinMm,
  minClearanceMm,
  onTogglePlay,
  onSeekFrame,
  onSpeedChange,
  theme = "solidworks",
}) => {
  const isLight = theme === "solidworks";
  const maxIdx = Math.max(0, framesCount - 1);
  const clampedIdx = Math.min(maxIdx, Math.max(0, currentFrameIdx));

  const clearanceColor =
    dMinMm < minClearanceMm
      ? "#ef4444"
      : dMinMm < minClearanceMm * 1.5
      ? "#f59e0b"
      : "#22c55e";

  const pillBg = isLight ? "rgba(248, 250, 252, 0.90)" : "rgba(15, 23, 42, 0.86)";
  const pillBorder = isLight ? "rgba(148, 163, 184, 0.65)" : "rgba(71, 85, 105, 0.65)";
  const textColor = isLight ? "#0f172a" : "#e2e8f0";
  const mutedText = isLight ? "#475569" : "#94a3b8";
  const btnBg = isLight ? "rgba(226, 232, 240, 0.9)" : "rgba(30, 41, 59, 0.9)";
  const btnBorder = isLight ? "rgba(148, 163, 184, 0.6)" : "rgba(71, 85, 105, 0.65)";

  return (
    <div
      style={{
        position: "absolute",
        bottom: 14,
        left: "50%",
        transform: "translateX(-50%)",
        zIndex: 15,
        display: "flex",
        alignItems: "center",
        gap: 10,
        padding: "7px 14px",
        borderRadius: 999,
        background: pillBg,
        border: `1px solid ${pillBorder}`,
        backdropFilter: "blur(10px)",
        WebkitBackdropFilter: "blur(10px)",
        boxShadow: isLight
          ? "0 8px 24px rgba(15, 23, 42, 0.14)"
          : "0 8px 24px rgba(0, 0, 0, 0.45)",
        color: textColor,
        fontSize: 12,
        maxWidth: "calc(100% - 28px)",
        pointerEvents: "auto",
        userSelect: "none",
      }}
    >
      {/* Play / Pause Button */}
      <button
        type="button"
        onClick={onTogglePlay}
        title={playing ? "Pausar simulación" : "Reproducir simulación"}
        aria-label={playing ? "Pause" : "Play"}
        style={{
          display: "inline-flex",
          alignItems: "center",
          justifyContent: "center",
          width: 28,
          height: 28,
          borderRadius: "50%",
          border: "none",
          background: playing ? "#0284c7" : "#10b981",
          color: "#ffffff",
          cursor: "pointer",
          fontSize: 11,
          fontWeight: 700,
          flexShrink: 0,
        }}
      >
        {playing ? "❚❚" : "▶"}
      </button>

      {/* Frame Scrubber */}
      <input
        type="range"
        min={0}
        max={maxIdx}
        step={1}
        value={clampedIdx}
        onChange={(e) => onSeekFrame(Number(e.target.value))}
        aria-label="Timeline scrubber"
        style={{
          width: 170,
          accentColor: "#0ea5e9",
          cursor: "pointer",
          margin: 0,
        }}
      />

      {/* Time Readout */}
      <span
        style={{
          fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace",
          fontVariantNumeric: "tabular-nums",
          fontSize: 11,
          color: mutedText,
          whiteSpace: "nowrap",
        }}
      >
        t ={" "}
        <strong style={{ color: textColor }}>{currentTimeS.toFixed(2)}</strong> /{" "}
        {totalTimeS.toFixed(2)} s
      </span>

      {/* Speed Selector */}
      <div
        style={{
          display: "inline-flex",
          alignItems: "center",
          gap: 3,
          paddingLeft: 4,
          borderLeft: `1px solid ${pillBorder}`,
        }}
      >
        {SPEED_OPTIONS.map((opt) => {
          const active = Math.abs(speed - opt) < 0.01;
          return (
            <button
              key={opt}
              type="button"
              onClick={() => onSpeedChange?.(opt)}
              style={{
                padding: "2px 6px",
                borderRadius: 6,
                border: `1px solid ${active ? "#0284c7" : btnBorder}`,
                background: active ? "#0284c7" : btnBg,
                color: active ? "#ffffff" : textColor,
                fontSize: 10,
                fontWeight: active ? 700 : 500,
                cursor: "pointer",
                lineHeight: 1.4,
              }}
            >
              {opt}×
            </button>
          );
        })}
      </div>

      {/* Live Clearance Indicator */}
      <div
        style={{
          display: "inline-flex",
          alignItems: "center",
          gap: 5,
          paddingLeft: 8,
          borderLeft: `1px solid ${pillBorder}`,
          fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace",
          fontVariantNumeric: "tabular-nums",
          fontSize: 11,
          whiteSpace: "nowrap",
        }}
        title={`Holgura mínima requerida: ${minClearanceMm.toFixed(0)} mm`}
      >
        <span
          style={{
            width: 8,
            height: 8,
            borderRadius: "50%",
            background: clearanceColor,
            boxShadow: `0 0 6px ${clearanceColor}`,
            display: "inline-block",
          }}
        />
        <span style={{ color: mutedText }}>d_min</span>
        <strong style={{ color: clearanceColor }}>{dMinMm.toFixed(1)} mm</strong>
      </div>
    </div>
  );
};
