import React, { useId, useMemo, useRef, useState } from "react";

export interface ThermalOdeChartProps {
  tempCurveS: number[];
  tempCurveC: number[];
  housingCurveC?: number[];
  status?: string;
  timeTo130cS?: number | null;
  limitClassFC?: number;
  limitClassHC?: number;
}

export interface ClearanceTimelineChartProps {
  frames: Array<{ t: number; d_min_mm: number }>;
  minClearanceReqMm: number;
  currentFrameIdx?: number;
  onSeekFrame?: (idx: number) => void;
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function findNearestIndex(xs: number[], target: number): number {
  if (xs.length <= 1) return 0;
  let lo = 0;
  let hi = xs.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (xs[mid] < target) lo = mid + 1;
    else hi = mid;
  }
  if (lo > 0 && Math.abs(xs[lo - 1] - target) <= Math.abs(xs[lo] - target)) {
    return lo - 1;
  }
  return lo;
}

function statusBadgeStyle(status?: string): { color: string; bg: string; border: string } {
  const s = (status ?? "").toUpperCase();
  if (s === "OK" || s === "SAFE" || s === "PASS") {
    return {
      color: "#4ade80",
      bg: "rgba(34, 197, 94, 0.14)",
      border: "rgba(74, 222, 128, 0.4)",
    };
  }
  if (s === "WARNING" || s === "WARN" || s === "CLASS_F") {
    return {
      color: "#fbbf24",
      bg: "rgba(245, 158, 11, 0.14)",
      border: "rgba(251, 191, 36, 0.4)",
    };
  }
  return {
    color: "#f87171",
    bg: "rgba(239, 68, 68, 0.16)",
    border: "rgba(248, 113, 113, 0.45)",
  };
}

export const ThermalOdeChart: React.FC<ThermalOdeChartProps> = ({
  tempCurveS,
  tempCurveC,
  housingCurveC,
  status,
  timeTo130cS,
  limitClassFC = 130,
  limitClassHC = 155,
}) => {
  const uid = useId().replace(/:/g, "");
  const svgRef = useRef<SVGSVGElement | null>(null);
  const [hoverIdx, setHoverIdx] = useState<number | null>(null);

  const W = 300;
  const H = 116;
  const padL = 32;
  const padR = 10;
  const padT = 13;
  const padB = 19;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;

  const n = Math.min(tempCurveS.length, tempCurveC.length);

  const chart = useMemo(() => {
    if (n === 0) return null;
    const xs = tempCurveS.slice(0, n);
    const tw = tempCurveC.slice(0, n);
    const th =
      housingCurveC && housingCurveC.length >= n
        ? housingCurveC.slice(0, n)
        : housingCurveC && housingCurveC.length > 0
          ? housingCurveC
          : null;

    const tMin = xs[0];
    const tMax = xs[n - 1] > tMin ? xs[n - 1] : tMin + 1;

    let dataMin = Infinity;
    let dataMax = -Infinity;
    for (let i = 0; i < n; i++) {
      if (tw[i] < dataMin) dataMin = tw[i];
      if (tw[i] > dataMax) dataMax = tw[i];
      if (th && i < th.length) {
        if (th[i] < dataMin) dataMin = th[i];
        if (th[i] > dataMax) dataMax = th[i];
      }
    }

    const yMin = Math.max(0, Math.floor(Math.min(20, dataMin - 5) / 10) * 10);
    const yMax = Math.ceil(Math.max(limitClassHC + 15, dataMax + 10) / 10) * 10;
    const ySpan = Math.max(10, yMax - yMin);

    const toX = (t: number) => padL + ((t - tMin) / (tMax - tMin)) * plotW;
    const toY = (c: number) => padT + (1 - (c - yMin) / ySpan) * plotH;

    const twPts = tw.map((c, i) => `${toX(xs[i]).toFixed(1)},${toY(c).toFixed(1)}`);
    const twLine = twPts.join(" ");
    const baselineY = (padT + plotH).toFixed(1);
    const twArea =
      `M ${toX(xs[0]).toFixed(1)},${baselineY} ` +
      twPts.map((p) => `L ${p}`).join(" ") +
      ` L ${toX(xs[n - 1]).toFixed(1)},${baselineY} Z`;

    const thLine = th
      ? th
          .slice(0, n)
          .map((c, i) => `${toX(xs[i]).toFixed(1)},${toY(c).toFixed(1)}`)
          .join(" ")
      : null;

    // Generate 4 clean Y grid ticks
    const step = Math.max(20, Math.round(ySpan / 4 / 10) * 10);
    const yTicks: number[] = [];
    for (let v = yMin; v <= yMax; v += step) {
      yTicks.push(v);
    }
    if (yTicks[yTicks.length - 1] !== yMax && yMax - yTicks[yTicks.length - 1] >= step * 0.4) {
      yTicks.push(yMax);
    }

    const xTicks = [tMin, tMin + (tMax - tMin) * 0.5, tMax];

    return {
      xs,
      tw,
      th,
      tMin,
      tMax,
      yMin,
      yMax,
      toX,
      toY,
      twLine,
      twArea,
      thLine,
      yTicks,
      xTicks,
    };
  }, [tempCurveS, tempCurveC, housingCurveC, n, limitClassHC, plotW, plotH]);

  const handleMouseMove = (e: React.MouseEvent<SVGSVGElement>) => {
    if (!chart || !svgRef.current) return;
    const rect = svgRef.current.getBoundingClientRect();
    if (rect.width <= 0) return;
    const svgX = ((e.clientX - rect.left) / rect.width) * W;
    const frac = clamp((svgX - padL) / plotW, 0, 1);
    const targetT = chart.tMin + frac * (chart.tMax - chart.tMin);
    setHoverIdx(findNearestIndex(chart.xs, targetT));
  };

  const badge = status ? statusBadgeStyle(status) : null;

  return (
    <div
      style={{
        background: "rgba(9, 14, 24, 0.72)",
        border: "1px solid rgba(148, 163, 184, 0.16)",
        borderRadius: 8,
        padding: "6px 8px 4px",
        display: "flex",
        flexDirection: "column",
        gap: 4,
      }}
    >
      <div
        style={{
          display: "flex",
          justifyContent: "space-between",
          alignItems: "center",
          gap: 6,
          fontSize: 10,
          color: "#cbd5e1",
        }}
      >
        <div style={{ display: "flex", alignItems: "center", gap: 8, flexWrap: "wrap" }}>
          <span style={{ fontWeight: 600, letterSpacing: "0.02em", color: "#e2e8f0" }}>
            ODE Térmica
          </span>
          <span style={{ display: "inline-flex", alignItems: "center", gap: 3 }}>
            <span
              style={{
                width: 7,
                height: 2,
                background: "#f97316",
                borderRadius: 1,
                display: "inline-block",
              }}
            />
            <span style={{ color: "#fdba74", fontFamily: "monospace" }}>T_w</span>
          </span>
          {chart?.th && (
            <span style={{ display: "inline-flex", alignItems: "center", gap: 3 }}>
              <span
                style={{
                  width: 7,
                  height: 2,
                  background: "#38bdf8",
                  borderRadius: 1,
                  display: "inline-block",
                }}
              />
              <span style={{ color: "#7dd3fc", fontFamily: "monospace" }}>T_h</span>
            </span>
          )}
        </div>
        <div style={{ display: "flex", alignItems: "center", gap: 5 }}>
          {timeTo130cS != null && (
            <span style={{ color: "#f87171", fontFamily: "monospace", fontSize: 9.5 }}>
              t130={timeTo130cS.toFixed(0)}s
            </span>
          )}
          {badge && status && (
            <span
              style={{
                fontSize: 9,
                fontWeight: 700,
                padding: "1px 5px",
                borderRadius: 999,
                color: badge.color,
                background: badge.bg,
                border: `1px solid ${badge.border}`,
              }}
            >
              {status}
            </span>
          )}
        </div>
      </div>

      {!chart ? (
        <div
          style={{
            height: 82,
            display: "flex",
            alignItems: "center",
            justifyContent: "center",
            fontSize: 10.5,
            color: "#64748b",
            fontFamily: "monospace",
          }}
        >
          Sin datos de curva térmica
        </div>
      ) : (
        <svg
          ref={svgRef}
          viewBox={`0 0 ${W} ${H}`}
          style={{
            width: "100%",
            height: "auto",
            display: "block",
            cursor: "crosshair",
            userSelect: "none",
          }}
          onMouseMove={handleMouseMove}
          onMouseLeave={() => setHoverIdx(null)}
          role="img"
          aria-label="Gráfica de temperatura térmica ODE de devanado y carcasa"
        >
          <defs>
            <linearGradient id={`tw-stroke-${uid}`} x1="0%" y1="0%" x2="100%" y2="0%">
              <stop offset="0%" stopColor="#f97316" />
              <stop offset="100%" stopColor="#ef4444" />
            </linearGradient>
            <linearGradient id={`tw-fill-${uid}`} x1="0%" y1="0%" x2="0%" y2="100%">
              <stop offset="0%" stopColor="#f97316" stopOpacity="0.34" />
              <stop offset="100%" stopColor="#f97316" stopOpacity="0.02" />
            </linearGradient>
          </defs>

          {/* Plot frame */}
          <rect
            x={padL}
            y={padT}
            width={plotW}
            height={plotH}
            fill="rgba(15, 23, 42, 0.55)"
            stroke="rgba(148, 163, 184, 0.14)"
            strokeWidth={0.75}
            rx={2}
          />

          {/* Horizontal Y grid & labels */}
          {chart.yTicks.map((v) => {
            const y = chart.toY(v);
            return (
              <g key={`yt-${v}`}>
                <line
                  x1={padL}
                  y1={y}
                  x2={padL + plotW}
                  y2={y}
                  stroke="rgba(148, 163, 184, 0.12)"
                  strokeWidth={0.6}
                />
                <text
                  x={padL - 4}
                  y={y + 2.5}
                  textAnchor="end"
                  fill="#94a3b8"
                  fontSize={7}
                  fontFamily="monospace"
                >
                  {v}°
                </text>
              </g>
            );
          })}

          {/* X axis labels */}
          {chart.xTicks.map((t, idx) => {
            const x = chart.toX(t);
            const anchor = idx === 0 ? "start" : idx === chart.xTicks.length - 1 ? "end" : "middle";
            return (
              <text
                key={`xt-${idx}`}
                x={x}
                y={H - 5}
                textAnchor={anchor}
                fill="#94a3b8"
                fontSize={7}
                fontFamily="monospace"
              >
                {t.toFixed(0)}s
              </text>
            );
          })}

          {/* Class F (130 C) reference line */}
          {limitClassFC >= chart.yMin && limitClassFC <= chart.yMax && (
            <g>
              <line
                x1={padL}
                y1={chart.toY(limitClassFC)}
                x2={padL + plotW}
                y2={chart.toY(limitClassFC)}
                stroke="#eab308"
                strokeWidth={0.9}
                strokeDasharray="3.5 2.5"
                strokeOpacity={0.85}
              />
              <text
                x={padL + plotW - 2}
                y={chart.toY(limitClassFC) - 2.5}
                textAnchor="end"
                fill="#eab308"
                fontSize={6.5}
                fontFamily="monospace"
                fontWeight={600}
              >
                {limitClassFC}°C Clase F
              </text>
            </g>
          )}

          {/* Class H (155 C) reference line */}
          {limitClassHC >= chart.yMin && limitClassHC <= chart.yMax && (
            <g>
              <line
                x1={padL}
                y1={chart.toY(limitClassHC)}
                x2={padL + plotW}
                y2={chart.toY(limitClassHC)}
                stroke="#ef4444"
                strokeWidth={0.9}
                strokeDasharray="3.5 2.5"
                strokeOpacity={0.9}
              />
              <text
                x={padL + plotW - 2}
                y={chart.toY(limitClassHC) - 2.5}
                textAnchor="end"
                fill="#f87171"
                fontSize={6.5}
                fontFamily="monospace"
                fontWeight={600}
              >
                {limitClassHC}°C Clase H
              </text>
            </g>
          )}

          {/* Optional timeTo130cS vertical marker */}
          {timeTo130cS != null && timeTo130cS >= chart.tMin && timeTo130cS <= chart.tMax && (
            <line
              x1={chart.toX(timeTo130cS)}
              y1={padT}
              x2={chart.toX(timeTo130cS)}
              y2={padT + plotH}
              stroke="#f87171"
              strokeWidth={0.75}
              strokeDasharray="2 2"
              strokeOpacity={0.75}
            />
          )}

          {/* Winding temperature area fill & stroke */}
          <path d={chart.twArea} fill={`url(#tw-fill-${uid})`} />
          <polyline
            fill="none"
            stroke={`url(#tw-stroke-${uid})`}
            strokeWidth={1.7}
            strokeLinejoin="round"
            strokeLinecap="round"
            points={chart.twLine}
          />

          {/* Housing temperature stroke */}
          {chart.thLine && (
            <polyline
              fill="none"
              stroke="#38bdf8"
              strokeWidth={1.35}
              strokeLinejoin="round"
              strokeLinecap="round"
              points={chart.thLine}
            />
          )}

          {/* Interactive Hover Crosshair & Tooltip */}
          {hoverIdx !== null && hoverIdx < chart.xs.length && (() => {
            const tVal = chart.xs[hoverIdx];
            const twVal = chart.tw[hoverIdx];
            const thVal = chart.th && hoverIdx < chart.th.length ? chart.th[hoverIdx] : null;
            const cx = chart.toX(tVal);
            const cyW = chart.toY(twVal);
            const cyH = thVal !== null ? chart.toY(thVal) : null;

            const boxW = 86;
            const boxH = thVal !== null ? 36 : 26;
            const placeLeft = cx + boxW + 8 > W - padR;
            const bx = placeLeft ? cx - boxW - 6 : cx + 6;
            const by = clamp(cyW - boxH * 0.5, padT + 2, padT + plotH - boxH - 2);

            return (
              <g pointerEvents="none">
                <line
                  x1={cx}
                  y1={padT}
                  x2={cx}
                  y2={padT + plotH}
                  stroke="rgba(226, 232, 240, 0.55)"
                  strokeWidth={0.8}
                  strokeDasharray="2 2"
                />
                <circle cx={cx} cy={cyW} r={2.8} fill="#f97316" stroke="#0f172a" strokeWidth={1} />
                {cyH !== null && (
                  <circle cx={cx} cy={cyH} r={2.4} fill="#38bdf8" stroke="#0f172a" strokeWidth={1} />
                )}
                <rect
                  x={bx}
                  y={by}
                  width={boxW}
                  height={boxH}
                  rx={4}
                  fill="rgba(2, 6, 23, 0.92)"
                  stroke="rgba(148, 163, 184, 0.35)"
                  strokeWidth={0.75}
                />
                <text
                  x={bx + 5}
                  y={by + 9.5}
                  fill="#94a3b8"
                  fontSize={6.8}
                  fontFamily="monospace"
                >
                  t = {tVal.toFixed(1)} s
                </text>
                <text
                  x={bx + 5}
                  y={by + 19.5}
                  fill="#fb923c"
                  fontSize={7.2}
                  fontFamily="monospace"
                  fontWeight={700}
                >
                  T_w = {twVal.toFixed(1)} °C
                </text>
                {thVal !== null && (
                  <text
                    x={bx + 5}
                    y={by + 29.5}
                    fill="#38bdf8"
                    fontSize={7.2}
                    fontFamily="monospace"
                    fontWeight={600}
                  >
                    T_h = {thVal.toFixed(1)} °C
                  </text>
                )}
              </g>
            );
          })()}
        </svg>
      )}
    </div>
  );
};

export const ClearanceTimelineChart: React.FC<ClearanceTimelineChartProps> = ({
  frames,
  minClearanceReqMm,
  currentFrameIdx,
  onSeekFrame,
}) => {
  const uid = useId().replace(/:/g, "");
  const svgRef = useRef<SVGSVGElement | null>(null);
  const [hoverIdx, setHoverIdx] = useState<number | null>(null);
  const [dragging, setDragging] = useState(false);

  const W = 300;
  const H = 96;
  const padL = 32;
  const padR = 10;
  const padT = 11;
  const padB = 18;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;

  const chart = useMemo(() => {
    if (!frames || frames.length === 0) return null;
    const ts = frames.map((f, i) => (Number.isFinite(f.t) ? f.t : i));
    const ds = frames.map((f) => (Number.isFinite(f.d_min_mm) ? f.d_min_mm : 0));

    const tMin = ts[0];
    const tMax = ts[ts.length - 1] > tMin ? ts[ts.length - 1] : tMin + Math.max(1, frames.length - 1);
    const maxD = Math.max(...ds, 0);
    const minD = Math.min(...ds, maxD);
    const yMax = Math.ceil(Math.max(minClearanceReqMm * 1.45, maxD * 1.12, 20) / 10) * 10;

    const toX = (i: number) =>
      frames.length === 1
        ? padL + plotW * 0.5
        : padL + ((ts[i] - tMin) / (tMax - tMin)) * plotW;
    const toY = (d: number) => padT + (1 - clamp(d / yMax, 0, 1)) * plotH;

    const pts = ds.map((d, i) => `${toX(i).toFixed(1)},${toY(d).toFixed(1)}`);
    const line = pts.join(" ");
    const baseY = (padT + plotH).toFixed(1);
    const area =
      `M ${toX(0).toFixed(1)},${baseY} ` +
      pts.map((p) => `L ${p}`).join(" ") +
      ` L ${toX(frames.length - 1).toFixed(1)},${baseY} Z`;

    const violations: Array<{ idx: number; x: number; y: number }> = [];
    for (let i = 0; i < ds.length; i++) {
      if (ds[i] < minClearanceReqMm) {
        violations.push({ idx: i, x: toX(i), y: toY(ds[i]) });
      }
    }

    const reqY = toY(minClearanceReqMm);
    const yTicks = [0, Math.round(yMax * 0.5), yMax];
    const xTicks = [tMin, tMin + (tMax - tMin) * 0.5, tMax];

    return {
      ts,
      ds,
      tMin,
      tMax,
      minD,
      yMax,
      reqY,
      toX,
      toY,
      line,
      area,
      violations,
      yTicks,
      xTicks,
    };
  }, [frames, minClearanceReqMm, plotW, plotH]);

  const idxFromClientX = (clientX: number): number | null => {
    if (!chart || !svgRef.current || frames.length === 0) return null;
    const rect = svgRef.current.getBoundingClientRect();
    if (rect.width <= 0) return null;
    const svgX = ((clientX - rect.left) / rect.width) * W;
    const frac = clamp((svgX - padL) / plotW, 0, 1);
    const targetT = chart.tMin + frac * (chart.tMax - chart.tMin);
    return findNearestIndex(chart.ts, targetT);
  };

  const handleMouseMove = (e: React.MouseEvent<SVGSVGElement>) => {
    const idx = idxFromClientX(e.clientX);
    setHoverIdx(idx);
    if (dragging && idx !== null && onSeekFrame) {
      onSeekFrame(idx);
    }
  };

  const handleMouseDown = (e: React.MouseEvent<SVGSVGElement>) => {
    const idx = idxFromClientX(e.clientX);
    if (idx !== null && onSeekFrame) {
      setDragging(true);
      onSeekFrame(idx);
    }
  };

  const handleClick = (e: React.MouseEvent<SVGSVGElement>) => {
    const idx = idxFromClientX(e.clientX);
    if (idx !== null && onSeekFrame) {
      onSeekFrame(idx);
    }
  };

  const activeIdx =
    currentFrameIdx !== undefined && frames.length > 0
      ? clamp(Math.round(currentFrameIdx), 0, frames.length - 1)
      : null;

  return (
    <div
      style={{
        background: "rgba(9, 14, 24, 0.72)",
        border: "1px solid rgba(148, 163, 184, 0.16)",
        borderRadius: 8,
        padding: "6px 8px 4px",
        display: "flex",
        flexDirection: "column",
        gap: 4,
      }}
    >
      <div
        style={{
          display: "flex",
          justifyContent: "space-between",
          alignItems: "center",
          gap: 6,
          fontSize: 10,
          color: "#cbd5e1",
        }}
      >
        <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
          <span style={{ fontWeight: 600, letterSpacing: "0.02em", color: "#e2e8f0" }}>
            Holgura Ciclo (d_min)
          </span>
          {onSeekFrame && (
            <span style={{ fontSize: 9, color: "#64748b" }}>clic para buscar</span>
          )}
        </div>
        {chart && (
          <span
            style={{
              fontFamily: "monospace",
              fontSize: 9.5,
              fontWeight: 700,
              color: chart.minD >= minClearanceReqMm ? "#4ade80" : "#f87171",
            }}
          >
            mín {chart.minD.toFixed(1)} mm
          </span>
        )}
      </div>

      {!chart ? (
        <div
          style={{
            height: 66,
            display: "flex",
            alignItems: "center",
            justifyContent: "center",
            fontSize: 10.5,
            color: "#64748b",
            fontFamily: "monospace",
          }}
        >
          Sin frames de holgura
        </div>
      ) : (
        <svg
          ref={svgRef}
          viewBox={`0 0 ${W} ${H}`}
          style={{
            width: "100%",
            height: "auto",
            display: "block",
            cursor: onSeekFrame ? "pointer" : "crosshair",
            userSelect: "none",
          }}
          onMouseMove={handleMouseMove}
          onMouseDown={handleMouseDown}
          onMouseUp={() => setDragging(false)}
          onMouseLeave={() => {
            setHoverIdx(null);
            setDragging(false);
          }}
          onClick={handleClick}
          role="img"
          aria-label="Línea de tiempo de distancia mínima entre brazos"
        >
          <defs>
            <linearGradient id={`clr-fill-${uid}`} x1="0%" y1="0%" x2="0%" y2="100%">
              <stop offset="0%" stopColor="#22d3ee" stopOpacity="0.28" />
              <stop offset="100%" stopColor="#22d3ee" stopOpacity="0.02" />
            </linearGradient>
          </defs>

          {/* Plot frame */}
          <rect
            x={padL}
            y={padT}
            width={plotW}
            height={plotH}
            fill="rgba(15, 23, 42, 0.55)"
            stroke="rgba(148, 163, 184, 0.14)"
            strokeWidth={0.75}
            rx={2}
          />

          {/* Danger zone below minClearanceReqMm */}
          {chart.reqY < padT + plotH && (
            <rect
              x={padL}
              y={chart.reqY}
              width={plotW}
              height={Math.max(0, padT + plotH - chart.reqY)}
              fill="rgba(239, 68, 68, 0.11)"
            />
          )}

          {/* Y grid & labels */}
          {chart.yTicks.map((v) => {
            const y = chart.toY(v);
            return (
              <g key={`cy-${v}`}>
                <line
                  x1={padL}
                  y1={y}
                  x2={padL + plotW}
                  y2={y}
                  stroke="rgba(148, 163, 184, 0.12)"
                  strokeWidth={0.6}
                />
                <text
                  x={padL - 4}
                  y={y + 2.5}
                  textAnchor="end"
                  fill="#94a3b8"
                  fontSize={6.8}
                  fontFamily="monospace"
                >
                  {v}
                </text>
              </g>
            );
          })}

          {/* X axis labels */}
          {chart.xTicks.map((t, idx) => {
            const x =
              idx === 0
                ? padL
                : idx === chart.xTicks.length - 1
                  ? padL + plotW
                  : padL + plotW * 0.5;
            const anchor = idx === 0 ? "start" : idx === chart.xTicks.length - 1 ? "end" : "middle";
            return (
              <text
                key={`cx-${idx}`}
                x={x}
                y={H - 4}
                textAnchor={anchor}
                fill="#94a3b8"
                fontSize={6.8}
                fontFamily="monospace"
              >
                {t.toFixed(1)}s
              </text>
            );
          })}

          {/* Threshold dashed line */}
          <line
            x1={padL}
            y1={chart.reqY}
            x2={padL + plotW}
            y2={chart.reqY}
            stroke="#f59e0b"
            strokeWidth={0.95}
            strokeDasharray="3.5 2.5"
          />
          <text
            x={padL + plotW - 2}
            y={Math.max(padT + 7, chart.reqY - 2.5)}
            textAnchor="end"
            fill="#fbbf24"
            fontSize={6.5}
            fontFamily="monospace"
            fontWeight={600}
          >
            Req {minClearanceReqMm.toFixed(0)} mm
          </text>

          {/* Clearance area & curve */}
          <path d={chart.area} fill={`url(#clr-fill-${uid})`} />
          <polyline
            fill="none"
            stroke="#22d3ee"
            strokeWidth={1.6}
            strokeLinejoin="round"
            strokeLinecap="round"
            points={chart.line}
          />

          {/* Violation markers */}
          {chart.violations.slice(0, 40).map((v) => (
            <circle
              key={`viol-${v.idx}`}
              cx={v.x}
              cy={v.y}
              r={1.7}
              fill="#ef4444"
              stroke="#0f172a"
              strokeWidth={0.5}
            />
          ))}

          {/* Live playback cursor line at currentFrameIdx */}
          {activeIdx !== null && (() => {
            const cx = chart.toX(activeIdx);
            const cy = chart.toY(chart.ds[activeIdx]);
            return (
              <g pointerEvents="none">
                <line
                  x1={cx}
                  y1={padT}
                  x2={cx}
                  y2={padT + plotH}
                  stroke="#e0f2fe"
                  strokeWidth={1.15}
                  strokeOpacity={0.92}
                />
                <circle
                  cx={cx}
                  cy={cy}
                  r={2.9}
                  fill="#ffffff"
                  stroke="#0284c7"
                  strokeWidth={1.2}
                />
              </g>
            );
          })()}

          {/* Hover preview crosshair & tooltip */}
          {hoverIdx !== null && hoverIdx < frames.length && (() => {
            const cx = chart.toX(hoverIdx);
            const cy = chart.toY(chart.ds[hoverIdx]);
            const dVal = chart.ds[hoverIdx];
            const tVal = chart.ts[hoverIdx];
            const ok = dVal >= minClearanceReqMm;

            const boxW = 78;
            const boxH = 25;
            const placeLeft = cx + boxW + 8 > W - padR;
            const bx = placeLeft ? cx - boxW - 5 : cx + 5;
            const by = clamp(cy - boxH * 0.5, padT + 2, padT + plotH - boxH - 2);

            return (
              <g pointerEvents="none">
                <line
                  x1={cx}
                  y1={padT}
                  x2={cx}
                  y2={padT + plotH}
                  stroke="rgba(148, 163, 184, 0.5)"
                  strokeWidth={0.75}
                  strokeDasharray="2 2"
                />
                <circle
                  cx={cx}
                  cy={cy}
                  r={2.4}
                  fill={ok ? "#22d3ee" : "#ef4444"}
                  stroke="#0f172a"
                  strokeWidth={0.9}
                />
                <rect
                  x={bx}
                  y={by}
                  width={boxW}
                  height={boxH}
                  rx={4}
                  fill="rgba(2, 6, 23, 0.92)"
                  stroke="rgba(148, 163, 184, 0.35)"
                  strokeWidth={0.75}
                />
                <text
                  x={bx + 5}
                  y={by + 9.5}
                  fill="#94a3b8"
                  fontSize={6.6}
                  fontFamily="monospace"
                >
                  #{hoverIdx} · {tVal.toFixed(2)}s
                </text>
                <text
                  x={bx + 5}
                  y={by + 19.5}
                  fill={ok ? "#67e8f9" : "#f87171"}
                  fontSize={7.2}
                  fontFamily="monospace"
                  fontWeight={700}
                >
                  d = {dVal.toFixed(1)} mm
                </text>
              </g>
            );
          })()}
        </svg>
      )}
    </div>
  );
};
