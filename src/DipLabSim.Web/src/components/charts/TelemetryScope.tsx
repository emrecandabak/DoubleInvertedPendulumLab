import { memo, useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { MouseEvent as ReactMouseEvent, MutableRefObject } from 'react';
import Plotly from 'plotly.js-dist-min';
import createPlotlyComponent from 'react-plotly.js/factory';
import type { Config, Data, Layout, Shape } from 'plotly.js';
import type { Frame } from '../../types/lab';
import type { RunStatus } from '../../hooks/useSimulation';

const Plot = createPlotlyComponent(Plotly);

interface TelemetryScopeProps {
  framesRef: MutableRefObject<Frame[]>;
  frameCount: number;
  finalTime: number;
  status: RunStatus;
}

interface SampledTraces {
  t: number[];
  x: number[];
  ref: Array<number | null>;
  theta1: number[];
  theta2: number[];
  u: number[];
  dist: number[];
  disturbanceSpans: Array<{ t0: number; t1: number }>;
}

const MAX_PLOT_POINTS = 800;
const REDRAW_INTERVAL_MS = 180;

const PLOT_CONFIG: Partial<Config> = {
  responsive: true,
  displaylogo: false,
  modeBarButtonsToRemove: ['lasso2d', 'select2d'],
};

const PLOT_STYLE = { width: '100%', height: '100%' } as const;

function buildSampledTraces(buffer: Frame[]): SampledTraces {
  const n = buffer.length;
  if (n === 0) {
    return { t: [], x: [], ref: [], theta1: [], theta2: [], u: [], dist: [], disturbanceSpans: [] };
  }

  const disturbanceSpans: Array<{ t0: number; t1: number }> = [];
  let activeStart: number | null = null;
  for (let i = 0; i < n; i++) {
    const active = Math.abs(buffer[i].disturbanceForce) > 1e-4;
    if (active && activeStart === null) {
      activeStart = buffer[i].time;
    } else if (!active && activeStart !== null) {
      disturbanceSpans.push({ t0: activeStart, t1: buffer[i].time });
      activeStart = null;
    }
  }
  if (activeStart !== null) {
    disturbanceSpans.push({ t0: activeStart, t1: buffer[n - 1].time });
  }

  const t: number[] = [];
  const x: number[] = [];
  const ref: Array<number | null> = [];
  const theta1: number[] = [];
  const theta2: number[] = [];
  const u: number[] = [];
  const dist: number[] = [];

  const pushFrame = (f: Frame) => {
    t.push(f.time);
    x.push(f.x);
    ref.push(f.reference);
    theta1.push(f.theta1);
    theta2.push(f.theta2);
    u.push(f.control);
    dist.push(f.disturbanceForce);
  };

  if (n <= MAX_PLOT_POINTS) {
    for (let i = 0; i < n; i++) pushFrame(buffer[i]);
  } else {
    // Min/max peak-preserving decimation per bucket so 1 ms pulses are never dropped (DLS.I.4, AT.16).
    const buckets = Math.max(1, Math.floor(MAX_PLOT_POINTS / 2));
    const bucketSize = n / buckets;
    let lastPushed = -1;
    for (let b = 0; b < buckets; b++) {
      const start = Math.floor(b * bucketSize);
      const end = Math.min(n - 1, Math.floor((b + 1) * bucketSize) - 1);
      if (start > end) continue;

      let minIdx = start;
      let maxIdx = start;
      let peakDistIdx = start;
      let maxAbsDist = Math.abs(buffer[start].disturbanceForce);
      let minU = buffer[start].control;
      let maxU = buffer[start].control;

      for (let i = start + 1; i <= end; i++) {
        const f = buffer[i];
        if (f.control < minU) {
          minU = f.control;
          minIdx = i;
        }
        if (f.control > maxU) {
          maxU = f.control;
          maxIdx = i;
        }
        const ad = Math.abs(f.disturbanceForce);
        if (ad > maxAbsDist) {
          maxAbsDist = ad;
          peakDistIdx = i;
        }
      }

      // Emit chosen extrema in strictly increasing time order without duplicates.
      const picks = [minIdx, maxIdx];
      if (maxAbsDist > 1e-9 && peakDistIdx !== minIdx && peakDistIdx !== maxIdx) {
        picks.push(peakDistIdx);
      }
      picks.sort((a, c) => a - c);
      for (const idx of picks) {
        if (idx > lastPushed) {
          pushFrame(buffer[idx]);
          lastPushed = idx;
        }
      }
    }
    if (lastPushed < n - 1) pushFrame(buffer[n - 1]);
  }

  return { t, x, ref, theta1, theta2, u, dist, disturbanceSpans };
}

/**
 * Memoized three-panel Plotly.js scope with ResizeObserver support (resizes smoothly when
 * dragging sidebar or workspace splitters) plus draggable vertical splitters between the 3 charts.
 */
export const TelemetryScope = memo(function TelemetryScope({
  framesRef,
  frameCount,
  finalTime,
  status,
}: TelemetryScopeProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const [boxSize, setBoxSize] = useState<{ width: number; height: number }>({ width: 900, height: 260 });
  const [splits, setSplits] = useState<[number, number]>([0.333, 0.667]);
  const [revision, setRevision] = useState(0);
  const lastDrawMs = useRef(0);

  // Track exact container pixel dimensions via ResizeObserver so splitter drags resize Plotly immediately
  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    let raf = 0;
    const obs = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const w = Math.max(260, Math.floor(entry.contentRect.width));
      const h = Math.max(120, Math.floor(entry.contentRect.height));
      cancelAnimationFrame(raf);
      raf = requestAnimationFrame(() => {
        setBoxSize((prev) => (prev.width === w && prev.height === h ? prev : { width: w, height: h }));
      });
    });
    obs.observe(el);
    return () => {
      cancelAnimationFrame(raf);
      obs.disconnect();
    };
  }, []);

  useEffect(() => {
    const now = performance.now();
    if (status !== 'running' || frameCount === 0 || now - lastDrawMs.current >= REDRAW_INTERVAL_MS) {
      lastDrawMs.current = now;
      setRevision((v) => v + 1);
      return;
    }

    const wait = Math.max(24, REDRAW_INTERVAL_MS - (now - lastDrawMs.current));
    const timer = window.setTimeout(() => {
      lastDrawMs.current = performance.now();
      setRevision((v) => v + 1);
    }, wait);
    return () => window.clearTimeout(timer);
  }, [frameCount, status]);

  const startDragChartSplit = useCallback(
    (which: 0 | 1, e: ReactMouseEvent<HTMLDivElement>) => {
      e.preventDefault();
      const el = containerRef.current;
      if (!el) return;
      const rect = el.getBoundingClientRect();
      const plotLeft = rect.left + 44;
      const plotWidth = Math.max(200, rect.width - 60);

      const onMove = (ev: MouseEvent) => {
        const frac = (ev.clientX - plotLeft) / plotWidth;
        setSplits(([s1, s2]) => {
          if (which === 0) {
            const next1 = Math.max(0.16, Math.min(s2 - 0.16, frac));
            return [next1, s2];
          }
          const next2 = Math.max(s1 + 0.16, Math.min(0.84, frac));
          return [s1, next2];
        });
      };

      const onUp = () => {
        window.removeEventListener('mousemove', onMove);
        window.removeEventListener('mouseup', onUp);
        document.body.style.cursor = '';
      };

      document.body.style.cursor = 'col-resize';
      window.addEventListener('mousemove', onMove);
      window.addEventListener('mouseup', onUp);
    },
    [],
  );

  const sampled = useMemo(() => {
    void revision;
    return buildSampledTraces(framesRef.current);
  }, [framesRef, revision]);

  // Time axis: the whole run when it has a final time. Without one (run until Stop) the axis
  // grows with the run. If the frame buffer has dropped its oldest frames, start where it starts.
  const hasFinalTime = Number.isFinite(finalTime) && finalTime > 0;
  const tFirst = sampled.t.length > 0 ? sampled.t[0] : 0;
  const tLast = sampled.t.length > 0 ? sampled.t[sampled.t.length - 1] : 0;
  const xStart = tFirst > 0 ? tFirst : 0;
  const xEnd = Math.max(xStart + 1, hasFinalTime ? Math.max(finalTime, tLast) : Math.max(10, tLast));

  const data: Data[] = useMemo(
    () => [
      {
        x: sampled.t,
        y: sampled.x,
        type: 'scatter',
        mode: 'lines',
        name: 'Cart x',
        line: { color: '#38BDF8', width: 2 },
        xaxis: 'x',
        yaxis: 'y',
      },
      {
        x: sampled.t,
        y: sampled.ref,
        type: 'scatter',
        mode: 'lines',
        name: 'Ref x*',
        connectgaps: false,
        line: { color: '#10B981', width: 1.5, dash: 'dash' },
        xaxis: 'x',
        yaxis: 'y',
      },
      {
        x: sampled.t,
        y: sampled.theta1,
        type: 'scatter',
        mode: 'lines',
        name: 'Link 1 θ₁',
        line: { color: '#00D2FF', width: 2 },
        xaxis: 'x2',
        yaxis: 'y2',
      },
      {
        x: sampled.t,
        y: sampled.theta2,
        type: 'scatter',
        mode: 'lines',
        name: 'Link 2 θ₂',
        line: { color: '#FF9E00', width: 2 },
        xaxis: 'x2',
        yaxis: 'y2',
      },
      {
        x: sampled.t,
        y: sampled.u,
        type: 'scatter',
        mode: 'lines',
        name: 'Control u',
        line: { color: '#FF2A85', width: 2 },
        xaxis: 'x3',
        yaxis: 'y3',
      },
      {
        x: sampled.t,
        y: sampled.dist,
        type: 'scatter',
        mode: 'lines',
        name: 'Link disturbance',
        line: { color: '#FF9E00', width: 1.8 },
        xaxis: 'x3',
        yaxis: 'y3',
      },
    ],
    [sampled],
  );

  const shapes: Partial<Shape>[] = useMemo(() => {
    const out: Partial<Shape>[] = [];
    for (const span of sampled.disturbanceSpans.slice(-16)) {
      const end = Math.max(span.t1, span.t0 + 0.02);
      for (const xref of ['x', 'x2', 'x3'] as const) {
        out.push({
          type: 'rect',
          xref,
          yref: 'paper',
          x0: span.t0,
          x1: end,
          y0: 0.04,
          y1: 0.88,
          fillcolor: 'rgba(255, 158, 0, 0.12)',
          line: { width: 0 },
        });
      }
    }
    return out;
  }, [sampled.disturbanceSpans]);

  const gap = 0.028;
  const d1End = Math.max(0.12, splits[0] - gap);
  const d2Start = Math.min(0.88, splits[0] + gap);
  const d2End = Math.max(d2Start + 0.1, splits[1] - gap);
  const d3Start = Math.min(0.92, splits[1] + gap);

  const layout: Partial<Layout> = useMemo(
    () => ({
      width: boxSize.width - 8,
      height: boxSize.height - 8,
      datarevision: revision,
      uirevision: hasFinalTime ? `scope-${finalTime}` : 'scope-live',
      paper_bgcolor: '#12131C',
      plot_bgcolor: '#0E0F17',
      margin: { l: 44, r: 16, t: 32, b: 30 },
      font: { family: 'Segoe UI, sans-serif', size: 10.5, color: '#94A3B8' },
      showlegend: true,
      legend: {
        orientation: 'h',
        x: 0.5,
        xanchor: 'center',
        y: -0.14,
        bgcolor: 'rgba(18, 19, 28, 0.7)',
        font: { size: 10, color: '#C0D0E8' },
      },
      annotations: [
        {
          text: '<b>CART POSITION: x(t) [m]</b>',
          xref: 'paper',
          yref: 'paper',
          x: d1End * 0.5,
          xanchor: 'center',
          y: 1.09,
          showarrow: false,
          font: { size: 11.5, color: '#C0D0E8' },
        },
        {
          text: '<b>PENDULUM ANGLES: θ₁(t), θ₂(t) [rad]</b>',
          xref: 'paper',
          yref: 'paper',
          x: (d2Start + d2End) * 0.5,
          xanchor: 'center',
          y: 1.09,
          showarrow: false,
          font: { size: 11.5, color: '#C0D0E8' },
        },
        {
          text: '<b>CART INPUT / LINK DISTURBANCE [N]</b>',
          xref: 'paper',
          yref: 'paper',
          x: (d3Start + 1.0) * 0.5,
          xanchor: 'center',
          y: 1.09,
          showarrow: false,
          font: { size: 11.5, color: '#C0D0E8' },
        },
      ],
      xaxis: {
        domain: [0, d1End],
        range: [xStart, xEnd],
        gridcolor: '#1C2030',
        zerolinecolor: '#2A2F45',
        linecolor: '#2A2F45',
        tickfont: { color: '#7080A0', size: 10 },
        title: { text: 't [s]', font: { size: 10, color: '#7080A0' }, standoff: 4 },
      },
      yaxis: {
        ...(sampled.t.length > 0 ? { autorange: true } : { range: [-2.0, 2.0] }),
        gridcolor: '#1C2030',
        zerolinecolor: '#2A2F45',
        linecolor: '#2A2F45',
        tickfont: { color: '#7080A0', size: 10 },
      },
      xaxis2: {
        domain: [d2Start, d2End],
        matches: 'x',
        gridcolor: '#1C2030',
        zerolinecolor: '#2A2F45',
        linecolor: '#2A2F45',
        tickfont: { color: '#7080A0', size: 10 },
        title: { text: 't [s]', font: { size: 10, color: '#7080A0' }, standoff: 4 },
      },
      // Each y axis sits on its own plot; without an anchor Plotly draws its ticks on the first plot.
      yaxis2: {
        anchor: 'x2',
        ...(sampled.t.length > 0 ? { autorange: true } : { range: [-Math.PI, Math.PI] }),
        gridcolor: '#1C2030',
        zerolinecolor: '#2A2F45',
        linecolor: '#2A2F45',
        tickfont: { color: '#7080A0', size: 10 },
      },
      xaxis3: {
        domain: [d3Start, 1.0],
        matches: 'x',
        gridcolor: '#1C2030',
        zerolinecolor: '#2A2F45',
        linecolor: '#2A2F45',
        tickfont: { color: '#7080A0', size: 10 },
        title: { text: 't [s]', font: { size: 10, color: '#7080A0' }, standoff: 4 },
      },
      yaxis3: {
        anchor: 'x3',
        ...(sampled.t.length > 0 ? { autorange: true } : { range: [-30, 30] }),
        gridcolor: '#1C2030',
        zerolinecolor: '#2A2F45',
        linecolor: '#2A2F45',
        tickfont: { color: '#7080A0', size: 10 },
      },
      shapes,
    }),
    [boxSize.width, boxSize.height, d1End, d2Start, d2End, d3Start, xStart, xEnd, hasFinalTime, finalTime, sampled.t.length, shapes, revision],
  );

  // Compute pixel X positions for the two inter-chart resize handles
  const plotAreaWidth = Math.max(100, boxSize.width - 60);
  const handle1LeftPx = 44 + splits[0] * plotAreaWidth;
  const handle2LeftPx = 44 + splits[1] * plotAreaWidth;

  return (
    <div ref={containerRef} className="w-full h-full bg-[#12131C] p-1 relative overflow-hidden">
      <Plot data={data} layout={layout} config={PLOT_CONFIG} style={PLOT_STYLE} />

      {/* Draggable Vertical Splitter 1 (between Cart Position and Pendulum Angles) */}
      <div
        title="Drag to resize charts (double-click to reset)"
        style={{ left: `${handle1LeftPx - 4}px` }}
        onMouseDown={(e) => startDragChartSplit(0, e)}
        onDoubleClick={() => setSplits([0.333, 0.667])}
        className="absolute top-2 bottom-2 w-2 cursor-col-resize z-10 flex items-center justify-center group"
      >
        <div className="w-[2px] h-10 rounded bg-[#2A2F45] group-hover:h-full group-hover:bg-[#00D2FF] transition-colors" />
      </div>

      {/* Draggable Vertical Splitter 2 (between Pendulum Angles and Cart Input) */}
      <div
        title="Drag to resize charts (double-click to reset)"
        style={{ left: `${handle2LeftPx - 4}px` }}
        onMouseDown={(e) => startDragChartSplit(1, e)}
        onDoubleClick={() => setSplits([0.333, 0.667])}
        className="absolute top-2 bottom-2 w-2 cursor-col-resize z-10 flex items-center justify-center group"
      >
        <div className="w-[2px] h-10 rounded bg-[#2A2F45] group-hover:h-full group-hover:bg-[#00D2FF] transition-colors" />
      </div>
    </div>
  );
});
