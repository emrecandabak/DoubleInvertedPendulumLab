import { memo, useEffect, useRef, useState } from 'react';
import type { Frame } from '../../types/lab';

interface PendulumCanvasProps {
  frame: Frame | null;
  isIdlePreview: boolean;
  previewX: number;
  previewTheta1: number;
  previewTheta2: number;
  previewL1: number;
  previewL2: number;
  /** Half length of the track x_lim [m] (plant parameter "xlim", DLS.F.6). */
  trackHalfLength: number;
  previewReference: number | null;
  controllerName: string;
  isSwingUpSupervisor: boolean;
}

function formatSigned(v: number, digits: number): string {
  if (!Number.isFinite(v)) return 'NaN';
  const sign = v > 0 ? '+' : v < 0 ? '-' : ' ';
  return `${sign}${Math.abs(v).toFixed(digits)}`;
}

/**
 * SVG 2D Pendulum Visualizer matching the WPF SkiaSharp PendulumCanvasControl.
 * Uses pure unit conversion (rad -> deg) and SVG drawing transforms so idle slider
 * drags render at 0 ms latency (60-144 Hz) and live runs render every server Frame (WEB.S.5).
 */
export const PendulumCanvas = memo(function PendulumCanvas({
  frame,
  isIdlePreview,
  previewX,
  previewTheta1,
  previewTheta2,
  previewL1,
  previewL2,
  trackHalfLength,
  previewReference,
  controllerName,
  isSwingUpSupervisor,
}: PendulumCanvasProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const [size, setSize] = useState<{ width: number; height: number }>({ width: 920, height: 500 });

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    const obs = new ResizeObserver((entries) => {
      for (const entry of entries) {
        const w = Math.max(300, Math.round(entry.contentRect.width));
        const h = Math.max(220, Math.round(entry.contentRect.height));
        setSize((prev) => (prev.width === w && prev.height === h ? prev : { width: w, height: h }));
      }
    });
    obs.observe(el);
    return () => obs.disconnect();
  }, []);

  const { width, height } = size;
  const railLimitMeters = Math.max(0.1, Number.isFinite(trackHalfLength) ? trackHalfLength : 1.8);
  const horizontalMarginPx = 64;
  const centerX = width * 0.5;
  const trackY = height * 0.52;

  const l1 = Math.max(0.05, isIdlePreview ? previewL1 : (frame?.l1 ?? previewL1));
  const l2 = Math.max(0.05, isIdlePreview ? previewL2 : (frame?.l2 ?? previewL2));
  const totalReach = l1 + l2;

  const horizScale = Math.max(10, (width - 2 * horizontalMarginPx) / (2 * railLimitMeters));
  const vertScale = (height * 0.43 - 30) / totalReach;
  const scale = Math.max(10, Math.min(horizScale, vertScale));

  const time = isIdlePreview ? 0 : (frame?.time ?? 0);
  const x = isIdlePreview ? previewX : (frame?.x ?? previewX);
  const theta1 = isIdlePreview ? previewTheta1 : (frame?.theta1 ?? previewTheta1);
  const theta2 = isIdlePreview ? previewTheta2 : (frame?.theta2 ?? previewTheta2);
  const controlU = isIdlePreview ? 0 : (frame?.control ?? 0);
  const disturbanceForce = isIdlePreview ? 0 : (frame?.disturbanceForce ?? 0);
  const disturbanceTarget = frame?.disturbanceTarget ?? 1;

  // Cart screen geometry
  const cartScreenX = centerX + x * scale;
  const cartScreenY = trackY;
  const cartWidth = 84;
  const cartHeight = 36;
  const halfW = cartWidth * 0.5;
  const halfH = cartHeight * 0.5;
  const pivotScreenX = cartScreenX;
  const pivotScreenY = cartScreenY - halfH;

  const l1Px = l1 * scale;
  const l2Px = l2 * scale;

  // Display unit conversion (radians -> degrees)
  const deg1 = (theta1 * 180.0) / Math.PI;
  const deg2 = (theta2 * 180.0) / Math.PI;

  const wheelRadius = 8;
  const wheelOffset = halfW - 14;
  const wheelY = cartScreenY + halfH + wheelRadius - 2;

  // Grid lines every 0.5 m
  const halfMeterPx = 0.5 * scale;
  const maxGridLines = Math.floor(width / halfMeterPx) + 1;
  const verticalLines: Array<{ x: number; major: boolean }> = [];
  for (let i = -maxGridLines; i <= maxGridLines; i++) {
    const gx = centerX + i * halfMeterPx;
    if (gx >= 0 && gx <= width) {
      verticalLines.push({ x: gx, major: i % 2 === 0 });
    }
  }
  const horizontalLines: number[] = [];
  for (let gy = trackY; gy >= 0; gy -= halfMeterPx) horizontalLines.push(gy);
  for (let gy = trackY + halfMeterPx; gy <= height; gy += halfMeterPx) horizontalLines.push(gy);

  // Track rail & ticks every 0.25 m, labelled every 0.5 m, up to the last half metre inside the rail
  const trackLeft = centerX - railLimitMeters * scale;
  const trackRight = centerX + railLimitMeters * scale;
  const ticks: Array<{ m: number; tx: number; major: boolean }> = [];
  const tickSteps = Math.floor((railLimitMeters - 0.2) / 0.5) * 2;
  for (let i = -tickSteps; i <= tickSteps; i++) {
    const m = i * 0.25;
    ticks.push({ m, tx: centerX + m * scale, major: i % 2 === 0 });
  }

  const leftStopHit = x <= -railLimitMeters + 0.005;
  const rightStopHit = x >= railLimitMeters - 0.005;

  // Control arrow & disturbance arrow (during live run, server frame supplies exact joint/tip coordinates)
  const showControlArrow = Math.abs(controlU) > 0.1;
  const controlArrowLen = Math.max(-70, Math.min(70, controlU * 2.5));

  const showDistArrow = !isIdlePreview && frame !== null && Math.abs(disturbanceForce) > 0.001;
  const pushPx =
    frame !== null
      ? centerX + (disturbanceTarget === 0 ? frame.joint1X : frame.tip2X) * scale
      : pivotScreenX;
  const pushPy =
    frame !== null
      ? pivotScreenY - (disturbanceTarget === 0 ? frame.joint1Y : frame.tip2Y) * scale
      : pivotScreenY;
  const pushMagPx = Math.min(100, Math.max(25, Math.abs(disturbanceForce) * 12));
  const pushLen = disturbanceForce >= 0 ? pushMagPx : -pushMagPx;
  const pushDir = pushLen >= 0 ? 1 : -1;
  const pushEnd = pushPx + pushLen;

  const refX = isIdlePreview ? previewReference : (frame?.reference ?? null);
  const refScreenX = refX !== null ? centerX + refX * scale : null;

  // Top-right Swing-Up Supervisor HUD styling
  const supMode = frame?.supervisorMode ?? 0;
  const modeLabel = supMode === 2 ? 'BALANCE' : supMode === 1 ? 'CAPTURE' : 'SWING-UP';
  const modeFg = supMode === 2 ? '#00E676' : supMode === 1 ? '#00E5FF' : '#FFAF24';
  const modeBg =
    supMode === 2
      ? 'rgba(10, 66, 38, 0.88)'
      : supMode === 1
        ? 'rgba(8, 58, 74, 0.88)'
        : 'rgba(72, 46, 8, 0.86)';
  const supStatus = frame?.supervisorStatus ?? 'Scanning';
  const lyapRatio = frame?.lyapunovRatio ?? null;
  const preGateAlpha = Math.max(1.0, frame?.preGateAlpha ?? 5.0);
  const ratioText =
    lyapRatio !== null && Number.isFinite(lyapRatio)
      ? `${lyapRatio < 100 ? lyapRatio.toFixed(2) : lyapRatio.toFixed(0)}  (gate < ${preGateAlpha.toFixed(1)})`
      : `∞  (gate < ${preGateAlpha.toFixed(1)})`;

  const readiness =
    lyapRatio !== null && Number.isFinite(lyapRatio) && lyapRatio >= 0
      ? preGateAlpha / (preGateAlpha + lyapRatio)
      : 0;

  const supBoxW = 290;
  const supBoxH = 128;
  const supBoxX = Math.max(296, width - supBoxW - 18);
  const showSupHud = isSwingUpSupervisor && supBoxX + supBoxW <= width - 10;
  const barW = supBoxW - 28;
  const fillW = Math.max(0, Math.min(barW, barW * readiness));

  return (
    <div ref={containerRef} className="w-full h-full bg-[#0E0F17] relative overflow-hidden">
      <svg width={width} height={height} className="block w-full h-full">
        {/* Background */}
        <rect x={0} y={0} width={width} height={height} fill="#0E0F17" />

        {/* Grid lines */}
        {verticalLines.map((line, idx) => (
          <line
            key={`vg-${idx}`}
            x1={line.x}
            y1={0}
            x2={line.x}
            y2={height}
            stroke={line.major ? '#1C1E2E' : '#141622'}
            strokeWidth={1}
          />
        ))}
        {horizontalLines.map((gy, idx) => (
          <line
            key={`hg-${idx}`}
            x1={0}
            y1={gy}
            x2={width}
            y2={gy}
            stroke="#141622"
            strokeWidth={1}
          />
        ))}

        {/* Track Rail & Slot */}
        <line
          x1={trackLeft}
          y1={trackY}
          x2={trackRight}
          y2={trackY}
          stroke="#2D3246"
          strokeWidth={10}
          strokeLinecap="round"
        />
        <line
          x1={trackLeft}
          y1={trackY}
          x2={trackRight}
          y2={trackY}
          stroke="#141826"
          strokeWidth={4}
          strokeLinecap="round"
        />

        {/* Physical ±x_lim End-Stop Bumpers */}
        <rect
          x={trackLeft - 8}
          y={trackY - 14}
          width={8}
          height={28}
          rx={2}
          fill={leftStopHit ? '#FF5A5A' : '#6E7DA0'}
        />
        <rect
          x={trackRight}
          y={trackY - 14}
          width={8}
          height={28}
          rx={2}
          fill={rightStopHit ? '#FF5A5A' : '#6E7DA0'}
        />

        {/* Reference Marker on Rail */}
        {refScreenX !== null && Math.abs(refX ?? 0) > 1e-4 && (
          <polygon
            points={`${refScreenX},${trackY + 6} ${refScreenX - 5},${trackY + 15} ${refScreenX + 5},${trackY + 15}`}
            fill="#10B981"
          />
        )}

        {/* Distance Scale Ticks */}
        {ticks.map((t) => (
          <g key={`tick-${t.m}`}>
            <line
              x1={t.tx}
              y1={trackY + 8}
              x2={t.tx}
              y2={trackY + 8 + (t.major ? 12 : 6)}
              stroke="#505A78"
              strokeWidth={2}
            />
            {t.major && (
              <text x={t.tx} y={trackY + 34} fill="#6E7DA0" fontSize={11} textAnchor="middle">
                {t.m.toFixed(1)}m
              </text>
            )}
          </g>
        ))}

        {/* Cart Wheels */}
        <circle
          cx={cartScreenX - wheelOffset}
          cy={wheelY}
          r={wheelRadius}
          fill="#121620"
          stroke="#5A6E96"
          strokeWidth={2}
        />
        <circle
          cx={cartScreenX + wheelOffset}
          cy={wheelY}
          r={wheelRadius}
          fill="#121620"
          stroke="#5A6E96"
          strokeWidth={2}
        />

        {/* Cart Body & Accent Stripe */}
        <rect
          x={cartScreenX - halfW}
          y={cartScreenY - halfH}
          width={cartWidth}
          height={cartHeight}
          rx={6}
          fill="#202638"
          stroke="#415073"
          strokeWidth={2.5}
        />
        <line
          x1={cartScreenX - halfW + 10}
          y1={cartScreenY - halfH + 6}
          x2={cartScreenX + halfW - 10}
          y2={cartScreenY - halfH + 6}
          stroke="#00E5FF"
          strokeWidth={3}
        />

        {/* Control Force Vector */}
        {showControlArrow && (
          <line
            x1={cartScreenX}
            y1={cartScreenY}
            x2={cartScreenX + controlArrowLen}
            y2={cartScreenY}
            stroke="#E6285A"
            strokeWidth={4}
            strokeLinecap="round"
          />
        )}

        {/* Two-Link Rig via Pure Declarative SVG Transforms (0 = upright, clockwise positive) */}
        <g transform={`translate(${pivotScreenX}, ${pivotScreenY}) rotate(${deg1})`}>
          {/* Link 1 (Cyan) */}
          <line x1={0} y1={0} x2={0} y2={-l1Px} stroke="#00D2FF" strokeWidth={8} strokeLinecap="round" />
          <line x1={0} y1={0} x2={0} y2={-l1Px} stroke="#C8F5FF" strokeWidth={3} strokeLinecap="round" />

          {/* Cart Pivot Pin */}
          <circle cx={0} cy={0} r={7} fill="#F0F5FF" stroke="#141826" strokeWidth={2} />
          <circle cx={0} cy={0} r={3.5} fill="#00A0E6" />

          {/* Joint 1 + Link 2 (theta2 is absolute from upright, so rotate by deg2 - deg1 relative to Link 1) */}
          <g transform={`translate(0, ${-l1Px}) rotate(${deg2 - deg1})`}>
            <line
              x1={0}
              y1={0}
              x2={0}
              y2={-l2Px}
              stroke="#FF9E00"
              strokeWidth={6.5}
              strokeLinecap="round"
            />
            <line
              x1={0}
              y1={0}
              x2={0}
              y2={-l2Px}
              stroke="#FFEBB4"
              strokeWidth={2.5}
              strokeLinecap="round"
            />

            {/* Joint 1 Pin */}
            <circle cx={0} cy={0} r={6.5} fill="#F0F5FF" stroke="#141826" strokeWidth={2} />
            <circle cx={0} cy={0} r={3} fill="#00A0E6" />

            {/* Tip 2 Bob */}
            <circle cx={0} cy={-l2Px} r={9} fill="rgba(255, 60, 100, 0.32)" />
            <circle cx={0} cy={-l2Px} r={5} fill="#FF3C64" />
          </g>
        </g>

        {/* Active Link Disturbance Push Arrow */}
        {showDistArrow && (
          <g>
            <line
              x1={pushPx}
              y1={pushPy}
              x2={pushEnd}
              y2={pushPy}
              stroke="#E6285A"
              strokeWidth={4}
              strokeLinecap="round"
            />
            <line
              x1={pushEnd}
              y1={pushPy}
              x2={pushEnd - pushDir * 9}
              y2={pushPy - 6}
              stroke="#E6285A"
              strokeWidth={4}
              strokeLinecap="round"
            />
            <line
              x1={pushEnd}
              y1={pushPy}
              x2={pushEnd - pushDir * 9}
              y2={pushPy + 6}
              stroke="#E6285A"
              strokeWidth={4}
              strokeLinecap="round"
            />
          </g>
        )}

        {/* Top-Left Telemetry HUD Box */}
        <g>
          <rect
            x={18}
            y={18}
            width={268}
            height={162}
            rx={8}
            fill="rgba(16, 20, 30, 0.88)"
            stroke="#2D3C5A"
            strokeWidth={1.5}
          />
          <text x={32} y={40} fill="#00E5FF" fontSize={12.5} fontWeight="bold">
            {controllerName || 'DIPC TELEMETRY'}
          </text>
          <line x1={32} y1={46} x2={272} y2={46} stroke="#2D3C5A" strokeWidth={1.5} />

          <text x={32} y={64} fill="#8CA0C3" fontSize={12}>
            Time (t):
          </text>
          <text x={147} y={64} fill="#F0F5FF" fontSize={12} fontFamily="Consolas, monospace">
            {time.toFixed(2)} s
          </text>

          <text x={32} y={84} fill="#8CA0C3" fontSize={12}>
            Cart Pos (x):
          </text>
          <text x={147} y={84} fill="#F0F5FF" fontSize={12} fontFamily="Consolas, monospace">
            {formatSigned(x, 3)} m
          </text>

          <text x={32} y={104} fill="#8CA0C3" fontSize={12}>
            Angle Link 1 (θ₁):
          </text>
          <text x={147} y={104} fill="#F0F5FF" fontSize={12} fontFamily="Consolas, monospace">
            {formatSigned(theta1, 2)} ({formatSigned(deg1, 1)}°)
          </text>

          <text x={32} y={124} fill="#8CA0C3" fontSize={12}>
            Angle Link 2 (θ₂):
          </text>
          <text x={147} y={124} fill="#F0F5FF" fontSize={12} fontFamily="Consolas, monospace">
            {formatSigned(theta2, 2)} ({formatSigned(deg2, 1)}°)
          </text>

          <text x={32} y={144} fill="#8CA0C3" fontSize={12}>
            Control Input (u):
          </text>
          <text x={147} y={144} fill="#F0F5FF" fontSize={12} fontFamily="Consolas, monospace">
            {formatSigned(controlU, 2)} N
          </text>

          <text x={32} y={164} fill="#8CA0C3" fontSize={12}>
            Geometry (L₁, L₂):
          </text>
          <text x={147} y={164} fill="#F0F5FF" fontSize={12} fontFamily="Consolas, monospace">
            {l1.toFixed(2)} m , {l2.toFixed(2)} m
          </text>
        </g>

        {/* Top-Right Swing-Up Switch Status HUD Card */}
        {showSupHud && (
          <g>
            <rect
              x={supBoxX}
              y={18}
              width={supBoxW}
              height={supBoxH}
              rx={8}
              fill="rgba(16, 20, 30, 0.90)"
              stroke={modeFg}
              strokeWidth={1.5}
            />
            <text x={supBoxX + 14} y={41} fill="#8CA0C3" fontSize={12.5} fontWeight="bold">
              SWING-UP SWITCH
            </text>

            <rect
              x={supBoxX + supBoxW - 98}
              y={26}
              width={86}
              height={20}
              rx={10}
              fill={modeBg}
              stroke={modeFg}
              strokeWidth={1.5}
            />
            <text
              x={supBoxX + supBoxW - 55}
              y={40}
              fill={modeFg}
              fontSize={12}
              fontWeight="bold"
              textAnchor="middle"
            >
              {modeLabel}
            </text>

            <line
              x1={supBoxX + 14}
              y1={52}
              x2={supBoxX + supBoxW - 14}
              y2={52}
              stroke="#2D3C5A"
              strokeWidth={1.5}
            />

            <text x={supBoxX + 14} y={72} fill="#8CA0C3" fontSize={12}>
              LQR Switch:
            </text>
            <text x={supBoxX + 96} y={72} fill={modeFg} fontSize={12} fontWeight="bold">
              {supStatus}
            </text>

            <text x={supBoxX + 14} y={94} fill="#8CA0C3" fontSize={12}>
              V / c_sat:
            </text>
            <text
              x={supBoxX + 96}
              y={94}
              fill="#F0F5FF"
              fontSize={12}
              fontFamily="Consolas, monospace"
            >
              {ratioText}
            </text>

            <rect x={supBoxX + 14} y={108} width={barW} height={10} rx={5} fill="#1E2436" />
            {fillW > 2 && (
              <rect x={supBoxX + 14} y={108} width={fillW} height={10} rx={5} fill={modeFg} />
            )}
            <line
              x1={supBoxX + 14 + barW * 0.5}
              y1={106}
              x2={supBoxX + 14 + barW * 0.5}
              y2={120}
              stroke="#F0F5FF"
              strokeWidth={1.5}
            />
            <text x={supBoxX + 14} y={134} fill="#8CA0C3" fontSize={10.5}>
              Far
            </text>
            <text
              x={supBoxX + 14 + barW * 0.5}
              y={134}
              fill="#8CA0C3"
              fontSize={10.5}
              textAnchor="middle"
            >
              Pre-Gate
            </text>
            <text x={supBoxX + 14 + barW} y={134} fill="#8CA0C3" fontSize={10.5} textAnchor="end">
              LQR Lock
            </text>
          </g>
        )}
      </svg>
    </div>
  );
});
