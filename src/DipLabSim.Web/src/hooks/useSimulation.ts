import { useCallback, useEffect, useRef, useState } from 'react';
import * as signalR from '@microsoft/signalr';
import { API_BASE } from '../api/labApi';
import type { DisturbanceTarget, Frame, LabParameters } from '../types/lab';

export type RunStatus = 'idle' | 'running' | 'paused' | 'finished' | 'error';
export type ConnectionState = 'connecting' | 'connected' | 'reconnecting' | 'disconnected';

/** At most this many frames are kept: ten minutes of 10 ms frames. */
const MAX_FRAMES = 60_000;

function sanitizeFrameNumber(v: unknown): number {
  if (typeof v === 'number') return v;
  if (v === 'NaN') return Number.NaN;
  if (v === 'Infinity') return Number.POSITIVE_INFINITY;
  if (v === '-Infinity') return Number.NEGATIVE_INFINITY;
  return Number(v);
}

function normalizeFrame(raw: Frame): Frame {
  return {
    ...raw,
    time: sanitizeFrameNumber(raw.time),
    x: sanitizeFrameNumber(raw.x),
    theta1: sanitizeFrameNumber(raw.theta1),
    theta2: sanitizeFrameNumber(raw.theta2),
    dx: sanitizeFrameNumber(raw.dx),
    dTheta1: sanitizeFrameNumber(raw.dTheta1),
    dTheta2: sanitizeFrameNumber(raw.dTheta2),
    reference: raw.reference === null ? null : sanitizeFrameNumber(raw.reference),
    control: sanitizeFrameNumber(raw.control),
    controllerForce: sanitizeFrameNumber(raw.controllerForce),
    manualCartForce: sanitizeFrameNumber(raw.manualCartForce),
    disturbanceForce: sanitizeFrameNumber(raw.disturbanceForce),
    l1: sanitizeFrameNumber(raw.l1),
    l2: sanitizeFrameNumber(raw.l2),
    joint1X: sanitizeFrameNumber(raw.joint1X),
    joint1Y: sanitizeFrameNumber(raw.joint1Y),
    tip2X: sanitizeFrameNumber(raw.tip2X),
    tip2Y: sanitizeFrameNumber(raw.tip2Y),
    lyapunovRatio: raw.lyapunovRatio === null ? null : sanitizeFrameNumber(raw.lyapunovRatio),
    preGateAlpha: raw.preGateAlpha === null ? null : sanitizeFrameNumber(raw.preGateAlpha),
    predictedWindowTime:
      raw.predictedWindowTime === null ? null : sanitizeFrameNumber(raw.predictedWindowTime),
  };
}

/**
 * The live run, as seen from the page. Frames go into a buffer that is NOT React state.
 * Batches of ~7 frames (66 ms) arrive ~15 times/sec; requestAnimationFrame smoothly steps
 * a playhead through every received server frame at 60-144 Hz without computing any physics.
 */
export function useSimulation() {
  const connection = useRef<signalR.HubConnection | null>(null);
  const frames = useRef<Frame[]>([]);
  const received = useRef(0);
  const statusRef = useRef<RunStatus>('idle');

  const [frameCount, setFrameCount] = useState(0);
  const [latest, setLatest] = useState<Frame | null>(null);
  const [status, setStatus] = useState<RunStatus>('idle');
  const [connectionState, setConnectionState] = useState<ConnectionState>('connecting');
  const [error, setError] = useState<string | null>(null);

  const updateStatus = useCallback((next: RunStatus) => {
    statusRef.current = next;
    setStatus(next);
  }, []);

  useEffect(() => {
    let disposed = false;
    const conn = new signalR.HubConnectionBuilder()
      .withUrl(`${API_BASE}/hubs/simulation`)
      .withAutomaticReconnect()
      .build();

    conn.on('FrameBatch', (batch: Frame[]) => {
      const buffer = frames.current;
      for (let i = 0; i < batch.length; i++) {
        buffer.push(normalizeFrame(batch[i]));
      }
      if (buffer.length > MAX_FRAMES) {
        buffer.splice(0, buffer.length - MAX_FRAMES);
      }
      received.current += batch.length;
    });

    conn.on('SimulationComplete', () => {
      const buffer = frames.current;
      if (buffer.length > 0) {
        setLatest(buffer[buffer.length - 1]);
        setFrameCount(buffer.length);
      }
      updateStatus('finished');
    });

    conn.on('SimulationError', (message: string) => {
      setError(message);
      updateStatus('error');
    });

    conn.onreconnecting(() => {
      if (!disposed) {
        setConnectionState('reconnecting');
        setError('Connection to server interrupted — attempting to reconnect...');
      }
    });

    conn.onreconnected(() => {
      if (!disposed) {
        setConnectionState('connected');
        setError(null);
      }
    });

    conn.onclose(() => {
      if (!disposed) {
        setConnectionState('disconnected');
        setError('Disconnected from the DipLabSim API server (http://localhost:5063).');
        if (statusRef.current === 'running' || statusRef.current === 'paused') {
          updateStatus('error');
        }
      }
    });

    conn
      .start()
      .then(() => {
        if (!disposed) {
          setConnectionState('connected');
        }
      })
      .catch(() => {
        if (!disposed) {
          setConnectionState('disconnected');
          setError(
            'Cannot reach the DipLabSim API server at http://localhost:5063. Start DipLabSim.Api and refresh or press Retry.',
          );
          updateStatus('error');
        }
      });

    connection.current = conn;
    return () => {
      disposed = true;
      void conn.stop();
    };
  }, [updateStatus]);

  // Smooth 60-144 Hz screen playback across buffered 10 ms server frames (at most once per rAF).
  useEffect(() => {
    let handle = 0;
    let shownReceived = -1;
    let shownFrameTime = -1;
    let playheadSimTime = -1;
    let lastRafMs = performance.now();

    const tick = (nowMs: number) => {
      const dtSec = Math.min(0.05, Math.max(0, (nowMs - lastRafMs) * 0.001));
      lastRafMs = nowMs;

      const buffer = frames.current;
      const len = buffer.length;
      const curStatus = statusRef.current;

      if (len === 0) {
        playheadSimTime = -1;
        shownFrameTime = -1;
      } else if (curStatus !== 'running') {
        // When paused, finished or stopped, show the exact latest received frame immediately.
        const endFrame = buffer[len - 1];
        if (shownFrameTime !== endFrame.time || shownReceived !== received.current) {
          shownFrameTime = endFrame.time;
          shownReceived = received.current;
          playheadSimTime = endFrame.time;
          setLatest(endFrame);
          setFrameCount(len);
        }
      } else {
        // Running: smoothly advance playhead through the 66 ms batch buffer at 1.0x pace
        // so every 10 ms server frame is displayed smoothly instead of stepping at 15 Hz.
        const newestTime = buffer[len - 1].time;
        if (playheadSimTime < 0) {
          playheadSimTime = buffer[0].time;
        } else {
          const backlog = newestTime - playheadSimTime;
          if (backlog > 0.25) {
            // The screen fell behind the run (few redraws per second: a slow computer, a heavy
            // plot or a background tab). Jump to the newest frames instead of trailing further
            // and further behind real time.
            playheadSimTime = newestTime - 0.066;
          } else {
            // Gentle catch-up if more than ~90 ms of frames are buffered, never exceeding newestTime
            const rate = backlog > 0.09 ? 1.15 : 1.0;
            playheadSimTime = Math.min(newestTime, playheadSimTime + dtSec * rate);
          }
        }

        // Binary-search the latest server frame with time <= playheadSimTime
        let lo = 0;
        let hi = len - 1;
        while (lo < hi) {
          const mid = (lo + hi + 1) >> 1;
          if (buffer[mid].time <= playheadSimTime) lo = mid;
          else hi = mid - 1;
        }
        const chosen = buffer[lo];

        if (chosen.time !== shownFrameTime) {
          shownFrameTime = chosen.time;
          setLatest(chosen);
        }
        if (received.current !== shownReceived) {
          shownReceived = received.current;
          setFrameCount(len);
        }
      }

      handle = requestAnimationFrame(tick);
    };

    handle = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(handle);
  }, []);

  const ensureConnected = useCallback(async () => {
    const conn = connection.current;
    if (!conn) throw new Error('SignalR connection is not initialized.');
    if (conn.state === signalR.HubConnectionState.Disconnected) {
      await conn.start();
      setConnectionState('connected');
    }
    if (conn.state !== signalR.HubConnectionState.Connected) {
      throw new Error(
        'Cannot reach the DipLabSim API server at http://localhost:5063. Make sure the server is running.',
      );
    }
    return conn;
  }, []);

  const call = useCallback(
    async (method: string, ...args: unknown[]) => {
      try {
        const conn = await ensureConnected();
        await conn.invoke(method, ...args);
      } catch (e: unknown) {
        const msg =
          e instanceof Error
            ? e.message
            : 'Cannot reach the DipLabSim API server at http://localhost:5063.';
        setError(msg);
        updateStatus('error');
      }
    },
    [ensureConnected, updateStatus],
  );

  const start = useCallback(
    async (parameters: LabParameters) => {
      frames.current = [];
      received.current = 0;
      setFrameCount(0);
      setLatest(null);
      setError(null);
      updateStatus('running');
      await call('StartSimulation', parameters);
    },
    [call, updateStatus],
  );

  const pause = useCallback(() => {
    updateStatus('paused');
    return call('PauseSimulation');
  }, [call, updateStatus]);

  const resume = useCallback(() => {
    updateStatus('running');
    return call('ResumeSimulation');
  }, [call, updateStatus]);

  const stop = useCallback(async () => {
    frames.current = [];
    received.current = 0;
    setFrameCount(0);
    setLatest(null);
    setError(null);
    updateStatus('idle');
    if (connection.current?.state === signalR.HubConnectionState.Connected) {
      await call('StopSimulation');
    }
  }, [call, updateStatus]);

  const clearError = useCallback(() => {
    setError(null);
    if (statusRef.current === 'error') {
      updateStatus('idle');
    }
  }, [updateStatus]);

  const exportCsv = useCallback(async (): Promise<string> => {
    const conn = connection.current;
    if (conn && conn.state === signalR.HubConnectionState.Connected) {
      try {
        const serverCsv = await conn.invoke<string>('ExportCsv');
        if (serverCsv && serverCsv.length > 0) return serverCsv;
      } catch {
        // Fallback to client frame buffer below if session was already cleared.
      }
    }
    const header =
      'time_s,x_m,theta1_rad,theta2_rad,dx_m_s,dtheta1_rad_s,dtheta2_rad_s,control_u_N,disturbance_N';
    const rows = frames.current.map(
      (f) =>
        `${f.time},${f.x},${f.theta1},${f.theta2},${f.dx},${f.dTheta1},${f.dTheta2},${f.control},${f.disturbanceForce}`,
    );
    return [header, ...rows].join('\n') + '\n';
  }, []);

  return {
    frames,
    frameCount,
    latest,
    status,
    connectionState,
    error,
    clearError,
    exportCsv,
    start,
    pause,
    resume,
    stop,
    setReference: (value: number) => call('SetReference', value),
    setManualCartForce: (force: number) => call('SetManualCartForce', force),
    pulseCart: (force: number, duration: number) => call('PulseCart', force, duration),
    pushLink: (target: DisturbanceTarget, force: number, duration: number) =>
      call('PushLink', target, force, duration),
  };
}
