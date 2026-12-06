import type { AutoCalculateResponse, Frame, LabMetadata, LabParameters } from '../types/lab';

// In development the page (port 5173) talks to the API on port 5063. In production both are
// served from the same address, so the path is relative.
export const API_BASE = import.meta.env.PROD ? '' : 'http://localhost:5063';

async function parseErrorMessage(r: Response, prefix: string): Promise<string> {
  const raw = await r.text();
  try {
    const parsed: unknown = JSON.parse(raw);
    if (Array.isArray(parsed) && parsed.every((x) => typeof x === 'string')) {
      return parsed.join(' ');
    }
    if (parsed && typeof parsed === 'object' && 'title' in parsed && typeof parsed.title === 'string') {
      return `${prefix}: ${parsed.title}`;
    }
  } catch {
    // Plain-text body
  }
  return raw ? `${prefix}: ${raw}` : `${prefix} (HTTP ${r.status})`;
}

function wrapNetworkError(err: unknown): Error {
  if (err instanceof TypeError) {
    return new Error(
      'Cannot reach the DipLabSim API server at http://localhost:5063. Make sure DipLabSim.Api is running.',
    );
  }
  return err instanceof Error ? err : new Error(String(err));
}

/** The engine's defaults. The page starts from these and never invents its own. */
export async function fetchDefaults(): Promise<LabParameters> {
  try {
    const r = await fetch(`${API_BASE}/api/simulation/defaults`);
    if (!r.ok) throw new Error(await parseErrorMessage(r, 'Defaults refused'));
    return (await r.json()) as LabParameters;
  } catch (err: unknown) {
    throw wrapNetworkError(err);
  }
}

/** Static component metadata, parameter descriptors and '?' help texts from the server. */
export async function fetchMetadata(): Promise<LabMetadata> {
  try {
    const r = await fetch(`${API_BASE}/api/simulation/metadata`);
    if (!r.ok) throw new Error(await parseErrorMessage(r, 'Metadata refused'));
    return (await r.json()) as LabMetadata;
  } catch (err: unknown) {
    throw wrapNetworkError(err);
  }
}

/** Server-validated t = 0 preview frame (world rig coordinates and controller gains summary). */
export async function fetchPreview(parameters: LabParameters): Promise<Frame> {
  try {
    const r = await fetch(`${API_BASE}/api/simulation/preview`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(parameters),
    });
    if (!r.ok) throw new Error(await parseErrorMessage(r, 'Invalid parameters'));
    return (await r.json()) as Frame;
  } catch (err: unknown) {
    throw wrapNetworkError(err);
  }
}

/** Server-side optimal controller gain auto-calculation for the current plant parameters. */
export async function requestAutoCalculate(parameters: LabParameters): Promise<AutoCalculateResponse> {
  try {
    const r = await fetch(`${API_BASE}/api/simulation/auto-calculate`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(parameters),
    });
    if (!r.ok) throw new Error(await parseErrorMessage(r, 'Auto-calculate refused'));
    return (await r.json()) as AutoCalculateResponse;
  } catch (err: unknown) {
    throw wrapNetworkError(err);
  }
}

/** A whole run as fast as the server can compute it. For a static plot or a check. */
export async function runWhole(parameters: LabParameters): Promise<Frame[]> {
  try {
    const r = await fetch(`${API_BASE}/api/simulation/run`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(parameters),
    });
    if (!r.ok) throw new Error(await parseErrorMessage(r, 'Run refused'));
    return (await r.json()) as Frame[];
  } catch (err: unknown) {
    throw wrapNetworkError(err);
  }
}
