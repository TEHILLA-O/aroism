import type { ScenarioSummary, Snapshot } from "./types";

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const response = await fetch(path, {
    headers: { "Content-Type": "application/json", ...(init?.headers ?? {}) },
    ...init,
  });
  if (!response.ok) {
    throw new Error(`${response.status} ${await response.text()}`);
  }
  if (response.headers.get("content-type")?.includes("application/pdf")) {
    return response as unknown as T;
  }
  return response.json() as Promise<T>;
}

export const api = {
  scenarios: () => request<ScenarioSummary[]>("/api/v1/scenarios"),
  create: (scenario: string) =>
    request<{ simulation_id: string; snapshot: Snapshot }>("/api/v1/simulations", {
      method: "POST",
      body: JSON.stringify({ scenario }),
    }),
  start: (id: string) => request<Snapshot>(`/api/v1/simulations/${id}/start`, { method: "POST" }),
  pause: (id: string) => request<Snapshot>(`/api/v1/simulations/${id}/pause`, { method: "POST" }),
  reset: (id: string) => request<Snapshot>(`/api/v1/simulations/${id}/reset`, { method: "POST" }),
  remove: (id: string) => request<{ stopped: string }>(`/api/v1/simulations/${id}`, { method: "DELETE" }),
  controls: (id: string, body: object) =>
    request<Snapshot>(`/api/v1/simulations/${id}/controls`, { method: "POST", body: JSON.stringify(body) }),
  environment: (id: string, body: object) =>
    request<Snapshot>(`/api/v1/simulations/${id}/environment`, { method: "POST", body: JSON.stringify(body) }),
  sensor: (id: string, body: object) =>
    request<Snapshot>(`/api/v1/simulations/${id}/sensors`, { method: "POST", body: JSON.stringify(body) }),
  faults: (id: string, health: number[]) =>
    request(`/api/v1/simulations/${id}/faults`, { method: "POST", body: JSON.stringify(health) }),
  mass: (id: string, mass: number) =>
    request<Snapshot>(`/api/v1/simulations/${id}/vehicle`, { method: "POST", body: JSON.stringify({ mass }) }),
  plan: (body: object) => request<{ success: boolean; path: number[][]; reason: string }>("/api/v1/routes", { method: "POST", body: JSON.stringify(body) }),
  experiments: () => request<Record<string, unknown>[]>("/api/v1/experiments"),
  runExperiment: (scenario: string, seeds: number[], gust_sigma?: number) =>
    request<Record<string, unknown>>("/api/v1/experiments", {
      method: "POST",
      body: JSON.stringify({ scenario, seeds, gust_sigma }),
    }),
  tests: () => request<{ state: string; results: { name: string; passed: boolean; metrics?: Record<string, number | null> }[] }>("/api/v1/tests"),
  startTests: () => request("/api/v1/tests", { method: "POST" }),
  replay: (id: string) => request<Record<string, unknown>>(`/api/v1/replays/${id}`),
  presets: () => request<Record<string, { wind_velocity: number[]; gust_sigma: number; turbulence: number }>>("/api/v1/weather-presets"),
  reportUrl: (id: string) => `/api/v1/reports/${id}`,
};
