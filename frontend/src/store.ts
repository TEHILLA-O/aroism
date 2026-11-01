import { create } from "zustand";
import type { CameraMode, Snapshot, Workspace } from "./types";

export interface Sample {
  t: number;
  accel: number[];
  gyro: number[];
  estimate: number[];
  truth: number[];
  gps: number[];
}

interface LabState {
  workspace: Workspace;
  camera: CameraMode;
  chrome: boolean;
  palette: boolean;
  simulationId: string | null;
  scenario: string;
  connected: boolean;
  offline: boolean;
  snapshot: Snapshot | null;
  previous: Snapshot | null;
  receivedAt: number;
  previousAt: number;
  fps: number;
  history: Sample[];
  setWorkspace: (workspace: Workspace) => void;
  setCamera: (camera: CameraMode) => void;
  setChrome: (chrome: boolean) => void;
  setPalette: (palette: boolean) => void;
  setScenario: (scenario: string) => void;
  setSimulationId: (simulationId: string | null) => void;
  setOffline: (offline: boolean) => void;
  pushSnapshot: (snapshot: Snapshot) => void;
  setFps: (fps: number) => void;
}

export const useLab = create<LabState>((set) => ({
  workspace: "flight",
  camera: "orbit",
  chrome: true,
  palette: false,
  simulationId: null,
  scenario: "hover",
  connected: false,
  offline: false,
  snapshot: null,
  previous: null,
  receivedAt: 0,
  previousAt: 0,
  fps: 0,
  history: [],
  setWorkspace: (workspace) => set({ workspace }),
  setCamera: (camera) => set({ camera }),
  setChrome: (chrome) => set({ chrome }),
  setPalette: (palette) => set({ palette }),
  setScenario: (scenario) => set({ scenario }),
  setSimulationId: (simulationId) => set({ simulationId, connected: false }),
  setOffline: (offline) => set({ offline }),
  setFps: (fps) => set({ fps }),
  pushSnapshot: (snapshot) =>
    set((state) => {
      const now = performance.now();
      const accel = snapshot.sensors.accelerometer?.noisy ?? snapshot.sensors.accelerometer?.ideal ?? [0, 0, 0];
      const gyro = snapshot.sensors.gyroscope?.noisy ?? [0, 0, 0];
      const sample: Sample = {
        t: snapshot.sim_time,
        accel,
        gyro,
        estimate: snapshot.estimated.position,
        truth: snapshot.position,
        gps: snapshot.sensors.gps?.delivered ?? [0, 0, 0],
      };
      const history = state.history.length && state.history[state.history.length - 1].t === sample.t
        ? state.history
        : [...state.history, sample].slice(-240);
      return {
        previous: state.snapshot,
        snapshot,
        previousAt: state.receivedAt || now,
        receivedAt: now,
        connected: true,
        offline: false,
        history,
      };
    }),
}));
