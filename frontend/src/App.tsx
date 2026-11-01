import { useEffect, useMemo, useState } from "react";
import { useQuery } from "@tanstack/react-query";
import { api } from "./api";
import { Hud, WorkspacePanel } from "./components/Panels";
import { Viewport } from "./three/Viewport";
import { useLab } from "./store";
import { format } from "./lib/math";
import type { CameraMode, Snapshot, Workspace } from "./types";

const WORKSPACES: { id: Workspace; label: string }[] = [
  { id: "flight", label: "Flight Deck" },
  { id: "mission", label: "Mission Studio" },
  { id: "sensors", label: "Sensor Lab" },
  { id: "physics", label: "Physics Lab" },
  { id: "environment", label: "Environment" },
  { id: "experiments", label: "Experiments" },
  { id: "replay", label: "Replay" },
  { id: "research", label: "Research" },
];

const CAMERAS: CameraMode[] = ["orbit", "chase", "top", "first", "free", "fixed"];

export function App() {
  const lab = useLab();
  const scenarios = useQuery({ queryKey: ["scenarios"], queryFn: api.scenarios });
  const [panelOpen, setPanelOpen] = useState(true);

  useEffect(() => {
    let active = true;
    api.create("hover").then((created) => {
      if (!active) {
        void api.remove(created.simulation_id);
        return;
      }
      useLab.getState().setSimulationId(created.simulation_id);
      useLab.getState().pushSnapshot(created.snapshot);
    }).catch(() => {
      if (active) useLab.getState().setOffline(true);
    });
    return () => {
      active = false;
    };
  }, []);

  useEffect(() => {
    const id = lab.simulationId;
    if (!id) return;
    const protocol = window.location.protocol === "https:" ? "wss" : "ws";
    const socket = new WebSocket(`${protocol}://${window.location.host}/api/v1/simulations/${id}/stream`);
    socket.onmessage = (event) => {
      const message = JSON.parse(event.data) as { data?: Snapshot };
      if (message.data) useLab.getState().pushSnapshot(message.data);
    };
    return () => socket.close();
  }, [lab.simulationId]);

  useEffect(() => {
    const pressed = new Set<string>();
    let manual = false;
    const typing = (event: KeyboardEvent) => event.target instanceof HTMLInputElement || event.target instanceof HTMLTextAreaElement;
    const onKeyDown = (event: KeyboardEvent) => {
      if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === "k") {
        event.preventDefault();
        useLab.getState().setPalette(!useLab.getState().palette);
        return;
      }
      if (typing(event)) return;
      pressed.add(event.key.toLowerCase());
      if (event.key === " ") {
        event.preventDefault();
        void toggleRun();
      }
    };
    const onKeyUp = (event: KeyboardEvent) => pressed.delete(event.key.toLowerCase());
    const timer = window.setInterval(() => {
      const state = useLab.getState();
      if (!state.simulationId || state.workspace !== "flight" || state.palette) return;
      const forward = (pressed.has("w") ? 1 : 0) - (pressed.has("s") ? 1 : 0);
      const left = (pressed.has("a") ? 1 : 0) - (pressed.has("d") ? 1 : 0);
      const up = (pressed.has("r") ? 1 : 0) - (pressed.has("f") ? 1 : 0);
      const yaw = (pressed.has("q") ? 1 : 0) - (pressed.has("e") ? 1 : 0);
      if (forward || left || up || yaw) {
        manual = true;
        void api.controls(state.simulationId, { mode: "manual", forward: forward * 2, left: left * 2, up: up * 1.2, yaw_rate: yaw * 0.8 });
      } else if (manual) {
        manual = false;
        const position = state.snapshot?.position;
        if (position) void api.controls(state.simulationId, { mode: "position_hold", position });
      }
    }, 120);
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    return () => {
      window.clearInterval(timer);
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
    };
  }, []);

  const commands = useMemo(() => [
    { label: "Start simulation", run: () => void runAction("start") },
    { label: "Pause simulation", run: () => void runAction("pause") },
    { label: "Reset simulation", run: () => void runAction("reset") },
    ...CAMERAS.map((camera) => ({ label: `Camera: ${camera}`, run: () => useLab.getState().setCamera(camera) })),
    ...WORKSPACES.map((item) => ({ label: item.label, run: () => useLab.getState().setWorkspace(item.id) })),
    { label: "Hide interface", run: () => useLab.getState().setChrome(false) },
  ], []);

  return (
    <main className="relative h-full overflow-hidden bg-[#07090e] text-ink">
      <Viewport />
      {lab.offline && (
        <div className="pointer-events-none absolute inset-0 grid place-items-center">
          <div className="glass max-w-md rounded-2xl px-6 py-5 text-center">
            <div className="text-lg">Physics engine offline</div>
            <p className="mt-2 text-sm leading-6 text-muted">Start the AeroSim API. The viewport will not invent a trajectory while the simulator is disconnected.</p>
          </div>
        </div>
      )}
      {lab.chrome && (
        <>
          <header className="glass absolute left-4 right-4 top-4 z-20 flex items-center gap-4 rounded-2xl px-4 py-2.5">
            <div className="flex items-center gap-2">
              <span className="grid h-7 w-7 place-items-center rounded-full border border-cyan/50 text-[10px] text-cyan">AS</span>
              <div>
                <div className="text-sm leading-none">AeroSim</div>
                <div className="text-[11px] text-muted">Flight laboratory</div>
              </div>
            </div>
            <label className="text-xs text-muted">
              Scenario
              <select
                className="ml-2 rounded-md bg-transparent text-ink"
                value={lab.scenario}
                onChange={(event) => void loadScenario(event.target.value)}
              >
                {(scenarios.data ?? [{ id: lab.scenario, description: "", world: "", seed: 0 }]).map((item) => (
                  <option key={item.id} value={item.id}>{item.id}</option>
                ))}
              </select>
            </label>
            <Status />
            <div className="ml-auto flex items-center gap-3 text-xs">
              <span className="num text-muted">{format(lab.snapshot?.sim_time ?? 0, 2)} s</span>
              <span className="num text-muted">{lab.fps} fps</span>
              <button className="rounded-full border border-white/10 px-3 py-1" onClick={() => lab.setPalette(true)}>Command</button>
            </div>
          </header>
          <nav className="glass absolute left-1/2 top-[4.6rem] z-20 flex -translate-x-1/2 gap-1 rounded-full px-2 py-1">
            {WORKSPACES.map((item) => (
              <button
                key={item.id}
                onClick={() => lab.setWorkspace(item.id)}
                className={`rounded-full px-3 py-1 text-xs ${lab.workspace === item.id ? "bg-white/10 text-ink" : "text-muted"}`}
              >
                {item.label}
              </button>
            ))}
          </nav>
          {(lab.workspace === "flight" || lab.workspace === "mission" || lab.workspace === "physics") && <Hud />}
          {panelOpen && (
            <aside className="glass absolute bottom-24 right-4 top-36 z-20 w-[340px] overflow-auto rounded-2xl p-4">
              <div className="mb-3 flex justify-end">
                <button className="text-xs text-muted" onClick={() => setPanelOpen(false)}>Hide</button>
              </div>
              <WorkspacePanel />
            </aside>
          )}
          {!panelOpen && (
            <button className="glass absolute bottom-24 right-4 z-20 rounded-full px-3 py-1 text-xs" onClick={() => setPanelOpen(true)}>Inspector</button>
          )}
          <footer className="glass absolute bottom-4 left-4 right-4 z-20 flex items-center gap-3 rounded-2xl px-4 py-3">
            <button className="rounded-full bg-cyan px-4 py-1.5 text-sm text-[#062029]" onClick={() => void runAction("start")}>Start</button>
            <button className="rounded-full border border-white/15 px-4 py-1.5 text-sm" onClick={() => void runAction("pause")}>Pause</button>
            <button className="rounded-full border border-white/15 px-4 py-1.5 text-sm" onClick={() => void runAction("reset")}>Reset</button>
            <button className="rounded-full border border-white/15 px-4 py-1.5 text-sm" onClick={() => lab.simulationId && void api.controls(lab.simulationId, { mode: "land" })}>Land</button>
            <div className="num ml-auto text-xs text-muted">
              {lab.snapshot ? `${lab.snapshot.simulation_status} · ${lab.snapshot.scenario_id}` : "waiting"}
            </div>
            <div className="flex gap-1">
              {CAMERAS.map((camera) => (
                <button key={camera} className={`rounded-full px-2 py-1 text-[11px] ${lab.camera === camera ? "text-cyan" : "text-muted"}`} onClick={() => lab.setCamera(camera)}>
                  {camera}
                </button>
              ))}
            </div>
          </footer>
        </>
      )}
      {!lab.chrome && (
        <button className="glass absolute bottom-4 left-4 z-20 rounded-full px-3 py-1 text-xs" onClick={() => lab.setChrome(true)}>Show interface</button>
      )}
      {lab.palette && <Palette commands={commands} onClose={() => lab.setPalette(false)} />}
    </main>
  );
}

function Status() {
  const snapshot = useLab((state) => state.snapshot);
  const connected = useLab((state) => state.connected);
  const tone = snapshot?.simulation_status === "running" ? "text-emerald" : snapshot?.simulation_status === "failed" ? "text-coral" : "text-amber";
  return <span className={`text-xs ${tone}`}>{connected ? snapshot?.simulation_status ?? "ready" : "offline"}</span>;
}

function Palette({ commands, onClose }: { commands: { label: string; run: () => void }[]; onClose: () => void }) {
  const [query, setQuery] = useState("");
  const visible = commands.filter((command) => command.label.toLowerCase().includes(query.toLowerCase()));
  return (
    <div className="absolute inset-0 z-30 grid place-items-start bg-black/40 pt-28" onClick={onClose}>
      <div className="glass w-[480px] rounded-2xl p-3" onClick={(event) => event.stopPropagation()}>
        <input autoFocus className="w-full bg-transparent px-2 py-2 outline-none" placeholder="Search commands" value={query} onChange={(event) => setQuery(event.target.value)} />
        <div className="max-h-80 overflow-auto">
          {visible.map((command) => (
            <button key={command.label} className="block w-full rounded-lg px-2 py-2 text-left text-sm hover:bg-white/5" onClick={() => { command.run(); onClose(); }}>
              {command.label}
            </button>
          ))}
        </div>
      </div>
    </div>
  );
}

async function loadScenario(name: string) {
  const current = useLab.getState().simulationId;
  if (current) await api.remove(current).catch(() => undefined);
  const created = await api.create(name);
  useLab.setState({ simulationId: created.simulation_id, scenario: name, history: [], previous: null });
  useLab.getState().pushSnapshot(created.snapshot);
}

async function runAction(action: "start" | "pause" | "reset") {
  const id = useLab.getState().simulationId;
  if (!id) return;
  const snapshot = action === "start" ? await api.start(id) : action === "pause" ? await api.pause(id) : await api.reset(id);
  useLab.getState().pushSnapshot(snapshot);
}

async function toggleRun() {
  const status = useLab.getState().snapshot?.simulation_status;
  await runAction(status === "running" ? "pause" : "start");
}
