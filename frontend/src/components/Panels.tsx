import { useEffect, useState } from "react";
import ReactECharts from "echarts-for-react";
import { useLab } from "../store";
import { api } from "../api";
import { degrees, format, windFromVector, windVector } from "../lib/math";
import type { Snapshot } from "../types";

function Chart({ title, traces }: { title: string; traces: { name: string; data: number[]; color: string }[] }) {
  return (
    <ReactECharts
      style={{ height: 150 }}
      option={{
        backgroundColor: "transparent",
        title: { text: title, textStyle: { color: "#e7e4df", fontSize: 12, fontFamily: "Outfit", fontWeight: 500 } },
        grid: { left: 38, right: 8, top: 28, bottom: 18 },
        xAxis: { type: "category", show: false, data: traces[0]?.data.map((_, index) => index) ?? [] },
        yAxis: {
          type: "value",
          axisLabel: { color: "#93a0b5", fontSize: 10 },
          splitLine: { lineStyle: { color: "rgba(255,255,255,0.06)" } },
        },
        series: traces.map((trace) => ({
          type: "line",
          name: trace.name,
          data: trace.data,
          showSymbol: false,
          lineStyle: { width: 1.4, color: trace.color },
        })),
      }}
    />
  );
}

export function WorkspacePanel() {
  const workspace = useLab((state) => state.workspace);
  if (workspace === "sensors") return <SensorPanel />;
  if (workspace === "physics") return <PhysicsPanel />;
  if (workspace === "environment") return <EnvironmentPanel />;
  if (workspace === "mission") return <MissionPanel />;
  if (workspace === "experiments") return <ExperimentPanel />;
  if (workspace === "replay") return <ReplayPanel />;
  if (workspace === "research") return <ResearchPanel />;
  return <FlightInspector />;
}

function FlightInspector() {
  const snapshot = useLab((state) => state.snapshot);
  if (!snapshot) return <Note>The vehicle inspector fills in when the physics engine sends a state.</Note>;
  return (
    <div className="space-y-3 text-sm">
      <Header title="Vehicle" detail={snapshot.vehicle_name} />
      <Row label="Mass response" value="1.10 kg nominal" />
      <Row label="Mode" value={snapshot.flight_mode} />
      <Row label="Mission" value={snapshot.mission_state} />
      <Row label="Seed" value={String(snapshot.seed)} />
      <Row label="Range down" value={snapshot.range_down == null ? "no return" : `${format(snapshot.range_down)} m`} />
      <Row label="Range forward" value={snapshot.range_forward == null ? "no return" : `${format(snapshot.range_forward)} m`} />
      <p className="text-xs leading-5 text-muted">
        Keyboard commands are velocity setpoints. W and S move forward and back, A and D move left and right, R and F climb and descend, Q and E yaw. Releasing the keys commands a position hold. They are not motor voltages.
      </p>
    </div>
  );
}

function SensorPanel() {
  const history = useLab((state) => state.history);
  const snapshot = useLab((state) => state.snapshot);
  const [noise, setNoise] = useState(0.08);
  const [dropout, setDropout] = useState(0);
  const id = useLab((state) => state.simulationId);
  return (
    <div className="space-y-2">
      <Header title="Sensor lab" detail="Measurements come from the simulated state" />
      <label className="block text-xs text-muted">
        Accelerometer noise σ (m/s²)
        <input className="mt-1 w-full" type="range" min={0} max={1.5} step={0.01} value={noise} onChange={(event) => {
          const value = Number(event.target.value);
          setNoise(value);
          if (id) void api.sensor(id, { name: "accelerometer", noise_std: [value, value, value] });
        }} />
      </label>
      <label className="block text-xs text-muted">
        GPS dropout probability
        <input className="mt-1 w-full" type="range" min={0} max={1} step={0.01} value={dropout} onChange={(event) => {
          const value = Number(event.target.value);
          setDropout(value);
          if (id) void api.sensor(id, { name: "gps", dropout_probability: value });
        }} />
      </label>
      <Status snapshot={snapshot} />
      <Chart title="Accelerometer (m/s²)" traces={[
        { name: "x", color: "#ff7d72", data: history.map((sample) => sample.accel[0] ?? 0) },
        { name: "y", color: "#3dcc97", data: history.map((sample) => sample.accel[1] ?? 0) },
        { name: "z", color: "#3dd6ff", data: history.map((sample) => sample.accel[2] ?? 0) },
      ]} />
      <Chart title="Estimated vs true east (m)" traces={[
        { name: "true", color: "#e7e4df", data: history.map((sample) => sample.truth[0] ?? 0) },
        { name: "estimate", color: "#b3a6ff", data: history.map((sample) => sample.estimate[0] ?? 0) },
      ]} />
    </div>
  );
}

function Status({ snapshot }: { snapshot: Snapshot | null }) {
  if (!snapshot) return null;
  return (
    <div className="grid grid-cols-2 gap-2 text-xs">
      {Object.entries(snapshot.sensors).map(([name, sensor]) => (
        <div key={name} className="rounded-md border border-white/10 px-2 py-1">
          <div className="text-muted">{name}</div>
          <div className={sensor.status === "ok" ? "text-emerald" : "text-amber"}>{sensor.status}</div>
        </div>
      ))}
    </div>
  );
}

function PhysicsPanel() {
  const snapshot = useLab((state) => state.snapshot);
  const id = useLab((state) => state.simulationId);
  const [mass, setMass] = useState(1.1);
  const [health, setHealth] = useState(1);
  if (!snapshot) return <Note>Start the simulation to see forces.</Note>;
  return (
    <div className="space-y-3 text-sm">
      <Header title="Forces" detail="Arrows are scaled for display" />
      <Row label="Collective thrust" value={`${format(snapshot.thrust_total)} N`} />
      <Row label="Torque" value={snapshot.torque_body.map((value) => format(value, 3)).join("  ") + " N·m"} />
      <Row label="Drag" value={snapshot.drag_world.map((value) => format(value, 2)).join("  ") + " N"} />
      <Row label="Gravity" value={`${format(snapshot.gravity_world[2])} N`} />
      <div className="space-y-1">
        {snapshot.rotor_rpm.map((rpm, index) => (
          <Row key={index} label={`Rotor ${index + 1}`} value={`${format(rpm, 0)} rpm  ${format(snapshot.rotor_thrust[index] ?? 0, 2)} N`} />
        ))}
      </div>
      <label className="block text-xs text-muted">
        Mass (kg)
        <input className="mt-1 w-full bg-transparent" type="number" step={0.05} min={0.4} max={3} value={mass} onChange={(event) => {
          const value = Number(event.target.value);
          setMass(value);
          if (id && value > 0) void api.mass(id, value);
        }} />
      </label>
      <label className="block text-xs text-muted">
        Motor 3 health ({format(health * 100, 0)}%)
        <input className="mt-1 w-full" type="range" min={0} max={1} step={0.05} value={health} onChange={(event) => {
          const value = Number(event.target.value);
          setHealth(value);
          if (id) void api.faults(id, [1, 1, value, 1]);
        }} />
      </label>
      <p className="text-xs leading-5 text-muted">A conventional quadrotor is not promised to survive a complete motor failure. Health scales delivered thrust after the mixer.</p>
    </div>
  );
}

function EnvironmentPanel() {
  const snapshot = useLab((state) => state.snapshot);
  const id = useLab((state) => state.simulationId);
  const [speed, setSpeed] = useState(0);
  const [direction, setDirection] = useState(0);
  const [gust, setGust] = useState(0);
  const wind = snapshot ? windFromVector(snapshot.wind_velocity) : null;
  return (
    <div className="space-y-3 text-sm">
      <Header title="Wind" detail="Air-velocity vector in ENU" />
      <Row label="Live speed" value={wind ? `${format(wind.speed)} m/s` : "—"} />
      <Row label="Coming from" value={wind ? `${format(wind.fromDeg, 0)}° from north` : "—"} />
      <label className="block text-xs text-muted">Speed (m/s)
        <input className="mt-1 w-full" type="range" min={0} max={12} step={0.1} value={speed} onChange={(event) => {
          const value = Number(event.target.value);
          setSpeed(value);
          if (id) void api.environment(id, { wind_velocity: windVector(value, direction), gust_sigma: gust });
        }} />
      </label>
      <label className="block text-xs text-muted">Direction wind comes from (deg, clockwise from north)
        <input className="mt-1 w-full" type="range" min={0} max={360} step={1} value={direction} onChange={(event) => {
          const value = Number(event.target.value);
          setDirection(value);
          if (id) void api.environment(id, { wind_velocity: windVector(speed, value), gust_sigma: gust });
        }} />
      </label>
      <label className="block text-xs text-muted">Gust sigma (m/s)
        <input className="mt-1 w-full" type="range" min={0} max={3} step={0.05} value={gust} onChange={(event) => {
          const value = Number(event.target.value);
          setGust(value);
          if (id) void api.environment(id, { wind_velocity: windVector(speed, direction), gust_sigma: value });
        }} />
      </label>
      <div className="flex flex-wrap gap-2">
        {[
          ["Calm", 0, 0],
          ["Crosswind", 8, 90],
          ["Gusts", 3, 40],
        ].map(([label, nextSpeed, nextDir]) => (
          <button key={String(label)} className="rounded-full border border-white/10 px-3 py-1 text-xs" onClick={() => {
            setSpeed(Number(nextSpeed));
            setDirection(Number(nextDir));
            if (id) void api.environment(id, { wind_velocity: windVector(Number(nextSpeed), Number(nextDir)), gust_sigma: label === "Gusts" ? 1.5 : 0.1 });
          }}>{label}</button>
        ))}
      </div>
      <p className="text-xs leading-5 text-muted">This is a steady wind plus a seeded gust process. It is not a CFD wind field. Density {snapshot ? format(snapshot.air_density, 3) : "—"} kg/m³.</p>
    </div>
  );
}

function MissionPanel() {
  const snapshot = useLab((state) => state.snapshot);
  const [reason, setReason] = useState("");
  const [goal, setGoal] = useState("4, 0, 1.5");
  return (
    <div className="space-y-3 text-sm">
      <Header title="Route" detail={snapshot?.mission_state ?? "no mission"} />
      <p className="text-xs leading-5 text-muted">{snapshot?.mission_reason || "Load the square or urban scenario, then start. The line in the world is the planned path. The vehicle tracks it through the controller."}</p>
      <label className="block text-xs text-muted">Plan to east, north, up
        <input className="mt-1 w-full rounded border border-white/10 bg-transparent px-2 py-1" value={goal} onChange={(event) => setGoal(event.target.value)} />
      </label>
      <button className="rounded-full bg-cyan/20 px-3 py-1 text-cyan" onClick={() => {
        const parts = goal.split(",").map((item) => Number(item.trim()));
        if (parts.length !== 3 || parts.some((value) => Number.isNaN(value))) return;
        void api.plan({
          world: snapshot?.world.name ?? "open_field",
          start: snapshot?.position ?? [0, 0, 1],
          goal: parts,
          clearance: 0.8,
          method: "astar",
        }).then((result) => setReason(result.success ? `Path has ${result.path.length} points` : result.reason));
      }}>Check clearance</button>
      {reason && <p className="text-xs text-amber">{reason}</p>}
    </div>
  );
}

function ExperimentPanel() {
  const [summary, setSummary] = useState<string>("No batch yet.");
  const [busy, setBusy] = useState(false);
  const [runs, setRuns] = useState<Record<string, unknown>[]>([]);
  useEffect(() => {
    void api.experiments().then(setRuns).catch(() => setRuns([]));
  }, []);
  return (
    <div className="space-y-3 text-sm">
      <Header title="Experiments" detail="Fixed seeds, headless physics" />
      <button disabled={busy} className="rounded-full bg-violet/20 px-3 py-1 text-violet disabled:opacity-40" onClick={() => {
        setBusy(true);
        setSummary("Running four hover seeds…");
        void api.runExperiment("hover", [1, 2, 3, 4]).then((result) => {
          setSummary(JSON.stringify(result, null, 2));
          setBusy(false);
        }).catch((error: Error) => {
          setSummary(error.message);
          setBusy(false);
        });
      }}>Run hover batch</button>
      <pre className="max-h-64 overflow-auto text-[11px] leading-4 text-muted">{summary}</pre>
      <div className="text-xs text-muted">{runs.length} stored runs</div>
    </div>
  );
}

function ReplayPanel() {
  const [runs, setRuns] = useState<{ id: string; scenario_id: string; status: string }[]>([]);
  const [note, setNote] = useState("Recorded samples are loaded from the catalogue. Scrubbing does not resimulate with a new seed.");
  useEffect(() => {
    void api.experiments().then((rows) => setRuns(rows as { id: string; scenario_id: string; status: string }[])).catch(() => setRuns([]));
  }, []);
  return (
    <div className="space-y-2 text-sm">
      <Header title="Replay" detail="Recorded state" />
      <p className="text-xs leading-5 text-muted">{note}</p>
      {runs.map((run) => (
        <button key={run.id} className="block w-full rounded border border-white/10 px-2 py-1 text-left text-xs" onClick={() => {
          void api.replay(run.id).then((row) => {
            const preview = row.preview as { time?: number[] } | undefined;
            setNote(`${run.scenario_id} · ${preview?.time?.length ?? 0} samples · ${run.status}`);
          }).catch((error: Error) => setNote(error.message));
        }}>{run.scenario_id} · {run.id}</button>
      ))}
      {runs.length === 0 && <p className="text-xs text-muted">Stop a simulation to store a replay.</p>}
    </div>
  );
}

function ResearchPanel() {
  const history = useLab((state) => state.history);
  const error = history.length
    ? Math.sqrt(history.reduce((sum, sample) => sum + (sample.truth[0] - sample.estimate[0]) ** 2 + (sample.truth[1] - sample.estimate[1]) ** 2 + (sample.truth[2] - sample.estimate[2]) ** 2, 0) / history.length)
    : null;
  return (
    <div className="space-y-3 text-sm">
      <Header title="Research" detail="Gymnasium tasks share this physics" />
      <p className="text-xs leading-5 text-muted">
        Tasks: hover, waypoint, wind, and urban avoidance. Observations can be ground truth, noisy sensors, or the estimator. Actions can be velocity, body rate, or direct motor commands. The baseline is the cascade PID already flying this vehicle. No training curve is shown because this build does not ship a learned policy.
      </p>
      <Row label="Estimate RMSE in view" value={error == null ? "—" : `${format(error, 3)} m`} />
    </div>
  );
}

function Header({ title, detail }: { title: string; detail: string }) {
  return (
    <div>
      <div className="text-xs uppercase tracking-[0.18em] text-muted">{title}</div>
      <div className="text-sm text-ink">{detail}</div>
    </div>
  );
}

function Row({ label, value }: { label: string; value: string }) {
  return (
    <div className="flex items-baseline justify-between gap-3 text-xs">
      <span className="text-muted">{label}</span>
      <span className="num text-right text-ink">{value}</span>
    </div>
  );
}

function Note({ children }: { children: string }) {
  return <p className="text-sm leading-6 text-muted">{children}</p>;
}

export function Hud() {
  const snapshot = useLab((state) => state.snapshot);
  if (!snapshot) return null;
  const [roll, pitch, yaw] = snapshot.euler_rpy;
  const ground = Math.hypot(snapshot.linear_velocity[0], snapshot.linear_velocity[1]);
  return (
    <div className="pointer-events-none absolute left-6 top-28 flex items-end gap-5">
      <svg width="132" height="132" viewBox="0 0 132 132" aria-label="Attitude">
        <circle cx="66" cy="66" r="58" fill="rgba(8,12,18,0.45)" stroke="rgba(255,255,255,0.16)" />
        <g transform={`rotate(${-degrees(roll)} 66 66)`}>
          <g transform={`translate(0 ${Math.max(-40, Math.min(40, degrees(pitch)))})`}>
            <line x1="28" y1="66" x2="104" y2="66" stroke="#3dd6ff" strokeWidth="2" />
            <line x1="40" y1="50" x2="92" y2="50" stroke="rgba(231,228,223,0.45)" />
            <line x1="40" y1="82" x2="92" y2="82" stroke="rgba(231,228,223,0.45)" />
          </g>
        </g>
        <polygon points="66,18 62,26 70,26" fill="#e7e4df" />
      </svg>
      <div className="space-y-1 text-xs">
        <div className="num text-lg text-ink">{format(snapshot.position[2], 2)} m</div>
        <div className="text-muted">altitude · vs {format(snapshot.linear_velocity[2])} m/s</div>
        <div className="num">{format(ground)} m/s ground</div>
        <div className="text-muted">yaw {format(degrees(yaw), 0)}° from east</div>
        <div className={snapshot.battery.low ? "text-coral" : "text-emerald"}>battery {format(snapshot.battery.state_of_charge * 100, 0)}%</div>
        <div className="text-cyan">{snapshot.flight_mode} · {snapshot.mission_state}</div>
      </div>
    </div>
  );
}
