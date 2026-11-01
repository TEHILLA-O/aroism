export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export type Workspace =
  | "flight"
  | "mission"
  | "sensors"
  | "physics"
  | "environment"
  | "experiments"
  | "replay"
  | "research";

export type CameraMode = "orbit" | "chase" | "top" | "first" | "free" | "fixed";

export interface SensorReading {
  status: string;
  ideal: number[] | null;
  noisy: number[] | null;
  delivered: number[] | null;
  units: string;
}

export interface Snapshot {
  simulation_status: string;
  sim_time: number;
  flight_mode: string;
  mission_state: string;
  mission_reason: string;
  position: Vec3;
  quaternion: Quat;
  linear_velocity: Vec3;
  angular_velocity_body: Vec3;
  euler_rpy: Vec3;
  rotor_omega: number[];
  rotor_rpm: number[];
  rotor_spin: number[];
  rotor_positions: number[][];
  rotor_thrust: number[];
  thrust_total: number;
  torque_body: Vec3;
  drag_world: Vec3;
  gravity_world: Vec3;
  wind_velocity: Vec3;
  battery: {
    state_of_charge: number;
    power_w: number;
    used_wh: number;
    remaining_wh: number;
    low: boolean;
  };
  position_target: Vec3;
  estimated: {
    position: Vec3;
    velocity: Vec3;
    quaternion: Quat;
    position_std: Vec3;
  };
  sensors: Record<string, SensorReading>;
  planned_path: number[][];
  collisions: number;
  world: WorldSpec;
  vehicle_name: string;
  scenario_id: string;
  seed: number;
  saturated: boolean;
  in_contact: boolean;
  range_down: number | null;
  range_forward: number | null;
  air_density: number;
  events: { time: number; type: string; message: string }[];
}

export interface WorldSpec {
  name: string;
  description: string;
  bounds_min: Vec3;
  bounds_max: Vec3;
  obstacles: { name: string; center: Vec3; half_extents: Vec3; color: number[] }[];
  pads: { name: string; center: Vec3; radius: number; color: number[] }[];
  terrain: { xs: number[]; ys: number[]; heights: number[][] } | null;
}

export interface ScenarioSummary {
  id: string;
  description: string;
  world: string;
  seed: number;
}

export interface StreamMessage {
  type: string;
  simulation_id: string;
  sequence: number;
  schema_version: number;
  sim_time: number;
  data: Snapshot;
}
