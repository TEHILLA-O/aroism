import type { Quat, Vec3 } from "../types";

/** ENU (east, north, up) to Three.js Y-up. */
export function enuToThree(x: number, y: number, z: number): [number, number, number] {
  return [x, z, -y];
}

export function bodyForward(q: Quat): Vec3 {
  const [x, y, z, w] = q;
  return [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)];
}

export function lerp(a: number, b: number, t: number) {
  return a + (b - a) * t;
}

export function format(value: number, digits = 2) {
  if (!Number.isFinite(value)) return "—";
  return value.toFixed(digits);
}

export function degrees(radians: number) {
  return (radians * 180) / Math.PI;
}

export function windFromVector(velocity: Vec3) {
  const speed = Math.hypot(velocity[0], velocity[1], velocity[2]);
  const from = Math.atan2(-velocity[0], -velocity[1]);
  const compass = (from * 180) / Math.PI;
  return { speed, fromDeg: (compass + 360) % 360 };
}

export function windVector(speed: number, fromDeg: number): Vec3 {
  const from = (fromDeg * Math.PI) / 180;
  return [-speed * Math.sin(from), -speed * Math.cos(from), 0];
}
