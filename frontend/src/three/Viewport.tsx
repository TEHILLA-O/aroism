import { useMemo, useRef } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { Line, OrbitControls } from "@react-three/drei";
import { BufferGeometry, Float32BufferAttribute, Quaternion, Vector3, type Group } from "three";
import type { OrbitControls as OrbitControlsImpl } from "three-stdlib";
import { useLab } from "../store";
import { bodyForward, enuToThree, lerp } from "../lib/math";

function Grid() {
  const geometry = useMemo(() => {
    const positions: number[] = [];
    for (let index = -20; index <= 20; index += 1) {
      positions.push(index, -20, 0.01, index, 20, 0.01, -20, index, 0.01, 20, index, 0.01);
    }
    const geo = new BufferGeometry();
    geo.setAttribute("position", new Float32BufferAttribute(positions, 3));
    return geo;
  }, []);
  return (
    <lineSegments geometry={geometry}>
      <lineBasicMaterial color={0x223044} />
    </lineSegments>
  );
}

function Terrain() {
  const signature = useLab((state) => (state.snapshot?.world.terrain ? state.snapshot.world.name : ""));
  const geometry = useMemo(() => {
    const terrain = useLab.getState().snapshot?.world.terrain;
    if (!terrain) return null;
    const rows = terrain.heights.length;
    const cols = terrain.heights[0]?.length ?? 0;
    const positions: number[] = [];
    const indices: number[] = [];
    for (let row = 0; row < rows; row += 1) {
      for (let col = 0; col < cols; col += 1) {
        positions.push(terrain.xs[col], terrain.ys[row], terrain.heights[row][col]);
      }
    }
    for (let row = 0; row < rows - 1; row += 1) {
      for (let col = 0; col < cols - 1; col += 1) {
        const i00 = row * cols + col;
        const i10 = i00 + 1;
        const i01 = i00 + cols;
        const i11 = i01 + 1;
        indices.push(i00, i01, i11, i00, i11, i10);
      }
    }
    const geo = new BufferGeometry();
    geo.setAttribute("position", new Float32BufferAttribute(positions, 3));
    geo.setIndex(indices);
    geo.computeVertexNormals();
    return geo;
  }, [signature]);
  if (!geometry) return null;
  return (
    <mesh geometry={geometry}>
      <meshStandardMaterial color="#3d4a3c" roughness={0.95} />
    </mesh>
  );
}

function WorldPieces() {
  const signature = useLab((state) =>
    state.snapshot
      ? `${state.snapshot.world.name}:${state.snapshot.world.obstacles.length}:${state.snapshot.planned_path.length}`
      : "none",
  );
  const snapshot = signature ? useLab.getState().snapshot : null;
  const obstacles = snapshot?.world.obstacles ?? [];
  const pads = snapshot?.world.pads ?? [];
  const path = snapshot?.planned_path ?? [];
  return (
    <group>
      <mesh rotation={[0, 0, 0]} position={[0, 0, 0]} receiveShadow>
        <planeGeometry args={[90, 90]} />
        <meshStandardMaterial color="#10151d" />
      </mesh>
      <Grid />
      <Terrain />
      {obstacles.map((obstacle) => (
        <mesh key={obstacle.name} position={obstacle.center} castShadow receiveShadow>
          <boxGeometry args={obstacle.half_extents.map((value) => value * 2) as [number, number, number]} />
          <meshStandardMaterial color="#8ea0b8" roughness={0.72} metalness={0.08} />
        </mesh>
      ))}
      {pads.map((pad) => (
        <mesh key={pad.name} position={[pad.center[0], pad.center[1], 0.02]} rotation={[0, 0, 0]}>
          <circleGeometry args={[pad.radius, 40]} />
          <meshStandardMaterial color="#1f8f78" emissive="#12382f" />
        </mesh>
      ))}
      {path.length > 1 && <Line points={path.map((point) => [point[0], point[1], point[2]] as [number, number, number])} color="#3dd6ff" lineWidth={1.5} />}
      {snapshot && (
        <mesh position={snapshot.position_target}>
          <sphereGeometry args={[0.08, 16, 16]} />
          <meshStandardMaterial color="#f0b429" emissive="#6a4b10" />
        </mesh>
      )}
    </group>
  );
}

function Arrow({ direction, length, color }: { direction: [number, number, number]; length: number; color: string }) {
  const quaternion = useMemo(() => {
    const quat = new Quaternion();
    const vector = new Vector3(...direction);
    if (vector.lengthSq() < 1e-8) return quat;
    quat.setFromUnitVectors(new Vector3(0, 1, 0), vector.normalize());
    return quat;
  }, [direction]);
  if (length < 0.05) return null;
  return (
    <group quaternion={quaternion}>
      <mesh position={[0, length / 2, 0]}>
        <cylinderGeometry args={[0.012, 0.012, length, 8]} />
        <meshStandardMaterial color={color} emissive={color} emissiveIntensity={0.25} />
      </mesh>
    </group>
  );
}

function Drone() {
  const body = useRef<Group>(null);
  const props = useRef<(Group | null)[]>([]);
  const scratchA = useMemo(() => new Quaternion(), []);
  const scratchB = useMemo(() => new Quaternion(), []);
  useFrame((_, delta) => {
    const { snapshot, previous, receivedAt, previousAt, workspace } = useLab.getState();
    if (!snapshot || !body.current) return;
    const span = Math.max(20, receivedAt - previousAt);
    const blend = previous ? Math.min(1, (performance.now() - receivedAt) / span) : 1;
    const from = previous ?? snapshot;
    const position = from.position.map((value, index) => lerp(value, snapshot.position[index], blend));
    body.current.position.set(position[0], position[1], position[2]);
    scratchA.set(...from.quaternion);
    scratchB.set(...snapshot.quaternion);
    if (scratchA.dot(scratchB) < 0) scratchB.set(-scratchB.x, -scratchB.y, -scratchB.z, -scratchB.w);
    scratchA.slerp(scratchB, blend);
    body.current.quaternion.copy(scratchA);
    snapshot.rotor_omega.forEach((omega, index) => {
      const propeller = props.current[index];
      if (!propeller) return;
      propeller.rotation.z += omega * (snapshot.rotor_spin[index] ?? 1) * delta;
    });
    body.current.visible = true;
    body.current.userData.showForces = workspace === "physics";
  });
  const positions = useLab((state) => state.snapshot?.rotor_positions);
  const rotors = positions ?? [
    [0.12, -0.12, 0],
    [0.12, 0.12, 0],
    [-0.12, 0.12, 0],
    [-0.12, -0.12, 0],
  ];
  const showForces = useLab((state) => state.workspace === "physics");
  const thrust = useLab((state) => state.snapshot?.thrust_total ?? 0);
  const drag = useLab((state) => state.snapshot?.drag_world ?? [0, 0, 0]);
  return (
    <group ref={body}>
      <mesh castShadow>
        <boxGeometry args={[0.18, 0.16, 0.05]} />
        <meshStandardMaterial color="#d7dde6" metalness={0.45} roughness={0.35} />
      </mesh>
      <mesh position={[0.11, 0, 0.01]}>
        <boxGeometry args={[0.06, 0.04, 0.02]} />
        <meshStandardMaterial color="#3dd6ff" emissive="#0c4a5c" />
      </mesh>
      {rotors.map((rotor, index) => {
        const quaternion = new Quaternion().setFromUnitVectors(
          new Vector3(0, 1, 0),
          new Vector3(rotor[0], rotor[1], rotor[2]).normalize(),
        );
        const length = Math.hypot(rotor[0], rotor[1], rotor[2]);
        return (
          <group key={index}>
            <mesh position={[rotor[0] / 2, rotor[1] / 2, rotor[2] / 2]} quaternion={quaternion}>
              <cylinderGeometry args={[0.012, 0.012, length, 8]} />
              <meshStandardMaterial color="#2c333d" />
            </mesh>
            <mesh position={rotor as [number, number, number]}>
              <cylinderGeometry args={[0.02, 0.02, 0.03, 12]} />
              <meshStandardMaterial color="#1b2129" metalness={0.6} roughness={0.3} />
            </mesh>
            <group
              ref={(node) => {
                props.current[index] = node;
              }}
              position={rotor as [number, number, number]}
            >
              <mesh>
                <boxGeometry args={[0.13, 0.018, 0.004]} />
                <meshStandardMaterial color={index % 2 ? "#9be7ff" : "#f0b429"} transparent opacity={0.85} />
              </mesh>
              <mesh rotation={[0, 0, Math.PI / 2]}>
                <boxGeometry args={[0.13, 0.018, 0.004]} />
                <meshStandardMaterial color={index % 2 ? "#9be7ff" : "#f0b429"} transparent opacity={0.7} />
              </mesh>
            </group>
          </group>
        );
      })}
      <mesh position={[0.05, 0.07, -0.045]}>
        <cylinderGeometry args={[0.008, 0.008, 0.08, 6]} />
        <meshStandardMaterial color="#8b939e" />
      </mesh>
      <mesh position={[0.05, -0.07, -0.045]}>
        <cylinderGeometry args={[0.008, 0.008, 0.08, 6]} />
        <meshStandardMaterial color="#8b939e" />
      </mesh>
      {showForces && (
        <group>
          <Arrow direction={[0, 0, 1]} length={Math.min(1.4, thrust / 12)} color="#3dd6ff" />
          <Arrow direction={[0, 0, -1]} length={0.7} color="#93a0b5" />
          <Arrow direction={[drag[0], drag[1], drag[2]]} length={Math.min(1.2, Math.hypot(...drag) * 0.4)} color="#f0b429" />
        </group>
      )}
    </group>
  );
}

function WindMarkers() {
  const group = useRef<Group>(null);
  useFrame(() => {
    const wind = useLab.getState().snapshot?.wind_velocity;
    if (!group.current || !wind) return;
    const speed = Math.hypot(wind[0], wind[1]);
    group.current.visible = speed > 0.15 && (useLab.getState().workspace === "environment" || useLab.getState().workspace === "flight");
    group.current.scale.setScalar(Math.min(2.2, 0.35 + speed * 0.12));
    const yaw = Math.atan2(wind[1], wind[0]);
    group.current.rotation.z = yaw;
  });
  return (
    <group ref={group} position={[0, 0, 2.2]}>
      {[-1.2, 0, 1.2].map((offset) => (
        <mesh key={offset} position={[0, offset, 0]} rotation={[0, 0, -Math.PI / 2]}>
          <coneGeometry args={[0.08, 0.28, 8]} />
          <meshStandardMaterial color="#9ad7ff" transparent opacity={0.7} />
        </mesh>
      ))}
    </group>
  );
}

function CameraRig() {
  const controls = useRef<OrbitControlsImpl>(null);
  const { camera } = useThree();
  const mode = useLab((state) => state.camera);
  const aim = useMemo(() => new Vector3(), []);
  const desired = useMemo(() => new Vector3(), []);
  const frames = useRef(0);
  const last = useRef(performance.now());
  useFrame(() => {
    frames.current += 1;
    const now = performance.now();
    if (now - last.current > 500) {
      useLab.getState().setFps(Math.round((frames.current * 1000) / (now - last.current)));
      frames.current = 0;
      last.current = now;
    }
    const snapshot = useLab.getState().snapshot;
    if (!snapshot) return;
    const [x, y, z] = snapshot.position;
    const target = aim.set(...enuToThree(x, y, z));
    if (controls.current && (mode === "orbit" || mode === "free")) {
      controls.current.enabled = true;
      camera.up.set(0, 1, 0);
      if (mode === "orbit") controls.current.target.lerp(target, 0.08);
      return;
    }
    if (controls.current) controls.current.enabled = false;
    const forward = bodyForward(snapshot.quaternion);
    if (mode === "chase") {
      desired.set(
        ...enuToThree(x - forward[0] * 3.4, y - forward[1] * 3.4, z + 1.3),
      );
      camera.up.set(0, 1, 0);
    } else if (mode === "top") {
      desired.set(target.x, target.y + 16, target.z + 0.01);
      camera.up.set(0, 0, -1);
    } else if (mode === "first") {
      desired.set(...enuToThree(x + forward[0] * 0.18, y + forward[1] * 0.18, z + 0.03));
      camera.up.set(0, 1, 0);
      camera.position.copy(desired);
      const look = enuToThree(x + forward[0] * 4, y + forward[1] * 4, z + forward[2] * 4);
      camera.lookAt(look[0], look[1], look[2]);
      return;
    } else {
      desired.set(7.5, 5.5, 7.5);
      camera.up.set(0, 1, 0);
    }
    camera.position.lerp(desired, 0.08);
    camera.lookAt(target);
  });
  return <OrbitControls ref={controls} enableDamping makeDefault maxPolarAngle={Math.PI * 0.49} />;
}

export function Viewport() {
  const hasDrone = useLab((state) => state.snapshot !== null);
  return (
    <div className="absolute inset-0">
      <Canvas camera={{ position: [6.5, 4.2, 6.5], fov: 42 }} shadows dpr={[1, 1.75]}>
        <color attach="background" args={["#090d13"]} />
        <fog attach="fog" args={["#090d13", 28, 88]} />
        <hemisphereLight args={["#d5e4f5", "#20241c", 0.85]} />
        <directionalLight position={[12, 18, 8]} intensity={2.1} castShadow />
        <ambientLight intensity={0.25} />
        <group rotation={[-Math.PI / 2, 0, 0]}>
          <WorldPieces />
          {hasDrone && <Drone />}
          <WindMarkers />
        </group>
        <CameraRig />
      </Canvas>
    </div>
  );
}
