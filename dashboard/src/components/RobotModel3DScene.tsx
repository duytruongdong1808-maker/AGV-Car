import { Suspense, useEffect, useMemo, useRef, useState } from "react";
import { Canvas, useFrame, useLoader, useThree } from "@react-three/fiber";
import type { RootState } from "@react-three/fiber";
import * as THREE from "three";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import type { MotionDisplayState } from "../lib/format";
import {
  MECANUM_GEOMETRY,
  WHEEL_LATERAL_SIGN,
  mecanumWheelSpeeds,
  type WheelKey,
} from "../lib/mecanumKinematics";
import type { ModelCameraPose } from "./RobotModel3D";
import { createWheelColors } from "../lib/wheelColors";

const UP = new THREE.Vector3(0, 1, 0);

/** Wheel centres in scene units: robot forward is +Z and robot left is +X. */
const WHEELS: { key: WheelKey; x: number; z: number }[] = [
  { key: "FL", x: 1.2, z: 0.85 },
  { key: "FR", x: -1.2, z: 0.85 },
  { key: "RL", x: 1.2, z: -0.85 },
  { key: "RR", x: -1.2, z: -0.85 },
];

function usePrefersReducedMotion(): boolean {
  const [reduced, setReduced] = useState(
    () =>
      window.matchMedia?.("(prefers-reduced-motion: reduce)").matches ?? false,
  );
  useEffect(() => {
    const media = window.matchMedia?.("(prefers-reduced-motion: reduce)");
    if (!media) return;
    const update = (event: MediaQueryListEvent) => setReduced(event.matches);
    media.addEventListener("change", update);
    return () => media.removeEventListener("change", update);
  }, []);
  return reduced;
}

interface SceneProps {
  camera: ModelCameraPose;
  theme: "light" | "dark";
  motionState: MotionDisplayState;
  onCreated: (state: RootState) => void;
}

function CameraRig({ camera }: { camera: ModelCameraPose }) {
  const { camera: activeCamera, invalidate } = useThree();

  useEffect(() => {
    const target = new THREE.Vector3(0, 1.05, 0);
    activeCamera.position.set(
      target.x +
        camera.distance * Math.sin(camera.pitch) * Math.sin(camera.yaw),
      target.y + camera.distance * Math.cos(camera.pitch),
      target.z +
        camera.distance * Math.sin(camera.pitch) * Math.cos(camera.yaw),
    );
    activeCamera.lookAt(target);
    activeCamera.updateProjectionMatrix();
    invalidate();
  }, [activeCamera, camera, invalidate]);

  return null;
}

const MESH_URLS = import.meta.glob<string>(
  "../../../ros2_ws/src/vehicle_description/meshes/orc_k2/*.stl",
  { query: "?url", import: "default", eager: true },
);

const PARTS = [
  ["chassis", "#30363a"],
  ["motors", "#30363a"],
  ["lidar_rails", "#30363a"],
  ["electronics", "#808080"],
  ["lidar_box", "#143da6"],
  ["lds02rr", "#d9400f"],
  ["conveyor_belt", "#f2bd14"],
  ["conveyor_frame", "#e0e0d9"],
  ["conveyor_rollers", "#e0e0d9"],
  ["conveyor_supports", "#d9400f"],
  ["conveyor_hardware", "#d9400f"],
  ["wheel_fl"],
  ["wheel_fr"],
  ["wheel_rl"],
  ["wheel_rr"],
] as const;

/** Display cap so fast commands still read as rotation, not a blur. */
const MAX_WHEEL_SPIN_RADPS = 14;

function CadWheel({
  geometry,
  spinRadps,
}: {
  geometry: THREE.BufferGeometry;
  spinRadps: number;
}) {
  const spinRef = useRef<THREE.Group>(null);
  const invalidate = useThree((state) => state.invalidate);
  const { centered, center } = useMemo(() => {
    const centered = geometry.clone();
    centered.computeBoundingBox();
    const center = centered.boundingBox!.getCenter(new THREE.Vector3());
    centered.translate(-center.x, -center.y, -center.z);
    centered.setAttribute(
      "color",
      createWheelColors(centered.getAttribute("position")),
    );
    return { centered, center };
  }, [geometry]);

  useEffect(() => invalidate(), [invalidate, spinRadps]);
  useFrame((state, delta) => {
    if (!spinRef.current || spinRadps === 0) return;
    spinRef.current.rotation.x += spinRadps * Math.min(delta, 0.1);
    state.invalidate();
  });

  return (
    <group position={center} ref={spinRef}>
      <mesh geometry={centered} castShadow receiveShadow>
        <meshStandardMaterial
          color="#ffffff"
          vertexColors
          roughness={0.85}
          metalness={0.05}
        />
      </mesh>
    </group>
  );
}

function CadModel({
  speeds,
  reduceMotion,
}: {
  speeds: Record<WheelKey, number> | null;
  reduceMotion: boolean;
}) {
  const urls = PARTS.map(
    ([name]) =>
      MESH_URLS[
        `../../../ros2_ws/src/vehicle_description/meshes/orc_k2/${name}.stl`
      ]!,
  );
  const loaded = useLoader(STLLoader, urls);
  const geometries = useMemo(() => {
    // Robot (x, y, z) mm -> scene (y, z, x), at 0.01 units per mm.
    const transform = new THREE.Matrix4().set(
      0,
      0.01,
      0,
      0,
      0,
      0,
      0.01,
      0,
      0.01,
      0,
      0,
      0,
      0,
      0,
      0,
      1,
    );
    return loaded.map((geometry) => geometry.clone().applyMatrix4(transform));
  }, [loaded]);
  const invalidate = useThree((state) => state.invalidate);
  // frameloop="demand" does not redraw when the meshes finish loading.
  useEffect(() => invalidate(), [invalidate, geometries]);

  return PARTS.map(([name, color], index) => {
    if (name.startsWith("wheel_")) {
      const key = name.slice(6).toUpperCase() as WheelKey;
      const spin = reduceMotion
        ? 0
        : THREE.MathUtils.clamp(
            (speeds?.[key] ?? 0) / MECANUM_GEOMETRY.wheelRadiusM,
            -MAX_WHEEL_SPIN_RADPS,
            MAX_WHEEL_SPIN_RADPS,
          );
      return (
        <CadWheel
          key={name}
          geometry={geometries[index]!}
          spinRadps={spin}
        />
      );
    }
    return (
      <mesh key={name} geometry={geometries[index]!} castShadow receiveShadow>
        <meshStandardMaterial color={color} roughness={0.7} metalness={0.15} />
      </mesh>
    );
  });
}

/** Ground arrow along the force a wheel applies, flipped when it runs backward. */
function WheelForceArrow({
  x,
  z,
  lateralSign,
  speed,
}: {
  x: number;
  z: number;
  lateralSign: 1 | -1;
  speed: number;
}) {
  const active = Math.abs(speed) > 0.005;
  const direction = Math.sign(speed) || 1;
  // Robot (forward, left) → scene (+Z, +X).
  const quaternion = useMemo(
    () =>
      new THREE.Quaternion().setFromUnitVectors(
        UP,
        new THREE.Vector3(lateralSign * direction, 0, direction).normalize(),
      ),
    [direction, lateralSign],
  );
  const color = speed >= 0 ? "#3ccf8e" : "#f2994a";
  if (!active) return null;
  return (
    <group position={[x, 0.06, z]} quaternion={quaternion}>
      <mesh>
        <cylinderGeometry args={[0.03, 0.03, 0.5, 8]} />
        <meshBasicMaterial color={color} transparent opacity={0.9} />
      </mesh>
      <mesh position={[0, 0.33, 0]}>
        <coneGeometry args={[0.09, 0.18, 10]} />
        <meshBasicMaterial color={color} transparent opacity={0.9} />
      </mesh>
    </group>
  );
}

function MotionArrow({
  position,
  direction,
  active,
  color,
}: {
  position: [number, number, number];
  direction: [number, number, number];
  active: boolean;
  color: string;
}) {
  const quaternion = useMemo(
    () =>
      new THREE.Quaternion().setFromUnitVectors(
        UP,
        new THREE.Vector3(...direction).normalize(),
      ),
    [direction],
  );
  return (
    <group position={position} quaternion={quaternion}>
      <mesh position={[0, 0.27, 0]}>
        <cylinderGeometry args={[0.035, 0.035, 0.42, 8]} />
        <meshStandardMaterial
          color={color}
          emissive={color}
          emissiveIntensity={active ? 0.55 : 0}
          transparent
          opacity={active ? 1 : 0.3}
          roughness={0.52}
        />
      </mesh>
      <mesh position={[0, 0.54, 0]}>
        <coneGeometry args={[0.12, 0.24, 10]} />
        <meshStandardMaterial
          color={color}
          emissive={color}
          emissiveIntensity={active ? 0.58 : 0}
          transparent
          opacity={active ? 1 : 0.3}
          roughness={0.5}
        />
      </mesh>
    </group>
  );
}

function TurnArrow({ left, active }: { left: boolean; active: boolean }) {
  const curve = useMemo(() => {
    const radius = 2.85;
    // Scene point (R sin a, R cos a): growing `a` swings the nose toward +X,
    // the robot's left, which is a counter-clockwise (+wz) turn from above.
    const start = left ? -0.3 : 0.3;
    const finish = left ? 1.52 : -1.52;
    const direction = left ? 1 : -1;
    const points = Array.from({ length: 24 }, (_, index) => {
      const progress = index / 23;
      const angle = start + (finish - start) * progress;
      return new THREE.Vector3(
        radius * Math.sin(angle),
        0.11,
        radius * Math.cos(angle),
      );
    });
    const path = new THREE.CatmullRomCurve3(points);
    const last = points.at(-1) ?? new THREE.Vector3();
    const tangent = new THREE.Vector3(
      radius * Math.cos(finish) * direction,
      0,
      -radius * Math.sin(finish) * direction,
    ).normalize();
    return {
      geometry: new THREE.TubeGeometry(path, 28, 0.023, 7, false),
      end: [last.x, last.y, last.z] as [number, number, number],
      quaternion: new THREE.Quaternion().setFromUnitVectors(UP, tangent),
    };
  }, [left]);
  const color = left ? "#2a8b66" : "#a66fc9";

  return (
    <group>
      <mesh geometry={curve.geometry}>
        <meshStandardMaterial
          color={color}
          transparent
          opacity={active ? 0.96 : 0.25}
          emissive={color}
          emissiveIntensity={active ? 0.34 : 0}
          roughness={0.52}
        />
      </mesh>
      <mesh position={curve.end} quaternion={curve.quaternion}>
        <coneGeometry args={[0.1, 0.22, 10]} />
        <meshStandardMaterial
          color={color}
          transparent
          opacity={active ? 0.96 : 0.25}
          emissive={color}
          emissiveIntensity={active ? 0.34 : 0}
          roughness={0.52}
        />
      </mesh>
    </group>
  );
}

function DirectionIndicators({ motion }: { motion: MotionDisplayState }) {
  const strafeColor =
    motion.lateralLabel === "lateral drift" ? "#d48b2f" : "#2d75db";
  return (
    <group>
      <MotionArrow
        position={[0, 0.11, 3.05]}
        direction={[0, 0, 1]}
        active={motion.forward}
        color="#338c68"
      />
      <MotionArrow
        position={[0, 0.11, -2.75]}
        direction={[0, 0, -1]}
        active={motion.reverse}
        color="#d26046"
      />
      {/* Facing +Z with +Y up, the robot's left (+vy) is scene +X. */}
      <MotionArrow
        position={[1.96, 0.11, 0]}
        direction={[1, 0, 0]}
        active={motion.left}
        color={strafeColor}
      />
      <MotionArrow
        position={[-1.96, 0.11, 0]}
        direction={[-1, 0, 0]}
        active={motion.right}
        color={strafeColor}
      />
      <TurnArrow left active={motion.turnLeft} />
      <TurnArrow left={false} active={motion.turnRight} />
    </group>
  );
}

function Robot({
  motionState,
  theme,
}: {
  motionState: MotionDisplayState;
  theme: "light" | "dark";
}) {
  const velocity = motionState.displayedMotion;
  const speeds = velocity ? mecanumWheelSpeeds(velocity) : null;
  const reduceMotion = usePrefersReducedMotion();
  return (
    <>
      <mesh
        position={[0, 0.025, 0]}
        rotation={[-Math.PI / 2, 0, 0]}
        receiveShadow
      >
        <circleGeometry args={[5.35, 72]} />
        <meshStandardMaterial
          color={theme === "dark" ? "#1f2833" : "#eceff3"}
          roughness={1}
        />
      </mesh>
      <mesh
        position={[0, 0.04, 0]}
        rotation={[-Math.PI / 2, 0, 0]}
        scale={[2.12, 2.78, 1]}
      >
        <circleGeometry args={[1, 56]} />
        <meshBasicMaterial
          color={theme === "dark" ? "#05080b" : "#344044"}
          transparent
          opacity={theme === "dark" ? 0.24 : 0.1}
          depthWrite={false}
        />
      </mesh>
      <Suspense fallback={null}>
        <CadModel speeds={speeds} reduceMotion={reduceMotion} />
      </Suspense>
      {WHEELS.map((wheel) => {
        const speed = speeds?.[wheel.key] ?? 0;
        const outward = Math.sign(wheel.x);
        return (
          <group key={wheel.key}>
            <WheelForceArrow
              x={wheel.x + outward * 0.62}
              z={wheel.z}
              lateralSign={WHEEL_LATERAL_SIGN[wheel.key]}
              speed={speed}
            />
          </group>
        );
      })}
      <DirectionIndicators motion={motionState} />
    </>
  );
}

export default function RobotModel3DScene({
  camera,
  theme,
  motionState,
  onCreated,
}: SceneProps) {
  return (
    <Canvas
      className="robot-model-canvas"
      camera={{
        fov: 35,
        near: 0.1,
        far: 60,
        position: [6, 7, 7],
      }}
      dpr={[1, 1.35]}
      frameloop="demand"
      gl={{ alpha: false, antialias: true, powerPreference: "low-power" }}
      onCreated={onCreated}
      aria-hidden="true"
    >
      <color
        attach="background"
        args={[theme === "dark" ? "#161c25" : "#f6f8fa"]}
      />
      <ambientLight intensity={1.2} />
      <hemisphereLight args={["#ffffff", "#c0bbaa", 1.25]} />
      <directionalLight position={[6, 10, 8]} intensity={2.7} color="#fff7e9" />
      <directionalLight
        position={[-7, 4, -5]}
        intensity={1.05}
        color="#e1ebff"
      />
      <CameraRig camera={camera} />
      <Robot motionState={motionState} theme={theme} />
    </Canvas>
  );
}
