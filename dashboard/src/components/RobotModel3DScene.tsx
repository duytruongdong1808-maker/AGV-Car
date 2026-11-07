import { useEffect, useMemo, useRef, useState } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import type { RootState } from "@react-three/fiber";
import * as THREE from "three";
import type { MotionDisplayState } from "../lib/format";
import {
  MECANUM_GEOMETRY,
  WHEEL_LATERAL_SIGN,
  mecanumWheelSpeeds,
  type WheelKey,
} from "../lib/mecanumKinematics";
import type { ModelCameraPose } from "./RobotModel3D";

const UP = new THREE.Vector3(0, 1, 0);

/** Wheel centres in scene units: robot forward is +Z and robot left is +X. */
const WHEELS: { key: WheelKey; x: number; z: number }[] = [
  { key: "FL", x: 1.28, z: 1.19 },
  { key: "FR", x: -1.28, z: 1.19 },
  { key: "RL", x: 1.28, z: -1.19 },
  { key: "RR", x: -1.28, z: -1.19 },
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
const FRAME_ORANGE = "#e86b24";
const FRAME_DARK = "#282e30";
const WHEEL_GOLD = "#edb91e";

interface SceneProps {
  camera: ModelCameraPose;
  theme: "light" | "dark";
  motionState: MotionDisplayState;
  onCreated: (state: RootState) => void;
}

function CameraRig({ camera }: { camera: ModelCameraPose }) {
  const { camera: activeCamera, invalidate } = useThree();

  useEffect(() => {
    const target = new THREE.Vector3(0, 1.65, 0);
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

function Beam({
  start,
  end,
  width,
  color = FRAME_ORANGE,
}: {
  start: [number, number, number];
  end: [number, number, number];
  width: number;
  color?: string;
}) {
  const { position, quaternion, length } = useMemo(() => {
    const from = new THREE.Vector3(...start);
    const to = new THREE.Vector3(...end);
    const vector = to.clone().sub(from);
    return {
      position: from.add(to).multiplyScalar(0.5),
      quaternion: new THREE.Quaternion().setFromUnitVectors(
        UP,
        vector.clone().normalize(),
      ),
      length: vector.length(),
    };
  }, [end, start]);

  return (
    <mesh position={position} quaternion={quaternion} castShadow>
      <boxGeometry args={[width, length, width]} />
      <meshStandardMaterial color={color} roughness={0.62} metalness={0.18} />
    </mesh>
  );
}

function Chassis() {
  const side = [-1, 1] as const;
  const end = [-1, 1] as const;
  return (
    <group>
      <mesh position={[0, 1.22, 0]} castShadow receiveShadow>
        <boxGeometry args={[1.88, 0.15, 2.75]} />
        <meshStandardMaterial
          color="#313a3c"
          roughness={0.74}
          metalness={0.22}
        />
      </mesh>
      {side.map((x) => (
        <group key={"side-" + x}>
          <mesh position={[x * 0.96, 1.26, 0]} castShadow>
            <boxGeometry args={[0.16, 0.2, 3.02]} />
            <meshStandardMaterial
              color={FRAME_ORANGE}
              roughness={0.58}
              metalness={0.2}
            />
          </mesh>
          <mesh position={[x * 0.88, 1.15, 0]} castShadow>
            <boxGeometry args={[0.045, 0.08, 2.52]} />
            <meshStandardMaterial color="#b84c1d" roughness={0.7} />
          </mesh>
        </group>
      ))}
      {end.map((z) => (
        <mesh key={"cross-" + z} position={[0, 1.25, z * 1.34]} castShadow>
          <boxGeometry args={[2.02, 0.2, 0.15]} />
          <meshStandardMaterial
            color={FRAME_ORANGE}
            roughness={0.58}
            metalness={0.2}
          />
        </mesh>
      ))}
      {side.flatMap((x) =>
        end.map((z) => {
          const topY = 2.64 - z * 0.2 - 0.2;
          return (
            <group key={"support-" + x + "-" + z}>
              <Beam
                start={[x * 0.82, 1.28, z * 1.04]}
                end={[x * 0.91, topY, z * 0.93]}
                width={0.12}
              />
              <Beam
                start={[x * 0.93, 1.32, z * 0.93]}
                end={[x * 0.91, topY - 0.12, z * 0.05]}
                width={0.09}
                color="#cf5b20"
              />
              <mesh position={[x * 0.92, topY - 0.04, z * 0.92]} castShadow>
                <boxGeometry args={[0.21, 0.25, 0.13]} />
                <meshStandardMaterial
                  color="#f28a38"
                  roughness={0.56}
                  metalness={0.16}
                />
              </mesh>
            </group>
          );
        }),
      )}
      <mesh position={[0, 1.43, 1.44]} castShadow>
        <boxGeometry args={[1.48, 0.24, 0.12]} />
        <meshStandardMaterial
          color="#f07a2b"
          roughness={0.55}
          metalness={0.18}
        />
      </mesh>
    </group>
  );
}

function Conveyor() {
  const slats = Array.from({ length: 16 }, (_, index) => {
    const z = -1.51 + index * 0.202;
    return (
      <group key={index} position={[0, 0.098, z]}>
        <mesh castShadow>
          <boxGeometry args={[1.76, 0.036, 0.18]} />
          <meshStandardMaterial
            color={index % 2 === 0 ? "#fff5d7" : "#f2c52d"}
            roughness={0.82}
          />
        </mesh>
        <mesh position={[0, 0.019, 0.092]}>
          <boxGeometry args={[1.76, 0.006, 0.009]} />
          <meshStandardMaterial color="#b48423" roughness={0.9} />
        </mesh>
      </group>
    );
  });

  return (
    <group position={[0, 2.64, -0.12]} rotation={[0.2, 0, 0]}>
      <mesh position={[0, -0.035, 0]} castShadow receiveShadow>
        <boxGeometry args={[1.92, 0.14, 3.58]} />
        <meshStandardMaterial
          color={FRAME_DARK}
          roughness={0.67}
          metalness={0.23}
        />
      </mesh>
      {[-1, 1].map((x) => (
        <group key={x}>
          <mesh position={[x * 0.99, 0.04, 0]} castShadow>
            <boxGeometry args={[0.12, 0.2, 3.72]} />
            <meshStandardMaterial
              color={FRAME_ORANGE}
              roughness={0.52}
              metalness={0.2}
            />
          </mesh>
          <mesh position={[x * 0.905, 0.126, 0]} castShadow>
            <boxGeometry args={[0.046, 0.07, 3.55]} />
            <meshStandardMaterial
              color={x < 0 ? "#e3b51f" : "#f3cc3c"}
              roughness={0.66}
            />
          </mesh>
        </group>
      ))}
      {slats}
      {[-1, 1].map((z) => (
        <group key={"roller-" + z} position={[0, 0.07, z * 1.77]}>
          <mesh rotation={[0, 0, Math.PI / 2]} castShadow>
            <cylinderGeometry args={[0.13, 0.13, 1.82, 20]} />
            <meshStandardMaterial
              color="#3b4448"
              roughness={0.42}
              metalness={0.55}
            />
          </mesh>
          {[-1, 1].map((x) => (
            <mesh
              key={x}
              position={[x * 0.91, 0, 0]}
              rotation={[0, 0, Math.PI / 2]}
            >
              <cylinderGeometry args={[0.16, 0.16, 0.09, 16]} />
              <meshStandardMaterial
                color="#d7a621"
                roughness={0.46}
                metalness={0.38}
              />
            </mesh>
          ))}
        </group>
      ))}
      <group position={[-0.58, 0.27, -1.77]}>
        <mesh castShadow>
          <boxGeometry args={[0.52, 0.27, 0.3]} />
          <meshStandardMaterial
            color="#c94d3e"
            roughness={0.48}
            metalness={0.26}
          />
        </mesh>
        <mesh position={[-0.29, 0, 0]} rotation={[0, 0, Math.PI / 2]}>
          <cylinderGeometry args={[0.12, 0.12, 0.12, 18]} />
          <meshStandardMaterial
            color="#292e30"
            roughness={0.42}
            metalness={0.4}
          />
        </mesh>
      </group>
    </group>
  );
}

const WHEEL_RADIUS = 0.49;
const WHEEL_WIDTH = 0.34;
const ROLLER_COUNT = 10;
const ROLLER_RADIUS = 0.1;
const ROLLER_LENGTH = 0.4;
const ROLLER_CENTER = WHEEL_RADIUS - ROLLER_RADIUS;
/** Display cap so fast commands still read as rotation, not a blur. */
const MAX_WHEEL_SPIN_RADPS = 14;

/** Barrel-shaped roller whose surface follows the wheel's outer circle. */
const rollerGeometry = (() => {
  const points = Array.from({ length: 13 }, (_, index) => {
    const y = -ROLLER_LENGTH / 2 + (index / 12) * ROLLER_LENGTH;
    const t = (2 * y) / ROLLER_LENGTH;
    return new THREE.Vector2(ROLLER_RADIUS * Math.sqrt(1 - 0.62 * t * t), y);
  });
  return new THREE.LatheGeometry(points, 14);
})();

/**
 * Mecanum wheel with its axle along scene X. `lateralSign` is the wheel's vy
 * coefficient: the roller touching the ground lies along (forward, lateralSign
 * × left), which is the direction the wheel can push the chassis.
 */
function MecanumWheel({
  x,
  z,
  lateralSign,
  spinRadps,
}: {
  x: number;
  z: number;
  lateralSign: 1 | -1;
  spinRadps: number;
}) {
  const spinRef = useRef<THREE.Group>(null);
  const invalidate = useThree((state) => state.invalidate);
  const rollers = useMemo(() => {
    // Bottom roller axis = (1, 0, -handedness) / √2 in scene coordinates.
    const handedness = -lateralSign;
    const axle = new THREE.Vector3(1, 0, 0);
    return Array.from({ length: ROLLER_COUNT }, (_, index) => {
      const angle = (index / ROLLER_COUNT) * Math.PI * 2;
      const tangent = new THREE.Vector3(0, -Math.sin(angle), Math.cos(angle));
      const axis = axle
        .clone()
        .multiplyScalar(Math.SQRT1_2)
        .addScaledVector(tangent, handedness * Math.SQRT1_2)
        .normalize();
      return {
        index,
        position: [
          0,
          ROLLER_CENTER * Math.cos(angle),
          ROLLER_CENTER * Math.sin(angle),
        ] as [number, number, number],
        quaternion: new THREE.Quaternion()
          .setFromUnitVectors(UP, axis)
          .toArray() as [number, number, number, number],
      };
    });
  }, [lateralSign]);
  const inward = x > 0 ? -1 : 1;

  useEffect(() => invalidate(), [invalidate, spinRadps]);

  useFrame((state, delta) => {
    if (!spinRef.current || spinRadps === 0) return;
    // Positive rotation about +X rolls the wheel toward +Z (robot forward).
    spinRef.current.rotation.x += spinRadps * Math.min(delta, 0.1);
    state.invalidate();
  });

  return (
    <group position={[x, 0.54, z]}>
      <group ref={spinRef}>
        {rollers.map(({ index, position, quaternion }) => (
          <mesh
            key={index}
            geometry={rollerGeometry}
            position={position}
            quaternion={quaternion}
            castShadow
          >
            <meshStandardMaterial
              color={index === 0 ? "#fff1b8" : "#f0bd1c"}
              roughness={0.72}
              metalness={0.06}
            />
          </mesh>
        ))}
        {[-1, 1].map((face) => (
          <group key={face} position={[face * WHEEL_WIDTH * 0.42, 0, 0]}>
            <mesh rotation={[0, 0, Math.PI / 2]} castShadow>
              <cylinderGeometry args={[0.29, 0.29, 0.04, 30]} />
              <meshStandardMaterial
                color="#3a4246"
                roughness={0.4}
                metalness={0.55}
              />
            </mesh>
            {/* One radial stripe per plate so rotation stays readable. */}
            <mesh
              position={[face * 0.022, 0.16, 0]}
              rotation={[0, 0, Math.PI / 2]}
            >
              <boxGeometry args={[0.1, 0.008, 0.045]} />
              <meshStandardMaterial
                color={WHEEL_GOLD}
                emissive={WHEEL_GOLD}
                emissiveIntensity={0.25}
              />
            </mesh>
            {Array.from({ length: 5 }, (_, bolt) => {
              const angle = (bolt / 5) * Math.PI * 2;
              return (
                <mesh
                  key={bolt}
                  position={[
                    face * 0.024,
                    0.22 * Math.sin(angle),
                    0.22 * Math.cos(angle),
                  ]}
                >
                  <sphereGeometry args={[0.022, 8, 6]} />
                  <meshStandardMaterial
                    color="#c9ccca"
                    roughness={0.34}
                    metalness={0.62}
                  />
                </mesh>
              );
            })}
          </group>
        ))}
        <mesh rotation={[0, 0, Math.PI / 2]}>
          <cylinderGeometry args={[0.15, 0.15, WHEEL_WIDTH * 0.9, 20]} />
          <meshStandardMaterial
            color="#2a3134"
            roughness={0.45}
            metalness={0.45}
          />
        </mesh>
      </group>
      {/* Static axle and gear motor on the chassis side. */}
      <mesh position={[inward * 0.2, 0, 0]} rotation={[0, 0, Math.PI / 2]}>
        <cylinderGeometry args={[0.05, 0.05, 0.3, 12]} />
        <meshStandardMaterial
          color="#8d9699"
          roughness={0.3}
          metalness={0.75}
        />
      </mesh>
      <mesh
        position={[inward * 0.42, 0.04, 0]}
        rotation={[0, 0, Math.PI / 2]}
        castShadow
      >
        <cylinderGeometry args={[0.13, 0.13, 0.26, 18]} />
        <meshStandardMaterial
          color="#b9c0c3"
          roughness={0.35}
          metalness={0.7}
        />
      </mesh>
      <mesh position={[inward * 0.33, 0.04, 0]} castShadow>
        <boxGeometry args={[0.07, 0.3, 0.3]} />
        <meshStandardMaterial
          color="#e5b422"
          roughness={0.55}
          metalness={0.2}
        />
      </mesh>
    </group>
  );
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

function Cable({
  points,
  color,
  radius = 0.025,
}: {
  points: [number, number, number][];
  color: string;
  radius?: number;
}) {
  const geometry = useMemo(() => {
    const curve = new THREE.CatmullRomCurve3(
      points.map((point) => new THREE.Vector3(...point)),
    );
    return new THREE.TubeGeometry(curve, 28, radius, 6, false);
  }, [points, radius]);

  return (
    <mesh geometry={geometry}>
      <meshStandardMaterial color={color} roughness={0.55} metalness={0.05} />
    </mesh>
  );
}

function Electronics() {
  return (
    <group>
      <mesh position={[1.39, 2.22, 0.2]} castShadow>
        <boxGeometry args={[0.98, 0.09, 1.25]} />
        <meshStandardMaterial
          color="#e77a2c"
          roughness={0.6}
          metalness={0.16}
        />
      </mesh>
      <Beam start={[0.88, 1.31, -0.32]} end={[1.53, 2.2, -0.32]} width={0.08} />
      <Beam start={[0.88, 1.31, 0.71]} end={[1.53, 2.2, 0.71]} width={0.08} />
      <group position={[1.39, 0.83, 0.18]} scale={[0.61, 1, 0.75]}>
        <mesh position={[0, 1.49, 0.12]} castShadow>
          <boxGeometry args={[1.6, 0.09, 1.42]} />
          <meshStandardMaterial
            color="#202729"
            roughness={0.54}
            metalness={0.28}
          />
        </mesh>
        <mesh position={[-0.03, 1.56, 0.12]} castShadow>
          <boxGeometry args={[1.08, 0.055, 0.94]} />
          <meshStandardMaterial
            color="#1b7b4e"
            roughness={0.7}
            metalness={0.08}
          />
        </mesh>
        <mesh position={[0.1, 1.61, 0.18]}>
          <boxGeometry args={[0.44, 0.09, 0.36]} />
          <meshStandardMaterial color="#171c20" roughness={0.52} />
        </mesh>
        <mesh position={[-0.31, 1.61, -0.13]}>
          <boxGeometry args={[0.23, 0.075, 0.2]} />
          <meshStandardMaterial
            color="#283035"
            roughness={0.44}
            metalness={0.25}
          />
        </mesh>
        <mesh position={[0.3, 1.615, -0.2]}>
          <boxGeometry args={[0.31, 0.075, 0.12]} />
          <meshStandardMaterial
            color="#31383a"
            roughness={0.42}
            metalness={0.36}
          />
        </mesh>
        {[-0.37, -0.22, 0.39].map((x) => (
          <mesh key={x} position={[x, 1.605, 0.43]}>
            <boxGeometry args={[0.075, 0.07, 0.17]} />
            <meshStandardMaterial
              color="#d9d8c9"
              roughness={0.42}
              metalness={0.25}
            />
          </mesh>
        ))}
        {[-0.43, 0.45].map((x) => (
          <mesh key={"led-" + x} position={[x, 1.61, 0.3]}>
            <sphereGeometry args={[0.035, 10, 8]} />
            <meshStandardMaterial
              color={x < 0 ? "#6bd49a" : "#f4c02b"}
              emissive={x < 0 ? "#24874e" : "#916d06"}
              emissiveIntensity={0.45}
            />
          </mesh>
        ))}
        <Cable
          color="#e6b522"
          points={[
            [-0.56, 1.66, 0.47],
            [-0.4, 1.91, 0.51],
            [0, 1.83, 0.69],
            [0.38, 1.91, 0.43],
            [0.62, 1.67, 0.33],
          ]}
        />
        <Cable
          color="#3a9c65"
          points={[
            [-0.58, 1.65, 0.24],
            [-0.34, 1.77, 0.01],
            [0.05, 1.85, -0.17],
            [0.4, 1.72, 0.02],
            [0.58, 1.65, 0.14],
          ]}
          radius={0.018}
        />
        <Cable
          color="#cf5541"
          points={[
            [-0.56, 1.67, -0.25],
            [-0.28, 1.78, -0.43],
            [0.1, 1.73, -0.42],
            [0.43, 1.85, -0.23],
            [0.61, 1.66, -0.12],
          ]}
          radius={0.018}
        />
      </group>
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
    const radius = 1.85;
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
        position={[0, 0.11, 2.34]}
        direction={[0, 0, 1]}
        active={motion.forward}
        color="#338c68"
      />
      <MotionArrow
        position={[0, 0.11, -2.3]}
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
      <Chassis />
      {WHEELS.map((wheel) => {
        const speed = speeds?.[wheel.key] ?? 0;
        const spin = reduceMotion
          ? 0
          : THREE.MathUtils.clamp(
              speed / MECANUM_GEOMETRY.wheelRadiusM,
              -MAX_WHEEL_SPIN_RADPS,
              MAX_WHEEL_SPIN_RADPS,
            );
        const outward = Math.sign(wheel.x);
        return (
          <group key={wheel.key}>
            <MecanumWheel
              x={wheel.x}
              z={wheel.z}
              lateralSign={WHEEL_LATERAL_SIGN[wheel.key]}
              spinRadps={spin}
            />
            <WheelForceArrow
              x={wheel.x + outward * 0.62}
              z={wheel.z}
              lateralSign={WHEEL_LATERAL_SIGN[wheel.key]}
              speed={speed}
            />
          </group>
        );
      })}
      <Electronics />
      <Conveyor />
      <mesh
        position={[0, 2.64 - 0.2 * 1.84 + 0.06, 1.84]}
        rotation={[Math.PI / 2, 0, 0]}
        castShadow
      >
        <coneGeometry args={[0.13, 0.24, 3]} />
        <meshStandardMaterial
          color="#e5b422"
          roughness={0.48}
          metalness={0.14}
        />
      </mesh>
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
