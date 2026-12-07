import React, { useMemo, useRef } from "react";
import { Canvas, useFrame } from "@react-three/fiber";
import { ContactShadows, Grid, Line, OrbitControls } from "@react-three/drei";
import * as THREE from "three";

export interface WorkcellArmMeta {
  id: string;
  base_x: number;
  base_y: number;
  base_z: number;
  yaw: number;
  L1: number;
  L2: number;
  L3: number;
}

export interface WorkcellFrame {
  t: number;
  joints: number[][];
  workpiece: [number, number, number];
  d_min_mm: number;
  min_pair_pts?: [[number, number, number], [number, number, number]] | null;
}

const ARM_COLORS = ["#0ea5e9", "#22c55e", "#f59e0b", "#a855f7"];

const ArticulatedArmRig: React.FC<{
  meta: WorkcellArmMeta;
  color: string;
  jointsRef: React.MutableRefObject<number[][]>;
  armIndex: number;
}> = ({ meta, color, jointsRef, armIndex }) => {
  const j0Ref = useRef<THREE.Group>(null);
  const j1Ref = useRef<THREE.Group>(null);
  const j2Ref = useRef<THREE.Group>(null);
  const j3Ref = useRef<THREE.Group>(null);

  useFrame(() => {
    const q = jointsRef.current[armIndex];
    if (!q || q.length < 4) return;
    if (j0Ref.current) j0Ref.current.rotation.y = q[0];
    if (j1Ref.current) j1Ref.current.rotation.z = q[1];
    if (j2Ref.current) j2Ref.current.rotation.z = q[2];
    if (j3Ref.current) j3Ref.current.rotation.z = q[3];
  });

  // Map MuJoCo Z-up (x, y, z) -> Three.js Y-up (x, z, -y)
  const px = meta.base_x;
  const py = meta.base_z;
  const pz = -meta.base_y;
  const baseH = 0.14;
  const reach = meta.L1 + meta.L2 + meta.L3;

  return (
    <group position={[px, py, pz]} rotation={[0, meta.yaw, 0]}>
      {/* Workspace reach overlap ring on floor */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.004, 0]}>
        <ringGeometry args={[Math.max(0.1, reach - 0.015), reach, 48]} />
        <meshBasicMaterial color={color} transparent opacity={0.28} side={THREE.DoubleSide} />
      </mesh>

      {/* Base pedestal */}
      <mesh position={[0, baseH * 0.5, 0]} castShadow receiveShadow>
        <cylinderGeometry args={[0.085, 0.105, baseH, 24]} />
        <meshStandardMaterial color="#1e293b" metalness={0.65} roughness={0.35} />
      </mesh>

      {/* J0 Base Yaw */}
      <group ref={j0Ref} position={[0, baseH, 0]}>
        <mesh position={[0, 0.045, 0]} castShadow>
          <cylinderGeometry args={[0.068, 0.075, 0.09, 20]} />
          <meshStandardMaterial color="#334155" metalness={0.55} roughness={0.32} />
        </mesh>

        {/* J1 Shoulder Pitch */}
        <group ref={j1Ref} position={[0, 0.09, 0]}>
          <mesh rotation={[Math.PI / 2, 0, 0]} castShadow>
            <cylinderGeometry args={[0.052, 0.052, 0.095, 20]} />
            <meshStandardMaterial color={color} metalness={0.45} roughness={0.3} />
          </mesh>
          <mesh position={[0, meta.L1 * 0.5, 0]} castShadow>
            <boxGeometry args={[0.058, meta.L1, 0.052]} />
            <meshStandardMaterial color="#cbd5e1" metalness={0.35} roughness={0.4} />
          </mesh>

          {/* J2 Elbow Pitch */}
          <group ref={j2Ref} position={[0, meta.L1, 0]}>
            <mesh rotation={[Math.PI / 2, 0, 0]} castShadow>
              <cylinderGeometry args={[0.044, 0.044, 0.082, 20]} />
              <meshStandardMaterial color={color} metalness={0.45} roughness={0.3} />
            </mesh>
            <mesh position={[0, meta.L2 * 0.5, 0]} castShadow>
              <boxGeometry args={[0.046, meta.L2, 0.042]} />
              <meshStandardMaterial color="#94a3b8" metalness={0.4} roughness={0.38} />
            </mesh>

            {/* J3 Wrist + End Effector */}
            <group ref={j3Ref} position={[0, meta.L2, 0]}>
              <mesh position={[0, meta.L3 * 0.5, 0]} castShadow>
                <cylinderGeometry args={[0.026, 0.032, meta.L3, 16]} />
                <meshStandardMaterial color="#475569" metalness={0.7} roughness={0.25} />
              </mesh>
              <mesh position={[0, meta.L3 + 0.025, 0]} castShadow>
                <boxGeometry args={[0.06, 0.045, 0.045]} />
                <meshStandardMaterial color={color} metalness={0.6} roughness={0.25} />
              </mesh>
            </group>
          </group>
        </group>
      </group>
    </group>
  );
};

const WorkcellSceneContent: React.FC<{
  armsMeta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  playing: boolean;
  speed: number;
  minClearanceMm: number;
  onLiveStats?: (t: number, dMinMm: number) => void;
}> = ({ armsMeta, frames, playing, speed, minClearanceMm, onLiveStats }) => {
  const jointsRef = useRef<number[][]>(armsMeta.map(() => [0, 0.3, -0.6, -0.3, 0, 0]));
  const workpieceRef = useRef<THREE.Mesh>(null);
  const timeRef = useRef<number>(0);
  const lastReportRef = useRef<number>(0);
  const [laserPts, setLaserPts] = React.useState<[[number, number, number], [number, number, number]] | null>(null);
  const [laserColor, setLaserColor] = React.useState<string>("#22c55e");

  const duration = useMemo(() => {
    if (!frames.length) return 1.0;
    return Math.max(0.2, frames[frames.length - 1].t);
  }, [frames]);

  useFrame((_, delta) => {
    if (!frames.length) return;
    if (playing) {
      timeRef.current = (timeRef.current + delta * speed) % duration;
    }
    const t = timeRef.current;
    const idx = Math.min(frames.length - 1, Math.max(0, Math.floor((t / duration) * (frames.length - 1))));
    const f = frames[idx];
    if (f) {
      jointsRef.current = f.joints;
      if (workpieceRef.current && f.workpiece) {
        workpieceRef.current.position.set(f.workpiece[0], Math.max(0.04, f.workpiece[2]), -f.workpiece[1]);
      }
      if (performance.now() - lastReportRef.current > 120) {
        lastReportRef.current = performance.now();
        onLiveStats?.(f.t, f.d_min_mm);
        if (f.min_pair_pts && f.min_pair_pts.length === 2) {
          const [p1, p2] = f.min_pair_pts;
          setLaserPts([
            [p1[0], p1[2], -p1[1]],
            [p2[0], p2[2], -p2[1]],
          ]);
          setLaserColor(
            f.d_min_mm < minClearanceMm ? "#ef4444" : f.d_min_mm < minClearanceMm * 1.5 ? "#f59e0b" : "#22c55e"
          );
        } else {
          setLaserPts(null);
        }
      }
    }
  });

  const beltLen = useMemo(() => {
    if (armsMeta.length <= 1) return 1.1;
    const xs = armsMeta.map((a) => a.base_x);
    return Math.max(1.4, Math.max(...xs) - Math.min(...xs) + 1.0);
  }, [armsMeta]);

  return (
    <>
      <ambientLight intensity={0.55} />
      <directionalLight position={[2.8, 4.2, 2.5]} intensity={1.35} castShadow />
      <directionalLight position={[-2.5, 2.5, -2.0]} intensity={0.45} color="#7dd3fc" />

      <Grid args={[8, 8]} cellSize={0.25} sectionSize={1.0} fadeDistance={7} cellColor="#1e293b" sectionColor="#334155" />
      <ContactShadows position={[0, 0.002, 0]} opacity={0.45} scale={6} blur={1.8} />

      {/* Shared Industrial Conveyor Belt */}
      <mesh position={[0, 0.06, -0.34]} receiveShadow castShadow>
        <boxGeometry args={[beltLen, 0.12, 0.30]} />
        <meshStandardMaterial color="#0f172a" metalness={0.5} roughness={0.55} />
      </mesh>
      <mesh position={[0, 0.123, -0.34]} receiveShadow>
        <boxGeometry args={[beltLen - 0.04, 0.01, 0.24]} />
        <meshStandardMaterial color="#1e293b" roughness={0.85} />
      </mesh>

      {/* Moving Workpiece */}
      <mesh ref={workpieceRef} position={[0, 0.16, -0.34]} castShadow>
        <boxGeometry args={[0.075, 0.075, 0.075]} />
        <meshStandardMaterial color="#f97316" emissive="#ea580c" emissiveIntensity={0.25} roughness={0.35} />
      </mesh>

      {/* 1..4 Articulated 6-DOF Arms */}
      {armsMeta.map((m, i) => (
        <ArticulatedArmRig key={m.id} meta={m} color={ARM_COLORS[i % ARM_COLORS.length]} jointsRef={jointsRef} armIndex={i} />
      ))}

      {/* Dynamic Inter-Arm Minimum Clearance Laser */}
      {laserPts && <Line points={laserPts} color={laserColor} lineWidth={2.5} dashed dashSize={0.03} gapSize={0.02} />}

      <OrbitControls makeDefault target={[0, 0.32, -0.1]} minDistance={0.6} maxDistance={6.5} />
    </>
  );
};

export interface WorkcellViewportProps {
  armsMeta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  playing: boolean;
  speed: number;
  minClearanceMm: number;
  title: string;
  subtitle: string;
}

export const WorkcellViewport: React.FC<WorkcellViewportProps> = ({
  armsMeta,
  frames,
  playing,
  speed,
  minClearanceMm,
  title,
  subtitle,
}) => {
  const [liveT, setLiveT] = React.useState(0);
  const [liveD, setLiveD] = React.useState(0);

  return (
    <div style={{ position: "relative", width: "100%", height: "100%", background: "#090d14" }}>
      <div className="vp-hud" style={{ zIndex: 10 }}>
        <strong>{title}</strong>
        <small>
          {subtitle}
          {frames.length > 0 ? ` · t=${liveT.toFixed(2)}s · d_min=${liveD.toFixed(1)} mm` : ""}
        </small>
      </div>
      <Canvas shadows camera={{ position: [1.65, 1.35, 1.85], fov: 42 }}>
        <color attach="background" args={["#090d14"]} />
        <WorkcellSceneContent
          armsMeta={armsMeta}
          frames={frames}
          playing={playing}
          speed={speed}
          minClearanceMm={minClearanceMm}
          onLiveStats={(t, d) => {
            setLiveT(t);
            setLiveD(d);
          }}
        />
      </Canvas>
    </div>
  );
};
