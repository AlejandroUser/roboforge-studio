import React, { useEffect, useMemo, useRef, useState } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { ContactShadows, Grid, Line, OrbitControls } from "@react-three/drei";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";

export interface WorkcellArmMeta {
  id: string | number;
  base_x: number;
  base_y: number;
  base_z: number;
  yaw: number;
  L1: number;
  L2: number;
  L3: number;
  pedestal_h?: number;
  base_h?: number;
  l3a?: number;
  l3b?: number;
  ee_offset?: number;
}

export interface WorkcellConveyorMeta {
  x?: number;
  y?: number;
  z?: number;
  hx?: number;
  hy?: number;
  hz?: number;
  y_offset_m?: number;
  height_m?: number;
  width_m?: number;
  speed_ms?: number;
  workpiece_size_m?: [number, number, number];
  pad_radius_m?: number;
  pad_height_m?: number;
}

export interface WorkcellFrame {
  t: number;
  joints: number[][];
  workpiece: [number, number, number];
  workpieces?: [number, number, number][];
  grasp_states?: number[];
  d_min_mm: number;
  d_env_mm?: number;
  min_pair_pts?: [[number, number, number], [number, number, number]] | null;
}

const ARM_COLORS = ["#0ea5e9", "#22c55e", "#f59e0b", "#a855f7"];
const WORKPIECE_COLORS = ["#f97316", "#38bdf8", "#34d399", "#c084fc"];
const WORKPIECE_EMISSIVES = ["#ea580c", "#0284c7", "#059669", "#9333ea"];
const WORKCELL_CAD_EDGE_THRESHOLD_DEG = 28;

function disposeWorkcellCadEdges(root: THREE.Object3D): void {
  const mats = new Set<THREE.Material>();
  root.traverse((obj: any) => {
    if (!obj.isMesh || !obj.userData?.cadEdges) return;
    const edgeLines = obj.userData.cadEdges as THREE.LineSegments;
    obj.remove(edgeLines);
    edgeLines.geometry?.dispose?.();
    if (Array.isArray(edgeLines.material)) {
      edgeLines.material.forEach((m) => mats.add(m));
    } else if (edgeLines.material) {
      mats.add(edgeLines.material);
    }
    delete obj.userData.cadEdges;
  });
  mats.forEach((m) => m.dispose());
}

function applyWorkcellCadEdges(root: THREE.Object3D): void {
  const edgeMat = new THREE.LineBasicMaterial({
    color: 0x18202c,
    transparent: true,
    opacity: 0.42,
    depthTest: true,
  });
  let attached = 0;
  root.traverse((obj: any) => {
    if (!obj.isMesh || !obj.geometry || obj.userData?.skipCadEdges) return;
    const edgeGeom = new THREE.EdgesGeometry(obj.geometry, WORKCELL_CAD_EDGE_THRESHOLD_DEG);
    const lines = new THREE.LineSegments(edgeGeom, edgeMat);
    lines.raycast = () => {};
    obj.add(lines);
    obj.userData.cadEdges = lines;
    attached += 1;
  });
  if (attached === 0) {
    edgeMat.dispose();
  }
}

interface CadArmTemplates {
  pedestal: THREE.Object3D | null;
  j0Turret: THREE.Object3D | null;
  j1Upper: THREE.Object3D | null;
  j1Accent: THREE.Object3D | null;
  j2Forearm: THREE.Object3D | null;
  j2Accent: THREE.Object3D | null;
  j3WristRoll: THREE.Object3D | null;
  j3Accent: THREE.Object3D | null;
  j4WristPitch: THREE.Object3D | null;
  j5Tool: THREE.Object3D | null;
  j5JawL: THREE.Object3D | null;
  j5JawR: THREE.Object3D | null;
}

function cloneCadNode(template: THREE.Object3D | null, accentColor?: string): THREE.Object3D | null {
  if (!template) return null;
  const cloned = template.clone(true);
  cloned.position.set(0, 0, 0);
  cloned.rotation.set(0, 0, 0);
  cloned.scale.set(1, 1, 1);
  cloned.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.castShadow = true;
      obj.receiveShadow = true;
      if (accentColor && obj.material) {
        const applyTint = (mat: THREE.Material) => {
          const m = mat.clone();
          if ("color" in m && m.color instanceof THREE.Color) {
            m.color.set(accentColor);
          }
          return m;
        };
        obj.material = Array.isArray(obj.material)
          ? obj.material.map(applyTint)
          : applyTint(obj.material);
      }
    }
  });
  return cloned;
}

const ArticulatedArmRig: React.FC<{
  meta: WorkcellArmMeta;
  color: string;
  jointsRef: React.MutableRefObject<number[][]>;
  graspStatesRef: React.MutableRefObject<number[]>;
  armIndex: number;
  cadTemplates: CadArmTemplates | null;
}> = ({ meta, color, jointsRef, graspStatesRef, armIndex, cadTemplates }) => {
  const j0Ref = useRef<THREE.Group>(null);
  const j1Ref = useRef<THREE.Group>(null);
  const j2Ref = useRef<THREE.Group>(null);
  const j3Ref = useRef<THREE.Group>(null);
  const j4Ref = useRef<THREE.Group>(null);
  const j5Ref = useRef<THREE.Group>(null);
  const jawLRef = useRef<THREE.Group>(null);
  const jawRRef = useRef<THREE.Group>(null);

  const scale = Math.max(0.75, Math.min(2.40, (meta.L1 + meta.L2) / 0.72));
  const jawStroke = 0.012 * scale;

  const cadNodes = useMemo(() => {
    if (!cadTemplates) return null;
    return {
      pedestal: cloneCadNode(cadTemplates.pedestal),
      j0Turret: cloneCadNode(cadTemplates.j0Turret),
      j1Upper: cloneCadNode(cadTemplates.j1Upper),
      j1Accent: cloneCadNode(cadTemplates.j1Accent, color),
      j2Forearm: cloneCadNode(cadTemplates.j2Forearm),
      j2Accent: cloneCadNode(cadTemplates.j2Accent, color),
      j3WristRoll: cloneCadNode(cadTemplates.j3WristRoll),
      j3Accent: cloneCadNode(cadTemplates.j3Accent, color),
      j4WristPitch: cloneCadNode(cadTemplates.j4WristPitch),
      j5Tool: cloneCadNode(cadTemplates.j5Tool),
      j5JawL: cloneCadNode(cadTemplates.j5JawL),
      j5JawR: cloneCadNode(cadTemplates.j5JawR),
    };
  }, [cadTemplates, color]);

  useFrame(() => {
    const q = jointsRef.current[armIndex];
    if (q && q.length >= 6) {
      // Exact SO(3) similarity map from MuJoCo Z-up (x, y, z) -> Three.js Y-up (x, z, -y):
      //   MuJoCo +Z hinge -> Three.js +Y (+q)
      //   MuJoCo +Y hinge -> Three.js -Z (-q)
      if (j0Ref.current) j0Ref.current.rotation.y = q[0];
      if (j1Ref.current) j1Ref.current.rotation.z = -q[1];
      if (j2Ref.current) j2Ref.current.rotation.z = -q[2];
      if (j3Ref.current) j3Ref.current.rotation.y = q[3];
      if (j4Ref.current) j4Ref.current.rotation.z = -q[4];
      if (j5Ref.current) j5Ref.current.rotation.y = q[5];
    }
    const g = graspStatesRef.current[armIndex] ?? 0;
    const targetL = (1 - g) * -jawStroke;
    const targetR = (1 - g) * jawStroke;
    if (jawLRef.current) jawLRef.current.position.x += (targetL - jawLRef.current.position.x) * 0.35;
    if (jawRRef.current) jawRRef.current.position.x += (targetR - jawRRef.current.position.x) * 0.35;
  });

  // Exact link offsets matching MJCF body hierarchy
  const px = meta.base_x;
  const py = meta.base_z;
  const pz = -meta.base_y;
  const pedestalH = meta.pedestal_h ?? 0.22 * scale;
  const baseH = meta.base_h ?? 0.08;
  const l3a = meta.l3a ?? meta.L3 * 0.45;
  const l3b = meta.l3b ?? meta.L3 * 0.55;
  const eeOffset = meta.ee_offset ?? 0.065;
  const reach = meta.L1 + meta.L2 + meta.L3;

  return (
    <group position={[px, py, pz]} rotation={[0, meta.yaw, 0]}>
      {/* Workspace reach overlap ring on floor */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.004, 0]} userData={{ skipCadEdges: true }}>
        <ringGeometry args={[Math.max(0.1, reach - 0.015), reach, 48]} />
        <meshBasicMaterial color={color} transparent opacity={0.28} side={THREE.DoubleSide} />
      </mesh>

      {/* Base pedestal */}
      {cadNodes?.pedestal ? (
        <primitive object={cadNodes.pedestal} />
      ) : (
        <mesh position={[0, pedestalH * 0.5, 0]} castShadow receiveShadow>
          <cylinderGeometry args={[0.068 * scale, 0.078 * scale, pedestalH, 24]} />
          <meshStandardMaterial color="#1e293b" metalness={0.65} roughness={0.35} />
        </mesh>
      )}

      {/* J0 Base Yaw (+Z in MuJoCo -> +Y in Three.js) */}
      <group ref={j0Ref} position={[0, pedestalH, 0]}>
        {cadNodes?.j0Turret ? (
          <primitive object={cadNodes.j0Turret} />
        ) : (
          <mesh position={[0, baseH * 0.5, 0]} castShadow>
            <cylinderGeometry args={[0.056 * scale, 0.062 * scale, baseH, 20]} />
            <meshStandardMaterial color="#334155" metalness={0.55} roughness={0.32} />
          </mesh>
        )}

        {/* J1 Shoulder Pitch (+Y in MuJoCo -> -Z in Three.js) */}
        <group ref={j1Ref} position={[0, baseH, 0]}>
          {cadNodes?.j1Upper ? (
            <>
              <primitive object={cadNodes.j1Upper} />
              {cadNodes.j1Accent && <primitive object={cadNodes.j1Accent} />}
            </>
          ) : (
            <>
              <mesh rotation={[Math.PI / 2, 0, 0]} castShadow>
                <cylinderGeometry args={[0.044 * scale, 0.044 * scale, 0.085 * scale, 20]} />
                <meshStandardMaterial color={color} metalness={0.45} roughness={0.3} />
              </mesh>
              <mesh position={[0, meta.L1 * 0.5, 0]} castShadow>
                <boxGeometry args={[0.052 * scale, meta.L1, 0.048 * scale]} />
                <meshStandardMaterial color="#cbd5e1" metalness={0.35} roughness={0.4} />
              </mesh>
            </>
          )}

          {/* J2 Elbow Pitch (+Y in MuJoCo -> -Z in Three.js) */}
          <group ref={j2Ref} position={[0, meta.L1, 0]}>
            {cadNodes?.j2Forearm ? (
              <>
                <primitive object={cadNodes.j2Forearm} />
                {cadNodes.j2Accent && <primitive object={cadNodes.j2Accent} />}
              </>
            ) : (
              <>
                <mesh rotation={[Math.PI / 2, 0, 0]} castShadow>
                  <cylinderGeometry args={[0.036 * scale, 0.036 * scale, 0.072 * scale, 20]} />
                  <meshStandardMaterial color={color} metalness={0.45} roughness={0.3} />
                </mesh>
                <mesh position={[0, meta.L2 * 0.5, 0]} castShadow>
                  <boxGeometry args={[0.042 * scale, meta.L2, 0.038 * scale]} />
                  <meshStandardMaterial color="#94a3b8" metalness={0.4} roughness={0.38} />
                </mesh>
              </>
            )}

            {/* J3 Wrist Roll (+Z in MuJoCo -> +Y in Three.js) */}
            <group ref={j3Ref} position={[0, meta.L2, 0]}>
              {cadNodes?.j3WristRoll ? (
                <>
                  <primitive object={cadNodes.j3WristRoll} />
                  {cadNodes.j3Accent && <primitive object={cadNodes.j3Accent} />}
                </>
              ) : (
                <mesh position={[0, l3a * 0.5, 0]} castShadow>
                  <cylinderGeometry args={[0.024 * scale, 0.028 * scale, l3a, 16]} />
                  <meshStandardMaterial color={color} metalness={0.6} roughness={0.28} />
                </mesh>
              )}

              {/* J4 Wrist Pitch (+Y in MuJoCo -> -Z in Three.js) */}
              <group ref={j4Ref} position={[0, l3a, 0]}>
                {cadNodes?.j4WristPitch ? (
                  <primitive object={cadNodes.j4WristPitch} />
                ) : (
                  <mesh position={[0, l3b * 0.5, 0]} castShadow>
                    <cylinderGeometry args={[0.020 * scale, 0.024 * scale, l3b, 16]} />
                    <meshStandardMaterial color="#64748b" metalness={0.65} roughness={0.25} />
                  </mesh>
                )}

                {/* J5 Tool Yaw + End Effector (+Z in MuJoCo -> +Y in Three.js) */}
                <group ref={j5Ref} position={[0, l3b, 0]}>
                  {cadNodes?.j5Tool ? (
                    <>
                      <primitive object={cadNodes.j5Tool} />
                      {cadNodes.j5JawL && (
                        <group ref={jawLRef}>
                          <primitive object={cadNodes.j5JawL} />
                        </group>
                      )}
                      {cadNodes.j5JawR && (
                        <group ref={jawRRef}>
                          <primitive object={cadNodes.j5JawR} />
                        </group>
                      )}
                    </>
                  ) : (
                    <>
                      <mesh position={[0, 0.018, 0]} castShadow>
                        <sphereGeometry args={[0.021 * scale, 16, 16]} />
                        <meshStandardMaterial color="#ef4444" metalness={0.55} roughness={0.25} />
                      </mesh>
                      <mesh position={[0, eeOffset * 0.52, 0]} castShadow>
                        <cylinderGeometry args={[0.008 * scale, 0.014 * scale, eeOffset * 0.55, 12]} />
                        <meshStandardMaterial color="#e2e8f0" metalness={0.7} roughness={0.2} />
                      </mesh>
                      <group ref={jawLRef}>
                        <mesh position={[-0.014 * scale, eeOffset * 0.88, 0]} castShadow>
                          <boxGeometry args={[0.007 * scale, 0.032 * scale, 0.014 * scale]} />
                          <meshStandardMaterial color="#cbd5e1" metalness={0.75} roughness={0.25} />
                        </mesh>
                      </group>
                      <group ref={jawRRef}>
                        <mesh position={[0.014 * scale, eeOffset * 0.88, 0]} castShadow>
                          <boxGeometry args={[0.007 * scale, 0.032 * scale, 0.014 * scale]} />
                          <meshStandardMaterial color="#cbd5e1" metalness={0.75} roughness={0.25} />
                        </mesh>
                      </group>
                    </>
                  )}
                  <mesh position={[0, eeOffset, 0]} userData={{ skipCadEdges: true }}>
                    <sphereGeometry args={[0.008, 10, 10]} />
                    <meshBasicMaterial color="#facc15" />
                  </mesh>
                </group>
              </group>
            </group>
          </group>
        </group>
      </group>
    </group>
  );
};

const CameraAutoFrame: React.FC<{
  cellScale: number;
  targetY: number;
  targetZ: number;
}> = ({ cellScale, targetY, targetZ }) => {
  const { camera } = useThree();
  const prevScaleRef = useRef<number | null>(null);

  useEffect(() => {
    const prev = prevScaleRef.current;
    if (prev === null || Math.abs(prev - cellScale) / Math.max(prev, 0.1) > 0.18) {
      prevScaleRef.current = cellScale;
      camera.position.set(1.65 * cellScale, 1.35 * cellScale, 1.85 * cellScale);
      if (camera instanceof THREE.PerspectiveCamera) {
        camera.far = Math.max(60, 45 * cellScale);
        camera.updateProjectionMatrix();
      }
      camera.lookAt(0, targetY, targetZ);
    }
  }, [camera, cellScale, targetY, targetZ]);

  return null;
};

const WorkcellSceneContent: React.FC<{
  armsMeta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  conveyor?: WorkcellConveyorMeta | null;
  armMeshUrl?: string | null;
  playing: boolean;
  speed: number;
  minClearanceMm: number;
  showCadEdges: boolean;
  onLiveStats?: (t: number, dMinMm: number) => void;
}> = ({ armsMeta, frames, conveyor, armMeshUrl, playing, speed, minClearanceMm, showCadEdges, onLiveStats }) => {
  const cadGroupRef = useRef<THREE.Group>(null);
  const jointsRef = useRef<number[][]>(armsMeta.map(() => [Math.PI / 2, 0.25, 1.35, 0, 1.54, 0]));
  const graspStatesRef = useRef<number[]>(armsMeta.map(() => 0));
  const workpieceRefs = useRef<(THREE.Mesh | null)[]>([]);
  const beltStripeRefs = useRef<(THREE.Mesh | null)[]>([]);
  const beltOffsetRef = useRef<number>(0);
  const timeRef = useRef<number>(0);
  const lastReportRef = useRef<number>(0);
  const [laserPts, setLaserPts] = useState<[[number, number, number], [number, number, number]] | null>(null);
  const [laserColor, setLaserColor] = useState<string>("#22c55e");
  const [cadTemplates, setCadTemplates] = useState<CadArmTemplates | null>(null);

  useEffect(() => {
    if (!armMeshUrl) {
      setCadTemplates(null);
      return;
    }
    let active = true;
    const loader = new GLTFLoader();
    loader.load(
      armMeshUrl,
      (gltf) => {
        if (!active) return;
        const root = gltf.scene;
        setCadTemplates({
          pedestal: root.getObjectByName("node_pedestal") ?? null,
          j0Turret: root.getObjectByName("node_j0_turret") ?? null,
          j1Upper: root.getObjectByName("node_j1_upper") ?? null,
          j1Accent: root.getObjectByName("node_j1_accent") ?? null,
          j2Forearm: root.getObjectByName("node_j2_forearm") ?? null,
          j2Accent: root.getObjectByName("node_j2_accent") ?? null,
          j3WristRoll: root.getObjectByName("node_j3_wrist_roll") ?? null,
          j3Accent: root.getObjectByName("node_j3_accent") ?? null,
          j4WristPitch: root.getObjectByName("node_j4_wrist_pitch") ?? null,
          j5Tool: root.getObjectByName("node_j5_tool") ?? null,
          j5JawL: root.getObjectByName("node_j5_jaw_l") ?? null,
          j5JawR: root.getObjectByName("node_j5_jaw_r") ?? null,
        });
      },
      undefined,
      () => {
        if (active) setCadTemplates(null);
      }
    );
    return () => {
      active = false;
    };
  }, [armMeshUrl]);

  // SOLIDWORKS-style Shaded With Edges (28 deg threshold) with clean GPU disposal
  useEffect(() => {
    const group = cadGroupRef.current;
    if (!group) return;
    disposeWorkcellCadEdges(group);
    if (showCadEdges) {
      applyWorkcellCadEdges(group);
    }
    return () => {
      disposeWorkcellCadEdges(group);
    };
  }, [showCadEdges, cadTemplates, armsMeta, conveyor]);

  const duration = useMemo(() => {
    if (!frames.length) return 1.0;
    return Math.max(0.2, frames[frames.length - 1].t);
  }, [frames]);

  // Dynamic conveyor dimensions & cell bounding scale for 0.85 m cobots up to 2.7 m OEM robots
  const convGeom = useMemo(() => {
    const xs = armsMeta.map((a) => a.base_x);
    const spanX = xs.length > 1 ? Math.max(...xs) - Math.min(...xs) : 0;
    const maxReach = armsMeta.length > 0 ? Math.max(...armsMeta.map((a) => a.L1 + a.L2 + a.L3)) : 0.78;
    const cellScale = Math.max(1.0, (spanX * 0.55 + maxReach) / 1.15);
    const defaultHx = Math.max(0.55, 0.5 * spanX + 0.45);
    const convY = conveyor?.y ?? conveyor?.y_offset_m ?? 0.34;
    const convH = conveyor?.height_m ?? (conveyor?.z !== undefined && conveyor?.hz !== undefined ? conveyor.z + conveyor.hz : 0.36);
    const hz = conveyor?.hz ?? 0.02;
    const convZ = conveyor?.z ?? convH - hz;
    const hx = conveyor?.hx ?? defaultHx;
    const hy = conveyor?.hy ?? (conveyor?.width_m ? conveyor.width_m * 0.5 : 0.14);
    const convX = conveyor?.x ?? 0.0;
    const legH = Math.max(0.05, convZ - hz);
    const wpSize = conveyor?.workpiece_size_m ?? [0.05, 0.05, 0.035];
    const padR = conveyor?.pad_radius_m ?? 0.09;
    const padH = conveyor?.pad_height_m ?? 0.02;
    const beltLen = Math.max(0.2, hx * 2 - 0.06);
    const stripeCount = Math.max(6, Math.min(28, Math.round(beltLen / Math.max(0.14, 0.14 * Math.sqrt(cellScale)))));
    const stripePitch = beltLen / stripeCount;
    const beltSpeed = conveyor?.speed_ms ?? 0.22;
    return {
      convX,
      convY,
      convZ,
      convH,
      hx,
      hy,
      hz,
      legH,
      wpSize,
      padR,
      padH,
      spanX,
      maxReach,
      cellScale,
      beltLen,
      stripeCount,
      stripePitch,
      beltSpeed,
    };
  }, [armsMeta, conveyor]);

  useFrame((_, delta) => {
    // Animate conveyor belt roller stripes when playing
    if (playing) {
      beltOffsetRef.current = (beltOffsetRef.current + delta * speed * convGeom.beltSpeed) % convGeom.stripePitch;
    }
    const halfBelt = convGeom.beltLen * 0.5;
    for (let s = 0; s < convGeom.stripeCount; s++) {
      const mesh = beltStripeRefs.current[s];
      if (!mesh) continue;
      const localX = -halfBelt + ((s * convGeom.stripePitch + beltOffsetRef.current) % convGeom.beltLen);
      mesh.position.x = convGeom.convX + localX;
    }

    if (!frames.length) return;
    if (playing) {
      timeRef.current = (timeRef.current + delta * speed) % duration;
    }
    const t = timeRef.current;
    const idx = Math.min(frames.length - 1, Math.max(0, Math.floor((t / duration) * (frames.length - 1))));
    const f = frames[idx];
    if (f) {
      jointsRef.current = f.joints;
      graspStatesRef.current = f.grasp_states ?? armsMeta.map(() => 0);

      const wps = f.workpieces && f.workpieces.length > 0 ? f.workpieces : f.workpiece ? [f.workpiece] : [];
      for (let i = 0; i < armsMeta.length; i++) {
        const mesh = workpieceRefs.current[i];
        if (!mesh) continue;
        const wp = wps[i];
        if (wp) {
          mesh.visible = true;
          mesh.position.set(wp[0], wp[2], -wp[1]);
        } else {
          mesh.visible = false;
        }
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

  const gridExtent = Math.ceil(8 * convGeom.cellScale);
  const gridCell = convGeom.cellScale > 1.8 ? 0.5 : 0.25;
  const gridSection = convGeom.cellScale > 1.8 ? 2.0 : 1.0;
  const targetY = Math.max(0.32, convGeom.convH);
  const targetZ = -convGeom.convY * 0.45;
  const stripeWidth = Math.max(0.012, convGeom.stripePitch * 0.14);

  return (
    <>
      <CameraAutoFrame cellScale={convGeom.cellScale} targetY={targetY} targetZ={targetZ} />
      <ambientLight intensity={0.55} />
      <directionalLight position={[2.8 * convGeom.cellScale, 4.2 * convGeom.cellScale, 2.5 * convGeom.cellScale]} intensity={1.35} castShadow />
      <directionalLight position={[-2.5 * convGeom.cellScale, 2.5 * convGeom.cellScale, -2.0 * convGeom.cellScale]} intensity={0.45} color="#7dd3fc" />

      <Grid
        args={[gridExtent, gridExtent]}
        cellSize={gridCell}
        sectionSize={gridSection}
        fadeDistance={7.5 * convGeom.cellScale}
        cellColor="#1e293b"
        sectionColor="#334155"
      />
      <ContactShadows position={[0, 0.002, 0]} opacity={0.45} scale={6 * convGeom.cellScale} blur={1.8} />

      <group ref={cadGroupRef}>
      {/* Shared Industrial Conveyor Belt (exact MJCF position & dimensions) */}
      <mesh position={[convGeom.convX, convGeom.convZ, -convGeom.convY]} receiveShadow castShadow>
        <boxGeometry args={[convGeom.hx * 2, convGeom.hz * 2, convGeom.hy * 2]} />
        <meshStandardMaterial color="#0f172a" metalness={0.5} roughness={0.55} />
      </mesh>
      <mesh position={[convGeom.convX, convGeom.convH + 0.002, -convGeom.convY]} receiveShadow>
        <boxGeometry args={[Math.max(0.2, convGeom.hx * 2 - 0.04), 0.004, Math.max(0.1, convGeom.hy * 2 - 0.04)]} />
        <meshStandardMaterial color="#1e293b" roughness={0.85} />
      </mesh>

      {/* Animated Conveyor Belt Roller / Chevron Stripes */}
      {Array.from({ length: convGeom.stripeCount }).map((_, s) => (
        <mesh
          key={`belt_stripe_${s}`}
          ref={(el) => {
            beltStripeRefs.current[s] = el;
          }}
          position={[
            convGeom.convX - convGeom.beltLen * 0.5 + s * convGeom.stripePitch,
            convGeom.convH + 0.0048,
            -convGeom.convY,
          ]}
          receiveShadow
          userData={{ skipCadEdges: true }}
        >
          <boxGeometry args={[stripeWidth, 0.0018, Math.max(0.08, convGeom.hy * 2 - 0.08)]} />
          <meshStandardMaterial color="#334155" metalness={0.35} roughness={0.65} />
        </mesh>
      ))}

      {/* Conveyor Support Legs */}
      <mesh position={[convGeom.convX - convGeom.hx + 0.08, convGeom.legH * 0.5, -convGeom.convY]} castShadow>
        <boxGeometry args={[0.08, convGeom.legH, convGeom.hy * 1.7]} />
        <meshStandardMaterial color="#111827" metalness={0.6} roughness={0.45} />
      </mesh>
      <mesh position={[convGeom.convX + convGeom.hx - 0.08, convGeom.legH * 0.5, -convGeom.convY]} castShadow>
        <boxGeometry args={[0.08, convGeom.legH, convGeom.hy * 1.7]} />
        <meshStandardMaterial color="#111827" metalness={0.6} roughness={0.45} />
      </mesh>

      {/* Station Pads along Conveyor */}
      {armsMeta.map((m) => (
        <mesh key={`pad_${m.id}`} position={[m.base_x, convGeom.convH + convGeom.padH * 0.5, -convGeom.convY]} receiveShadow>
          <cylinderGeometry args={[convGeom.padR, convGeom.padR, convGeom.padH, 24]} />
          <meshStandardMaterial color="#0e7490" transparent opacity={0.72} roughness={0.4} />
        </mesh>
      ))}

      {/* Physically Coupled Synchronized Multi-Workpieces (up to N = armsMeta.length) */}
      {armsMeta.map((m, i) => (
        <mesh
          key={`wp_${m.id}_${i}`}
          ref={(el) => {
            workpieceRefs.current[i] = el;
          }}
          position={[m.base_x, convGeom.convH + convGeom.wpSize[2] * 0.5 + 0.005, -convGeom.convY]}
          castShadow
        >
          <boxGeometry args={[convGeom.wpSize[0], convGeom.wpSize[2], convGeom.wpSize[1]]} />
          <meshStandardMaterial
            color={WORKPIECE_COLORS[i % WORKPIECE_COLORS.length]}
            emissive={WORKPIECE_EMISSIVES[i % WORKPIECE_EMISSIVES.length]}
            emissiveIntensity={0.22}
            metalness={0.35}
            roughness={0.32}
          />
        </mesh>
      ))}

      {/* 1..4 Articulated 6-DOF Arms */}
      {armsMeta.map((m, i) => (
        <ArticulatedArmRig
          key={String(m.id)}
          meta={m}
          color={ARM_COLORS[i % ARM_COLORS.length]}
          jointsRef={jointsRef}
          graspStatesRef={graspStatesRef}
          armIndex={i}
          cadTemplates={cadTemplates}
        />
      ))}
      </group>

      {/* Dynamic Inter-Arm Minimum Clearance Laser */}
      {laserPts && <Line points={laserPts} color={laserColor} lineWidth={2.5} dashed dashSize={0.03 * convGeom.cellScale} gapSize={0.02 * convGeom.cellScale} />}

      <OrbitControls
        makeDefault
        target={[0, targetY, targetZ]}
        minDistance={0.5 * convGeom.cellScale}
        maxDistance={8.0 * convGeom.cellScale}
      />
    </>
  );
};

export interface WorkcellViewportProps {
  armsMeta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  conveyor?: WorkcellConveyorMeta | null;
  armMeshUrl?: string | null;
  playing: boolean;
  speed: number;
  minClearanceMm: number;
  showCadEdges?: boolean;
  title: string;
  subtitle: string;
}

export const WorkcellViewport: React.FC<WorkcellViewportProps> = ({
  armsMeta,
  frames,
  conveyor,
  armMeshUrl,
  playing,
  speed,
  minClearanceMm,
  showCadEdges = true,
  title,
  subtitle,
}) => {
  const [liveT, setLiveT] = useState(0);
  const [liveD, setLiveD] = useState(0);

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
          conveyor={conveyor}
          armMeshUrl={armMeshUrl}
          playing={playing}
          speed={speed}
          minClearanceMm={minClearanceMm}
          showCadEdges={showCadEdges}
          onLiveStats={(t, d) => {
            setLiveT(t);
            setLiveD(d);
          }}
        />
      </Canvas>
    </div>
  );
};
