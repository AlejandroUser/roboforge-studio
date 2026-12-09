import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { Canvas, ThreeEvent, useFrame, useThree } from "@react-three/fiber";
import { Line, OrbitControls, TransformControls } from "@react-three/drei";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  MeasureOverlay,
  MeasurePair,
  SectionClipConfig,
  StudioSceneRig,
  VIEWPORT_THEME_BG,
  ViewportTheme,
} from "./StudioSceneRig";
import { ViewportTimelineBar } from "./ViewportTimelineBar";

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

export interface ViewportObstacle {
  id: string;
  kind: "box" | "cylinder" | "safety_fence" | "pallet" | "pillar";
  label: string;
  pos: [number, number, number];
  size: [number, number, number];
  color: string;
}

function mujocoToThreePos(pos: readonly [number, number, number]): [number, number, number] {
  return [pos[0], pos[2], -pos[1]];
}

function roundCoord(v: number): number {
  const rounded = Math.round(v * 10000) / 10000;
  return Object.is(rounded, -0) ? 0 : rounded;
}

function threeToMujocoPos(x: number, y: number, z: number): [number, number, number] {
  return [roundCoord(x), roundCoord(-z), roundCoord(y)];
}

const ARM_COLORS = ["#0ea5e9", "#22c55e", "#f59e0b", "#a855f7"];
const WORKPIECE_COLORS = ["#f97316", "#38bdf8", "#34d399", "#c084fc"];
const WORKPIECE_EMISSIVES = ["#ea580c", "#0284c7", "#059669", "#9333ea"];
const WORKCELL_CAD_EDGE_THRESHOLD_DEG = 28;
const HARDWARE_MESH_NAME_RE = /bolt|pin|conn|cable|screw|ring/i;

function isTinyOrHardwareMesh(mesh: THREE.Mesh): boolean {
  if (mesh.name && HARDWARE_MESH_NAME_RE.test(mesh.name)) {
    return true;
  }
  const geom = mesh.geometry as THREE.BufferGeometry | undefined;
  if (!geom) return true;
  const triCount = geom.index
    ? geom.index.count / 3
    : (geom.getAttribute("position")?.count ?? 0) / 3;
  if (triCount < 8) return true;
  if (!geom.boundingBox) {
    geom.computeBoundingBox();
  }
  if (geom.boundingBox) {
    const sx = geom.boundingBox.max.x - geom.boundingBox.min.x;
    const sy = geom.boundingBox.max.y - geom.boundingBox.min.y;
    const sz = geom.boundingBox.max.z - geom.boundingBox.min.z;
    if (Math.max(sx, sy, sz) < 0.024 && triCount < 120) {
      return true;
    }
  }
  return false;
}

function disposeWorkcellCadEdges(root: THREE.Object3D): void {
  const geoms = new Set<THREE.BufferGeometry>();
  const mats = new Set<THREE.Material>();
  root.traverse((obj: any) => {
    if (!obj.isMesh || !obj.userData?.cadEdges) return;
    const edgeLines = obj.userData.cadEdges as THREE.LineSegments;
    obj.remove(edgeLines);
    if (edgeLines.geometry) {
      geoms.add(edgeLines.geometry);
    }
    if (Array.isArray(edgeLines.material)) {
      edgeLines.material.forEach((m) => mats.add(m));
    } else if (edgeLines.material) {
      mats.add(edgeLines.material);
    }
    delete obj.userData.cadEdges;
  });
  geoms.forEach((g) => g.dispose());
  mats.forEach((m) => m.dispose());
}

function applyWorkcellCadEdges(root: THREE.Object3D): void {
  const edgeMat = new THREE.LineBasicMaterial({
    color: 0x18202c,
    transparent: true,
    opacity: 0.42,
    depthTest: true,
  });
  const edgeGeomCache = new Map<string, THREE.EdgesGeometry>();
  let attached = 0;
  root.traverse((obj: any) => {
    if (!obj.isMesh || !obj.geometry || obj.userData?.skipCadEdges) return;
    if (isTinyOrHardwareMesh(obj as THREE.Mesh)) return;
    const geomUuid: string = obj.geometry.uuid;
    let edgeGeom = edgeGeomCache.get(geomUuid);
    if (!edgeGeom) {
      edgeGeom = new THREE.EdgesGeometry(obj.geometry, WORKCELL_CAD_EDGE_THRESHOLD_DEG);
      edgeGeomCache.set(geomUuid, edgeGeom);
    }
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
      const decorative = isTinyOrHardwareMesh(obj);
      obj.castShadow = !decorative;
      obj.receiveShadow = !decorative;
      if (decorative) {
        obj.userData.skipCadEdges = true;
      }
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

const CABLE_TUBULAR_SEGMENTS = 24;
const CABLE_RADIAL_SEGMENTS = 6;
const CABLE_RING_COS_SIN: ReadonlyArray<readonly [number, number]> = Array.from(
  { length: CABLE_RADIAL_SEGMENTS + 1 },
  (_, j) => {
    const theta = (j / CABLE_RADIAL_SEGMENTS) * Math.PI * 2;
    return [Math.cos(theta), Math.sin(theta)] as const;
  }
);

const DynamicCableConduit: React.FC<{
  jointsRef: React.MutableRefObject<number[][]>;
  armIndex: number;
  scale: number;
  pedestalH: number;
  baseH: number;
  L1: number;
  L2: number;
}> = React.memo(({ jointsRef, armIndex, scale, pedestalH, baseH, L1, L2 }) => {
  const cableData = useMemo(() => {
    const vertCount = (CABLE_TUBULAR_SEGMENTS + 1) * (CABLE_RADIAL_SEGMENTS + 1);
    const positions = new Float32Array(vertCount * 3);
    const normals = new Float32Array(vertCount * 3);
    const indices: number[] = [];
    const ringStride = CABLE_RADIAL_SEGMENTS + 1;
    for (let i = 0; i < CABLE_TUBULAR_SEGMENTS; i++) {
      for (let j = 0; j < CABLE_RADIAL_SEGMENTS; j++) {
        const a = i * ringStride + j;
        const b = (i + 1) * ringStride + j;
        const c = (i + 1) * ringStride + (j + 1);
        const d = i * ringStride + (j + 1);
        indices.push(a, b, d, b, c, d);
      }
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 3));
    geometry.setIndex(indices);

    const pts = [
      new THREE.Vector3(),
      new THREE.Vector3(),
      new THREE.Vector3(),
      new THREE.Vector3(),
      new THREE.Vector3(),
    ];
    const curve = new THREE.CatmullRomCurve3(pts, false, "catmullrom", 0.5);

    return {
      geometry,
      positions,
      normals,
      pts,
      curve,
      p: new THREE.Vector3(),
      t: new THREE.Vector3(),
      n: new THREE.Vector3(),
      b: new THREE.Vector3(),
      fallbackUp: new THREE.Vector3(),
      lastQ: [Number.NaN, Number.NaN, Number.NaN],
      frameCount: 0,
    };
  }, []);

  useEffect(() => {
    return () => {
      cableData.geometry.dispose();
    };
  }, [cableData]);

  useFrame(() => {
    // Throttle dynamic cable tessellation to <= 30 Hz (every 2nd frame) after initial build
    cableData.frameCount += 1;
    if (!Number.isNaN(cableData.lastQ[0]) && (cableData.frameCount & 1) !== 0) {
      return;
    }

    const q = jointsRef.current[armIndex];
    const q0 = q && q.length >= 3 ? q[0] : Math.PI / 2;
    const q1 = q && q.length >= 3 ? q[1] : 0.25;
    const q2 = q && q.length >= 3 ? q[2] : 1.35;

    const { lastQ } = cableData;
    if (
      Math.abs(q0 - lastQ[0]) + Math.abs(q1 - lastQ[1]) + Math.abs(q2 - lastQ[2]) <
      1e-4
    ) {
      return;
    }
    lastQ[0] = q0;
    lastQ[1] = q1;
    lastQ[2] = q2;

    const c0 = Math.cos(q0);
    const s0 = Math.sin(q0);
    const c1 = Math.cos(q1);
    const s1 = Math.sin(q1);
    const c12 = Math.cos(q1 + q2);
    const s12 = Math.sin(q1 + q2);

    const { pts, curve, positions, normals, geometry, p, t, n, b, fallbackUp } = cableData;

    // 0: Base pedestal anchor (fixed on pedestal)
    pts[0].set(-0.068 * scale, pedestalH * 0.42, 0.042 * scale);

    // Helper: transform J0-local (x, y, z) into arm root frame
    const setFromJ0 = (out: THREE.Vector3, lx: number, ly: number, lz: number) => {
      out.set(lx * c0 + lz * s0, pedestalH + ly, -lx * s0 + lz * c0);
    };

    // 1: Shoulder turret side (J0 frame)
    setFromJ0(pts[1], -0.062 * scale, baseH * 0.68, 0.056 * scale);

    // 2: Upper arm mid (J1 frame, rotated by -q1 around Z)
    const u2x = -0.064 * scale;
    const u2y = L1 * 0.48;
    const u2z = 0.052 * scale;
    setFromJ0(pts[2], u2x * c1 + u2y * s1, baseH - u2x * s1 + u2y * c1, u2z);

    // 3: Elbow outer bend (J1 frame, bowed outward for realistic slack)
    const e3x = -0.068 * scale;
    const e3y = L1 + 0.024 * scale;
    const e3z = 0.048 * scale;
    setFromJ0(pts[3], e3x * c1 + e3y * s1, baseH - e3x * s1 + e3y * c1, e3z);

    // 4: Forearm mid (J2 frame, rotated by -(q1 + q2) around Z from J2 origin)
    const f4x = -0.044 * scale;
    const f4y = L2 * 0.48;
    const f4z = 0.036 * scale;
    const j2OriginX = L1 * s1;
    const j2OriginY = baseH + L1 * c1;
    setFromJ0(
      pts[4],
      j2OriginX + f4x * c12 + f4y * s12,
      j2OriginY - f4x * s12 + f4y * c12,
      f4z
    );

    const radius = 0.0082 * scale;
    const ringStride = CABLE_RADIAL_SEGMENTS + 1;

    for (let i = 0; i <= CABLE_TUBULAR_SEGMENTS; i++) {
      const u = i / CABLE_TUBULAR_SEGMENTS;
      curve.getPoint(u, p);
      curve.getTangent(u, t).normalize();

      if (i === 0) {
        if (Math.abs(t.y) < 0.9) {
          fallbackUp.set(0, 1, 0);
        } else {
          fallbackUp.set(1, 0, 0);
        }
        n.crossVectors(t, fallbackUp).normalize();
      } else {
        // Parallel-transport (Bishop frame) to avoid Frenet twist flips
        n.addScaledVector(t, -n.dot(t));
        if (n.lengthSq() < 1e-6) {
          if (Math.abs(t.y) < 0.9) {
            fallbackUp.set(0, 1, 0);
          } else {
            fallbackUp.set(1, 0, 0);
          }
          n.crossVectors(t, fallbackUp).normalize();
        } else {
          n.normalize();
        }
      }
      b.crossVectors(t, n).normalize();

      for (let j = 0; j <= CABLE_RADIAL_SEGMENTS; j++) {
        const [cosT, sinT] = CABLE_RING_COS_SIN[j];
        const nx = cosT * n.x + sinT * b.x;
        const ny = cosT * n.y + sinT * b.y;
        const nz = cosT * n.z + sinT * b.z;
        const idx = (i * ringStride + j) * 3;
        normals[idx] = nx;
        normals[idx + 1] = ny;
        normals[idx + 2] = nz;
        positions[idx] = p.x + radius * nx;
        positions[idx + 1] = p.y + radius * ny;
        positions[idx + 2] = p.z + radius * nz;
      }
    }

    (geometry.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    (geometry.attributes.normal as THREE.BufferAttribute).needsUpdate = true;
  });

  return (
    <mesh
      geometry={cableData.geometry}
      castShadow={false}
      receiveShadow={false}
      frustumCulled={false}
      userData={{ skipCadEdges: true, skipMeasure: true }}
    >
      <meshStandardMaterial color="#181c24" roughness={0.78} metalness={0.14} />
    </mesh>
  );
});

const ArticulatedArmRig: React.FC<{
  meta: WorkcellArmMeta;
  color: string;
  jointsRef: React.MutableRefObject<number[][]>;
  graspStatesRef: React.MutableRefObject<number[]>;
  armIndex: number;
  cadTemplates: CadArmTemplates | null;
}> = React.memo(({ meta, color, jointsRef, graspStatesRef, armIndex, cadTemplates }) => {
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
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.004, 0]} userData={{ skipCadEdges: true, skipMeasure: true }}>
        <ringGeometry args={[Math.max(0.1, reach - 0.015), reach, 48]} />
        <meshBasicMaterial color={color} transparent opacity={0.28} side={THREE.DoubleSide} />
      </mesh>

      {/* Dynamic Flexible Rubber Cable Harness (Base -> Shoulder -> Upper -> Elbow -> Forearm) */}
      <DynamicCableConduit
        jointsRef={jointsRef}
        armIndex={armIndex}
        scale={scale}
        pedestalH={pedestalH}
        baseH={baseH}
        L1={meta.L1}
        L2={meta.L2}
      />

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
});

export type WorkcellCameraPreset = "iso" | "top" | "front" | "side" | "fit";

interface SavedXrayMatProps {
  transparent: boolean;
  opacity: number;
  depthWrite: boolean;
}

const origXrayMaterialProps = new WeakMap<THREE.Material, SavedXrayMatProps>();

function forEachMaterial(obj: THREE.Object3D, fn: (mat: THREE.Material) => void): void {
  if (!(obj instanceof THREE.Mesh) || !obj.material) return;
  if (Array.isArray(obj.material)) {
    for (const m of obj.material) fn(m);
  } else {
    fn(obj.material);
  }
}

const CameraAutoFrame: React.FC<{
  cellScale: number;
  targetY: number;
  targetZ: number;
  cameraPreset?: WorkcellCameraPreset | null;
  cameraPresetNonce?: number;
  orbitRef: React.MutableRefObject<any>;
}> = ({ cellScale, targetY, targetZ, cameraPreset, cameraPresetNonce, orbitRef }) => {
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
      if (orbitRef.current) {
        orbitRef.current.target.set(0, targetY, targetZ);
        orbitRef.current.update();
      }
    }
  }, [camera, cellScale, targetY, targetZ, orbitRef]);

  useEffect(() => {
    if (!cameraPreset) return;
    if (cameraPreset === "top") {
      camera.position.set(0.001, 2.85 * cellScale, targetZ + 0.001);
    } else if (cameraPreset === "front") {
      camera.position.set(0, targetY + 0.12 * cellScale, targetZ + 2.55 * cellScale);
    } else if (cameraPreset === "side") {
      camera.position.set(2.55 * cellScale, targetY + 0.12 * cellScale, targetZ);
    } else {
      // "iso" | "fit"
      camera.position.set(1.65 * cellScale, 1.35 * cellScale, 1.85 * cellScale);
    }
    if (camera instanceof THREE.PerspectiveCamera) {
      camera.far = Math.max(60, 45 * cellScale);
      camera.updateProjectionMatrix();
    }
    camera.lookAt(0, targetY, targetZ);
    if (orbitRef.current) {
      orbitRef.current.target.set(0, targetY, targetZ);
      orbitRef.current.update();
    }
  }, [camera, cameraPreset, cameraPresetNonce, cellScale, targetY, targetZ, orbitRef]);

  return null;
};

const IndustrialObstacleMesh: React.FC<{
  obstacle: ViewportObstacle;
  selected: boolean;
  measureMode: boolean;
  isDraggingRef: React.MutableRefObject<boolean>;
  onSelect?: (id: string) => void;
  onRegisterGroup: (id: string, group: THREE.Group | null) => void;
}> = React.memo(({ obstacle, selected, measureMode, isDraggingRef, onSelect, onRegisterGroup }) => {
  const groupRef = useRef<THREE.Group | null>(null);
  const latestPosRef = useRef(obstacle.pos);
  latestPosRef.current = obstacle.pos;

  const setGroupRef = useCallback(
    (node: THREE.Group | null) => {
      groupRef.current = node;
      if (node) {
        const [tx, ty, tz] = mujocoToThreePos(latestPosRef.current);
        node.position.set(tx, ty, tz);
      }
      onRegisterGroup(obstacle.id, node);
    },
    [obstacle.id, onRegisterGroup]
  );

  useEffect(() => {
    if (groupRef.current && !(selected && isDraggingRef.current)) {
      const [tx, ty, tz] = mujocoToThreePos(obstacle.pos);
      groupRef.current.position.set(tx, ty, tz);
    }
  }, [obstacle.pos, selected, isDraggingRef]);

  const handleClick = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      if (measureMode) return;
      e.stopPropagation();
      onSelect?.(obstacle.id);
    },
    [measureMode, onSelect, obstacle.id]
  );

  const sx = Math.max(0.02, obstacle.size[0]);
  const sy = Math.max(0.02, obstacle.size[1]);
  const sz = Math.max(0.02, obstacle.size[2]);
  const baseColor = obstacle.color || "#eab308";
  const selEmissive = selected ? "#38bdf8" : "#000000";
  const selEmissiveIntensity = selected ? 0.3 : 0;

  if (obstacle.kind === "pillar" || obstacle.kind === "cylinder") {
    const radius = Math.max(sx, sy) * 0.5;
    const collarH = Math.min(0.04, sz * 0.12);
    const bandH = Math.min(0.045, sz * 0.1);
    const showMidBands = sz >= 0.22;

    return (
      <group ref={setGroupRef} onClick={handleClick}>
        <mesh castShadow receiveShadow>
          <cylinderGeometry args={[radius, radius, sz, 28]} />
          <meshStandardMaterial
            color={baseColor}
            metalness={0.35}
            roughness={0.44}
            emissive={selEmissive}
            emissiveIntensity={selEmissiveIntensity}
          />
        </mesh>
        {/* Top & bottom industrial charcoal collars */}
        <mesh position={[0, sz * 0.5 - collarH * 0.5, 0]} castShadow receiveShadow>
          <cylinderGeometry args={[radius * 1.04, radius * 1.04, collarH, 28]} />
          <meshStandardMaterial color="#1e293b" metalness={0.68} roughness={0.34} />
        </mesh>
        <mesh position={[0, -sz * 0.5 + collarH * 0.5, 0]} castShadow receiveShadow>
          <cylinderGeometry args={[radius * 1.05, radius * 1.06, collarH, 28]} />
          <meshStandardMaterial color="#1e293b" metalness={0.68} roughness={0.34} />
        </mesh>
        {/* High-visibility safety-yellow / charcoal hazard bands */}
        {showMidBands && (
          <>
            <mesh position={[0, sz * 0.16, 0]} userData={{ skipCadEdges: true }}>
              <cylinderGeometry args={[radius * 1.018, radius * 1.018, bandH, 28]} />
              <meshStandardMaterial color="#1e293b" metalness={0.4} roughness={0.48} />
            </mesh>
            <mesh position={[0, 0, 0]} userData={{ skipCadEdges: true }}>
              <cylinderGeometry args={[radius * 1.022, radius * 1.022, bandH, 28]} />
              <meshStandardMaterial color="#facc15" metalness={0.2} roughness={0.42} />
            </mesh>
            <mesh position={[0, -sz * 0.16, 0]} userData={{ skipCadEdges: true }}>
              <cylinderGeometry args={[radius * 1.018, radius * 1.018, bandH, 28]} />
              <meshStandardMaterial color="#1e293b" metalness={0.4} roughness={0.48} />
            </mesh>
          </>
        )}
        {selected && (
          <mesh
            position={[0, -sz * 0.5 + 0.005, 0]}
            rotation={[-Math.PI / 2, 0, 0]}
            userData={{ skipCadEdges: true, skipMeasure: true }}
            raycast={() => {}}
          >
            <ringGeometry args={[radius * 1.15, radius * 1.32, 32]} />
            <meshBasicMaterial color="#38bdf8" transparent opacity={0.85} side={THREE.DoubleSide} />
          </mesh>
        )}
      </group>
    );
  }

  if (obstacle.kind === "safety_fence") {
    const alongX = sx >= sy;
    const span = alongX ? sx : sy;
    const thick = Math.max(0.025, Math.min(alongX ? sy : sx, 0.09));
    const postW = Math.max(0.03, Math.min(0.055, thick));
    const railH = Math.min(0.04, sz * 0.09);
    const panelW = Math.max(0.02, span - postW);
    const panelH = Math.max(0.02, sz - railH * 2);
    const panelThick = Math.max(0.012, postW * 0.36);
    const postOffsets = span > 1.1 ? [-span * 0.5 + postW * 0.5, 0, span * 0.5 - postW * 0.5] : [-span * 0.5 + postW * 0.5, span * 0.5 - postW * 0.5];

    return (
      <group ref={setGroupRef} onClick={handleClick}>
        <group rotation={[0, alongX ? 0 : Math.PI / 2, 0]}>
          {/* Dark steel vertical frame posts */}
          {postOffsets.map((px, idx) => (
            <mesh key={`post_${idx}`} position={[px, 0, 0]} castShadow receiveShadow>
              <boxGeometry args={[postW, sz, postW]} />
              <meshStandardMaterial
                color="#1e293b"
                metalness={0.7}
                roughness={0.34}
                emissive={selEmissive}
                emissiveIntensity={selected ? 0.25 : 0}
              />
            </mesh>
          ))}
          {/* Top & bottom steel horizontal rails */}
          <mesh position={[0, sz * 0.5 - railH * 0.5, 0]} castShadow receiveShadow>
            <boxGeometry args={[span, railH, postW]} />
            <meshStandardMaterial
              color="#1e293b"
              metalness={0.7}
              roughness={0.34}
              emissive={selEmissive}
              emissiveIntensity={selected ? 0.25 : 0}
            />
          </mesh>
          <mesh position={[0, -sz * 0.5 + railH * 0.5, 0]} castShadow receiveShadow>
            <boxGeometry args={[span, railH, postW]} />
            <meshStandardMaterial
              color="#1e293b"
              metalness={0.7}
              roughness={0.34}
              emissive={selEmissive}
              emissiveIntensity={selected ? 0.25 : 0}
            />
          </mesh>
          {/* Translucent yellow-tinted protective barrier panel */}
          <mesh userData={{ skipCadEdges: true }}>
            <boxGeometry args={[panelW, panelH, panelThick]} />
            <meshStandardMaterial
              color={baseColor}
              transparent
              opacity={selected ? 0.44 : 0.3}
              roughness={0.22}
              metalness={0.08}
              emissive={selected ? "#38bdf8" : baseColor}
              emissiveIntensity={selected ? 0.26 : 0.08}
              depthWrite={false}
            />
          </mesh>
        </group>
      </group>
    );
  }

  // "pallet" | "box": industrial crate/pallet with matte/satin finish and emissive rim when selected
  const isPallet = obstacle.kind === "pallet" && sz >= 0.08;
  const runnerH = isPallet ? Math.min(0.035, sz * 0.28) : 0;

  return (
    <group ref={setGroupRef} onClick={handleClick}>
      <mesh castShadow receiveShadow>
        <boxGeometry args={[sx, sz, sy]} />
        <meshStandardMaterial
          color={baseColor}
          metalness={0.18}
          roughness={0.56}
          emissive={selEmissive}
          emissiveIntensity={selEmissiveIntensity}
        />
      </mesh>
      {isPallet && (
        <>
          <mesh position={[0, -sz * 0.5 + runnerH * 0.5, -sy * 0.34]} castShadow receiveShadow userData={{ skipCadEdges: true }}>
            <boxGeometry args={[sx * 1.004, runnerH, Math.min(0.07, sy * 0.16)]} />
            <meshStandardMaterial color="#1e293b" metalness={0.35} roughness={0.62} />
          </mesh>
          <mesh position={[0, -sz * 0.5 + runnerH * 0.5, sy * 0.34]} castShadow receiveShadow userData={{ skipCadEdges: true }}>
            <boxGeometry args={[sx * 1.004, runnerH, Math.min(0.07, sy * 0.16)]} />
            <meshStandardMaterial color="#1e293b" metalness={0.35} roughness={0.62} />
          </mesh>
        </>
      )}
      {selected && (
        <mesh userData={{ skipCadEdges: true, skipMeasure: true }} raycast={() => {}}>
          <boxGeometry args={[sx + 0.014, sz + 0.014, sy + 0.014]} />
          <meshBasicMaterial color="#38bdf8" wireframe transparent opacity={0.8} />
        </mesh>
      )}
    </group>
  );
});

const PlannedTcpPathLines: React.FC<{
  paths?: number[][][];
  collisionEvents?: number;
}> = React.memo(({ paths, collisionEvents = 0 }) => {
  const convertedPaths = useMemo(() => {
    if (!paths || paths.length === 0) return [];
    const result: [number, number, number][][] = [];
    for (const armPath of paths) {
      if (!Array.isArray(armPath) || armPath.length < 2) continue;
      const pts: [number, number, number][] = [];
      for (const pt of armPath) {
        if (
          Array.isArray(pt) &&
          pt.length >= 3 &&
          Number.isFinite(pt[0]) &&
          Number.isFinite(pt[1]) &&
          Number.isFinite(pt[2])
        ) {
          pts.push(mujocoToThreePos([pt[0], pt[1], pt[2]]));
        }
      }
      if (pts.length >= 2) {
        result.push(pts);
      }
    }
    return result;
  }, [paths]);

  if (convertedPaths.length === 0) return null;
  const lineColor = collisionEvents > 0 ? "#ef4444" : "#10b981";

  return (
    <>
      {convertedPaths.map((pts, idx) => (
        <Line
          key={`tcp_path_${idx}`}
          points={pts}
          color={lineColor}
          lineWidth={2.5}
          transparent
          opacity={0.92}
        />
      ))}
    </>
  );
});

const WorkcellSceneContent: React.FC<{
  armsMeta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  conveyor?: WorkcellConveyorMeta | null;
  armMeshUrl?: string | null;
  playing: boolean;
  speed: number;
  minClearanceMm: number;
  showCadEdges: boolean;
  viewportTheme: ViewportTheme;
  xrayMode: boolean;
  sectionClip?: SectionClipConfig;
  measureMode: boolean;
  measurePair: MeasurePair;
  onMeasureClick: (pt: [number, number, number]) => void;
  onClearMeasure: () => void;
  seekRequest: { idx: number; nonce: number } | null;
  cameraPreset?: WorkcellCameraPreset | null;
  cameraPresetNonce?: number;
  onLiveStats?: (t: number, dMinMm: number, frameIdx: number) => void;
  obstacles?: ViewportObstacle[];
  selectedObstacleId?: string | null;
  onSelectObstacle?: (id: string | null) => void;
  onMoveObstacle?: (id: string, pos: [number, number, number]) => void;
  plannedTcpPaths?: number[][][];
  collisionEvents?: number;
}> = React.memo(({
  armsMeta,
  frames,
  conveyor,
  armMeshUrl,
  playing,
  speed,
  minClearanceMm,
  showCadEdges,
  viewportTheme,
  xrayMode,
  sectionClip,
  measureMode,
  measurePair,
  onMeasureClick,
  onClearMeasure,
  seekRequest,
  cameraPreset,
  cameraPresetNonce,
  onLiveStats,
  obstacles,
  selectedObstacleId,
  onSelectObstacle,
  onMoveObstacle,
  plannedTcpPaths,
  collisionEvents,
}) => {
  const { gl } = useThree();
  const cadGroupRef = useRef<THREE.Group>(null);
  const armsGroupRef = useRef<THREE.Group>(null);
  const orbitRef = useRef<any>(null);
  const clipPlaneRef = useRef<THREE.Plane>(new THREE.Plane(new THREE.Vector3(-1, 0, 0), 0));
  const jointsRef = useRef<number[][]>(armsMeta.map(() => [Math.PI / 2, 0.25, 1.35, 0, 1.54, 0]));
  const graspStatesRef = useRef<number[]>(armsMeta.map(() => 0));
  const workpieceRefs = useRef<(THREE.Mesh | null)[]>([]);
  const beltInstancedRef = useRef<THREE.InstancedMesh | null>(null);
  const stripeMatrixRef = useRef<THREE.Matrix4>(new THREE.Matrix4());
  const beltOffsetRef = useRef<number>(0);
  const timeRef = useRef<number>(0);
  const lastReportRef = useRef<number>(0);
  const [laserPts, setLaserPts] = useState<[[number, number, number], [number, number, number]] | null>(null);
  const [laserColor, setLaserColor] = useState<string>("#22c55e");
  const [cadTemplates, setCadTemplates] = useState<CadArmTemplates | null>(null);
  const obstacleGroupsRef = useRef<Map<string, THREE.Group>>(new Map());
  const [groupRegistryTick, setGroupRegistryTick] = useState(0);
  const isDraggingObstacleRef = useRef<boolean>(false);
  const lastDragReportRef = useRef<number>(0);

  const obstacleGeometryKey = useMemo(
    () => (obstacles ?? []).map((o) => `${o.id}:${o.kind}:${o.size.join(",")}`).join("|"),
    [obstacles]
  );

  const handleRegisterObstacleGroup = useCallback((id: string, group: THREE.Group | null) => {
    const map = obstacleGroupsRef.current;
    if (group) {
      if (map.get(id) !== group) {
        map.set(id, group);
        setGroupRegistryTick((t) => t + 1);
      }
    } else if (map.has(id)) {
      map.delete(id);
      setGroupRegistryTick((t) => t + 1);
    }
  }, []);

  const selectedObstacle = useMemo(
    () => (selectedObstacleId && obstacles ? obstacles.find((o) => o.id === selectedObstacleId) ?? null : null),
    [obstacles, selectedObstacleId]
  );

  const selectedObstacleGroup = useMemo(() => {
    if (!selectedObstacleId) return null;
    void groupRegistryTick;
    return obstacleGroupsRef.current.get(selectedObstacleId) ?? null;
  }, [selectedObstacleId, groupRegistryTick]);

  const emitClampedObstaclePos = useCallback(
    (force: boolean) => {
      if (!selectedObstacle || !selectedObstacleGroup || !onMoveObstacle) return;
      const minY = Math.max(0.01, selectedObstacle.size[2] * 0.5);
      if (selectedObstacleGroup.position.y < minY) {
        selectedObstacleGroup.position.y = minY;
      }
      const now = performance.now();
      if (!force && now - lastDragReportRef.current < 80) return;
      lastDragReportRef.current = now;
      const clampedY = Math.max(minY, selectedObstacleGroup.position.y);
      const nextPos = threeToMujocoPos(
        selectedObstacleGroup.position.x,
        clampedY,
        selectedObstacleGroup.position.z
      );
      onMoveObstacle(selectedObstacle.id, nextPos);
    },
    [selectedObstacle, selectedObstacleGroup, onMoveObstacle]
  );

  const handleTransformMouseDown = useCallback(() => {
    isDraggingObstacleRef.current = true;
    if (orbitRef.current) {
      orbitRef.current.enabled = false;
    }
  }, []);

  const handleTransformMouseUp = useCallback(() => {
    isDraggingObstacleRef.current = false;
    if (orbitRef.current) {
      orbitRef.current.enabled = true;
    }
    emitClampedObstaclePos(true);
  }, [emitClampedObstaclePos]);

  const handleTransformObjectChange = useCallback(() => {
    emitClampedObstaclePos(false);
  }, [emitClampedObstaclePos]);

  // Safety cleanup: always restore OrbitControls if selection clears or unmounts mid-drag
  useEffect(() => {
    return () => {
      if (isDraggingObstacleRef.current) {
        isDraggingObstacleRef.current = false;
        if (orbitRef.current) {
          orbitRef.current.enabled = true;
        }
      }
    };
  }, [selectedObstacleId]);

  const handleFloorClick = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      if (measureMode || isDraggingObstacleRef.current) return;
      if (e.delta > 4) return;
      onSelectObstacle?.(null);
    },
    [measureMode, onSelectObstacle]
  );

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
  }, [showCadEdges, cadTemplates, armsMeta, conveyor, obstacleGeometryKey]);

  // X-Ray translucent inspection mode on arm meshes with clean material restoration
  useEffect(() => {
    const group = armsGroupRef.current;
    if (!group) return;

    const applyXray = (enable: boolean) => {
      group.traverse((obj) => {
        if (!(obj instanceof THREE.Mesh) || obj.userData?.skipCadEdges) return;
        forEachMaterial(obj, (mat) => {
          if (enable) {
            if (!origXrayMaterialProps.has(mat)) {
              origXrayMaterialProps.set(mat, {
                transparent: mat.transparent,
                opacity: mat.opacity,
                depthWrite: mat.depthWrite,
              });
            }
            mat.transparent = true;
            mat.opacity = 0.35;
            mat.depthWrite = false;
            mat.needsUpdate = true;
          } else {
            const orig = origXrayMaterialProps.get(mat);
            if (orig) {
              mat.transparent = orig.transparent;
              mat.opacity = orig.opacity;
              mat.depthWrite = orig.depthWrite;
              mat.needsUpdate = true;
            }
          }
        });
      });
    };

    applyXray(xrayMode);
    return () => {
      if (xrayMode) {
        applyXray(false);
      }
    };
  }, [xrayMode, cadTemplates, armsMeta]);

  // Update shared section clipping plane geometry in-place (zero material re-traversal during drag)
  useEffect(() => {
    const plane = clipPlaneRef.current;
    const axis = sectionClip?.axis ?? "x";
    const pos = sectionClip?.position ?? 0;
    if (axis === "x") {
      plane.normal.set(-1, 0, 0);
    } else if (axis === "y") {
      plane.normal.set(0, -1, 0);
    } else {
      plane.normal.set(0, 0, -1);
    }
    plane.constant = pos;
  }, [sectionClip?.axis, sectionClip?.position]);

  // Attach/detach shared section clipping plane across all arm & conveyor materials
  useEffect(() => {
    const group = cadGroupRef.current;
    if (!group) return;
    const enabled = Boolean(sectionClip?.enabled);
    gl.localClippingEnabled = enabled;
    const planes = enabled ? [clipPlaneRef.current] : null;

    group.traverse((obj) => {
      forEachMaterial(obj, (mat) => {
        mat.clippingPlanes = planes;
        mat.clipShadows = enabled;
        mat.needsUpdate = true;
      });
    });

    return () => {
      if (enabled) {
        group.traverse((obj) => {
          forEachMaterial(obj, (mat) => {
            mat.clippingPlanes = null;
            mat.clipShadows = false;
            mat.needsUpdate = true;
          });
        });
        gl.localClippingEnabled = false;
      }
    };
  }, [sectionClip?.enabled, cadTemplates, armsMeta, conveyor, obstacleGeometryKey, gl]);

  const duration = useMemo(() => {
    if (!frames.length) return 1.0;
    return Math.max(0.2, frames[frames.length - 1].t);
  }, [frames]);

  const applyFrameState = useCallback(
    (idx: number, forceReport: boolean) => {
      const f = frames[idx];
      if (!f) return;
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

      const now = performance.now();
      if (forceReport || now - lastReportRef.current > 100) {
        lastReportRef.current = now;
        onLiveStats?.(f.t, f.d_min_mm, idx);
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
    },
    [frames, armsMeta, minClearanceMm, onLiveStats]
  );

  // Sync external/scrubber seek requests immediately (even while paused)
  useEffect(() => {
    if (!seekRequest || !frames.length) return;
    const clampedIdx = Math.min(frames.length - 1, Math.max(0, seekRequest.idx));
    timeRef.current = frames.length > 1 ? (clampedIdx / (frames.length - 1)) * duration : 0;
    applyFrameState(clampedIdx, true);
  }, [seekRequest, frames, duration, applyFrameState]);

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

  const updateBeltStripeMatrices = useCallback(() => {
    const inst = beltInstancedRef.current;
    if (!inst) return;
    const halfBelt = convGeom.beltLen * 0.5;
    const mat = stripeMatrixRef.current;
    const sy = convGeom.convH + 0.0048;
    const sz = -convGeom.convY;
    for (let s = 0; s < convGeom.stripeCount; s++) {
      const localX = -halfBelt + ((s * convGeom.stripePitch + beltOffsetRef.current) % convGeom.beltLen);
      mat.makeTranslation(convGeom.convX + localX, sy, sz);
      inst.setMatrixAt(s, mat);
    }
    inst.instanceMatrix.needsUpdate = true;
  }, [convGeom]);

  useEffect(() => {
    updateBeltStripeMatrices();
  }, [updateBeltStripeMatrices]);

  useFrame((_, delta) => {
    // Animate instanced conveyor belt roller stripes when playing (1 GPU draw call)
    if (playing) {
      beltOffsetRef.current = (beltOffsetRef.current + delta * speed * convGeom.beltSpeed) % convGeom.stripePitch;
      updateBeltStripeMatrices();
    }

    if (!frames.length) return;
    if (playing) {
      timeRef.current = (timeRef.current + delta * speed) % duration;
    }
    const t = timeRef.current;
    const idx = Math.min(frames.length - 1, Math.max(0, Math.floor((t / duration) * (frames.length - 1))));
    applyFrameState(idx, false);
  });

  const handleCadClick = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      if (!measureMode) return;
      if (e.object?.userData?.skipMeasure) return;
      e.stopPropagation();
      onMeasureClick([e.point.x, e.point.y, e.point.z]);
    },
    [measureMode, onMeasureClick]
  );

  const gridExtent = Math.ceil(8 * convGeom.cellScale);
  const gridCell = convGeom.cellScale > 1.8 ? 0.5 : 0.25;
  const gridSection = convGeom.cellScale > 1.8 ? 2.0 : 1.0;
  const targetY = Math.max(0.32, convGeom.convH);
  const targetZ = -convGeom.convY * 0.45;
  const stripeWidth = Math.max(0.012, convGeom.stripePitch * 0.14);

  return (
    <>
      <CameraAutoFrame
        cellScale={convGeom.cellScale}
        targetY={targetY}
        targetZ={targetZ}
        cameraPreset={cameraPreset}
        cameraPresetNonce={cameraPresetNonce}
        orbitRef={orbitRef}
      />

      <StudioSceneRig
        theme={viewportTheme}
        floorY={0}
        gridSize={gridExtent}
        gridCellSize={gridCell}
        gridSectionSize={gridSection}
        gridFadeDistance={7.5 * convGeom.cellScale}
        lightScale={convGeom.cellScale}
        shadowScale={6 * convGeom.cellScale}
        showGrid={true}
        showViewcube={true}
      />

      {/* Invisible floor click catcher to deselect obstacles when clicking empty floor */}
      <mesh
        position={[0, -0.002, 0]}
        rotation={[-Math.PI / 2, 0, 0]}
        onClick={handleFloorClick}
        userData={{ skipCadEdges: true, skipMeasure: true }}
      >
        <planeGeometry args={[gridExtent * 2, gridExtent * 2]} />
        <meshBasicMaterial transparent opacity={0} depthWrite={false} />
      </mesh>

      <group ref={cadGroupRef} onClick={handleCadClick}>
      {/* Shared Industrial Conveyor Belt (exact MJCF position & dimensions) */}
      <mesh position={[convGeom.convX, convGeom.convZ, -convGeom.convY]} receiveShadow castShadow>
        <boxGeometry args={[convGeom.hx * 2, convGeom.hz * 2, convGeom.hy * 2]} />
        <meshStandardMaterial color="#0f172a" metalness={0.5} roughness={0.55} />
      </mesh>
      <mesh position={[convGeom.convX, convGeom.convH + 0.002, -convGeom.convY]} receiveShadow>
        <boxGeometry args={[Math.max(0.2, convGeom.hx * 2 - 0.04), 0.004, Math.max(0.1, convGeom.hy * 2 - 0.04)]} />
        <meshStandardMaterial color="#1e293b" roughness={0.85} />
      </mesh>

      {/* Animated Conveyor Belt Roller / Chevron Stripes (1 instanced draw call) */}
      <instancedMesh
        key={`belt_stripes_${convGeom.stripeCount}`}
        ref={beltInstancedRef}
        args={[undefined, undefined, convGeom.stripeCount]}
        castShadow={false}
        receiveShadow={false}
        frustumCulled={false}
        userData={{ skipCadEdges: true, skipMeasure: true }}
      >
        <boxGeometry args={[stripeWidth, 0.0018, Math.max(0.08, convGeom.hy * 2 - 0.08)]} />
        <meshStandardMaterial color="#334155" metalness={0.35} roughness={0.65} />
      </instancedMesh>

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
      <group ref={armsGroupRef}>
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

      {/* Industrial 3D Obstacles (Pillars, Safety Fences, Pallets, Crates) */}
      {obstacles && obstacles.length > 0 && (
        <group>
          {obstacles.map((obs) => (
            <IndustrialObstacleMesh
              key={obs.id}
              obstacle={obs}
              selected={obs.id === selectedObstacleId}
              measureMode={measureMode}
              isDraggingRef={isDraggingObstacleRef}
              onSelect={onSelectObstacle}
              onRegisterGroup={handleRegisterObstacleGroup}
            />
          ))}
        </group>
      )}
      </group>

      {/* Interactive 3D TransformControls Gizmo for Selected Obstacle */}
      {selectedObstacle && selectedObstacleGroup && !measureMode && (
        <TransformControls
          object={selectedObstacleGroup}
          mode="translate"
          size={0.75}
          onMouseDown={handleTransformMouseDown}
          onMouseUp={handleTransformMouseUp}
          onObjectChange={handleTransformObjectChange}
        />
      )}

      {/* 3D Planned TCP Detour Curves (RRT* / Collision-Free Trajectories) */}
      <PlannedTcpPathLines paths={plannedTcpPaths} collisionEvents={collisionEvents} />

      {/* Dynamic Inter-Arm Minimum Clearance Laser */}
      {laserPts && <Line points={laserPts} color={laserColor} lineWidth={2.5} dashed dashSize={0.03 * convGeom.cellScale} gapSize={0.02 * convGeom.cellScale} />}

      {/* Interactive 3D Distance Measurement Overlay */}
      <MeasureOverlay
        pair={measurePair}
        unitScaleToMm={1000}
        theme={viewportTheme}
        onClear={onClearMeasure}
      />

      <OrbitControls
        ref={orbitRef}
        makeDefault
        target={[0, targetY, targetZ]}
        minDistance={0.5 * convGeom.cellScale}
        maxDistance={8.0 * convGeom.cellScale}
      />
    </>
  );
});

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
  viewportTheme?: ViewportTheme;
  xrayMode?: boolean;
  sectionClip?: SectionClipConfig;
  measureMode?: boolean;
  onFrameIdxChange?: (idx: number) => void;
  seekFrameIdx?: number | null;
  onTogglePlay?: () => void;
  onSpeedChange?: (speed: number) => void;
  cameraPreset?: WorkcellCameraPreset | null;
  cameraPresetNonce?: number;
  obstacles?: ViewportObstacle[];
  selectedObstacleId?: string | null;
  onSelectObstacle?: (id: string | null) => void;
  onMoveObstacle?: (id: string, pos: [number, number, number]) => void;
  plannedTcpPaths?: number[][][];
  collisionEvents?: number;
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
  viewportTheme = "solidworks",
  xrayMode = false,
  sectionClip,
  measureMode = false,
  onFrameIdxChange,
  seekFrameIdx = null,
  onTogglePlay,
  onSpeedChange,
  cameraPreset = null,
  cameraPresetNonce = 0,
  obstacles,
  selectedObstacleId = null,
  onSelectObstacle,
  onMoveObstacle,
  plannedTcpPaths,
  collisionEvents = 0,
}) => {
  const [liveT, setLiveT] = useState(0);
  const [liveD, setLiveD] = useState(0);
  const [currentFrameIdx, setCurrentFrameIdx] = useState(0);
  const [measurePair, setMeasurePair] = useState<MeasurePair>({ p1: null, p2: null });
  const [seekRequest, setSeekRequest] = useState<{ idx: number; nonce: number } | null>(null);
  const seekNonceRef = useRef(0);

  // Local fallback controls if parent hasn't wired onTogglePlay / onSpeedChange yet
  const [localPlaying, setLocalPlaying] = useState<boolean>(playing);
  const [localSpeed, setLocalSpeed] = useState<number>(speed);

  useEffect(() => {
    setLocalPlaying(playing);
  }, [playing]);

  useEffect(() => {
    setLocalSpeed(speed);
  }, [speed]);

  const effectivePlaying = onTogglePlay ? playing : localPlaying;
  const effectiveSpeed = onSpeedChange ? speed : localSpeed;

  useEffect(() => {
    if (seekFrameIdx === null || seekFrameIdx === undefined) return;
    seekNonceRef.current += 1;
    setSeekRequest({ idx: seekFrameIdx, nonce: seekNonceRef.current });
  }, [seekFrameIdx]);

  // Escape key clears active 3D measurement
  useEffect(() => {
    if (!measureMode && !measurePair.p1 && !measurePair.p2) return;
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === "Escape") {
        setMeasurePair({ p1: null, p2: null });
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [measureMode, measurePair.p1, measurePair.p2]);

  const handleMeasureClick = useCallback((pt: [number, number, number]) => {
    setMeasurePair((prev) => {
      if (!prev.p1 || (prev.p1 && prev.p2)) {
        return { p1: pt, p2: null };
      }
      return { p1: prev.p1, p2: pt };
    });
  }, []);

  const handleClearMeasure = useCallback(() => {
    setMeasurePair({ p1: null, p2: null });
  }, []);

  const handleSeekFrame = useCallback(
    (idx: number) => {
      seekNonceRef.current += 1;
      setSeekRequest({ idx, nonce: seekNonceRef.current });
      setCurrentFrameIdx(idx);
      onFrameIdxChange?.(idx);
    },
    [onFrameIdxChange]
  );

  const handleTogglePlay = useCallback(() => {
    if (onTogglePlay) {
      onTogglePlay();
    } else {
      setLocalPlaying((p) => !p);
    }
  }, [onTogglePlay]);

  const handleSpeedChange = useCallback(
    (nextSpeed: number) => {
      if (onSpeedChange) {
        onSpeedChange(nextSpeed);
      } else {
        setLocalSpeed(nextSpeed);
      }
    },
    [onSpeedChange]
  );

  const handleLiveStats = useCallback(
    (t: number, d: number, idx: number) => {
      setLiveT(t);
      setLiveD(d);
      setCurrentFrameIdx(idx);
      onFrameIdxChange?.(idx);
    },
    [onFrameIdxChange]
  );

  const totalTimeS = frames.length > 0 ? Math.max(0.2, frames[frames.length - 1].t) : 0;
  const bgHex = VIEWPORT_THEME_BG[viewportTheme];

  return (
    <div style={{ position: "relative", width: "100%", height: "100%", background: bgHex }}>
      <div className="vp-hud" style={{ zIndex: 10 }}>
        <strong>{title}</strong>
        <small>
          {subtitle}
          {frames.length > 0 ? ` · t=${liveT.toFixed(2)}s · d_min=${liveD.toFixed(1)} mm` : ""}
        </small>
      </div>

      {measureMode && (
        <div
          style={{
            position: "absolute",
            top: 12,
            left: "50%",
            transform: "translateX(-50%)",
            zIndex: 15,
            padding: "5px 12px",
            borderRadius: 999,
            background: "rgba(15, 23, 42, 0.88)",
            color: "#38bdf8",
            border: "1px solid rgba(56, 189, 248, 0.55)",
            fontSize: 11,
            fontWeight: 600,
            pointerEvents: "none",
            whiteSpace: "nowrap",
            boxShadow: "0 4px 12px rgba(0, 0, 0, 0.25)",
          }}
        >
          Clic en 2 puntos para medir (Esc limpia)
        </div>
      )}

      <Canvas
        shadows
        dpr={[1, 1.5]}
        camera={{ position: [1.65, 1.35, 1.85], fov: 42 }}
        onPointerMissed={() => {
          if (!measureMode) {
            onSelectObstacle?.(null);
          }
        }}
      >
        <WorkcellSceneContent
          armsMeta={armsMeta}
          frames={frames}
          conveyor={conveyor}
          armMeshUrl={armMeshUrl}
          playing={effectivePlaying}
          speed={effectiveSpeed}
          minClearanceMm={minClearanceMm}
          showCadEdges={showCadEdges}
          viewportTheme={viewportTheme}
          xrayMode={xrayMode}
          sectionClip={sectionClip}
          measureMode={measureMode}
          measurePair={measurePair}
          onMeasureClick={handleMeasureClick}
          onClearMeasure={handleClearMeasure}
          seekRequest={seekRequest}
          cameraPreset={cameraPreset}
          cameraPresetNonce={cameraPresetNonce}
          onLiveStats={handleLiveStats}
          obstacles={obstacles}
          selectedObstacleId={selectedObstacleId}
          onSelectObstacle={onSelectObstacle}
          onMoveObstacle={onMoveObstacle}
          plannedTcpPaths={plannedTcpPaths}
          collisionEvents={collisionEvents}
        />
      </Canvas>

      {frames.length > 1 && (
        <ViewportTimelineBar
          framesCount={frames.length}
          currentFrameIdx={currentFrameIdx}
          currentTimeS={liveT}
          totalTimeS={totalTimeS}
          playing={effectivePlaying}
          speed={effectiveSpeed}
          dMinMm={liveD}
          minClearanceMm={minClearanceMm}
          onTogglePlay={handleTogglePlay}
          onSeekFrame={handleSeekFrame}
          onSpeedChange={handleSpeedChange}
          theme={viewportTheme}
        />
      )}
    </div>
  );
};
