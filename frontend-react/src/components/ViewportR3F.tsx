import React, { useEffect, useMemo, useRef, useState } from "react";
import { Canvas, useThree } from "@react-three/fiber";
import { OrbitControls } from "@react-three/drei";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { FamilyId, KinematicsType } from "../types";
import { countSceneTriangles, createCadPhysicalMaterial } from "../utils/cadMaterials";
import {
  MeasureOverlay,
  StudioSceneRig,
  VIEWPORT_THEME_BG,
  type MeasurePair,
  type SectionClipConfig,
  type ViewportTheme,
} from "./StudioSceneRig";

export type StudioTheme = "dark_studio" | "light_keyshot" | "blueprint";
export type SectionAxis = "off" | "x" | "y" | "z";

interface XrayOriginalMaterialState {
  opacity: number;
  transparent: boolean;
  depthWrite: boolean;
}

const XRAY_ORIGINAL_MATERIAL_STATE = new WeakMap<THREE.Material, XrayOriginalMaterialState>();

const MAX_EDGE_TRIANGLES = 90_000;
const CAD_EDGE_THRESHOLD_DEG = 28;

const SEMANTIC_PART_KEYS = [
  "base_pedestal",
  "shoulder_mount",
  "shoulder_gear",
  "upper_arm_link",
  "elbow_gear",
  "forearm_link",
  "wrist_tube",
  "tcp_flange",
  "motor_j1_shoulder",
  "motor_j2_elbow",
  "motor_j3_wrist",
  "bearing_j1",
  "bearing_j2",
  "bearing_j3",
  "fasteners_kit",
  "controller_box",
  "horn_25t_j1",
  "horn_25t_j2",
  "horn_25t_j3",
  "clevis_shoulder",
  "clevis_elbow",
  "gripper_assembly",
  "gripper_base",
  "gripper_finger_left",
  "gripper_finger_right",
  "cycloidal_j1",
  "cycloidal_j2",
  "planetary_j1",
  "planetary_j2",
  "belt_scara",
  "linear_rail_z",
  "z_carriage",
  "scara_arm_1",
  "scara_arm_2",
  "z_quill",
  "upper_arm_roll_j3",
  "wrist_j4_roll",
  "wrist_j5_pitch",
  "wrist_j6_flange",
  "homing_sensor_j1",
  "gantry_frame_2020",
  "gantry_y_bridge",
  "gantry_x_carriage",
  "gantry_z_head",
  "vacuum_nozzle",
  "motor_x",
  "motor_y",
  "motor_z",
  "delta_top_frame",
  "delta_motor_1",
  "delta_motor_2",
  "delta_motor_3",
  "delta_bicep_1",
  "delta_bicep_2",
  "delta_bicep_3",
  "delta_forearms_1",
  "delta_forearms_2",
  "delta_forearms_3",
  "delta_platform",
  "delta_z_shaft",
  "continuum_actuator_base",
  "continuum_backbone",
  "continuum_spacer_disks",
  "continuum_tendons",
  "micro_forceps",
  "bevel_wrist_diff",
  "parallelogram_rod",
  "capstan_drum_j1",
  "capstan_drum_j2",
  "tendon_cables",
  "bimanual_torso",
  "stewart_base",
  "stewart_platform",
  "stewart_leg_1",
  "stewart_leg_2",
  "stewart_leg_3",
  "stewart_leg_4",
  "stewart_leg_5",
  "stewart_leg_6",
  "bellows_chamber_1",
  "bellows_chamber_2",
  "bellows_chamber_3",
  "bellows_end_cap",
  "pneumatic_manifold",
  "torque_sensor_j1",
  "torque_sensor_j2",
  "torque_sensor_j3",
  "em_brake_j1",
  "em_brake_j2",
  "em_brake_j3",
  "iso9409_flange",
] as const;

const FALLBACK_EXPLODE_VECTORS: Record<string, [number, number, number]> = {
  base_pedestal: [0, 0, -45],
  controller_box: [-75, 0, -25],
  shoulder_mount: [0, -35, 0],
  clevis_shoulder: [0, 0, 20],
  shoulder_gear: [0, -60, 15],
  cycloidal_j1: [0, -65, 18],
  planetary_j1: [0, -62, 16],
  motor_j1_shoulder: [0, -90, 10],
  bearing_j1: [0, -45, 25],
  horn_25t_j1: [0, -72, 15],
  homing_sensor_j1: [-35, -35, 10],
  upper_arm_link: [35, 0, 35],
  upper_arm_roll_j3: [48, 0, 42],
  clevis_elbow: [55, 0, 48],
  elbow_gear: [55, 45, 50],
  cycloidal_j2: [55, 55, 52],
  planetary_j2: [55, 52, 50],
  motor_j2_elbow: [55, 80, 50],
  bearing_j2: [55, 30, 50],
  horn_25t_j2: [55, 62, 50],
  forearm_link: [90, 0, 65],
  wrist_tube: [130, 0, 80],
  wrist_j4_roll: [122, 0, 76],
  wrist_j5_pitch: [142, 0, 84],
  wrist_j6_flange: [160, 0, 92],
  motor_j3_wrist: [130, 65, 80],
  bearing_j3: [130, 30, 80],
  horn_25t_j3: [130, 48, 80],
  tcp_flange: [165, 0, 95],
  gripper_assembly: [185, 0, 100],
  gripper_base: [175, 0, 95],
  gripper_finger_left: [195, -24, 100],
  gripper_finger_right: [195, 24, 100],
  linear_rail_z: [0, -45, 20],
  z_carriage: [25, 0, 35],
  scara_arm_1: [55, 0, 45],
  belt_scara: [75, 0, 62],
  scara_arm_2: [110, 0, 55],
  z_quill: [145, 0, -25],
  fasteners_kit: [0, 75, 15],
  gantry_frame_2020: [0, 0, -30],
  gantry_y_bridge: [0, 0, 35],
  gantry_x_carriage: [0, -35, 55],
  gantry_z_head: [0, -55, 70],
  vacuum_nozzle: [0, 0, -55],
  motor_x: [-60, 0, 40],
  motor_y: [0, 65, 15],
  motor_z: [0, -55, 110],
  delta_top_frame: [0, 0, 55],
  delta_motor_1: [55, 0, 65],
  delta_motor_2: [-28, 48, 65],
  delta_motor_3: [-28, -48, 65],
  delta_bicep_1: [70, 0, 20],
  delta_bicep_2: [-35, 60, 20],
  delta_bicep_3: [-35, -60, 20],
  delta_forearms_1: [85, 0, -20],
  delta_forearms_2: [-42, 72, -20],
  delta_forearms_3: [-42, -72, -20],
  delta_platform: [0, 0, -65],
  delta_z_shaft: [0, 0, -35],
  continuum_actuator_base: [0, 0, -45],
  continuum_backbone: [0, 0, 15],
  continuum_spacer_disks: [0, 35, 35],
  continuum_tendons: [0, -35, 35],
  micro_forceps: [0, 0, 75],
  bevel_wrist_diff: [152, 0, 88],
  parallelogram_rod: [42, -38, 45],
  capstan_drum_j1: [0, -58, 12],
  capstan_drum_j2: [50, -52, 46],
  tendon_cables: [40, -65, 36],
  bimanual_torso: [0, 0, -45],
  stewart_base: [0, 0, -45],
  stewart_platform: [0, 0, 75],
  stewart_leg_1: [45, 25, 15],
  stewart_leg_2: [45, -25, 15],
  stewart_leg_3: [0, 50, 15],
  stewart_leg_4: [-45, 25, 15],
  stewart_leg_5: [-45, -25, 15],
  stewart_leg_6: [0, -50, 15],
  bellows_chamber_1: [35, 0, 20],
  bellows_chamber_2: [-18, 30, 20],
  bellows_chamber_3: [-18, -30, 20],
  bellows_end_cap: [0, 0, 70],
  pneumatic_manifold: [0, 0, -45],
  torque_sensor_j1: [0, -76, 14],
  torque_sensor_j2: [55, 68, 52],
  torque_sensor_j3: [130, 56, 82],
  em_brake_j1: [0, -104, 12],
  em_brake_j2: [55, 96, 50],
  em_brake_j3: [130, 82, 80],
  iso9409_flange: [175, 0, 98],
};

const PART_LABELS_ES: Record<string, string> = {
  base_pedestal: "Pedestal Base",
  shoulder_mount: "Montura Hombro",
  clevis_shoulder: "Horquilla Hombro",
  clevis_elbow: "Horquilla Codo",
  shoulder_gear: "Transmisión Hombro",
  cycloidal_j1: "Reductor Cicloidal J1",
  cycloidal_j2: "Reductor Cicloidal J2",
  planetary_j1: "Reductor Planetario J1",
  planetary_j2: "Reductor Planetario J2",
  upper_arm_link: "Brazo Superior",
  upper_arm_roll_j3: "Eje Redundante Roll J3 (7-DOF)",
  elbow_gear: "Transmisión Codo",
  forearm_link: "Antebrazo",
  wrist_tube: "Muñeca",
  wrist_j4_roll: "Muñeca J4 Roll",
  wrist_j5_pitch: "Muñeca J5 Pitch",
  wrist_j6_flange: "Muñeca J6 Brida",
  tcp_flange: "Brida TCP",
  motor_j1_shoulder: "Motor J1 Hombro",
  motor_j2_elbow: "Motor J2 Codo",
  motor_j3_wrist: "Motor J3 Muñeca",
  bearing_j1: "Rodamiento J1",
  bearing_j2: "Rodamiento J2",
  bearing_j3: "Rodamiento J3",
  fasteners_kit: "Kit Tornillería ISO 4762",
  controller_box: "Caja Controlador STM32 / CAN-FD",
  horn_25t_j1: "Horn Aluminio 25T J1",
  horn_25t_j2: "Horn Aluminio 25T J2",
  horn_25t_j3: "Horn Aluminio 25T J3",
  gripper_assembly: "Pinza / Garra Robótica",
  gripper_base: "Base de Pinza",
  gripper_finger_left: "Dedo Pinza Izq.",
  gripper_finger_right: "Dedo Pinza Der.",
  linear_rail_z: "Guía Lineal Prismática Z (MGN12)",
  z_carriage: "Carro Vertical Z",
  scara_arm_1: "Brazo SCARA 1 (Horizontal)",
  belt_scara: "Correa Cerrada GT2 SCARA",
  scara_arm_2: "Antebrazo SCARA 2",
  z_quill: "Husillo / Quill Z",
  homing_sensor_j1: "Sensor Inductivo Homing J1",
  gantry_frame_2020: "Estructura Pórtico Aluminio 2020",
  gantry_y_bridge: "Puente Móvil Y",
  gantry_x_carriage: "Carro Lineal X",
  gantry_z_head: "Cabezal Vertical Z",
  vacuum_nozzle: "Boquilla de Vacío (EOAT)",
  motor_x: "Motor Eje X",
  motor_y: "Motor Eje Y",
  motor_z: "Motor Eje Z",
  delta_top_frame: "Chasis Superior Delta",
  delta_motor_1: "Motor Delta 1",
  delta_motor_2: "Motor Delta 2",
  delta_motor_3: "Motor Delta 3",
  delta_bicep_1: "Brazo Superior Delta 1",
  delta_bicep_2: "Brazo Superior Delta 2",
  delta_bicep_3: "Brazo Superior Delta 3",
  delta_forearms_1: "Varillas Carbono Delta 1",
  delta_forearms_2: "Varillas Carbono Delta 2",
  delta_forearms_3: "Varillas Carbono Delta 3",
  delta_platform: "Plataforma Móvil Delta",
  delta_z_shaft: "Eje Cardán Telescópico Z",
  continuum_actuator_base: "Base de Actuación Tendones",
  continuum_backbone: "Espina Flexible Nitinol (PCC)",
  continuum_spacer_disks: "Discos Espaciadores PEEK",
  continuum_tendons: "Micro-Tendones (120°)",
  micro_forceps: "Micro-Fórceps Quirúrgico",
  bevel_wrist_diff: "Muñeca Diferencial Cónica (Bevel)",
  parallelogram_rod: "Varilla Paralelogramo 4-Barras",
  capstan_drum_j1: "Tambor Capstan J1",
  capstan_drum_j2: "Tambor Capstan J2",
  tendon_cables: "Cables Tensores Capstan",
  bimanual_torso: "Torso Dual-Arm Bimanual",
  stewart_base: "Base Hexápodo Stewart",
  stewart_platform: "Plataforma Móvil 6-DOF Stewart",
  stewart_leg_1: "Actuador Lineal Stewart 1",
  stewart_leg_2: "Actuador Lineal Stewart 2",
  stewart_leg_3: "Actuador Lineal Stewart 3",
  stewart_leg_4: "Actuador Lineal Stewart 4",
  stewart_leg_5: "Actuador Lineal Stewart 5",
  stewart_leg_6: "Actuador Lineal Stewart 6",
  bellows_chamber_1: "Fuelle Neumático TPU 1",
  bellows_chamber_2: "Fuelle Neumático TPU 2",
  bellows_chamber_3: "Fuelle Neumático TPU 3",
  bellows_end_cap: "Tapa Efectora Fuelle",
  pneumatic_manifold: "Colector Neumático / Electroválvulas",
  torque_sensor_j1: "Sensor de Par J1 (Galgas 16-bit)",
  torque_sensor_j2: "Sensor de Par J2 (Galgas 16-bit)",
  torque_sensor_j3: "Sensor de Par J3 (Galgas 16-bit)",
  em_brake_j1: "Freno Electromagnético 24V J1",
  em_brake_j2: "Freno Electromagnético 24V J2",
  em_brake_j3: "Freno Electromagnético 24V J3",
  iso9409_flange: "Brida Industrial ISO 9409-1-50-4-M6",
};

function resolveSemanticKey(obj: THREE.Object3D | null): string | null {
  let cur: THREE.Object3D | null = obj;
  for (let depth = 0; depth < 4 && cur; depth++) {
    const lower = (cur.name || "").toLowerCase();
    for (const key of SEMANTIC_PART_KEYS) {
      if (lower === key || lower.includes(key)) return key;
    }
    if (lower.startsWith("joint_hw")) return cur.name;
    cur = cur.parent;
  }
  return obj?.name || null;
}

export interface ViewportR3FProps {
  glbUrl: string | null;
  secondaryGlbUrl?: string | null;
  ghostGlbUrl?: string | null;
  isFeaMesh?: boolean;
  wireframe: boolean;
  showCadEdges?: boolean;
  onShowCadEdgesChange?: (show: boolean) => void;
  autoRotate: boolean;
  showLoads: boolean;
  meshOpacity: number;
  family: FamilyId;
  materialId?: string;
  loadDirection: "y_inplane" | "z_outofplane";
  armAngles?: {
    baseYaw?: number;
    shoulder: number;
    elbow: number;
    wrist: number;
    gripperOpenPct?: number;
    kinematicsType?: KinematicsType;
    zAxisMm?: number;
  };
  armReachMm?: number;
  armBaseHeightMm?: number;
  selectedArmNode?: string | null;
  onSelectArmNode?: (nodeName: string) => void;
  explodeVectors?: Record<string, number[]> | null;
  explodeFactor?: number;
  onExplodeFactorChange?: (factor: number) => void;
  hoveredArmPart?: string | null;
  onHoverArmPart?: (partName: string | null) => void;
  ikTargetMm?: { x: number; y: number; z: number; reachable?: boolean } | null;
  studioTheme?: StudioTheme;
  onStudioThemeChange?: (theme: StudioTheme) => void;
  onFitCamera?: () => void;
  cameraPreset: { view: "iso" | "top" | "front" | "side"; nonce: number };
  viewportTheme?: ViewportTheme;
  xrayMode?: boolean;
  sectionClip?: SectionClipConfig;
  measureMode?: boolean;
  explodePct?: number;
}

function ClippingSync({ enabled }: { enabled: boolean }) {
  const { gl } = useThree();
  useEffect(() => {
    gl.localClippingEnabled = enabled;
  }, [gl, enabled]);
  return null;
}

function disposeCadEdges(root: THREE.Object3D) {
  root.traverse((obj: any) => {
    if (!obj.isMesh || !obj.userData?.cadEdges) return;
    const edgeLines = obj.userData.cadEdges as THREE.LineSegments;
    obj.remove(edgeLines);
    edgeLines.geometry?.dispose?.();
    if (Array.isArray(edgeLines.material)) {
      edgeLines.material.forEach((m) => m.dispose());
    } else {
      edgeLines.material?.dispose?.();
    }
    delete obj.userData.cadEdges;
  });
}

function LoadedModel({
  url,
  family,
  materialId,
  isFeaMesh,
  wireframe,
  xrayMode,
  showEdges,
  viewportTheme,
  clipPlane,
  meshOpacity,
  armAngles,
  selectedArmNode,
  hoveredArmPart,
  explodeVectors,
  explodeFactor,
  explodePct,
  measureMode,
  onMeasurePoint,
  onSelectArmNode,
  onHoverArmPart,
  onBounds,
  onModelMeta,
}: {
  url: string;
  family: FamilyId;
  materialId?: string;
  isFeaMesh?: boolean;
  wireframe: boolean;
  xrayMode: boolean;
  showEdges: boolean;
  viewportTheme: ViewportTheme;
  clipPlane: THREE.Plane | null;
  meshOpacity: number;
  armAngles?: {
    baseYaw?: number;
    shoulder: number;
    elbow: number;
    wrist: number;
    gripperOpenPct?: number;
    kinematicsType?: KinematicsType;
    zAxisMm?: number;
  };
  selectedArmNode?: string | null;
  hoveredArmPart?: string | null;
  explodeVectors?: Record<string, number[]> | null;
  explodeFactor: number;
  explodePct?: number;
  measureMode?: boolean;
  onMeasurePoint?: (pt: THREE.Vector3) => void;
  onSelectArmNode?: (name: string) => void;
  onHoverArmPart?: (name: string | null) => void;
  onBounds?: (box: THREE.Box3) => void;
  onModelMeta?: (meta: { triangles: number; hasVertexColors: boolean }) => void;
}) {
  const [sceneObj, setSceneObj] = useState<THREE.Group | null>(null);
  const metaRef = useRef<{ triangles: number; hasVertexColors: boolean }>({
    triangles: 0,
    hasVertexColors: false,
  });

  useEffect(() => {
    let cancelled = false;
    let loadedWrapper: THREE.Group | null = null;
    const loader = new GLTFLoader();
    loader.load(
      url,
      (gltf) => {
        if (cancelled) return;
        const root = gltf.scene;

        // In arm mode, group all mobile nodes under a vertical-axis turret pivot so J0 Base Yaw
        // rotates the entire arm at 60 FPS while base_pedestal & controller_box remain fixed.
        if (family === "arm") {
          const turretPivot = new THREE.Group();
          turretPivot.name = "__turret_yaw_pivot";
          const children = [...root.children];
          for (const child of children) {
            const lower = (child.name || "").toLowerCase();
            const isStaticBase =
              lower.includes("base_pedestal") ||
              lower.includes("controller_box") ||
              lower.includes("gantry_") ||
              lower.includes("delta_") ||
              lower.includes("continuum_") ||
              lower.includes("stewart_") ||
              lower.includes("bimanual_") ||
              lower.includes("bellows_") ||
              lower.includes("pneumatic_");
            if (!isStaticBase) {
              turretPivot.add(child);
            }
          }
          if (turretPivot.children.length > 0) {
            root.add(turretPivot);
          }
        }

        root.rotation.x = -Math.PI / 2;
        root.updateMatrixWorld(true);

        const box = new THREE.Box3().setFromObject(root);
        const center = new THREE.Vector3();
        box.getCenter(center);
        root.position.x -= center.x;
        root.position.z -= center.z;
        root.position.y -= box.min.y;
        root.updateMatrixWorld(true);

        let hasVertexColors = false;
        root.traverse((obj: any) => {
          if (obj !== root && obj.name) {
            obj.userData.basePosition = obj.position.clone();
          }
          if (!obj.isMesh) return;
          if (obj.geometry && !obj.geometry.attributes?.normal) {
            obj.geometry.computeVertexNormals();
          }
          if (isFeaMesh || obj.geometry?.attributes?.color) {
            hasVertexColors = true;
            obj.geometry?.computeVertexNormals?.();
            obj.material = new THREE.MeshBasicMaterial({
              color: 0xffffff,
              vertexColors: true,
              side: THREE.DoubleSide,
            });
          } else {
            // Apply calibrated industrial CAD physical material by semantic node role
            obj.material = createCadPhysicalMaterial(obj as THREE.Mesh, family, materialId);
          }
          obj.castShadow = true;
          obj.receiveShadow = true;
        });

        const triangles = countSceneTriangles(root);
        metaRef.current = { triangles, hasVertexColors };
        onModelMeta?.({ triangles, hasVertexColors });

        const wrapper = new THREE.Group();
        wrapper.add(root);
        loadedWrapper = wrapper;
        const finalBox = new THREE.Box3().setFromObject(wrapper);
        onBounds?.(finalBox);
        setSceneObj(wrapper);
      },
      undefined,
      (err) => console.error("GLB load error:", err)
    );
    return () => {
      cancelled = true;
      if (loadedWrapper) {
        disposeCadEdges(loadedWrapper);
      }
    };
  }, [url, isFeaMesh, family, materialId]);

  // Apply wireframe, opacity, X-Ray (WeakMap restore), Section Cut clipping plane, selection & hover highlight live
  useEffect(() => {
    if (!sceneObj) return;
    const planes = clipPlane ? [clipPlane] : [];
    sceneObj.traverse((obj: any) => {
      if (!obj.isMesh || !obj.material) return;
      const semantic = resolveSemanticKey(obj);
      const isSelected = Boolean(
        selectedArmNode &&
          ((obj.name && obj.name.includes(selectedArmNode)) ||
            (semantic && semantic.includes(selectedArmNode)))
      );
      const isHovered = Boolean(
        !isSelected &&
          hoveredArmPart &&
          ((obj.name && obj.name === hoveredArmPart) || semantic === hoveredArmPart)
      );
      const mats: THREE.Material[] = Array.isArray(obj.material) ? obj.material : [obj.material];
      mats.forEach((m: any) => {
        m.wireframe = wireframe;
        if (xrayMode) {
          if (!XRAY_ORIGINAL_MATERIAL_STATE.has(m)) {
            XRAY_ORIGINAL_MATERIAL_STATE.set(m, {
              opacity: typeof m.opacity === "number" ? m.opacity : 1,
              transparent: Boolean(m.transparent),
              depthWrite: typeof m.depthWrite === "boolean" ? m.depthWrite : true,
            });
          }
          m.opacity = 0.35;
          m.transparent = true;
          m.depthWrite = false;
        } else {
          const orig = XRAY_ORIGINAL_MATERIAL_STATE.get(m);
          if (orig) {
            m.opacity = meshOpacity < 0.99 ? meshOpacity : orig.opacity;
            m.transparent = meshOpacity < 0.99 ? true : orig.transparent;
            m.depthWrite = orig.depthWrite;
            XRAY_ORIGINAL_MATERIAL_STATE.delete(m);
          } else {
            m.transparent = meshOpacity < 0.99;
            m.opacity = meshOpacity;
            m.depthWrite = true;
          }
        }
        m.clippingPlanes = planes;
        m.clipShadows = true;
        if (isSelected) {
          m.emissive?.setHex?.(0x38bdf8);
          m.emissiveIntensity = 0.38;
        } else if (isHovered) {
          m.emissive?.setHex?.(0x38bdf8);
          m.emissiveIntensity = 0.2;
        } else if (m.emissive) {
          m.emissive.setHex(0x000000);
          m.emissiveIntensity = 0;
        }
        m.needsUpdate = true;
      });
    });
  }, [sceneObj, wireframe, xrayMode, meshOpacity, clipPlane, selectedArmNode, hoveredArmPart]);

  // Exploded View (explodePct: 0..100) — radial/axial centroid separation with vertical Y bias for stacked arms
  useEffect(() => {
    if (!sceneObj || explodePct === undefined) return;
    const root = sceneObj.children[0];
    if (!root) return;

    const targets: THREE.Object3D[] = [];
    for (const child of root.children) {
      if (child.name === "__turret_yaw_pivot") {
        for (const sub of child.children) {
          targets.push(sub);
        }
      } else {
        targets.push(child);
      }
    }
    const resolvedTargets =
      targets.length === 1 && !(targets[0] as any).isMesh && targets[0].children.length > 1
        ? [...targets[0].children]
        : targets;

    if (resolvedTargets.length === 0) return;

    for (const child of resolvedTargets) {
      if (!child.userData._origPos) {
        child.userData._origPos = child.position.clone();
      }
    }

    if (explodePct <= 0) {
      for (const child of resolvedTargets) {
        const orig = child.userData._origPos as THREE.Vector3 | undefined;
        if (orig) child.position.copy(orig);
      }
      sceneObj.updateMatrixWorld(true);
      return;
    }

    const needsDirs = resolvedTargets.some((c) => !c.userData._explodeDir);
    if (needsDirs) {
      for (const child of resolvedTargets) {
        const orig = child.userData._origPos as THREE.Vector3 | undefined;
        if (orig) child.position.copy(orig);
      }
      sceneObj.updateMatrixWorld(true);

      const modelBox = new THREE.Box3().setFromObject(sceneObj);
      const centroid = new THREE.Vector3();
      modelBox.getCenter(centroid);

      const parentQuat = new THREE.Quaternion();
      const invParentQuat = new THREE.Quaternion();
      const childBox = new THREE.Box3();
      const childCenter = new THREE.Vector3();

      resolvedTargets.forEach((child, idx) => {
        childBox.setFromObject(child);
        if (childBox.isEmpty()) {
          childCenter.copy(centroid);
        } else {
          childBox.getCenter(childCenter);
        }

        const worldDir = childCenter.clone().sub(centroid);
        const yDelta = childCenter.y - centroid.y;
        if (family === "arm") {
          const stackBias = (idx - (resolvedTargets.length - 1) * 0.5) / Math.max(1, resolvedTargets.length);
          worldDir.y += yDelta * 0.85 + stackBias * 0.5;
        } else {
          worldDir.y += yDelta * 0.35;
        }

        if (worldDir.lengthSq() < 1e-8) {
          const angle = idx * 2.3999632;
          worldDir.set(Math.cos(angle), 0.5 + (idx / Math.max(1, resolvedTargets.length)) * 0.5, Math.sin(angle));
        }
        worldDir.normalize();

        if (child.parent) {
          child.parent.getWorldQuaternion(parentQuat);
          invParentQuat.copy(parentQuat).invert();
          worldDir.applyQuaternion(invParentQuat);
        }
        child.userData._explodeDir = worldDir.normalize();
      });
    }

    const clampedPct = Math.min(100, Math.max(0, explodePct));
    const dist = (clampedPct / 100) * 0.14;
    for (const child of resolvedTargets) {
      const orig = child.userData._origPos as THREE.Vector3 | undefined;
      const dir = child.userData._explodeDir as THREE.Vector3 | undefined;
      if (orig && dir) {
        child.position.copy(orig).addScaledVector(dir, dist);
      }
    }
    sceneObj.updateMatrixWorld(true);
  }, [sceneObj, explodePct, family]);

  // 60 FPS client-side Exploded View (Despiece 3D) for Arm & Multi-Project + Gripper Open/Close
  useEffect(() => {
    if (!sceneObj || explodePct !== undefined || (family !== "arm" && family !== "projects")) return;
    const vecMap: Record<string, number[]> = {
      ...FALLBACK_EXPLODE_VECTORS,
      ...(explodeVectors || {}),
    };
    const gripOffsetMm = ((armAngles?.gripperOpenPct ?? 50) / 100) * 14.0;

    const displaced = new Set<THREE.Object3D>();
    sceneObj.traverse((obj: any) => {
      if (!obj.name || obj.name === "__turret_yaw_pivot" || !obj.userData?.basePosition) return;
      // Avoid double-offsetting a child whose ancestor was already exploded
      let anc: THREE.Object3D | null = obj.parent;
      while (anc) {
        if (displaced.has(anc)) return;
        anc = anc.parent;
      }

      const lower = obj.name.toLowerCase();
      let vec: number[] | undefined = vecMap[obj.name] || vecMap[lower];
      if (!vec) {
        for (const key of SEMANTIC_PART_KEYS) {
          if (lower.includes(key)) {
            vec = vecMap[key];
            break;
          }
        }
      }

      const base = obj.userData.basePosition as THREE.Vector3;
      const ex = vec && vec.length >= 3 ? vec[0] * explodeFactor : 0;
      const ey = vec && vec.length >= 3 ? vec[1] * explodeFactor : 0;
      const ez = vec && vec.length >= 3 ? vec[2] * explodeFactor : 0;

      let gripY = 0;
      if (lower.includes("gripper_finger_left")) {
        gripY = -gripOffsetMm;
      } else if (lower.includes("gripper_finger_right")) {
        gripY = gripOffsetMm;
      }

      // v5.0 & v6.0 60 FPS GPU Linear Kinematics: SCARA Z, Cartesian Gantry X/Y/Z, Delta Platform Z
      let linX = 0;
      let linY = 0;
      let linZ = 0;
      const kt = armAngles?.kinematicsType || "articulated";
      if (kt === "scara" && (lower.includes("z_quill") || lower.includes("z_carriage"))) {
        linZ = -(armAngles?.zAxisMm ?? 0);
      } else if (kt === "cartesian_gantry") {
        const xShift = (armAngles?.shoulder ?? 0) * 0.9;
        const yShift = (armAngles?.elbow ?? 0) * 0.9;
        const zShift = -(armAngles?.zAxisMm ?? 0);
        if (lower.includes("gantry_y_bridge")) {
          linY = yShift;
        } else if (lower.includes("gantry_x_carriage")) {
          linX = xShift;
          linY = yShift;
        } else if (lower.includes("gantry_z_head") || lower.includes("vacuum_nozzle") || lower.includes("motor_z")) {
          linX = xShift;
          linY = yShift;
          linZ = zShift;
        }
      } else if (kt === "delta_parallel") {
        if (
          lower.includes("delta_platform") ||
          lower.includes("delta_z_shaft") ||
          lower.includes("vacuum_nozzle")
        ) {
          linZ = -(armAngles?.zAxisMm ?? 0);
        }
      } else if (kt === "stewart_hexapod") {
        if (lower.includes("stewart_platform") || lower.includes("tcp_flange")) {
          linZ = (armAngles?.zAxisMm ?? 0) * 0.65;
        }
      }

      if (vec || gripY !== 0 || linX !== 0 || linY !== 0 || linZ !== 0) {
        obj.position.set(base.x + ex + linX, base.y + ey + gripY + linY, base.z + ez + linZ);
        displaced.add(obj);
      }
    });
    sceneObj.updateMatrixWorld(true);
  }, [
    sceneObj,
    family,
    explodeFactor,
    explodePct,
    explodeVectors,
    armAngles?.gripperOpenPct,
    armAngles?.kinematicsType,
    armAngles?.zAxisMm,
    armAngles?.shoulder,
    armAngles?.elbow,
  ]);

  // Apply / remove technical CAD Edges (28 deg threshold), skipped for FEA or >40k triangles
  useEffect(() => {
    if (!sceneObj) return;
    disposeCadEdges(sceneObj);

    const { triangles, hasVertexColors } = metaRef.current;
    const allowEdges =
      showEdges &&
      !wireframe &&
      !isFeaMesh &&
      !hasVertexColors &&
      triangles <= MAX_EDGE_TRIANGLES;

    if (!allowEdges) return;

    const edgeColor = viewportTheme === "fea" ? 0x7dd3fc : 0x18202c;
    const edgeOpacity =
      viewportTheme === "fea"
        ? Math.min(0.65, meshOpacity * 0.7)
        : Math.min(0.42, meshOpacity * 0.48);

    sceneObj.traverse((obj: any) => {
      if (!obj.isMesh || !obj.geometry) return;
      const edgeGeom = new THREE.EdgesGeometry(obj.geometry, CAD_EDGE_THRESHOLD_DEG);
      const edgeMat = new THREE.LineBasicMaterial({
        color: edgeColor,
        transparent: true,
        opacity: edgeOpacity,
        depthTest: true,
        clippingPlanes: clipPlane ? [clipPlane] : [],
      });
      const lines = new THREE.LineSegments(edgeGeom, edgeMat);
      lines.raycast = () => {};
      obj.add(lines);
      obj.userData.cadEdges = lines;
    });

    return () => {
      disposeCadEdges(sceneObj);
    };
  }, [sceneObj, showEdges, wireframe, isFeaMesh, meshOpacity, viewportTheme, clipPlane]);

  // 60 FPS real-time GPU FK for J0 Base Yaw, hierarchical articulated J1/J2/J3, and SCARA horizontal arms
  useEffect(() => {
    if (!sceneObj || !armAngles) return;
    const turret = sceneObj.getObjectByName("__turret_yaw_pivot");
    if (turret) {
      turret.rotation.set(0, 0, THREE.MathUtils.degToRad(armAngles.baseYaw || 0));
    }
    if (armAngles.kinematicsType === "scara") {
      const s1 = sceneObj.getObjectByName("scara_arm_1");
      const s2 = sceneObj.getObjectByName("scara_arm_2");
      if (s1) s1.rotation.set(0, 0, THREE.MathUtils.degToRad(armAngles.shoulder || 0));
      if (s2) s2.rotation.set(0, 0, THREE.MathUtils.degToRad(armAngles.elbow || 0));
    } else {
      const j1 = sceneObj.getObjectByName("joint_shoulder");
      const j2 = sceneObj.getObjectByName("joint_elbow");
      const j3 = sceneObj.getObjectByName("joint_wrist");
      if (j1 && j2 && j3) {
        j1.rotation.set(0, -THREE.MathUtils.degToRad(armAngles.shoulder), 0);
        j2.rotation.set(0, -THREE.MathUtils.degToRad(armAngles.elbow), 0);
        j3.rotation.set(0, -THREE.MathUtils.degToRad(armAngles.wrist), 0);
      }
    }
    sceneObj.updateMatrixWorld(true);
  }, [
    sceneObj,
    armAngles?.kinematicsType,
    armAngles?.baseYaw,
    armAngles?.shoulder,
    armAngles?.elbow,
    armAngles?.wrist,
  ]);

  if (!sceneObj) return null;
  return (
    <primitive
      object={sceneObj}
      onClick={(e: any) => {
        if (measureMode && onMeasurePoint && e.point && !e.object?.userData?.skipMeasure) {
          e.stopPropagation();
          onMeasurePoint(e.point.clone());
          return;
        }
        if (!onSelectArmNode) return;
        e.stopPropagation();
        const name = resolveSemanticKey(e.object) || e.object?.name || "";
        if (name) onSelectArmNode(name);
      }}
      onPointerOver={(e: any) => {
        if (family !== "arm" || !onHoverArmPart) return;
        e.stopPropagation();
        const name = resolveSemanticKey(e.object);
        if (name) onHoverArmPart(name);
      }}
      onPointerOut={(e: any) => {
        if (family !== "arm" || !onHoverArmPart) return;
        e.stopPropagation();
        onHoverArmPart(null);
      }}
    />
  );
}

function SecondaryGhostModel({
  url,
  offsetZ,
  colorHex,
  opacity,
}: {
  url: string;
  offsetZ: number;
  colorHex: number;
  opacity: number;
}) {
  const [sceneObj, setSceneObj] = useState<THREE.Group | null>(null);

  useEffect(() => {
    let cancelled = false;
    const loader = new GLTFLoader();
    loader.load(url, (gltf) => {
      if (cancelled) return;
      const root = gltf.scene;
      root.rotation.x = -Math.PI / 2;
      root.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(root);
      const center = new THREE.Vector3();
      box.getCenter(center);
      root.position.x -= center.x;
      root.position.z -= center.z;
      root.position.y -= box.min.y;
      const mat = new THREE.MeshStandardMaterial({
        color: colorHex,
        emissive: colorHex,
        emissiveIntensity: 0.22,
        metalness: 0.15,
        roughness: 0.55,
        transparent: true,
        opacity,
        depthWrite: opacity > 0.5,
        side: THREE.DoubleSide,
      });
      root.traverse((obj: any) => {
        if (!obj.isMesh) return;
        obj.geometry?.computeVertexNormals?.();
        obj.material = mat;
      });
      const wrap = new THREE.Group();
      wrap.position.z = offsetZ;
      wrap.add(root);
      setSceneObj(wrap);
    });
    return () => {
      cancelled = true;
    };
  }, [url, offsetZ, colorHex, opacity]);

  if (!sceneObj) return null;
  return <primitive object={sceneObj} />;
}

function CameraController({
  bounds,
  preset,
  autoRotate,
  family,
  explodeFactor,
}: {
  bounds: THREE.Box3 | null;
  preset: { view: "iso" | "top" | "front" | "side"; nonce: number };
  autoRotate: boolean;
  family: FamilyId;
  explodeFactor: number;
}) {
  const { camera } = useThree();
  const controlsRef = useRef<any>(null);

  useEffect(() => {
    if (!bounds || bounds.isEmpty()) return;
    const sphere = new THREE.Sphere();
    bounds.getBoundingSphere(sphere);
    const r = Math.max(sphere.radius, 30);
    const target = sphere.center.clone();
    const isExplodedArm = family === "arm" && explodeFactor > 0.01;
    if (isExplodedArm) {
      target.x += explodeFactor * r * 0.22;
    }
    const dist = r * (2.55 + (isExplodedArm ? explodeFactor * 0.85 : 0));

    let dir = new THREE.Vector3(0.72, 0.55, 0.78);
    if (preset.view === "top") dir = new THREE.Vector3(0.001, 1, 0.001);
    else if (preset.view === "front") dir = new THREE.Vector3(0, 0.1, 1);
    else if (preset.view === "side") dir = new THREE.Vector3(1, 0.12, 0);
    dir.normalize();

    camera.position.copy(target).addScaledVector(dir, dist);
    camera.near = Math.max(0.5, r * 0.01);
    camera.far = Math.max(4000, r * 30);
    camera.updateProjectionMatrix();
    if (controlsRef.current) {
      controlsRef.current.target.copy(target);
      controlsRef.current.update();
    }
  }, [bounds, preset.view, preset.nonce, family, explodeFactor, camera]);

  return <OrbitControls ref={controlsRef} makeDefault enableDamping autoRotate={autoRotate} autoRotateSpeed={1.6} />;
}

function EngineeringOverlays({
  bounds,
  family,
  loadDirection,
  armReachMm,
  armBaseHeightMm,
}: {
  bounds: THREE.Box3 | null;
  family: FamilyId;
  loadDirection: "y_inplane" | "z_outofplane";
  armReachMm: number;
  armBaseHeightMm: number;
}) {
  const arrowObj = useMemo(() => {
    if (!bounds || bounds.isEmpty()) return null;
    const size = new THREE.Vector3();
    const center = new THREE.Vector3();
    bounds.getSize(size);
    bounds.getCenter(center);

    const len = Math.max(24, Math.max(size.x, size.y) * 0.22);
    const dir =
      family === "arm" || loadDirection === "z_outofplane"
        ? new THREE.Vector3(0, -1, 0)
        : new THREE.Vector3(0, 0, 1);
    const origin =
      family === "arm"
        ? new THREE.Vector3(bounds.max.x, bounds.max.y * 0.8 + len, center.z)
        : new THREE.Vector3(
            bounds.max.x - 8,
            bounds.max.y + (loadDirection === "z_outofplane" ? len + 4 : 0),
            center.z - (loadDirection === "z_outofplane" ? 0 : len + 6)
          );
    return new THREE.ArrowHelper(dir, origin, len, 0xef4444, len * 0.32, len * 0.22);
  }, [bounds, family, loadDirection]);

  if (!bounds || bounds.isEmpty()) return null;
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  bounds.getCenter(center);
  bounds.getSize(size);

  return (
    <group>
      {arrowObj && <primitive object={arrowObj} />}
      <mesh
        rotation={[-Math.PI / 2, 0, 0]}
        position={[bounds.min.x + Math.min(28, size.x * 0.2), bounds.min.y + 0.8, center.z]}
      >
        <ringGeometry args={[12, 16, 32]} />
        <meshBasicMaterial color="#10b981" transparent opacity={0.75} side={THREE.DoubleSide} />
      </mesh>
      {family === "arm" && (
        <mesh position={[center.x - size.x * 0.22, armBaseHeightMm, center.z]}>
          <ringGeometry args={[armReachMm - 2.5, armReachMm, 64, 1, -Math.PI * 0.25, Math.PI * 1.15]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.25} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
      )}
    </group>
  );
}

function IkTargetMarker({
  target,
}: {
  target: { x: number; y: number; z: number; reachable?: boolean };
}) {
  const color = target.reachable === false ? "#f59e0b" : "#22d3ee";
  // CAD (X, Y, Z) maps to Three.js (X, Z, -Y) because root.rotation.x = -Math.PI/2
  const tx = target.x;
  const ty = Math.max(0, target.z);
  const tz = -target.y;

  const dropLineGeom = useMemo(() => {
    const g = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(tx, 0.5, tz),
      new THREE.Vector3(tx, ty, tz),
    ]);
    return g;
  }, [tx, ty, tz]);

  useEffect(() => {
    return () => dropLineGeom.dispose();
  }, [dropLineGeom]);

  return (
    <group>
      {/* Glowing target sphere */}
      <mesh position={[tx, ty, tz]}>
        <sphereGeometry args={[6.5, 24, 24]} />
        <meshStandardMaterial
          color={color}
          emissive={color}
          emissiveIntensity={0.85}
          roughness={0.2}
          metalness={0.15}
        />
      </mesh>
      {/* Horizontal crosshair ring */}
      <mesh position={[tx, ty, tz]} rotation={[-Math.PI / 2, 0, 0]}>
        <ringGeometry args={[10.5, 13.5, 36]} />
        <meshBasicMaterial color={color} transparent opacity={0.82} side={THREE.DoubleSide} />
      </mesh>
      {/* Vertical crosshair ring */}
      <mesh position={[tx, ty, tz]}>
        <ringGeometry args={[10.5, 13.0, 36]} />
        <meshBasicMaterial color={color} transparent opacity={0.55} side={THREE.DoubleSide} />
      </mesh>
      {/* Floor shadow target ring */}
      <mesh position={[tx, 0.6, tz]} rotation={[-Math.PI / 2, 0, 0]}>
        <ringGeometry args={[5.5, 8.5, 28]} />
        <meshBasicMaterial color={color} transparent opacity={0.4} side={THREE.DoubleSide} />
      </mesh>
      {/* Vertical drop line */}
      <lineSegments geometry={dropLineGeom}>
        <lineBasicMaterial color={color} transparent opacity={0.45} />
      </lineSegments>
    </group>
  );
}

export const ViewportR3F: React.FC<ViewportR3FProps> = (props) => {
  const [bounds, setBounds] = useState<THREE.Box3 | null>(null);
  const [internalShowEdges, setInternalShowEdges] = useState<boolean>(true);
  const [internalXrayMode, setInternalXrayMode] = useState<boolean>(false);
  const [internalTheme, setInternalTheme] = useState<StudioTheme>("light_keyshot");
  const [sectionAxis, setSectionAxis] = useState<SectionAxis>("off");
  const [sectionPos, setSectionPos] = useState<number>(0);
  const [internalExplode, setInternalExplode] = useState<number>(0);
  const [internalHoverPart, setInternalHoverPart] = useState<string | null>(null);
  const [measurePair, setMeasurePair] = useState<MeasurePair>({ p1: null, p2: null });
  const [modelMeta, setModelMeta] = useState<{ triangles: number; hasVertexColors: boolean }>({
    triangles: 0,
    hasVertexColors: false,
  });

  const sharedClipPlaneRef = useRef<THREE.Plane>(new THREE.Plane(new THREE.Vector3(-1, 0, 0), 0));

  const showEdges = props.showCadEdges ?? internalShowEdges;
  const setShowEdges = (next: boolean | ((prev: boolean) => boolean)) => {
    const resolved = typeof next === "function" ? next(showEdges) : next;
    if (props.onShowCadEdgesChange) {
      props.onShowCadEdgesChange(resolved);
    } else {
      setInternalShowEdges(resolved);
    }
  };
  const studioTheme = props.studioTheme ?? internalTheme;
  const setStudioTheme = props.onStudioThemeChange ?? setInternalTheme;

  const viewportTheme: ViewportTheme =
    props.viewportTheme ??
    (studioTheme === "light_keyshot"
      ? "solidworks"
      : studioTheme === "blueprint"
        ? "fea"
        : "dark");

  const xrayMode = props.xrayMode ?? internalXrayMode;
  const measureMode = props.measureMode ?? false;
  const explodeFactor = props.explodeFactor ?? internalExplode;
  const setExplodeFactor = props.onExplodeFactorChange ?? setInternalExplode;
  const hoveredPart = props.hoveredArmPart !== undefined ? props.hoveredArmPart : internalHoverPart;
  const setHoveredPart = props.onHoverArmPart ?? setInternalHoverPart;

  // Escape resets 3D measurement
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === "Escape") {
        setMeasurePair({ p1: null, p2: null });
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, []);

  const handleMeasurePoint = (pt: THREE.Vector3) => {
    const tuple: [number, number, number] = [pt.x, pt.y, pt.z];
    setMeasurePair((prev) => {
      if (!prev.p1 || (prev.p1 && prev.p2)) {
        return { p1: tuple, p2: null };
      }
      return { p1: prev.p1, p2: tuple };
    });
  };

  const { splitOffsetZ } = useMemo(() => {
    if (!bounds || bounds.isEmpty()) {
      return { splitOffsetZ: 70 };
    }
    const s = new THREE.Vector3();
    bounds.getSize(s);
    return {
      splitOffsetZ: Math.max(45, s.z + 24),
    };
  }, [bounds]);

  // Shared THREE.Plane for Section Clipping (sectionClip prop takes precedence over internal toolbar)
  const clipEnabled = props.sectionClip ? Boolean(props.sectionClip.enabled) : sectionAxis !== "off";
  const activeClipPlane = useMemo(() => {
    if (!clipEnabled) return null;
    const plane = sharedClipPlaneRef.current;
    if (props.sectionClip) {
      const { axis, position } = props.sectionClip;
      if (axis === "x") plane.set(new THREE.Vector3(-1, 0, 0), position);
      else if (axis === "y") plane.set(new THREE.Vector3(0, -1, 0), position);
      else plane.set(new THREE.Vector3(0, 0, -1), position);
      return plane;
    }
    const min = bounds && !bounds.isEmpty() ? bounds.min : new THREE.Vector3(-150, 0, -150);
    const max = bounds && !bounds.isEmpty() ? bounds.max : new THREE.Vector3(150, 260, 150);
    const t = (sectionPos + 1) * 0.5;
    if (sectionAxis === "x") {
      plane.set(new THREE.Vector3(-1, 0, 0), THREE.MathUtils.lerp(min.x - 5, max.x + 5, t));
    } else if (sectionAxis === "y") {
      plane.set(new THREE.Vector3(0, -1, 0), THREE.MathUtils.lerp(min.y - 5, max.y + 5, t));
    } else {
      plane.set(new THREE.Vector3(0, 0, -1), THREE.MathUtils.lerp(min.z - 5, max.z + 5, t));
    }
    return plane;
  }, [
    clipEnabled,
    props.sectionClip?.enabled,
    props.sectionClip?.axis,
    props.sectionClip?.position,
    sectionAxis,
    sectionPos,
    bounds,
  ]);

  const edgesBlockedReason = useMemo(() => {
    if (props.isFeaMesh || modelMeta.hasVertexColors) {
      return "Aristas omitidas en malla FEA";
    }
    if (modelMeta.triangles > MAX_EDGE_TRIANGLES) {
      return `Omitido (>90k triángulos: ${modelMeta.triangles.toLocaleString("es")})`;
    }
    return "Alternar aristas técnicas CAD (umbral 28°)";
  }, [props.isFeaMesh, modelMeta]);

  const edgesDisabled =
    Boolean(props.isFeaMesh) || modelMeta.hasVertexColors || modelMeta.triangles > MAX_EDGE_TRIANGLES;

  const canvasBg = VIEWPORT_THEME_BG[viewportTheme];
  const canExplode = props.family === "arm" || props.family === "projects";

  return (
    <div style={{ position: "relative", width: "100%", height: "100%" }}>
      <Canvas
        shadows="soft"
        dpr={[1, 2]}
        gl={{
          antialias: true,
          localClippingEnabled: clipEnabled,
          toneMapping: THREE.ACESFilmicToneMapping,
          toneMappingExposure: viewportTheme === "solidworks" ? 1.02 : 1.08,
        }}
        camera={{ position: [180, 140, 210], fov: 42, near: 0.5, far: 8000 }}
        style={{
          width: "100%",
          height: "100%",
          background: canvasBg,
          cursor: measureMode ? "crosshair" : undefined,
        }}
      >
        <ClippingSync enabled={clipEnabled} />

        {/* Unified Studio Scene Rig (IBL softboxes, studio lighting, grid, contact shadows, ViewCube) */}
        <StudioSceneRig
          theme={viewportTheme}
          floorY={0}
          gridSize={1.2}
          showGrid={true}
          showViewcube={true}
        />

        {props.glbUrl && (
          <LoadedModel
            url={props.glbUrl}
            family={props.family}
            materialId={props.materialId}
            isFeaMesh={props.isFeaMesh}
            wireframe={props.wireframe}
            xrayMode={xrayMode}
            showEdges={showEdges}
            viewportTheme={viewportTheme}
            clipPlane={activeClipPlane}
            meshOpacity={props.meshOpacity}
            armAngles={props.family === "arm" ? props.armAngles : undefined}
            selectedArmNode={props.selectedArmNode}
            hoveredArmPart={hoveredPart}
            explodeVectors={props.explodeVectors}
            explodeFactor={explodeFactor}
            explodePct={props.explodePct}
            measureMode={measureMode}
            onMeasurePoint={handleMeasurePoint}
            onSelectArmNode={props.onSelectArmNode}
            onHoverArmPart={setHoveredPart}
            onBounds={setBounds}
            onModelMeta={setModelMeta}
          />
        )}

        {props.secondaryGlbUrl && (
          <SecondaryGhostModel url={props.secondaryGlbUrl} offsetZ={splitOffsetZ} colorHex={0x94a3b8} opacity={0.7} />
        )}

        {props.ghostGlbUrl && (
          <SecondaryGhostModel url={props.ghostGlbUrl} offsetZ={0} colorHex={0x38bdf8} opacity={0.28} />
        )}

        {props.showLoads && (
          <EngineeringOverlays
            bounds={bounds}
            family={props.family}
            loadDirection={props.loadDirection}
            armReachMm={props.armReachMm || 445}
            armBaseHeightMm={props.armBaseHeightMm || 95}
          />
        )}

        {props.family === "arm" && props.ikTargetMm && (
          <IkTargetMarker target={props.ikTargetMm} />
        )}

        {(measureMode || measurePair.p1 || measurePair.p2) && (
          <MeasureOverlay
            pair={measurePair}
            unitScaleToMm={1000}
            theme={viewportTheme}
            onClear={() => setMeasurePair({ p1: null, p2: null })}
          />
        )}

        <CameraController
          bounds={bounds}
          preset={props.cameraPreset}
          autoRotate={props.autoRotate}
          family={props.family}
          explodeFactor={props.explodePct !== undefined ? props.explodePct / 100 : explodeFactor}
        />
      </Canvas>

      {/* Floating hovered/selected part label */}
      {props.family === "arm" && (hoveredPart || props.selectedArmNode) && (
        <div
          style={{
            position: "absolute",
            left: 14,
            bottom: 72,
            zIndex: 8,
            padding: "5px 11px",
            borderRadius: 999,
            background: "rgba(17, 19, 24, 0.86)",
            border: "1px solid rgba(56, 189, 248, 0.45)",
            backdropFilter: "blur(10px)",
            color: "#e2e8f0",
            fontSize: 11.5,
            fontWeight: 600,
            pointerEvents: "none",
          }}
        >
          <span style={{ color: "#38bdf8", marginRight: 6 }}>●</span>
          {PART_LABELS_ES[hoveredPart || props.selectedArmNode || ""] || hoveredPart || props.selectedArmNode}
        </div>
      )}

      {/* Unified Floating Bottom Pill Toolbar (Phase A & D) */}
      <div className="vp-pill-dock">
        {/* Studio Scene Switcher */}
        <div className="vp-pill-group" title="Escena de Estudio Fotográfico (100% Offline)">
          {(
            [
              ["dark_studio", "Dark"],
              ["light_keyshot", "KeyShot"],
              ["blueprint", "Blueprint"],
            ] as const
          ).map(([tid, lbl]) => (
            <button
              key={tid}
              type="button"
              className={`vp-pill-btn ${studioTheme === tid ? "active" : ""}`}
              onClick={() => setStudioTheme(tid)}
            >
              {lbl}
            </button>
          ))}
        </div>

        <span className="vp-pill-sep" />

        {/* Bordes CAD */}
        <button
          type="button"
          className={`vp-pill-btn ${showEdges && !edgesDisabled ? "active" : ""}`}
          onClick={() => !edgesDisabled && setShowEdges((v) => !v)}
          disabled={edgesDisabled}
          title={edgesBlockedReason}
        >
          Bordes CAD
        </button>

        {/* Rayos X */}
        <button
          type="button"
          className={`vp-pill-btn ${xrayMode ? "active" : ""}`}
          onClick={() => setInternalXrayMode((v) => !v)}
          title="Modo Rayos X translúcido para inspeccionar cavidades internas"
        >
          Rayos X
        </button>

        {/* Section Cut (Off / X / Y / Z + slider) */}
        <div className="vp-pill-group" title="Plano de Corte (Section Cut) para inspeccionar interiores B-Rep">
          {(["off", "x", "y", "z"] as const).map((ax) => (
            <button
              key={ax}
              type="button"
              className={`vp-pill-btn ${sectionAxis === ax ? "active" : ""}`}
              onClick={() => {
                setSectionAxis(ax);
                if (ax !== "off" && sectionAxis === "off") setSectionPos(0);
              }}
            >
              {ax === "off" ? "Corte" : ax.toUpperCase()}
            </button>
          ))}
          {sectionAxis !== "off" && (
            <input
              type="range"
              min={-100}
              max={100}
              step={2}
              value={Math.round(sectionPos * 100)}
              onChange={(e) => setSectionPos(Number(e.target.value) / 100)}
              style={{ width: 68, accentColor: "#38bdf8", cursor: "pointer", marginLeft: 4 }}
              title={`Posición plano de corte ${sectionAxis.toUpperCase()}`}
            />
          )}
        </div>

        {/* Despiece 3D (enabled for BOTH Arm AND Multi-Project 3D!) */}
        {canExplode && (
          <>
            <span className="vp-pill-sep" />
            <div className="vp-pill-slider">
              <span style={{ color: explodeFactor > 0 ? "#38bdf8" : "#94a3b8" }}>Despiece</span>
              <input
                type="range"
                min={0}
                max={100}
                step={1}
                value={Math.round(explodeFactor * 100)}
                onChange={(e) => setExplodeFactor(Number(e.target.value) / 100)}
                style={{ width: 76, accentColor: "#38bdf8", cursor: "pointer" }}
                title="Despiece interactivo 3D (60 FPS)"
              />
              <span className="mono" style={{ minWidth: 30, textAlign: "right", color: "#7dd3fc" }}>
                {Math.round(explodeFactor * 100)}%
              </span>
            </div>
          </>
        )}

        {/* Fit Camera (F) */}
        {props.onFitCamera && (
          <>
            <span className="vp-pill-sep" />
            <button
              type="button"
              className="vp-pill-btn"
              onClick={props.onFitCamera}
              title="Ajustar Cámara al Modelo (Atajo: F)"
            >
              Ajustar (F)
            </button>
          </>
        )}
      </div>
    </div>
  );
};
