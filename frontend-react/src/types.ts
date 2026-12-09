import type { WorkcellArmMeta, WorkcellConveyorMeta, WorkcellFrame } from "./components/WorkcellViewport";

export type FamilyId = "links" | "mounts" | "gears" | "arm" | "projects" | "organic" | "adversarial" | "workcell";

export interface AdversarialLabRequest {
  preset_id: string;
  material_id: string;
  altitude_m: number;
  wind_gust_kmh: number;
  motor_temp_c: number;
  extra_payload_g: number;
  compliant_tpu_skids: boolean;
  n_sobol_corners?: number;
}

export interface AdversarialLabResponse {
  design_hash: string;
  preset_id: string;
  name: string;
  glb_url: string;
  standard: {
    total_score_100: number;
    modal: { f1_hz: number; status: string };
    monte_carlo: { pf_structural_pct: number; reliability_beta: number };
    discovered_failures: string[];
  };
  extreme: {
    extreme_score_100: number;
    tests_passed: number;
    breakdown: Record<string, number>;
    details: Record<string, any>;
    discovered_failures: string[];
  };
  sobol: {
    survival_rate_pct: number;
    envelope_extremes: { max_tsai_wu_fi: number; max_miner_damage_100: number; min_flight_time_min: number };
    worst_case_corner: Record<string, any>;
    recommendations: string[];
  };
  mujoco: {
    mujoco_score_100: number;
    scenarios_passed: number;
    drop_test: { peak_impact_g: number; pass: boolean };
  };
  orcaslicer: {
    orcaslicer_3mf_ok: boolean;
    filament_mass_g: number;
    estimated_print_time_min: number;
    overhang_gt45_pct: number;
    tsai_wu_xy_aligned: boolean;
  };
}

export interface MissionDesignerResponse {
  design_hash: string;
  selected_family: string;
  selected_preset: string;
  material_id: string;
  name: string;
  rationale: string;
  parsed_requirements: Record<string, any>;
  iteration_log: string[];
  dfm_status: string;
  glb_url: string;
  downloads: Record<string, string>;
  metrics: Record<string, any>;
  notes: string[];
}

export type OrganicDomainId =
  | "link"
  | "mount"
  | "transmission"
  | "full_arm"
  | "propeller"
  | "fpv_drone";

export interface OrganicStudioRequest {
  domain: OrganicDomainId;
  material_id: string;
  printer_id: string;
  params: Record<string, unknown>;
}

export interface OrganicStudioResponse {
  design_hash: string;
  domain: OrganicDomainId;
  name: string;
  glb_url: string;
  stl_url?: string;
  threemf_url?: string;
  step_url?: string;
  dxf_url?: string;
  explode_vectors?: Record<string, number[]>;
  metrics: Record<string, number | string | boolean>;
  compliance_history?: number[];
  pareto_winners?: PropellerWinner[];
  dfm_audit: DFMAuditReport;
  notes?: string[];
}

export interface AlertItem {
  level: "info" | "warning" | "critical";
  code: string;
  message: string;
}

export interface VariantMetrics {
  volume_cm3: number;
  mass_g: number;
  mass_savings_pct: number;
  reference_savings_pct?: number | null;
  rotational_inertia_kg_cm2: number;
  max_stress_mpa: number;
  effective_yield_mpa: number;
  safety_factor: number;
  tip_deflection_mm: number;
  dynamic_torque_nm: number;
  estimated_cost_usd: number;
  stiffness_to_weight_score: number;
  print_without_supports: boolean;
  passes_requirements: boolean;
  stress_profile?: number[];
}

export interface VariantResult {
  variant_id: string;
  name: string;
  tagline: string;
  is_valid_solid: boolean;
  metrics: VariantMetrics;
  glb_url: string;
  step_url: string;
  stl_url: string;
  threemf_url?: string | null;
  alerts: AlertItem[];
}

export interface GenerateResponse {
  design_hash: string;
  recommended_variant: string;
  material_name: string;
  pitch_diameter_mm?: number;
  outer_diameter_mm?: number;
  global_alerts: AlertItem[];
  variants: VariantResult[];
}

export interface FEAResult {
  design_hash: string;
  variant_id: string;
  solver_name: string;
  node_count: number;
  element_count: number;
  solve_time_s: number;
  max_von_mises_mpa: number;
  p95_von_mises_mpa: number;
  max_displacement_mm: number;
  effective_yield_mpa: number;
  fea_safety_factor: number;
  passes_fea: boolean;
  is_orthotropic?: boolean;
  first_natural_freq_hz?: number | null;
  buckling_critical_load_n?: number | null;
  buckling_safety_factor?: number | null;
  fea_glb_url: string;
  notes: string[];
}

export interface JointTorqueSummary {
  joint_id: string;
  joint_name: string;
  segment_length_mm: number;
  segment_mass_g: number;
  motor_mass_g: number;
  static_torque_nm: number;
  dynamic_torque_nm: number;
  gear_ratio: number;
  required_motor_torque_nm: number;
  recommended_actuator: string;
  safety_factor: number;
}

export interface BOMItem {
  category: string;
  part_name: string;
  spec: string;
  qty: number;
  unit_cost_usd: number;
  total_cost_usd: number;
}

export interface ArmAssemblyResponse {
  design_hash: string;
  preset_name: string;
  material_name: string;
  dof: number;
  max_reach_mm: number;
  total_arm_mass_kg: number;
  printed_mass_g: number;
  estimated_total_cost_usd: number;
  tcp_position_mm: number[];
  tcp_deflection_mm: number;
  joints: JointTorqueSummary[];
  bom: BOMItem[];
  global_alerts: AlertItem[];
  glb_url: string;
  step_url: string;
  stl_url: string;
  urdf_url: string;
  mujoco_url: string;
  bom_csv_url: string;
}

export interface CopilotResponse {
  summary: string;
  parsed_constraints: string[];
  optimized_request: Record<string, any>;
  iterations: Array<{
    step: number;
    root_width_mm: number;
    thickness_mm: number;
    mass_g: number;
    safety_factor: number;
    tip_deflection_mm: number;
    passes: boolean;
  }>;
  converged: boolean;
  fea_verified: boolean;
  fea_result?: FEAResult | null;
}

export interface BlueprintAnalysisResponse {
  filename: string;
  extraction_mode: "multimodal_llm" | "cv_offline";
  detected_aspect_ratio: number;
  detected_holes_count: number;
  notes: string[];
  copilot_result: CopilotResponse;
}

export interface GyroidResult {
  design_hash: string;
  cell_size_mm: number;
  voxel_grid: number[];
  triangle_count: number;
  volume_cm3: number;
  mass_g: number;
  solve_time_s: number;
  glb_url: string;
  stl_url: string;
  threemf_url: string;
  notes: string[];
}

// v3.0: Ensamblador Modular Real + Contrato de Acoples + Cascada con Masas Reales
export type ArmSlotKey =
  | "shoulder_mount"
  | "shoulder_gear"
  | "upper_arm"
  | "elbow_gear"
  | "forearm";

export interface ModularArmSlots {
  shoulder_mount?: Record<string, any> | null;
  shoulder_mount_variant: string;
  shoulder_gear?: Record<string, any> | null;
  shoulder_gear_variant: string;
  upper_arm?: Record<string, any> | null;
  upper_arm_variant: string;
  elbow_gear?: Record<string, any> | null;
  elbow_gear_variant: string;
  forearm?: Record<string, any> | null;
  forearm_variant: string;
}

export type KinematicsType =
  | "articulated"
  | "scara"
  | "cartesian_gantry"
  | "delta_parallel"
  | "continuum_pcc"
  | "bimanual_dual_arm"
  | "stewart_hexapod"
  | "soft_pneumatic_bellows";

export type EnvironmentMode = "earth" | "space_zero_g" | "underwater_rov";

export interface PrintPlateInfo {
  plate_index?: number;
  plate_number?: number;
  filename?: string;
  url?: string;
  parts: string[];
  part_count?: number;
  estimated_filament_g?: number;
  estimated_hours?: number;
}

export interface PrintReadinessSummary {
  fits_bed: boolean;
  printer_name: string;
  bed_mm: number[];
  total_plates: number;
  total_filament_g: number;
  estimated_print_hours: number;
  layer_height_mm: number;
  wall_loops: number;
  infill_pct: number;
  infill_pattern: string;
  nozzle_temp_c: number;
  bed_temp_c: number;
  plates: PrintPlateInfo[];
  warnings: string[];
  // v7.1 MSLA Resin fields
  process_type?: "fdm" | "msla_resin";
  exposure_s?: number | null;
  bottom_exposure_s?: number | null;
  recommended_tilt_deg?: number | null;
  // v10.0 Auto-Dovetail Split
  split_parts_count?: number;
}

export interface ModularArmRequest {
  dof: number;
  payload_kg: number;
  material_id: string;
  printer_id?: string | null;
  base_height_mm: number;
  wrist_mm: number;
  max_accel_rad_s2: number;
  joint_angles_deg: [number, number, number];
  slots: ModularArmSlots;
  auto_fix?: boolean;
  mechatronics?: MechatronicsConfig | null;
  // v5.0 & v6.0 Universal Arms
  kinematics_type?: KinematicsType;
  z_stroke_mm?: number;
  wrist_3dof?: boolean;
  cnc_plate_mode?: boolean;
  remote_base_motors?: boolean;
  four_bar_parallelogram?: boolean;
  bevel_differential_wrist?: boolean;
  vacuum_eoat?: boolean;
  // v7.0 Environments & Counterbalance
  environment_mode?: EnvironmentMode;
  gravity_m_s2?: number;
  counterbalance_j2?: boolean;
  // v10.0 Industrial Cobots (DH offsets, Torque Sensors, 24V Brakes, Auto-Dovetail Split)
  dh_lateral_offsets_mm?: number[];
  joint_torque_sensors?: boolean;
  electromagnetic_brakes?: boolean;
  auto_dovetail_split?: boolean;
}

export interface CompatibilityIssue {
  severity: "ok" | "warning" | "critical";
  slot: string;
  parameter: string;
  current_value: string;
  suggested_value: string;
  message: string;
}

export interface PartPhysicsMetric {
  slot: string;
  part_name: string;
  variant: string;
  mass_g: number;
  volume_mm3: number;
  safety_factor: number;
  torque_nm: number;
  status: "ok" | "warning" | "critical";
}

export interface ModularArmResponse {
  design_hash: string;
  compatible: boolean;
  auto_fixed: boolean;
  auto_fix_notes: string[];
  compatibility_issues: CompatibilityIssue[];
  per_part_metrics: PartPhysicsMetric[];
  total_mass_g: number;
  reach_mm: number;
  shoulder_torque_nm: number;
  min_safety_factor: number;
  tcp_position_mm: number[];
  explode_vectors: Record<string, number[]>;
  files: Record<string, string>;
  slots_used: ModularArmSlots;
  joints: JointTorqueSummary[];
  bom: BOMItem[];
  mechatronics?: MechatronicsResponse | null;
  print_readiness?: PrintReadinessSummary | null;
}

// v4.0/v5.0/v7.1: Mecatrónica Completa — Motores, Curvas Torque–RPM, Presupuesto Eléctrico y BOM Maestro
export type BusArchitecture =
  | "can_fd_bus"
  | "stm32_step_dir"
  | "arduino_pca9685_i2c"
  | "uart_serial_bus"
  | "teensy_dm542"
  | "esp32_pca9685_5v";
export type MotorType =
  | "stepper"
  | "closed_loop_stepper"
  | "bldc_qdd"
  | "rc_servo"
  | "serial_bus_servo";

export interface JointActuatorSpec {
  motor_id: string;
  reducer_id: string;
  target_rpm: number;
  parallel_count?: number;
}

export interface MechatronicsConfig {
  bus_architecture: BusArchitecture;
  system_voltage_v: number;
  joint_actuators: Record<string, JointActuatorSpec>;
}

export interface TorqueSpeedPoint {
  rpm: number;
  continuous_torque_nm: number;
  peak_torque_nm: number;
}

export interface JointMechatronicsReport {
  joint_id: string;
  joint_name: string;
  motor_id: string;
  motor_name: string;
  motor_type: MotorType;
  parallel_count?: number;
  reducer_id: string;
  reducer_name: string;
  gear_ratio: number;
  efficiency: number;
  operating_rpm: number;
  required_rms_torque_nm: number;
  required_peak_torque_nm: number;
  available_continuous_torque_nm: number;
  available_peak_torque_nm: number;
  torque_margin_pct: number;
  thermal_margin_pct: number;
  continuous_current_a: number;
  peak_current_a: number;
  status: "ok" | "warning" | "critical";
  torque_speed_curve: TorqueSpeedPoint[];
}

export interface PowerBudget {
  bus_architecture: BusArchitecture;
  system_voltage_v: number;
  continuous_current_a: number;
  peak_current_a: number;
  continuous_power_w: number;
  peak_power_w: number;
  recommended_psu: string;
  psu_cost_usd: number;
  power_wire_awg: string;
  signal_wire_awg: string;
  total_harness_length_m: number;
  fuse_rating_a: number;
}

export type MasterBomCategory =
  | "printed_cnc"
  | "actuators_reducers"
  | "electronics_wiring"
  | "fasteners_hardware";

export interface MasterBomItem {
  category: MasterBomCategory;
  category_label: string;
  part_code: string;
  part_name: string;
  spec: string;
  qty: number;
  unit_cost_usd: number;
  total_cost_usd: number;
}

export interface MechatronicsResponse {
  bus_architecture: BusArchitecture;
  joint_reports: JointMechatronicsReport[];
  power_budget: PowerBudget;
  master_bom: MasterBomItem[];
  total_bom_cost_usd: number;
  notes: string[];
}

export interface ActuatorCatalogItem {
  id: string;
  name: string;
  motor_type: MotorType;
  voltage_v: number;
  rated_torque_nm: number;
  peak_torque_nm: number;
  no_load_rpm: number;
  corner_rpm: number;
  rated_current_a: number;
  peak_current_a: number;
  mass_g: number;
  unit_cost_usd: number;
}

export interface ReducerCatalogItem {
  id: string;
  name: string;
  ratio: number;
  efficiency: number;
  unit_cost_usd?: number;
}

export interface ArchitectureCatalogItem {
  id: BusArchitecture;
  name: string;
  description?: string;
}

export interface MechatronicsCatalog {
  actuators: ActuatorCatalogItem[];
  reducers: ReducerCatalogItem[];
  architectures: ArchitectureCatalogItem[];
}

// v5.0: Base de Datos de Brazos Robóticos Reales
export interface ArmDatabaseEntry {
  id: string;
  name: string;
  manufacturer_or_project: string;
  category: string;
  kinematics_type: string;
  dof: number;
  reach_mm: number;
  payload_kg: number;
  repeatability_mm: number;
  mass_kg: number;
  primary_materials: string[];
  actuators_summary: string;
  transmission_summary: string;
  electronics_summary: string;
  estimated_cost_usd: number;
  roboforge_preset_id: string | null;
  roboforge_replicability_pct: number;
  supported_today: string[];
  missing_capabilities: string[];
}

export interface ArmDatabaseResponse {
  schema_version?: string;
  total_arms?: number;
  average_replicability_pct?: number;
  arms: ArmDatabaseEntry[];
}

// v8.0: Cinemática Inversa 3D, Calibración Pie de Rey y Control USB en Vivo
export interface ArmIkRequest {
  target_x_mm: number;
  target_y_mm: number;
  target_z_mm: number;
  l1_mm: number;
  l2_mm: number;
  l3_mm: number;
  base_height_mm: number;
  kinematics_type?: string;
  elbow_up?: boolean;
}

export interface ArmIkResponse {
  reachable: boolean;
  reach_error_mm: number;
  tcp_mm: number[];
  j0_base_deg: number;
  j1_shoulder_deg: number;
  j2_elbow_deg: number;
  j3_wrist_deg: number;
  z_mm?: number;
}

export interface CaliperCalibrateRequest {
  measured_m3_mm: number;
  measured_bore_mm: number;
  nominal_m3_mm?: number;
  nominal_bore_mm?: number;
  process_type?: "fdm" | "msla_resin";
}

export interface CaliperCalibrateResponse {
  status: "perfect" | "tight" | "loose";
  xy_hole_compensation_mm: number;
  recommended_clearance_mm: number;
  exposure_delta_s?: number | null;
  mean_error_mm?: number;
  diagnosis?: string;
  message?: string;
  slicer_tip?: string;
}

export interface HardwarePortInfo {
  port: string;
  description: string;
}

export interface LiveArmPose {
  j0_base: number;
  j1_shoulder: number;
  j2_elbow: number;
  j3_wrist: number;
  gripper_pct: number;
}

export interface HardwarePoseRequest extends LiveArmPose {
  port: string;
  baudrate?: number;
}

export interface HardwarePoseResponse {
  ok: boolean;
  frame: string;
  port: string;
  mode: string;
  error?: string;
}

// v9.0: Auditor DFM Goldfish + Familias Multi-Proyecto (FPV Drone, Rover 4WD, Camera Gimbal)
export type DFMStatus = "pass" | "warn" | "fail";

export interface DFMCheckItem {
  id: string;
  label: string;
  status: DFMStatus;
  detail: string;
}

export interface DFMAuditReport {
  status: DFMStatus;
  summary: string;
  checks: DFMCheckItem[];
}

export type ProjectFamilyId =
  | "fpv_drone"
  | "rover_4wd"
  | "camera_gimbal"
  | "propeller"
  | "vtol_tiltrotor"
  | "hexacopter_x8"
  | "quadruped_qdd"
  | "underwater_rov"
  | "actuator_qdd"
  | "robotic_gripper"
  | "usv_catamaran";

export interface ProjectPresetInfo {
  id: string;
  name: string;
  subtitle?: string;
  defaults?: Record<string, any>;
  material_id?: string;
  printer_id?: string;
}

export interface ProjectFamilyInfo {
  id: ProjectFamilyId;
  name: string;
  subtitle: string;
  icon?: string;
  presets: ProjectPresetInfo[];
}

export interface ProjectGenerateRequest {
  preset_id: string;
  material_id: string;
  printer_id: string;
  params: Record<string, any>;
}

export interface ProjectGenerateResponse {
  family_id: string;
  preset_id: string;
  design_hash: string;
  name: string;
  metrics: Record<string, any>;
  bom: MasterBomItem[];
  total_bom_cost_usd: number;
  dfm_audit: DFMAuditReport;
  explode_vectors: Record<string, number[]>;
  files: Record<string, string>;
}

// v13.0: Diseño Generativo por Física (Evolucionador NSGA-II de Hélices + TopOpt Orgánico SIMP 3D)
export interface PropellerEvolveRequest {
  target_thrust_g: number;
  diameter_inch: number;
  rpm: number;
  blade_count: number;
  prop_style: string;
  material_id: string;
}

export interface PropellerWinner {
  candidate_id: string;
  label: string;
  summary: string;
  airfoil_id: string;
  sweep_deg: number;
  rake_deg: number;
  metrics: Record<string, any>;
  stations: Array<Record<string, any>>;
}

export interface PropellerEvolveResponse {
  baseline_metrics: Record<string, any>;
  elapsed_s: number;
  evaluations: number;
  winners: PropellerWinner[];
  pareto_front: Array<Record<string, any>>;
}

export interface Simp3DLinkRequest {
  length_mm: number;
  root_width_mm: number;
  tip_width_mm: number;
  thickness_mm: number;
  payload_kg: number;
  angular_accel_rad_s2: number;
  volume_fraction: number;
  overhang_filter_45: boolean;
  material_id: string;
  printer_id: string;
}

export interface Simp3DLinkResponse {
  design_hash: string;
  name: string;
  glb_url: string;
  stl_url: string;
  threemf_url?: string | null;
  metrics: Record<string, any>;
  compliance_history: number[];
  dfm_audit: DFMAuditReport;
  notes: string[];
}

// v26.2 / v27.0: Multi-Arm Workcell Deep Physics & RF-HD6 Multi-CAD Link Styles
export type WorkcellTrajectoryProfile = "min_jerk" | "ruckig_scurve";
export type WorkcellLinkStyle =
  | "auto"
  | "hollow_cobot"
  | "organic_ibeam"
  | "rounded_truss"
  | "tapered_solid"
  | "cnc_industrial";
export type WorkcellThermalStatus = "OK" | "WARNING" | "DERATING" | "FAULT";

export interface WorkcellThermalArmDetail {
  arm_idx: number;
  winding_temp_600s_c: number;
  housing_temp_600s_c: number;
  thermal_status: WorkcellThermalStatus;
  time_to_130c_s?: number | null;
  hot_joint_idx?: number;
  per_joint_winding_c?: number[];
  per_joint_housing_c?: number[];
  [key: string]: any;
}

export interface WorkcellThermal600s {
  per_arm: WorkcellThermalArmDetail[];
  ambient_c: number;
  duration_s: number;
  limit_class_f_c: number;
  limit_class_h_c: number;
}

export interface WorkcellPerArmMetric {
  arm_idx: number;
  station_role?: string;
  peak_torque_nm: number;
  peak_joint_torques_nm?: number[];
  rms_joint_torques_nm?: number[];
  thermal_duty_pct?: number;
  winding_temp_600s_c?: number;
  housing_temp_600s_c?: number;
  thermal_status_600s?: WorkcellThermalStatus;
  min_manipulability?: number;
  min_joint_limit_margin_deg?: number;
  L1?: number;
  L2?: number;
  L3?: number;
  payload_kg?: number;
  energy_wh?: number;
  friction_energy_wh?: number;
  peak_tcp_speed_ms?: number;
  max_tracking_error_mm?: number;
  load_index?: number;
}

// v30.0: 3D Obstacle Editor & Collision-Free RRT* Motion Planner
export type WorkcellObstacleKind = "box" | "cylinder" | "safety_fence" | "pallet" | "pillar";
export type WorkcellPlanner = "direct" | "rrt_star";

export interface WorkcellObstacle {
  id: string;
  kind: WorkcellObstacleKind;
  label: string;
  pos: [number, number, number];
  size: [number, number, number];
  color: string;
}

export interface WorkcellPlannerMetrics {
  planner_used: WorkcellPlanner;
  obstacles_count: number;
  segments_replanned: number;
  total_waypoints: number;
  rrt_elapsed_ms: number;
  min_obstacle_clearance_mm: number;
  all_segments_collision_free: boolean;
}

export interface WorkcellSimResult {
  domain_id: string;
  domain_name: string;
  n_arms: number;
  mode: string;
  trajectory_profile?: WorkcellTrajectoryProfile;
  payload_kg?: number;
  base_spacing_m?: number;
  link_style?: WorkcellLinkStyle | string;
  is_oem_plant?: boolean;
  oem_robot?: string;
  parts_per_hour: number;
  cycle_time_s: number;
  line_balance_pct: number;
  bottleneck_arm_idx: number;
  peak_torque_nm: number;
  rated_torque_nm: number;
  torque_sf: number;
  max_thermal_duty_pct?: number;
  thermal_safe?: boolean;
  max_winding_temp_600s_c?: number;
  max_housing_temp_600s_c?: number;
  thermal_status_600s?: WorkcellThermalStatus;
  time_to_130c_s?: number | null;
  thermal_600s?: WorkcellThermal600s;
  min_manipulability?: number;
  singularity_warning?: boolean;
  min_joint_limit_margin_deg?: number;
  per_arm_metrics?: WorkcellPerArmMetric[];
  energy_wh_cycle: number;
  friction_energy_wh_cycle?: number;
  min_interarm_dist_mm: number;
  min_env_clearance_mm?: number;
  min_clearance_req_mm: number;
  min_clearance_required_mm?: number;
  collision_events: number;
  peak_tcp_speed_ms: number;
  peak_kinetic_energy_j: number;
  iso15066_ok: boolean;
  sim_elapsed_ms: number;
  conveyor?: WorkcellConveyorMeta | null;
  arms_meta: WorkcellArmMeta[];
  frames: WorkcellFrame[];
  mjcf_url?: string | null;
  arm_mesh_url?: string | null;
  planner?: WorkcellPlanner;
  obstacles?: WorkcellObstacle[];
  planner_metrics?: WorkcellPlannerMetrics;
  planned_tcp_paths?: number[][][];
  improvements?: {
    throughput_gain_pct: number;
    clearance_gain_mm: number;
    energy_change_pct: number;
  } | null;
}
