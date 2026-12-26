export type PageId = "explore" | "manipulate" | "navigate" | "interact";
export type CameraId = "scene" | "left_wrist" | "right_wrist" | "navis_front";

export interface Pose2D {
  x: number;
  y: number;
  yaw: number;
}

export interface Pose6D {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
}

export interface ArmDeltaFeedback {
  dx_mm: number;
  dy_mm: number;
  dz_mm: number;
  dyaw_deg: number;
  note: string;
}

export interface ArmState {
  side: "left" | "right";
  enabled: boolean;
  joints_rad: number[];
  end_pose: Pose6D;
  tcp_vel_base: number[];
  gripper_width_m: number;
  gripper_pct: number;
  gripper_force_n?: number;
  gripper_force_threshold_n?: number;
  gripper_state?: "open" | "closing" | "holding" | "closed_empty" | "positioning";
  gripper_fault?: string | null;
  deg_from_down: number;
  posture_state?: "folded" | "transitioning" | "ready";
  manipulability?: number;
  min_singular_value?: number;
  collision_blocked?: boolean;
  ik_status?: "ok" | "relaxed" | "singularity" | "limit" | "rejected_ik" | "rejected_collision" | "diverged" | "feedback_lost";
  warning: string | null;
  last_delta: ArmDeltaFeedback;
}

export interface LiftAxisState {
  online: boolean;
  initialized: boolean;
  height_m: number;
  target_m: number;
  moving: boolean;
  reached: boolean;
  fault: boolean;
  fault_text: string;
}

export interface LiftState {
  height_m: number;
  min_m: number;
  max_m: number;
  moving: boolean;
  online?: boolean;
  initialized?: boolean;
  left?: LiftAxisState | null;
  right?: LiftAxisState | null;
  warning?: string | null;
}

export type TeleopPhase =
  | "idle"
  | "starting"
  | "ready"
  | "arming"
  | "aligning"
  | "active"
  | "high_follow"
  | "hold"
  | "error";

export interface TeleopArmState {
  side: "left" | "right";
  leader_online: boolean;
  leader_hz: number;
  phase: TeleopPhase;
  align_error_deg?: number | null;
  gripper_forwarding?: boolean;
  last_message?: string;
}

export interface TeleopState {
  active: boolean;
  control_source: "console" | "teleop";
  leader_host: string;
  high_follow: boolean;
  slow_align: boolean;
  leader_online: boolean;
  left: TeleopArmState;
  right: TeleopArmState;
  last_error?: string | null;
  summary: string;
}

export interface TelemetryFrame {
  timestamp_ms: number;
  backend_mode: "mock" | "real";
  connected: boolean;
  battery_pct: number;
  robot_mode: "mapping" | "nav" | "idle";
  map_version: number;
  action_state: "READY" | "BUSY" | "ESTOP" | "ERROR";
  last_action_summary: string;
  base: {
    pose: Pose2D;
    vx: number;
    vy: number;
    wz: number;
    steering_mode: "idle" | "holonomic" | "omni" | "spin";
    wheel_steering_rad?: number[];
    wheel_spin_rad?: number[];
    online?: boolean;
    control_mode?: string;
    fault_code?: number;
    battery_voltage_v?: number;
  };
  lidar: {
    sectors_m: number[];
    blocked_directions: string[];
    scan_xy_map: [number, number][];
  };
  left_arm: ArmState;
  right_arm: ArmState;
  lift: LiftState;
  nav: {
    status: "idle" | "navigating" | "arrived" | "stuck" | "canceled";
    goal: Pose2D | null;
    goal_label: string | null;
    remaining_distance_m: number;
    path_xy_map: [number, number][];
    active_map_name?: string | null;
    localization_lost?: boolean;
    mapping_active?: boolean;
    map_progress_pct?: number;
    navis_status_text?: string;
  };
  safety: {
    estop_active: boolean;
    watchdog_tripped: boolean;
    dual_arm_gap_m: number;
    gap_warn: boolean;
    self_collision_active?: boolean;
    collision_pairs?: string[];
    ik_error_active?: boolean;
    active_warnings: string[];
  };
  teleop?: TeleopState;
}

export interface SemanticLandmark {
  id: string;
  name: string;
  category: string;
  x: number;
  y: number;
  z: number;
  yaw: number;
  source: string;
  note: string;
  snapshot_url: string | null;
  created_at: string;
}

export interface OccupancyMapMeta {
  width: number;
  height: number;
  resolution: number;
  origin_x: number;
  origin_y: number;
  version: number;
}

export interface SavedMapSummary {
  name: string;
  saved_at: string;
  landmark_count: number;
  meta: OccupancyMapMeta;
}

export interface RemoteMapInfo {
  id: string;
  name: string;
  map_time: string;
  tasks: string[];
}

export interface DepthQueryResponse {
  camera_id: string;
  u: number;
  v: number;
  depth_m: number | null;
  point_cam_xyz: number[] | null;
  valid: boolean;
}

export interface ActionReceipt {
  type?: "receipt";
  request_id: string;
  ok: boolean;
  cmd: string;
  message: string;
  clamped: boolean;
  details?: Record<string, unknown>;
}

export interface ActionLogEntry {
  timestamp_ms: number;
  request_id: string;
  cmd: string;
  ok: boolean;
  message: string;
  clamped: boolean;
}
