export type OperatingMode = 'TELEOP' | 'AUTONOMOUS' | 'STOPPED' | 'FAULTED';
export type WorkspacePage = 'drive' | 'map' | 'inspect' | 'manipulate';

export interface ActiveTask {
  task_id: string;
  action: string;
  target: string;
  status: 'pending' | 'running' | 'completed' | 'cancelled' | 'failed';
  step: string;
  progress: number;
  failure_reason: string | null;
}

export interface AuthorityState {
  confirmed_mode: OperatingMode;
  pending_mode: OperatingMode | null;
  stop_latched: boolean;
  stop_reason: string | null;
  faults: string[];
  active_control_source: string;
  deadman_engaged: boolean;
  speed_limit: number;
  watchdog_triggered: boolean;
  twist: { vx: number; vy: number; wz: number };
  active_task: ActiveTask | null;
}

export interface CameraMeta {
  source?: string;
  status: 'live' | 'frozen' | 'disconnected';
  age_s: number | null;
  fps: number;
  width: number;
  height: number;
  resolution: 'native' | '1080p' | '720p' | '480p';
  target_fps: number;
  jpeg_quality: number;
}

export interface Detection {
  id: string;
  model: string;
  label: string;
  confidence?: number;
  payload?: string;
  bbox: [number, number, number, number]; // normalized [x, y, w, h]
}

export interface TopicStat {
  topic: string;
  msg_type: string;
  hz: number;
  age_s: number | null;
  stale: boolean;
}

export interface TelemetryState {
  profile: string;
  ros2_connected: boolean;
  ros2_error: string | null;
  pose: { x: number; y: number; z: number; qx: number; qy: number; qz: number; qw: number } | null;
  pose_age_s: number | null;
  pose_stale: boolean;
  localization_ok: boolean;
  joints?: number[] | null;
  cloud_xyz?: Float32Array;
  cloud_pose?: TelemetryState['pose'];
  cmd_subscribers?: number;
  battery: {
    percentage: number | null;
    voltage: number | null;
    age_s: number | null;
    stale: boolean;
    warning: boolean;
  };
  imu: {
    yaw_rate: number | null;
    age_s: number | null;
    stale: boolean;
  };
  cameras: Record<string, CameraMeta>;
  perception: {
    toggles: Record<string, boolean>;
    fresh?: boolean;
    error?: string | null;
    inference_fps: number;
    inference_ms: number;
    detections: Detection[];
  };
  topics: TopicStat[];
  thresholds: {
    telemetry_stale_s: number;
    video_frozen_s: number;
    teleop_watchdog_ms: number;
  };
}

export interface Finding {
  id: string;
  title: string;
  category: string;
  payload: string;
  confidence: number | null;
  notes: string;
  source_camera: string;
  image_filename: string | null;
  image_data_url: string | null;
  pose: Record<string, number> | null;
  created_at: string;
  updated_at: string;
  confirmed: boolean;
}

export interface BackendState {
  authority: AuthorityState;
  telemetry: TelemetryState;
  capabilities: Record<string, boolean>;
  session: {
    session_id: string;
    saved_to_disk: boolean;
    findings_count: number;
  };
}
