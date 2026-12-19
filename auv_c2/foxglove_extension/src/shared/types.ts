// Message shapes of auv_interfaces as Foxglove / Lichtblick decode them
// (ROS 2 CDR). Keep in sync with auv_interfaces/msg/*.msg.

export type RosTime = { sec: number; nsec?: number; nanosec?: number };
export type Header = { stamp: RosTime; frame_id: string };
export type NumArray = ArrayLike<number>;

export type GeoWaypoint = { name: string; latitude: number; longitude: number };

export type MissionSquare = {
  name: string;
  latitude: number;
  longitude: number;
  size_m: number;
  rotation_deg: number;
};

export type MissionPlan = {
  header: Header;
  plan_id: number;
  waypoints: GeoWaypoint[];
  squares: MissionSquare[];
  start: GeoWaypoint;
  finish: GeoWaypoint;
  finish_radius_m: number;
};

export const EventType = {
  PLAN_UPLOADED: 0,
  MISSION_STARTED: 1,
  MISSION_ABORTED: 2,
  SQUARE_ENTERED: 3,
  SQUARE_EXITED: 4,
  SURFACED: 5,
  DIVED: 6,
  TARGET_DETECTED: 7,
  FINISH_REACHED: 8,
  TIME_LIMIT: 9,
  MISSION_RESET: 10,
  INFO: 11,
  WARNING: 12,
} as const;

export type MissionEvent = {
  header: Header;
  type: number;
  square: string;
  mission_time_s: number;
  latitude: number;
  longitude: number;
  text: string;
};

export type MissionEventLog = { header: Header; events: MissionEvent[] };

export const MissionState = { IDLE: 0, READY: 1, RUNNING: 2, FINISHED: 3, ABORTED: 4 } as const;

export type MissionStatus = {
  header: Header;
  state: number;
  state_text: string;
  simulation: boolean;
  plan_id: number;
  plan_loaded: boolean;
  elapsed_s: number;
  time_limit_s: number;
  position_valid: boolean;
  datum_source: string;
  current_square: string;
  square_names: string[];
  square_entered: boolean[];
  square_entry_time_s: NumArray;
  square_surfaced: boolean[];
  surfaced: boolean;
  surface_count: number;
  surface_time_s: number;
  target_detected: boolean;
  target_square: string;
  distance_to_finish_m: number;
  finish_reached: boolean;
  trail_frozen: boolean;
};

export type VehicleTelemetry = {
  header: Header;
  position_valid: boolean;
  latitude: number;
  longitude: number;
  east_m: number;
  north_m: number;
  position_source: string;
  heading_deg: number;
  altitude_valid: boolean;
  altitude_m: number;
  depth_m: number;
  speed_mps: number;
  odom_age_s: number;
};

export type GeoTrail = {
  header: Header;
  latitudes: NumArray;
  longitudes: NumArray;
  mission_times_s: NumArray;
  frozen: boolean;
};

export type CompressedImage = { header: Header; format: string; data: Uint8Array };

export type TargetDetection = {
  header: Header;
  mission_time_s: number;
  class_name: string;
  confidence: number;
  bbox_x: number;
  bbox_y: number;
  bbox_width: number;
  bbox_height: number;
  image_width: number;
  image_height: number;
  image: CompressedImage;
  latitude: number;
  longitude: number;
  east_m: number;
  north_m: number;
  location_method: string;
  square: string;
};

export type TriggerResponse = { success: boolean; message: string };
export type UploadResponse = { success: boolean; message: string; plan_id: number };
