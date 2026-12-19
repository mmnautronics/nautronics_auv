// Topic and service names published / served by auv_c2's c2_bridge node.
export const TOPIC = {
  telemetry: "/c2/telemetry",
  status: "/c2/status",
  trail: "/c2/trail",
  eventLog: "/c2/event_log",
  plan: "/c2/mission_plan",
  detection: "/c2/detection",
  detectionImage: "/c2/detection/image",
  camera: "/c2/camera/compressed",
} as const;

export const SERVICE = {
  upload: "/c2/upload_mission",
  start: "/c2/start_mission",
  abort: "/c2/abort_mission",
  reset: "/c2/reset_mission",
} as const;
