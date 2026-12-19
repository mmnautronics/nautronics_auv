#!/usr/bin/env python3
"""C2 bridge: the vehicle side of the Command & Control (K-K) software.

Runs ON THE VEHICLE next to the autonomy stack and is the only thing the
Foxglove / Lichtblick UI talks to (through foxglove_bridge over the tether):

* turns the EKF odometry into a WGS84 position, heading, depth and altitude;
* keeps the trail and freezes it at the finish point;
* detects square entries, surfacing and the finish, and logs them as events;
* confirms the target detection and records the snapshot, time, estimated
  position and square;
* serves upload-plan / start / abort / reset for the UI.

It never generates data of its own: every number on the C2 screen comes from
a vehicle sensor or estimator topic (spec 7.3.1 "Veri Doğruluğu"). The
autonomy runs onboard; the UI only uploads the plan before the start and
sends Start / Abort.

The logic lives in the ROS-free modules (monitor, plan, geo, detection) and
is unit-tested in test/.
"""

from __future__ import annotations

import collections
import datetime
import json
import math
import os

import rclpy
from auv_interfaces.msg import (DetectionArray, GeoTrail, GeoWaypoint, MissionEvent,
                                MissionEventLog, MissionPlan, MissionSquare, MissionStatus,
                                TargetDetection, VehicleTelemetry)
from auv_interfaces.srv import UploadMission
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, NavSatFix, NavSatStatus, Range
from std_msgs.msg import Empty
from std_srvs.srv import SetBool, Trigger

from . import monitor as mon
from .annotate import annotate_snapshot, format_latlon
from .detection import CameraModel, Candidate, estimate_object_enu, TargetConfirmer
from .geo import Anchor, enu_yaw_to_compass_deg, LocalFrame
from .monitor import MissionMonitor, MonitorConfig, mmss
from .plan import Plan, Square, validate_plan, Waypoint

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENTS_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
DATUM_MODES = ('start_point', 'gps', 'fixed')


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class C2Bridge(Node):

    def __init__(self):
        super().__init__('c2_bridge')
        p = self._declare_parameters()
        self.p = p
        if p['datum_mode'] not in DATUM_MODES:
            raise ValueError(f"datum_mode must be one of {DATUM_MODES}, got {p['datum_mode']}")

        self.monitor = MissionMonitor(MonitorConfig(
            time_limit_s=p['time_limit_s'],
            surface_depth_m=p['surface_depth_m'],
            surface_hysteresis_m=p['surface_hysteresis_m'],
            surface_debounce_s=p['surface_debounce_s'],
            square_exit_margin_m=p['square_exit_margin_m'],
            finish_trigger=p['finish_trigger'],
            finish_arm_margin_m=p['finish_arm_margin_m'],
            trail_min_spacing_m=p['trail_min_spacing_m'],
            trail_max_points=p['trail_max_points'],
        ))
        self.confirmer = TargetConfirmer(p['target_classes'], p['min_confidence'],
                                         p['min_consecutive'], p['max_gap_s'])
        self.simulation = bool(self.get_parameter('use_sim_time').value)

        self.frame: LocalFrame | None = None
        self.anchor: Anchor | None = None
        self.datum_source = ''
        if p['datum_mode'] == 'fixed':
            self.frame = LocalFrame(p['fixed_datum_lat'], p['fixed_datum_lon'])
            self.anchor = Anchor(0.0, 0.0, 0.0, 0.0, p['frame_rotation_deg'])
            self.datum_source = 'fixed'

        self.plan_msg: MissionPlan | None = None
        self.plan_id = 0
        self.odom = None           # (x, y, z, yaw, speed, receipt time)
        self.altitude = None       # (metres, receipt time)
        self.depth_override = None
        self.gps_fix: NavSatFix | None = None
        self.gps_time = None
        self.camera_model: CameraModel | None = None
        self.images = collections.deque(maxlen=max(1, p['image_buffer']))
        self.detection_msg: TargetDetection | None = None
        self.published_events = 0
        self.last_trail_sent = (-1, None)
        self.last_trail_time = -1e9
        self.last_republish = -1e9

        self._make_publishers()
        self._make_subscriptions()
        self._make_services()
        self.create_timer(1.0 / max(0.5, p['publish_rate_hz']), self._on_timer)

        self._load_initial_plan()
        self._publish_event_log()
        self._publish_status()
        self.get_logger().info(
            f"C2 bridge hazır (datum={p['datum_mode']}, finish={p['finish_trigger']}, "
            f"{'SİMÜLASYON' if self.simulation else 'GERÇEK ARAÇ'})")

    # ================================================================ setup
    def _declare_parameters(self) -> dict:
        defaults = {
            # inputs
            'odom_topic': '/odometry/filtered',
            'odom_timeout_s': 1.0,
            'odom_surface_z': 0.0,         # odom z at the water surface (depth = surface_z - z)
            'depth_topic': '',             # optional std_msgs/Float64, positive down
            'altitude_source': 'dvl',      # dvl | range | none
            'dvl_topic': '/waterlinked_dvl_driver/velocity_report',
            'range_topic': '/sonar',
            'altitude_timeout_s': 2.0,
            'gps_topic': '',               # sensor_msgs/NavSatFix, for datum_mode gps
            'gps_timeout_s': 2.0,
            'image_topic': '/camera/front',
            'image_buffer': 30,
            'camera_info_topic': '/camera/front/camera_info',
            'camera_orientation': 'forward',  # forward | down
            'camera_offset_fwd_m': 0.0,
            # live camera for the UI: JPEG preview so the tether is not flooded
            'camera_preview_rate_hz': 10.0,   # 0 disables /c2/camera/compressed
            'camera_preview_max_width': 640,
            'camera_preview_quality': 70,
            'detections_topic': '/yolo/detections',
            'mission_finished_topic': '/mission/finished',
            # geo
            'datum_mode': 'start_point',   # start_point | gps | fixed
            'fixed_datum_lat': 0.0,
            'fixed_datum_lon': 0.0,
            'frame_rotation_deg': 0.0,     # odom -> true east/north, CCW
            # mission rules
            'time_limit_s': 600.0,
            'surface_depth_m': 0.3,
            'surface_hysteresis_m': 0.2,
            'surface_debounce_s': 1.0,
            'square_exit_margin_m': 0.5,
            'finish_trigger': 'surface_in_radius',
            'finish_arm_margin_m': 1.0,
            'trail_min_spacing_m': 0.2,
            'trail_max_points': 20000,
            'trail_rate_hz': 2.0,
            'publish_rate_hz': 5.0,
            # Latched topics are also re-sent this often: a Foxglove/Lichtblick
            # panel opened after the bridge subscribed would otherwise miss them.
            'republish_period_s': 3.0,
            # detection
            'target_classes': [''],
            'min_confidence': 0.6,
            'min_consecutive': 5,
            'max_gap_s': 1.0,
            'detect_only_when_running': True,
            'jpeg_quality': 85,
            # abort
            'abort_setbool_services': ['/rc_output/enable'],
            'abort_disarm': True,
            'arm_service': '/arm',
            # plan persistence
            'plan_file': '',
            'plan_store_path': '~/.ros/auv_c2_last_plan.json',
        }
        out = {}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
            out[name] = self.get_parameter(name).value
        out['target_classes'] = [c for c in out['target_classes'] if c]
        return out

    def _make_publishers(self):
        self.pub_telemetry = self.create_publisher(VehicleTelemetry, '/c2/telemetry', 10)
        self.pub_fix = self.create_publisher(NavSatFix, '/c2/fix', 10)
        self.pub_status = self.create_publisher(MissionStatus, '/c2/status', LATCHED)
        self.pub_trail = self.create_publisher(GeoTrail, '/c2/trail', LATCHED)
        self.pub_event = self.create_publisher(MissionEvent, '/c2/events', EVENTS_QOS)
        self.pub_event_log = self.create_publisher(MissionEventLog, '/c2/event_log', LATCHED)
        self.pub_plan = self.create_publisher(MissionPlan, '/c2/mission_plan', LATCHED)
        self.pub_route_local = self.create_publisher(Path, '/c2/route_local', LATCHED)
        self.pub_detection = self.create_publisher(TargetDetection, '/c2/detection', LATCHED)
        self.pub_detection_image = self.create_publisher(
            CompressedImage, '/c2/detection/image', LATCHED)
        self.pub_camera = self.create_publisher(CompressedImage, '/c2/camera/compressed',
                                                qos_profile_sensor_data)
        self.last_preview = -1e9

    def _make_subscriptions(self):
        p = self.p
        self.create_subscription(Odometry, p['odom_topic'], self._on_odom, 20)
        if p['depth_topic']:
            from std_msgs.msg import Float64
            self.create_subscription(Float64, p['depth_topic'], self._on_depth, 10)
        if p['altitude_source'] == 'dvl':
            from marine_acoustic_msgs.msg import Dvl
            self.create_subscription(Dvl, p['dvl_topic'], self._on_dvl, qos_profile_sensor_data)
        elif p['altitude_source'] == 'range':
            self.create_subscription(Range, p['range_topic'], self._on_range,
                                     qos_profile_sensor_data)
        if p['gps_topic']:
            self.create_subscription(NavSatFix, p['gps_topic'], self._on_gps,
                                     qos_profile_sensor_data)
        if p['image_topic']:
            if p['image_topic'].endswith('/compressed'):
                self.create_subscription(CompressedImage, p['image_topic'], self._on_image,
                                         qos_profile_sensor_data)
            else:
                self.create_subscription(Image, p['image_topic'], self._on_image,
                                         qos_profile_sensor_data)
        if p['camera_info_topic']:
            self.create_subscription(CameraInfo, p['camera_info_topic'], self._on_camera_info,
                                     qos_profile_sensor_data)
        self.create_subscription(DetectionArray, p['detections_topic'], self._on_detections,
                                 qos_profile_sensor_data)
        if p['mission_finished_topic']:
            self.create_subscription(Empty, p['mission_finished_topic'],
                                     self._on_mission_finished, 10)

    def _make_services(self):
        self.create_service(UploadMission, '/c2/upload_mission', self._srv_upload)
        self.create_service(Trigger, '/c2/start_mission', self._srv_start)
        self.create_service(Trigger, '/c2/abort_mission', self._srv_abort)
        self.create_service(Trigger, '/c2/reset_mission', self._srv_reset)
        self.abort_clients = [self.create_client(SetBool, name)
                              for name in self.p['abort_setbool_services'] if name]
        self.arm_client = self.create_client(SetBool, self.p['arm_service'])

    # ================================================================ helpers
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_fresh(self, now: float) -> bool:
        return self.odom is not None and now - self.odom[5] <= self.p['odom_timeout_s']

    def depth(self) -> float | None:
        if self.depth_override is not None:
            return self.depth_override
        if self.odom is None:
            return None
        return self.p['odom_surface_z'] - self.odom[2]

    def enu(self) -> tuple[float, float] | None:
        if self.odom is None or self.anchor is None:
            return None
        return self.anchor.odom_to_enu(self.odom[0], self.odom[1])

    def heading_deg(self) -> float:
        if self.odom is None:
            return math.nan
        return enu_yaw_to_compass_deg(self.odom[3] + math.radians(self.p['frame_rotation_deg']))

    def altitude_m(self, now: float) -> float | None:
        if self.altitude is None or now - self.altitude[1] > self.p['altitude_timeout_s']:
            return None
        return self.altitude[0]

    def latlon(self, east: float, north: float) -> tuple[float, float]:
        if self.frame is None or not (math.isfinite(east) and math.isfinite(north)):
            return math.nan, math.nan
        return self.frame.to_geo(east, north)

    def _set_anchor(self, now: float, reason: str) -> str:
        """Tie the odometry frame to the plan frame. Returns a log line."""
        if self.odom is None or self.frame is None or self.p['datum_mode'] == 'fixed':
            return ''
        x, y = self.odom[0], self.odom[1]
        rot = self.p['frame_rotation_deg']
        fix = self.gps_fix
        if (self.p['datum_mode'] == 'gps' and fix is not None
                and now - self.gps_time <= self.p['gps_timeout_s']
                and fix.status.status >= NavSatStatus.STATUS_FIX):
            e, n = self.frame.to_enu(fix.latitude, fix.longitude)
            self.anchor = Anchor(x, y, e, n, rot)
            self.datum_source = 'gps'
            return f'Datum GPS ile bağlandı ({reason}): {format_latlon(fix.latitude, fix.longitude)}'
        self.anchor = Anchor(x, y, 0.0, 0.0, rot)
        self.datum_source = 'start_point'
        note = ' (GPS yok, başlangıç noktası kullanıldı)' if self.p['datum_mode'] == 'gps' else ''
        return f'Datum başlangıç noktasına bağlandı ({reason}){note}'

    # ================================================================ inputs
    def _on_odom(self, msg: Odometry):
        now = self.now()
        p, t = msg.pose.pose.position, msg.twist.twist.linear
        self.odom = (p.x, p.y, p.z, yaw_from_quaternion(msg.pose.pose.orientation),
                     math.hypot(t.x, t.y), now)
        en = self.enu()
        if en is not None and self.monitor.plan is not None:
            events = self.monitor.update(now, en[0], en[1], self.depth())
            self._publish_events(events)

    def _on_depth(self, msg):
        self.depth_override = float(msg.data)

    def _on_dvl(self, msg):
        if msg.altitude > 0.0 and math.isfinite(msg.altitude):
            self.altitude = (float(msg.altitude), self.now())

    def _on_range(self, msg: Range):
        r = float(msg.range)
        if math.isfinite(r) and msg.min_range <= r <= msg.max_range:
            self.altitude = (r, self.now())

    def _on_gps(self, msg: NavSatFix):
        self.gps_fix = msg
        self.gps_time = self.now()

    def _on_image(self, msg):
        self.images.append((stamp_to_sec(msg.header.stamp), msg))
        rate = self.p['camera_preview_rate_hz']
        now = self.now()
        if rate <= 0.0 or now - self.last_preview < 1.0 / rate:
            return
        if self.pub_camera.get_subscription_count() == 0:
            return
        self.last_preview = now
        preview = self._encode(msg, None, self.p['camera_preview_max_width'],
                               self.p['camera_preview_quality'])
        if preview is not None:
            self.pub_camera.publish(preview)

    def _to_bgr(self, frame_msg):
        import cv2
        import numpy as np
        if isinstance(frame_msg, CompressedImage):
            return cv2.imdecode(np.frombuffer(bytes(frame_msg.data), np.uint8), cv2.IMREAD_COLOR)
        from cv_bridge import CvBridge
        return CvBridge().imgmsg_to_cv2(frame_msg, 'bgr8')

    def _encode(self, frame_msg, draw, max_width: int, quality: int) -> CompressedImage | None:
        """Camera frame -> JPEG CompressedImage, optionally drawn on by draw(bgr)."""
        try:
            import cv2
            bgr = self._to_bgr(frame_msg)
            if bgr is None:
                return None
            if draw is not None:
                bgr = draw(bgr)
            if max_width > 0 and bgr.shape[1] > max_width:
                scale = max_width / bgr.shape[1]
                bgr = cv2.resize(bgr, (max_width, int(round(bgr.shape[0] * scale))),
                                 interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
            if not ok:
                return None
        except Exception as exc:  # noqa: BLE001 - a broken frame must not kill the node
            self.get_logger().error(f'Görüntü kodlanamadı: {exc!r}', throttle_duration_sec=5.0)
            return None
        self._last_encoded_size = (int(bgr.shape[1]), int(bgr.shape[0]))
        out = CompressedImage()
        out.header = frame_msg.header
        out.format = 'jpeg'
        out.data = buf.tobytes()
        return out

    def _on_camera_info(self, msg: CameraInfo):
        self.camera_model = CameraModel.from_k(list(msg.k))

    def _on_mission_finished(self, _msg):
        if self.monitor.external_finish(self.now()):
            self._publish_events([])
            self._publish_trail(force=True)
            self._publish_status()

    def _on_detections(self, msg: DetectionArray):
        if self.monitor.target_detected or self.monitor.plan is None:
            return
        if self.p['detect_only_when_running'] and not self.monitor.running:
            return
        stamp = stamp_to_sec(msg.header.stamp)
        cands = []
        for d in msg.detections:
            bearing = self.camera_model.bearing(d.bbox_center_x) if self.camera_model else 0.0
            cands.append(Candidate(stamp, d.class_name, float(d.confidence),
                                   float(d.bbox_center_x), float(d.bbox_center_y),
                                   float(d.bbox_width), float(d.bbox_height),
                                   float(d.distance), bearing))
        hit = self.confirmer.feed(stamp, cands)
        if hit is not None:
            self._record_detection(hit, msg.header)

    # ================================================================ detection record
    def _record_detection(self, cand: Candidate, header):
        now = self.now()
        en = self.enu()
        if en is None:
            self.get_logger().warn('Tespit var ama araç konumu yok; kayıt bekletiliyor')
            self.confirmer.reset()
            return
        e, n, method = estimate_object_enu(
            en, self.heading_deg(), cand, self.p['camera_orientation'], self.camera_model,
            self.altitude_m(now), self.p['camera_offset_fwd_m'])
        event, square = self.monitor.report_detection(now, e, n, cand.class_name)
        lat, lon = self.latlon(e, n)

        det = TargetDetection()
        det.header = header
        det.mission_time_s = float(event.mission_time)
        det.class_name = cand.class_name
        det.confidence = float(cand.confidence)
        x, y, w, h = cand.bbox_xywh
        det.bbox_x, det.bbox_y, det.bbox_width, det.bbox_height = (float(x), float(y),
                                                                   float(w), float(h))
        det.latitude, det.longitude = float(lat), float(lon)
        det.east_m, det.north_m = float(e), float(n)
        det.location_method = method
        det.square = square

        when = f'Tespit ani: {mmss(event.mission_time)}'
        if not self.simulation:  # sim time is not a wall clock
            stamp = stamp_to_sec(header.stamp)
            when += f" (saat {datetime.datetime.fromtimestamp(stamp).strftime('%H:%M:%S')})"
        lines = [when,
                 f'Tahmini konum: {format_latlon(lat, lon)}',
                 f"Kare: {square or 'kare disinda'}"]
        if self.simulation:
            lines.append('SIMULASYON')
        image = self._snapshot(header, cand, lines)
        if image is not None:
            det.image = image
            det.image_width, det.image_height = self._snapshot_size
            self.pub_detection_image.publish(image)
        else:
            self.get_logger().warn('Tespit anına ait kamera karesi bulunamadı')
        self.detection_msg = det
        self.pub_detection.publish(det)
        self._publish_events([])
        self._publish_status()
        self.get_logger().info(f'TESPİT: {cand.class_name} {cand.confidence:.2f} -> '
                               f'{square or "kare dışı"} ({method})')

    def _snapshot(self, header, cand: Candidate, lines) -> CompressedImage | None:
        if not self.images:
            return None
        target = stamp_to_sec(header.stamp)
        stamp, frame_msg = min(self.images, key=lambda item: abs(item[0] - target))
        if abs(stamp - target) > 0.5:
            self.get_logger().warn(f'En yakın kare {stamp - target:+.2f} s uzakta')
        label = f'{cand.class_name} {cand.confidence:.2f}'
        out = self._encode(frame_msg,
                           lambda bgr: annotate_snapshot(bgr, cand.bbox_xywh, label, lines),
                           0, self.p['jpeg_quality'])
        if out is not None:
            self._snapshot_size = self._last_encoded_size
        return out

    # ================================================================ services
    def _srv_upload(self, request, response):
        now = self.now()
        try:
            plan = self._plan_from_msg(request.plan)
        except (ValueError, TypeError) as exc:
            response.success, response.message = False, f'plan okunamadı: {exc}'
            return response
        ok, message = self._apply_plan(plan, now, source='UI')
        response.success, response.message, response.plan_id = ok, message, self.plan_id
        return response

    def _srv_start(self, _request, response):
        now = self.now()
        if not self.odom_fresh(now):
            response.success, response.message = False, 'odometri yok/eski: görev başlatılamaz'
            return response
        if self.monitor.state == mon.READY:
            line = self._set_anchor(now, 'başlatma')
            if line:
                self.monitor.events.append(mon.Event(mon.INFO, now, -1.0, line))
            en = self.enu()
            if en is not None:
                self.monitor.update(now, en[0], en[1], self.depth())
        ok, message = self.monitor.start(now)
        if ok:
            self.confirmer.reset()
            self._publish_route_local()
        self._after_command()
        response.success, response.message = ok, message
        return response

    def _srv_abort(self, _request, response):
        now = self.now()
        ok, message = self.monitor.abort(now, 'K-K')
        # Stop the thrusters whatever the mission state: the button must always work.
        for client in self.abort_clients:
            if client.service_is_ready():
                client.call_async(SetBool.Request(data=False))
            else:
                self.get_logger().error(f'İptal: {client.srv_name} servisi yok')
        if self.p['abort_disarm'] and self.arm_client.service_is_ready():
            self.arm_client.call_async(SetBool.Request(data=False))
        if not ok:
            message = f'{message}; motorlar yine de durduruldu'
            ok = True
        self._after_command()
        self.get_logger().warn('GÖREV İPTAL (K-K)')
        response.success, response.message = ok, message
        return response

    def _srv_reset(self, _request, response):
        ok, message = self.monitor.reset(self.now())
        if ok:
            self.confirmer.reset()
            self.detection_msg = None
            self.published_events = 0
            self.pub_detection.publish(TargetDetection())
            self.pub_detection_image.publish(CompressedImage())
        self._after_command()
        response.success, response.message = ok, message
        return response

    def _after_command(self):
        self._publish_events([])
        self._publish_trail(force=True)
        self._publish_status()

    # ================================================================ plan
    def _plan_from_msg(self, msg: MissionPlan) -> Plan:
        def wp(w):
            return Waypoint(w.name, float(w.latitude), float(w.longitude))

        return Plan(
            waypoints=[wp(w) for w in msg.waypoints],
            squares=[Square(s.name, float(s.latitude), float(s.longitude), float(s.size_m),
                            float(s.rotation_deg)) for s in msg.squares],
            start=wp(msg.start),
            finish=wp(msg.finish),
            finish_radius_m=float(msg.finish_radius_m) if msg.finish_radius_m > 0 else 4.0,
        )

    def _plan_to_msg(self, plan: Plan) -> MissionPlan:
        def wp(w):
            return GeoWaypoint(name=w.name, latitude=w.lat, longitude=w.lon)

        msg = MissionPlan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.plan_id = self.plan_id
        msg.waypoints = [wp(w) for w in plan.waypoints]
        msg.squares = [MissionSquare(name=s.name, latitude=s.lat, longitude=s.lon,
                                     size_m=s.size_m, rotation_deg=s.rotation_deg)
                       for s in plan.squares]
        msg.start = wp(plan.start)
        msg.finish = wp(plan.finish)
        msg.finish_radius_m = plan.finish_radius_m
        return msg

    def _apply_plan(self, plan: Plan, now: float, source: str) -> tuple[bool, str]:
        if self.monitor.running:
            return False, 'görev sürerken plan değiştirilemez (şartname 7.2.2)'
        errors, warnings = validate_plan(plan)
        if errors:
            return False, '; '.join(errors)
        if self.p['datum_mode'] != 'fixed':
            self.frame = plan.frame()
        ok, message = self.monitor.set_plan(plan, now, self.frame)
        if not ok:
            return False, message
        self.plan_id += 1
        anchor_line = self._set_anchor(now, 'plan yükleme')
        if anchor_line:
            self.monitor.events.append(mon.Event(mon.INFO, now, -1.0, anchor_line))
        for w in warnings:
            self.monitor.events.append(mon.Event(mon.WARNING, now, -1.0, f'Plan uyarısı: {w}'))
        self.plan_msg = self._plan_to_msg(plan)
        self.pub_plan.publish(self.plan_msg)
        self._publish_route_local()
        self._store_plan(plan)
        self._after_command()
        self.get_logger().info(f'Plan #{self.plan_id} yüklendi ({source})')
        text = f'plan #{self.plan_id} yüklendi'
        return True, text + (f" (uyarı: {'; '.join(warnings)})" if warnings else '')

    def _publish_route_local(self):
        """The route in the odometry frame, for the onboard mission tree."""
        if self.plan_msg is None or self.anchor is None or self.frame is None:
            return
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'
        for w in self.plan_msg.waypoints:
            x, y = self.anchor.enu_to_odom(*self.frame.to_enu(w.latitude, w.longitude))
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.pub_route_local.publish(path)

    def _store_plan(self, plan: Plan):
        path = os.path.expanduser(self.p['plan_store_path'])
        if not path:
            return
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as f:
                f.write(plan.to_json())
        except OSError as exc:
            self.get_logger().warn(f'Plan kaydedilemedi ({path}): {exc}')

    def _load_initial_plan(self):
        """A plan prepared before the match (plan_file), else the last uploaded one."""
        for path, source in ((self.p['plan_file'], 'plan_file'),
                             (self.p['plan_store_path'], 'son yüklenen')):
            path = os.path.expanduser(path or '')
            if not path or not os.path.isfile(path):
                continue
            try:
                with open(path, encoding='utf-8') as f:
                    text = f.read()
                if path.endswith(('.yaml', '.yml')):
                    import yaml
                    plan = Plan.from_dict(yaml.safe_load(text))
                else:
                    plan = Plan.from_dict(json.loads(text))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.get_logger().error(f'Plan okunamadı ({path}): {exc}')
                continue
            ok, message = self._apply_plan(plan, self.now(), source)
            if ok:
                return
            self.get_logger().error(f'Plan reddedildi ({path}): {message}')

    # ================================================================ outputs
    def _on_timer(self):
        now = self.now()
        self._publish_events(self.monitor.tick(now))
        self._publish_telemetry(now)
        self._publish_status()
        if now - self.last_trail_time >= 1.0 / max(0.1, self.p['trail_rate_hz']):
            self._publish_trail()
        period = self.p['republish_period_s']
        if period > 0.0 and now - self.last_republish >= period:
            self.last_republish = now
            self._republish_latched()

    def _republish_latched(self):
        self._publish_trail(force=True)
        self._publish_event_log()
        if self.plan_msg is not None:
            self.pub_plan.publish(self.plan_msg)
        if self.detection_msg is not None:
            self.pub_detection.publish(self.detection_msg)
            if self.detection_msg.image.data:
                self.pub_detection_image.publish(self.detection_msg.image)

    def _publish_telemetry(self, now: float):
        msg = VehicleTelemetry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'wgs84'
        fresh = self.odom_fresh(now)
        en = self.enu() if fresh else None
        msg.position_valid = en is not None and self.frame is not None
        if msg.position_valid:
            msg.east_m, msg.north_m = en
            msg.latitude, msg.longitude = self.latlon(*en)
        else:
            msg.east_m = msg.north_m = msg.latitude = msg.longitude = math.nan
        msg.position_source = f'EKF ({self.p["odom_topic"]}), datum: {self.datum_source or "-"}'
        msg.heading_deg = self.heading_deg() if fresh else math.nan
        alt = self.altitude_m(now)
        msg.altitude_valid = alt is not None
        msg.altitude_m = alt if alt is not None else math.nan
        depth = self.depth() if fresh else None
        msg.depth_m = depth if depth is not None else math.nan
        msg.speed_mps = self.odom[4] if fresh else math.nan
        msg.odom_age_s = now - self.odom[5] if self.odom is not None else math.inf
        self.pub_telemetry.publish(msg)

        if msg.position_valid:
            fix = NavSatFix()
            fix.header = msg.header
            fix.header.frame_id = 'base_link'
            # Dead-reckoned estimate, not a GNSS fix: say so in the status.
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.status.service = NavSatStatus.SERVICE_GPS if self.datum_source == 'gps' else 0
            fix.latitude, fix.longitude = msg.latitude, msg.longitude
            fix.altitude = -msg.depth_m if math.isfinite(msg.depth_m) else 0.0
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            self.pub_fix.publish(fix)

    def _publish_status(self):
        now = self.now()
        snap = self.monitor.snapshot(now, self.odom_fresh(now) and self.anchor is not None)
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = snap.state
        msg.state_text = mon.STATE_TEXT.get(snap.state, '?')
        msg.simulation = self.simulation
        msg.plan_id = self.plan_id
        msg.plan_loaded = snap.plan_loaded
        msg.elapsed_s = float(snap.elapsed)
        msg.time_limit_s = float(self.p['time_limit_s'])
        msg.position_valid = snap.position_valid
        msg.datum_source = self.datum_source
        msg.current_square = snap.current_square
        msg.square_names = [s[0] for s in snap.squares]
        msg.square_entered = [bool(s[1]) for s in snap.squares]
        msg.square_entry_time_s = [float(s[2]) for s in snap.squares]
        msg.square_surfaced = [bool(s[3]) for s in snap.squares]
        msg.surfaced = snap.surfaced
        msg.surface_count = snap.surface_count
        msg.surface_time_s = float(snap.surface_time)
        msg.target_detected = snap.target_detected
        msg.target_square = snap.target_square
        msg.distance_to_finish_m = float(snap.distance_to_finish)
        msg.finish_reached = snap.finish_reached
        msg.trail_frozen = snap.trail_frozen
        self.pub_status.publish(msg)

    def _publish_trail(self, force=False):
        trail = self.monitor.trail
        key = (len(trail), self.monitor.trail_frozen)
        if not force and key == self.last_trail_sent:
            return
        self.last_trail_sent = key
        self.last_trail_time = self.now()
        msg = GeoTrail()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'wgs84'
        lats, lons = [], []
        for pt in trail:
            lat, lon = self.latlon(pt.east, pt.north)
            lats.append(lat)
            lons.append(lon)
        msg.latitudes, msg.longitudes = lats, lons
        msg.mission_times_s = [float(pt.mission_time) for pt in trail]
        msg.frozen = self.monitor.trail_frozen
        self.pub_trail.publish(msg)

    def _event_msg(self, ev: mon.Event) -> MissionEvent:
        msg = MissionEvent()
        sec = int(ev.stamp)
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, int((ev.stamp - sec) * 1e9)
        msg.type = ev.type
        msg.square = ev.square
        msg.mission_time_s = float(ev.mission_time)
        msg.latitude, msg.longitude = self.latlon(ev.east, ev.north)
        msg.text = ev.text
        return msg

    def _publish_events(self, _new_events):
        """Publish every monitor event not sent yet, then the whole log."""
        events = self.monitor.events
        if self.published_events > len(events):   # log was reset
            self.published_events = 0
        if self.published_events == len(events):
            return
        for ev in events[self.published_events:]:
            msg = self._event_msg(ev)
            self.pub_event.publish(msg)
            if ev.type in (mon.WARNING, mon.MISSION_ABORTED, mon.TIME_LIMIT):
                self.get_logger().warn(ev.text)
            else:
                self.get_logger().info(ev.text)
        self.published_events = len(events)
        self._publish_event_log()

    def _publish_event_log(self):
        log = MissionEventLog()
        log.header.stamp = self.get_clock().now().to_msg()
        log.events = [self._event_msg(ev) for ev in self.monitor.events]
        self.pub_event_log.publish(log)


def main(args=None):
    rclpy.init(args=args)
    node = C2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
