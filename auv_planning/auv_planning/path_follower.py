#!/usr/bin/env python3
"""Path follower: nokta listesini duz cizgilerle takip eder.

waypoint_follower'daki PID'leri aynen kullanir; tek farki hedefi
parametrelerden degil, yol uzerindeki havuc noktasindan almasidir.

Yolu iki yerden alabilir:
  1. /planner/path (nav_msgs/Path): mission dugumu boyle gonderir. Mesaj
     gelince dugum kendini etkinlestirir. Bos mesaj = dur ve devre disi kal.
  2. `waypoints` parametresi: elle test icin. [x1, y1, z1, x2, y2, z2, ...]

Her iki durumda da yolun ilk noktasi aracin o anki konumu olur. Ilk nokta
aracin tam ustunde ve daha derinde verilirse arac once oldugu yerde dalar.

Dikey mod: Path mesajinin header.frame_id'si 'bottom' ise noktalarin z'si
tabana yukseklik (irtifa), aksi halde ('odom') derinliktir. waypoints
parametresiyle verilen yol icin z_mode parametresi gecerlidir.

Durumunu /planner/status'a (std_msgs/String) yazar:
  IDLE                      devre disi ya da yol yok
  FOLLOWING <id> <i>/<n>    <id> numarali yolda, n parcanin i'incisinde
  DONE <id>                 yolun son noktasina varildi, orada tutuluyor
<id>, gelen Path mesajinin header.stamp'idir ("sn.nanosn"); elle verilen
yol icin "param".
"""

import math

from nav_msgs.msg import Path as PathMsg
from rclpy.parameter import Parameter
from std_msgs.msg import String

from auv_planning.path import Path
from auv_planning.waypoint_follower import WaypointFollower, run


def stamp_id(stamp):
    return f'{stamp.sec}.{stamp.nanosec:09d}'


class PathFollower(WaypointFollower):

    def __init__(self):
        super().__init__('path_follower')
        self.declare_parameter('waypoints', [0.0])      # [x1, y1, z1, x2, ...]
        self.declare_parameter('lookahead', 1.0)        # havuc mesafesi [m]
        self.declare_parameter('switch_radius', 0.5)    # siradaki noktaya gecis [m]
        self.declare_parameter('align_before_move', True)
        self.declare_parameter('align_tol_deg', 20.0)
        self.declare_parameter('path_topic', '/planner/path')
        self.declare_parameter('status_topic', '/planner/status')

        self.path = None
        self.path_id = ''
        self.pending = None     # (noktalar, id, mod): etkinlesince yuklenecek yol
        self.path_mode = 'depth'

        self.create_subscription(PathMsg, self.p('path_topic'), self.on_path, 10)
        self.status_pub = self.create_publisher(String, self.p('status_topic'), 10)
        self.create_timer(0.2, self.publish_status)

    # ---------------------------------------------------------------- yol al

    def on_path(self, msg):
        pid = stamp_id(msg.header.stamp)
        mode = 'altitude' if msg.header.frame_id == 'bottom' else 'depth'
        pts = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
               for p in msg.poses]
        if not pts:
            self.get_logger().info(f'Bos yol ({pid}): durup devre disi kaliniyor.')
            self.path = None
            self.pending = None
            self.set_enabled(False)
            return
        self.pending = (pts, pid, mode)
        if self.was_enabled and self.pose is not None:
            self.load_pending()          # zaten calisiyoruz: yolu hemen degistir
        else:
            self.set_enabled(True)       # on_enable() bir sonraki adimda yukler

    def set_enabled(self, value):
        self.set_parameters([Parameter('enabled', Parameter.Type.BOOL, bool(value))])

    def load(self, pts, pid, mode):
        x, y, z, yaw = self.pose
        # Irtifa modunda baslangic noktasinin z'si de irtifa olmali; ilk
        # noktanin irtifasi kullanilir (yol boyunca sabit irtifa).
        z0 = pts[0][2] if mode == 'altitude' else z
        self.path = Path([(x, y, z0)] + list(pts), start_yaw=yaw)
        self.path_id = pid
        self.path_mode = mode
        zname = 'irtifa' if mode == 'altitude' else 'derinlik'
        self.get_logger().info(
            f'Yol {pid} yuklendi ({zname} modu): baslangic ({x:.2f}, {y:.2f}, {z0:.2f}) '
            f'+ {len(pts)} nokta')
        for i, p in enumerate(pts, start=1):
            self.get_logger().info(f'  {i}: ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})')
        self.publish_status()

    def load_pending(self):
        pts, pid, mode = self.pending
        self.pending = None
        self.load(pts, pid, mode)

    def on_enable(self):
        if self.pending is not None:
            self.load_pending()
            return
        flat = [float(v) for v in self.p('waypoints')]
        if len(flat) < 3 or len(flat) % 3 != 0:
            self.get_logger().error(
                f'waypoints 3\'un kati uzunlukta olmali (x, y, z), {len(flat)} eleman var.')
            self.path = None
            return
        mode = 'altitude' if self.p('z_mode') == 'altitude' else 'depth'
        self.load([tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)], 'param', mode)

    # ---------------------------------------------------------------- takip

    def get_target(self):
        if self.path is None:
            return None
        x, y, z, yaw = self.pose
        if self.path_mode == 'altitude':
            # Nokta gecisinde irtifa karsilastirilir; DVL yoksa dikey kontrol atlanir.
            z_meas = self.altitude if self.altitude_ok() else None
        else:
            z_meas = z
        align_tol = (math.radians(float(self.p('align_tol_deg')))
                     if self.p('align_before_move') else None)
        cx, cy, cz, cyaw, event = self.path.update(
            x, y, z_meas, yaw,
            lookahead=float(self.p('lookahead')),
            switch_radius=float(self.p('switch_radius')),
            tol_z=float(self.p('tol_z')),
            align_tol=align_tol)
        if event is not None:
            kind, i = event
            if kind == 'waypoint':
                self.get_logger().info(f'Nokta {i} gecildi, {i + 1}. noktaya gidiliyor.')
            else:
                self.get_logger().info(f'YOL TAMAM: son nokta ({i}) ulasildi, tutuluyor.')
            self.publish_status()
        return cx, cy, cz, cyaw, self.path_mode

    def publish_status(self):
        if not self.p('enabled') or self.path is None:
            text = 'IDLE'
        elif self.path.done:
            text = f'DONE {self.path_id}'
        else:
            text = (f'FOLLOWING {self.path_id} '
                    f'{self.path.seg + 1}/{self.path.n_segments}')
        self.status_pub.publish(String(data=text))


def main(args=None):
    run(PathFollower, args)


if __name__ == '__main__':
    main()
