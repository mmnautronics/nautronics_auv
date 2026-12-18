#!/usr/bin/env python3
"""Path follower: nokta listesini duz cizgilerle takip eder.

waypoint_follower'daki PID'leri aynen kullanir; tek farki hedefi
parametrelerden degil, yol uzerindeki havuc noktasindan almasidir.

Etkinlestirildiginde yolun ilk noktasi aracin o anki konumu olur, sonra
`waypoints` listesindeki noktalar gelir. Ilk nokta aracin tam ustunde ve
daha derinde verilirse (or. [0, 0, -1]) arac once oldugu yerde dalar.

waypoints duz bir listedir: [x1, y1, z1, x2, y2, z2, ...] (odom, ENU, metre).
"""

import math

from auv_planning.path import Path
from auv_planning.waypoint_follower import WaypointFollower, run


class PathFollower(WaypointFollower):

    def __init__(self):
        super().__init__('path_follower')
        self.declare_parameter('waypoints', [0.0])      # [x1, y1, z1, x2, ...]
        self.declare_parameter('lookahead', 1.0)        # havuc mesafesi [m]
        self.declare_parameter('switch_radius', 0.5)    # siradaki noktaya gecis [m]
        self.declare_parameter('align_before_move', True)
        self.declare_parameter('align_tol_deg', 20.0)
        self.path = None

    def on_enable(self):
        flat = [float(v) for v in self.p('waypoints')]
        if len(flat) < 3 or len(flat) % 3 != 0:
            self.get_logger().error(
                f'waypoints 3\'un kati uzunlukta olmali (x, y, z), {len(flat)} eleman var.')
            self.path = None
            return
        pts = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        x, y, z, yaw = self.pose
        self.path = Path([(x, y, z)] + pts, start_yaw=yaw)
        self.get_logger().info(
            f'Yol yuklendi: baslangic ({x:.2f}, {y:.2f}, {z:.2f}) + {len(pts)} nokta')
        for i, p in enumerate(pts, start=1):
            self.get_logger().info(f'  {i}: ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})')

    def get_target(self):
        if self.path is None:
            return None
        x, y, z, yaw = self.pose
        align_tol = (math.radians(float(self.p('align_tol_deg')))
                     if self.p('align_before_move') else None)
        cx, cy, cz, cyaw, event = self.path.update(
            x, y, z, yaw,
            lookahead=float(self.p('lookahead')),
            switch_radius=float(self.p('switch_radius')),
            tol_z=float(self.p('tol_z')),
            align_tol=align_tol)
        if event is not None:
            kind, i = event
            if kind == 'waypoint':
                self.get_logger().info(f'Nokta {i} gecildi, {i + 1}. noktaya gidiliyor.')
            else:
                self.get_logger().info(f'GOREV TAMAM: son nokta ({i}) ulasildi, tutuluyor.')
        return cx, cy, cz, cyaw


def main(args=None):
    run(PathFollower, args)


if __name__ == '__main__':
    main()
