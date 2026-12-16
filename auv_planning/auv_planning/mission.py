#!/usr/bin/env python3
"""TEKNOFEST Ileri Kategori gorev dugumu (durum makinesi).

Akis:
  IDLE -> DIVE -> GOTO_SQ1 -> SEARCH_SQ1 -> GOTO_SQ2 -> SEARCH_SQ2
       -> GOTO_ARRIVAL -> SURFACE -> DONE

Her durumda path_follower'a /planner/path ile bir yol gonderir ve
/planner/status'ta o yol icin DONE gelmesini bekler. Kontrol path_follower'da;
bu dugum sadece "simdi nereye gidilecek" karar verir.

Her durumda gecerli kurallar:
  - Sure: kalan sure varisa yetmeyecekse arama birakilir, varisa gidilir.
    Sure tamamen biterse oldugu yerde yuzeye cikilir.
  - Geofence: arac sinirin disina cikarsa sinirin icine geri getirilir,
    sonra yarim kalan duruma devam edilir.
  - Yuzeye sadece varis noktasinda (ya da sure bitince) cikilir.

Dikey eksen: dalis derinlik modunda (cruise_z) yapilir. Sonraki seyir ve
arama cruise_mode'a gore ya derinlik (cruise_z) ya da irtifa (cruise_altitude,
DVL'nin tabana yuksekligi) modunda yapilir. Yuzeye cikis derinlik modundadir.

Baslatma:  ros2 param set /mission start true
Acil dur:  ros2 param set /mission abort true   (bos yol -> motorlar durur)
Tum koordinatlar odom cercevesinde (ENU, metre).
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from std_msgs.msg import String


def stamp_id(stamp):
    return f'{stamp.sec}.{stamp.nanosec:09d}'


def inside_fence(x, y, fence, margin=0.0):
    xmin, xmax, ymin, ymax = fence
    return (xmin + margin <= x <= xmax - margin) and (ymin + margin <= y <= ymax - margin)


def clamp_into_fence(x, y, fence, margin):
    xmin, xmax, ymin, ymax = fence
    return (min(max(x, xmin + margin), xmax - margin),
            min(max(y, ymin + margin), ymax - margin))


# Varisa kadar gidilen ve sure kontrolu yapilan durumlar
PRE_ARRIVAL = ('DIVE', 'GOTO_SQ1', 'SEARCH_SQ1', 'GOTO_SQ2', 'SEARCH_SQ2')
ACTIVE = PRE_ARRIVAL + ('GOTO_ARRIVAL', 'SURFACE', 'FENCE')


class Mission(Node):

    def __init__(self):
        super().__init__('mission')

        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('path_topic', '/planner/path')
        self.declare_parameter('status_topic', '/planner/status')
        self.declare_parameter('state_topic', '/mission/state')

        self.declare_parameter('start', False)
        self.declare_parameter('abort', False)

        # Gorev geometrisi [x, y] (odom)
        self.declare_parameter('square1', [0.0, 0.0])
        self.declare_parameter('square2', [0.0, 0.0])
        self.declare_parameter('arrival', [0.0, 0.0])
        self.declare_parameter('cruise_z', -1.0)        # dalis (ve derinlik modunda seyir) z
        self.declare_parameter('cruise_mode', 'altitude')   # 'altitude' ya da 'depth'
        self.declare_parameter('cruise_altitude', 1.0)  # irtifa modunda tabana yukseklik [m]
        self.declare_parameter('surface_z', 0.0)        # yuzeye cikista hedef z
        self.declare_parameter('search_time', 20.0)     # karede bekleme [s]

        # Sure
        self.declare_parameter('time_limit', 600.0)     # gorev suresi [s]
        self.declare_parameter('speed_estimate', 0.3)   # varis icin kotumser hiz [m/s]
        self.declare_parameter('surface_time', 20.0)    # yuzeye cikma payi [s]
        self.declare_parameter('time_margin', 30.0)     # ek guvenlik payi [s]

        # Geofence [xmin, xmax, ymin, ymax] (odom)
        self.declare_parameter('fence', [-100.0, 100.0, -100.0, 100.0])
        self.declare_parameter('fence_margin', 1.0)     # geri donulecek nokta icin pay [m]

        self.declare_parameter('resend_after', 2.0)     # cevap gelmezse yolu tekrar gonder [s]

        self.pose = None
        self.status = 'IDLE'
        self.state = 'IDLE'
        self.resume_state = None
        self.t_start = None
        self.t_state = None
        self.sent_id = None
        self.sent_msg = None
        self.t_sent = None
        self.t_done = None          # bu durumdaki yol ne zaman bitti
        self.last_stamp = None

        self.create_subscription(Odometry, self.p('odom_topic'), self.on_odom, 10)
        self.create_subscription(String, self.p('status_topic'), self.on_status, 10)
        self.path_pub = self.create_publisher(PathMsg, self.p('path_topic'), 10)
        self.state_pub = self.create_publisher(String, self.p('state_topic'), 10)

        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.report)

        self.check_config()

    def p(self, name):
        return self.get_parameter(name).value

    def xy(self, name):
        v = [float(a) for a in self.p(name)]
        return v[0], v[1]

    def fence(self):
        return tuple(float(a) for a in self.p('fence'))

    def now(self):
        return self.get_clock().now()

    def secs_since(self, t):
        return (self.now() - t).nanoseconds * 1e-9

    # --------------------------------------------------------------- kontrol

    def check_config(self):
        fence = self.fence()
        ok = True
        for name in ('square1', 'square2', 'arrival'):
            x, y = self.xy(name)
            self.get_logger().info(f'{name}: ({x:.2f}, {y:.2f})')
            if not inside_fence(x, y, fence):
                self.get_logger().error(f'{name} geofence disinda! fence={fence}')
                ok = False
        if self.p('cruise_mode') not in ('altitude', 'depth'):
            self.get_logger().error("cruise_mode 'altitude' ya da 'depth' olmali.")
            ok = False
        if self.p('cruise_mode') == 'altitude':
            vert = f'irtifa {self.p("cruise_altitude")} m'
        else:
            vert = f'derinlik {self.p("cruise_z")} m'
        self.get_logger().info(
            f'dalis {self.p("cruise_z")} m, seyir {vert}, sure {self.p("time_limit")} s, '
            f'fence {fence}')
        if ok:
            self.get_logger().info('Hazir. Baslatmak icin: ros2 param set /mission start true')
        return ok

    # -------------------------------------------------------------------- io

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z)

    def on_status(self, msg):
        self.status = msg.data

    def send_path(self, points, frame='odom'):
        """points: [(x, y, z), ...]. Bos liste = path_follower'i durdur.

        frame 'odom': z derinlik, 'bottom': z tabana yukseklik (irtifa).
        """
        msg = PathMsg()
        stamp = self.now().to_msg()
        if self.last_stamp is not None and stamp_id(stamp) == self.last_stamp:
            stamp.nanosec = (stamp.nanosec + 1) % 1_000_000_000   # id tekil olsun
        self.last_stamp = stamp_id(stamp)
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        for x, y, z in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = float(z)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        self.sent_id = self.last_stamp
        self.sent_msg = msg
        self.t_sent = self.now()
        self.t_done = None

    def path_done(self):
        parts = self.status.split()
        return len(parts) >= 2 and parts[0] == 'DONE' and parts[1] == self.sent_id

    def path_acknowledged(self):
        parts = self.status.split()
        return len(parts) >= 2 and parts[1] == self.sent_id

    # ---------------------------------------------------------------- durumlar

    def send_cruise(self, x, y):
        """Seyir yuksekliginde (x, y)'ye giden yol gonderir."""
        if self.p('cruise_mode') == 'altitude':
            self.send_path([(x, y, float(self.p('cruise_altitude')))], frame='bottom')
        else:
            self.send_path([(x, y, float(self.p('cruise_z')))])

    def enter(self, state):
        old = self.state
        self.state = state
        self.t_state = self.now()
        el = self.secs_since(self.t_start) if self.t_start is not None else 0.0
        self.get_logger().info(f'[{el:6.1f} s] {old} -> {state}')

        x, y, _ = self.pose
        cz = float(self.p('cruise_z'))
        if state == 'DIVE':
            self.send_path([(x, y, cz)])
        elif state in ('GOTO_SQ1', 'SEARCH_SQ1'):
            self.send_cruise(*self.xy('square1'))
        elif state in ('GOTO_SQ2', 'SEARCH_SQ2'):
            self.send_cruise(*self.xy('square2'))
        elif state == 'GOTO_ARRIVAL':
            self.send_cruise(*self.xy('arrival'))
        elif state == 'SURFACE':
            self.send_path([(x, y, float(self.p('surface_z')))])
        elif state == 'FENCE':
            self.send_cruise(*clamp_into_fence(
                x, y, self.fence(), float(self.p('fence_margin'))))
        elif state in ('DONE', 'ABORTED'):
            self.send_path([])

    def step(self):
        if self.pose is None:
            return

        if self.p('abort') and self.state != 'ABORTED':
            self.get_logger().warn('ABORT istendi.')
            self.enter('ABORTED')
            return

        if self.state == 'IDLE':
            if self.p('start'):
                if not self.check_config():
                    self.get_logger().error('Ayarlar hatali, gorev baslatilmadi.')
                    self.set_parameters([Parameter('start', Parameter.Type.BOOL, False)])
                    return
                self.t_start = self.now()
                self.enter('DIVE')
            return

        if self.state not in ACTIVE:
            return

        # Yol path_follower'a ulasmadiysa tekrar gonder.
        if (not self.path_acknowledged()
                and self.secs_since(self.t_sent) > float(self.p('resend_after'))):
            self.get_logger().warn('path_follower cevap vermedi, yol tekrar gonderiliyor.')
            self.sent_msg.header.stamp = self.now().to_msg()
            self.path_pub.publish(self.sent_msg)
            self.sent_id = stamp_id(self.sent_msg.header.stamp)
            self.t_sent = self.now()

        done = self.path_done()
        if done and self.t_done is None:
            self.t_done = self.now()

        elapsed = self.secs_since(self.t_start)
        limit = float(self.p('time_limit'))
        x, y, _ = self.pose

        # --- sure tamamen bitti: oldugu yerde yuzeye cik
        if elapsed > limit and self.state != 'SURFACE':
            self.get_logger().warn('SURE DOLDU: oldugu yerde yuzeye cikiliyor.')
            self.enter('SURFACE')
            return

        # --- geofence
        if self.state != 'FENCE' and not inside_fence(x, y, self.fence()):
            self.get_logger().warn(f'GEOFENCE disi ({x:.2f}, {y:.2f}): iceri donuluyor.')
            self.resume_state = self.state
            self.enter('FENCE')
            return

        # --- kalan sure varisa yetecek mi?
        if self.state in PRE_ARRIVAL:
            ax, ay = self.xy('arrival')
            need = (math.hypot(ax - x, ay - y) / float(self.p('speed_estimate'))
                    + float(self.p('surface_time')) + float(self.p('time_margin')))
            if limit - elapsed < need:
                self.get_logger().warn(
                    f'Sure azaliyor (kalan {limit - elapsed:.0f} s, gerekli {need:.0f} s): '
                    'dogrudan varisa gidiliyor.')
                self.enter('GOTO_ARRIVAL')
                return

        # --- normal gecisler
        s = self.state
        if s == 'DIVE' and done:
            self.enter('GOTO_SQ1')
        elif s == 'GOTO_SQ1' and done:
            self.enter('SEARCH_SQ1')
        elif s == 'SEARCH_SQ1' and done and self.secs_since(self.t_done) > float(
                self.p('search_time')):
            self.enter('GOTO_SQ2')
        elif s == 'GOTO_SQ2' and done:
            self.enter('SEARCH_SQ2')
        elif s == 'SEARCH_SQ2' and done and self.secs_since(self.t_done) > float(
                self.p('search_time')):
            self.enter('GOTO_ARRIVAL')
        elif s == 'GOTO_ARRIVAL' and done:
            self.enter('SURFACE')
        elif s == 'SURFACE' and done:
            self.get_logger().info(f'GOREV TAMAMLANDI: {elapsed:.1f} s')
            self.enter('DONE')
        elif s == 'FENCE' and done:
            resume = self.resume_state or 'GOTO_ARRIVAL'
            self.resume_state = None
            self.enter(resume)

    def report(self):
        text = self.state
        if self.t_start is not None and self.state not in ('IDLE',):
            text += f' {self.secs_since(self.t_start):.0f}s'
        self.state_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
