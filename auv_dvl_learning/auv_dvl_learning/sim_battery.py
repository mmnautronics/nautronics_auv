#!/usr/bin/env python3
"""Simule batarya: iticilerin cektigi akima gore gerilimi dusurur.

Gazebo'daki TableThruster itici basina akimi yayinlar ve besleme gerilimini
bir topic'ten okur. Bu dugum aradaki bataryadir (6S LiPo):
    gerilim = acik_devre_gerilimi(doluluk) - akim * ic_direnc
Sonucu hem Gazebo'ya hem /battery/status'a yazar (gercek aractaki
battery_node ile ayni topic ve mesaj tipi).
"""

import math
import threading

import gz.transport13 as gz_transport
import rclpy
from gz.msgs10.double_pb2 import Double
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

# 6S LiPo: doluluk orani -> yuksuz gerilim [V]
SOC = [0.0, 0.1, 0.2, 0.5, 0.8, 0.9, 1.0]
OCV = [19.8, 21.6, 22.2, 23.0, 24.1, 24.6, 25.2]


def ocv(soc):
    soc = min(max(soc, 0.0), 1.0)
    for i in range(len(SOC) - 1):
        if soc <= SOC[i + 1]:
            f = (soc - SOC[i]) / (SOC[i + 1] - SOC[i])
            return OCV[i] + f * (OCV[i + 1] - OCV[i])
    return OCV[-1]


class SimBattery(Node):

    def __init__(self):
        super().__init__('sim_battery')
        self.declare_parameter('start_soc', 0.8)            # baslangic dolulugu, 0..1
        self.declare_parameter('capacity_ah', 16.0)
        self.declare_parameter('internal_resistance', 0.03)  # [ohm], kablolar dahil
        self.declare_parameter('hotel_current', 2.0)        # bilgisayar vb. [A]

        self.soc = float(self.get_parameter('start_soc').value)
        self.voltage = ocv(self.soc)
        self.last_t = None
        self.lock = threading.Lock()
        self.amps = [0.0] * 8

        self.gz = gz_transport.Node()
        for i in range(8):
            self.gz.subscribe(Double, f'/model/prototype_vehicle/thruster{i + 1}/current',
                              lambda m, i=i: self.on_current(i, m))
        self.gz_pub = self.gz.advertise('/model/prototype_vehicle/battery_voltage', Double)
        self.pub = self.create_publisher(BatteryState, '/battery/status', 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'Batarya: doluluk %{100 * self.soc:.0f}, {self.voltage:.1f} V')

    def on_current(self, i, msg):
        with self.lock:             # gz-transport kendi thread'inden cagirir
            self.amps[i] = abs(msg.data)

    def step(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        dt = 0.0 if self.last_t is None else min(max(t - self.last_t, 0.0), 0.5)
        self.last_t = t
        with self.lock:
            amps = sum(self.amps) + float(self.get_parameter('hotel_current').value)

        self.soc = max(0.0, self.soc - amps * dt / 3600.0
                       / float(self.get_parameter('capacity_ah').value))
        target = ocv(self.soc) - amps * float(self.get_parameter('internal_resistance').value)
        self.voltage += (1.0 - math.exp(-dt / 0.2)) * (target - self.voltage)

        gz_msg = Double()
        gz_msg.data = self.voltage
        self.gz_pub.publish(gz_msg)

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        msg.voltage = self.voltage
        msg.current = amps
        msg.percentage = self.soc
        msg.present = True
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimBattery()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
