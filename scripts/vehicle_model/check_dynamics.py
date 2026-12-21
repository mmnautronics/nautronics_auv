#!/usr/bin/env python3
"""Headless sanity check of the simulated vehicle's dynamics.

Runs gz-sim (no GUI, no rendering, no ArduPilot) with the vehicle exactly as
launch/gazebo.launch.py spawns it, drives the thrusters directly and prints what a
pool test would measure: does it sit level, how fast does it rise, how fast
does it go flat out, how quickly does it respond, does it float at the
surface. Run it after regenerating the model:

    source ~/nautronics_ws/install/setup.bash
    python3 scripts/vehicle_model/check_dynamics.py [--thruster-model t200|gz] [--voltage 24]

Needs python3-gz-sim8 and python3-gz-transport13 (both come with Harmonic).
"""

import argparse
import math
import os
import re
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml

import gz.math7  # noqa: F401  (registers Pose3d etc. with the bindings)
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from gz.common5 import set_verbosity
from gz.msgs10.double_pb2 import Double
from gz.sim8 import Link, Model, TestFixture, World, world_entity
from gz.transport13 import Node

DT = 0.004

WORLD = """<?xml version="1.0"?>
<sdf version="1.11">
  <world name="check">
    <physics name="p" type="ignored">
      <max_step_size>{dt}</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-buoyancy-system" name="gz::sim::systems::Buoyancy">
      <graded_buoyancy>
        <default_density>1000</default_density>
        <density_change><above_depth>0</above_depth><density>1</density></density_change>
      </graded_buoyancy>
      <enable>prototype_vehicle</enable>
    </plugin>
    {model}
  </world>
</sdf>
"""


def pulse_for_thrust(thruster_model, voltage, newtons):
    """Smallest forward pulse whose table thrust reaches `newtons` (1600 for gz)."""
    if thruster_model == 'gz':
        return 1600
    path = os.path.join(get_package_share_directory('auv_description'), 'models',
                        'prototype_vehicle', 'config', f'{thruster_model}_performance.yaml')
    with open(path) as f:
        tab = yaml.safe_load(f)
    curves = tab['curves']
    volts = [c['voltage'] for c in curves]
    i = int(np.clip(np.searchsorted(volts, voltage) - 1, 0, len(curves) - 2))
    lo, hi = curves[i], curves[i + 1]
    t = float(np.clip((voltage - lo['voltage']) / (hi['voltage'] - lo['voltage']), 0, 1))
    thrust = (1 - t) * np.array(lo['thrust']) + t * np.array(hi['thrust'])
    for p in range(1500, 2001):
        if np.interp(p, tab['pwm'], thrust) >= newtons:
            return p
    return 1900


def vehicle_model_xml(thruster_model, voltage):
    pkg = 'auv_description'
    share = get_package_share_directory(pkg)
    tool = os.path.join(get_package_prefix(pkg), 'lib', pkg, 'urdf_to_sdf.py')
    xacro_file = os.path.join(share, 'models', 'prototype_vehicle', 'prototype.urdf.xacro')
    out = os.path.join(tempfile.gettempdir(), 'check_dynamics_vehicle.sdf')
    subprocess.run([tool, xacro_file, out, '--collide-bitmask', '0x1',
                    f'thruster_model:={thruster_model}', f'battery_voltage:={voltage}'],
                   check=True, stdout=subprocess.DEVNULL)
    text = open(out).read()
    model = text[text.index('<model'):text.rindex('</model>') + len('</model>')]
    model = re.sub(r"<model name=['\"][^'\"]*['\"]>",
                   "<model name='prototype_vehicle'><pose>0 0 -1.5 0 0 0</pose>", model, count=1)
    # No SITL here: without it ArduPilotPlugin would only wait for packets.
    model = re.sub(r'<plugin[^>]*ArduPilotPlugin.*?</plugin>', '', model, flags=re.S)
    xmlns = 'xmlns:gz="http://gazebosim.org/schema"'
    return model.replace('<model ', f'<model {xmlns} ', 1) if 'gz:' in model else model


class Sim:
    def __init__(self, thruster_model, voltage):
        self.thruster_model = thruster_model
        world = WORLD.format(dt=DT, model=vehicle_model_xml(thruster_model, voltage))
        path = os.path.join(tempfile.gettempdir(), 'check_dynamics_world.sdf')
        open(path, 'w').write(world)
        self.fix = TestFixture(path)
        self.state = {}
        self.link = None
        self.fix.on_pre_update(self._pre)
        self.fix.on_post_update(self._post)
        self.fix.finalize()
        self.node = Node()
        self.pubs = {}
        for i in range(1, 9):
            topic = (f'/model/prototype_vehicle/thruster{i}/cmd_pwm' if thruster_model != 'gz'
                     else f'/model/prototype_vehicle/joint/thruster{i}_joint/cmd_thrust')
            self.pubs[i] = self.node.advertise(topic, Double)
        time.sleep(0.5)

    def _pre(self, info, ecm):
        if self.link is None:
            w = World(world_entity(ecm))
            m = Model(w.model_by_name(ecm, 'prototype_vehicle'))
            self.link = Link(m.canonical_link(ecm))
            self.link.enable_velocity_checks(ecm, True)

    def _post(self, info, ecm):
        pose = self.link.world_pose(ecm)
        v = self.link.world_linear_velocity(ecm)
        w = self.link.world_angular_velocity(ecm)
        self.state = dict(pos=pose.pos(), rot=pose.rot(), v=v, w=w)

    def command(self, pwm):
        """pwm: {thruster: pulse_us}; others go to neutral (1500)."""
        for i in range(1, 9):
            p = pwm.get(i, 1500)
            msg = Double()
            msg.data = (p - 1500) if self.thruster_model != 'gz' else (p - 1500) / 800 * 100
            self.pubs[i].publish(msg)
        time.sleep(0.05)

    def run(self, seconds, every=None, cb=None):
        steps = int(round(seconds / DT))
        if every is None:
            self.fix.server().run(True, steps, False)
            return
        chunk = int(round(every / DT))
        for _ in range(0, steps, chunk):
            self.fix.server().run(True, chunk, False)
            cb(self.state)

    def euler_deg(self):
        r = self.state['rot']
        return [math.degrees(a) for a in (r.roll(), r.pitch(), r.yaw())]

    def body_v(self):
        return self.state['rot'].rotate_vector_reverse(self.state['v'])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--thruster-model', default='w30', choices=['w30', 't200', 'gz'])
    ap.add_argument('--voltage', type=float, default=22.2)
    args = ap.parse_args()
    set_verbosity(1)
    sim = Sim(args.thruster_model, args.voltage)
    ok = True

    def check(cond, text):
        nonlocal ok
        ok &= bool(cond)
        print(('  PASS ' if cond else '  FAIL ') + text)

    print('1. Released at 1.5 m depth, thrusters off (20 s)')
    sim.run(0.1)
    z0 = sim.state['pos'].z()
    track = []
    sim.run(20, every=1.0, cb=lambda s: track.append((s['pos'].z(), s['v'].z())))
    roll, pitch, _ = sim.euler_deg()
    rise = track[-1][0] - z0
    print(f'     rose {rise:.2f} m, ascent rate {track[5][1]:.3f} m/s, '
          f'roll {roll:.2f} pitch {pitch:.2f} deg')
    check(abs(roll) < 2 and abs(pitch) < 2, 'stays level at rest')
    check(0.02 < track[5][1] < 0.25, 'rises slowly (slightly positive buoyancy)')

    print('2. Floating at the surface')
    sim.run(40)
    z = sim.state['pos'].z()
    print(f'     hull centre at z = {z:+.3f} m (top of vehicle at z = {z + 0.108:+.3f})')
    check(-0.2 < z < 0.1 and z + 0.108 > 0, 'floats with its top just out of the water')

    print('3. Full forward surge at 1 m depth')
    # Dive first, then surge; positive on 5-8 pushes down.
    # 5 N per vertical thruster whatever the model and voltage: with the
    # vertical thrusters' centroid behind the centre of mass, a hard open-loop
    # dive pitches the nose up (ArduSub's attitude loop handles that on the
    # real vehicle; this check is open loop).
    dive = pulse_for_thrust(args.thruster_model, args.voltage, 5.0)
    sim.command({5: dive, 6: dive, 7: dive, 8: dive})
    sim.run(10)
    print(f'     dived at {dive} us: z = {sim.state["pos"].z():.2f} m, '
          f'pitch {sim.euler_deg()[1]:.1f} deg')
    samples, att = [], []
    yaw0 = sim.euler_deg()[2]

    def rec(_):
        samples.append(sim.body_v()[0])
        att.append(sim.euler_deg() + [sim.state['pos'].z()])

    # Verticals at neutral: the vehicle only rises at ~7 cm/s, and any fixed
    # down-thrust would make it dive while surging (and pitch with it).
    sim.command({1: 1100, 2: 1100, 3: 1900, 4: 1900})
    sim.run(12, every=0.05, cb=rec)
    vmax = samples[-1]
    t63 = next((i + 1) * 0.05 for i, v in enumerate(samples) if v > 0.63 * vmax)
    print('     t[s]  u[m/s]  roll  pitch  yaw-change [deg]  z[m]')
    for i in range(39, len(samples), 40):
        dyaw = (att[i][2] - yaw0 + 180) % 360 - 180
        print(f'     {(i + 1) * 0.05:4.0f}  {samples[i]:6.2f} {att[i][0]:5.1f} {att[i][1]:6.1f} {dyaw:7.1f}'
              f'           {att[i][3]:5.2f}')
    print(f'     top speed {vmax:.2f} m/s ({vmax * 1.944:.1f} kn), 63% of it after {t63:.2f} s')
    check(0.8 < vmax < 2.5, 'top speed in the open-frame ROV range (0.8-2.5 m/s)')
    worst = max(abs((a[2] - yaw0 + 180) % 360 - 180) for a in att)
    check(worst < 20, f'holds its heading open loop at full speed (max yaw change {worst:.1f} deg)')

    print('4. Coast down')
    sim.command({})
    sim.run(3)
    v3 = sim.body_v()[0]
    print(f'     {v3:.2f} m/s three seconds after cutting thrust')
    check(v3 < 0.35 * vmax, 'drag stops it within a few seconds')

    print('5. Full yaw')
    sim.command({1: 1100, 2: 1900, 3: 1900, 4: 1100})
    sim.run(6)
    r = sim.state['w'].z()
    print(f'     yaw rate {math.degrees(r):.0f} deg/s')
    check(math.radians(60) < abs(r) < math.radians(600), 'yaw rate plausible')
    sim.command({})
    sim.run(4)

    print('6. Dead band: 1510 us forward on the horizontals vs neutral')

    def drift(pulse):
        sim.command({1: 3000 - pulse, 2: 3000 - pulse, 3: pulse, 4: pulse})
        p0 = sim.state['pos']
        x0, y0 = p0.x(), p0.y()
        sim.run(3)
        p1 = sim.state['pos']
        return math.hypot(p1.x() - x0, p1.y() - y0)
    d_neutral, d_band = drift(1500), drift(1510)
    print(f'     moved {d_band:.3f} m at 1510 us vs {d_neutral:.3f} m at 1500 us')
    # Only the T200 table has measured points inside the dead band; the W30
    # charts jump from 1500 to 1350/1650 us, so its dead band is unknown.
    if args.thruster_model == 't200':
        check(abs(d_band - d_neutral) < 0.02, 'no thrust inside the ESC dead band')
    d_out = drift(1600)
    print(f'     moved {d_out:.3f} m at 1600 us')
    check(d_out > 0.2, 'thrust outside the dead band')
    print('ALL PASS' if ok else 'SOME CHECKS FAILED')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
