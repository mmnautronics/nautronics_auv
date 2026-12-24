#!/usr/bin/env python3
"""Shows the ChArUco board to a simulated camera from many angles (Gazebo).
 
  python3 move_charuco.py --cam -5 -5 -1 0
 
--cam   camera position and heading in the world: x y z yaw (m, rad)
--hfov  horizontal field of view of the camera, rad
--scale below 1 brings the board closer (low-resolution cameras)
Loops until Ctrl+C, then puts the board back where the world file has it.
"""
import argparse, math, subprocess, time
 
p = argparse.ArgumentParser()
p.add_argument("--cam", type=float, nargs=4, default=[-5, -5, -1, 0], metavar=("X", "Y", "Z", "YAW"))
p.add_argument("--hfov", type=float, default=1.3963)
p.add_argument("--aspect", type=float, default=16 / 9, help="image width / height")
p.add_argument("--scale", type=float, default=1.0, help="multiplies every distance; 0.6 = closer")
p.add_argument("--period", type=float, default=1.2, help="seconds per pose")
p.add_argument("--world", default="prototype_world")
p.add_argument("--name", default="charuco_board")
a = p.parse_args()
 
# distance m, horizontal and vertical offset (-1..1 = image edge; + is left/up),
# then roll, pitch, yaw of the board in degrees
POSES = [
    (2.0,  0.0,  0.0,   0,   0,   0), (1.8,  0.0,  0.0,   0,   0,  35),
    (1.8,  0.0,  0.0,   0,   0, -35), (1.8,  0.0,  0.0,   0,  35,   0),
    (1.8,  0.0,  0.0,   0, -35,   0), (2.0,  0.6,  0.3,   0,  15,  25),
    (2.0, -0.6,  0.3,   0,  15, -25), (2.0,  0.6, -0.3,   0, -15,  25),
    (2.0, -0.6, -0.3,   0, -15, -25), (1.4,  0.4,  0.0,  15,   0, -30),
    (1.4, -0.4,  0.0, -15,   0,  30), (2.2,  0.7,  0.0,  90,  20,   0),
    (2.2, -0.7,  0.0,  90, -20,   0), (1.8,  0.0,  0.3,  45,  25,  20),
    (1.8,  0.0, -0.3, -45, -25,  20), (1.3,  0.0,  0.0,  90,   0,  30),
    (1.3,  0.0,  0.0,  90,  30,   0), (2.3,  0.7,  0.4,  30, -20, -30),
    (2.3, -0.7,  0.4, -30, -20,  30), (2.3,  0.7, -0.4, -30,  25, -20),
    (2.3, -0.7, -0.4,  30,  25,  20), (1.6,  0.2,  0.1,  20,  30,  30),
]
 
 
def set_pose(x, y, z, roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    req = (f'name: "{a.name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, orientation: {{'
           f'w: {cr*cp*cy + sr*sp*sy:.6f}, x: {sr*cp*cy - cr*sp*sy:.6f}, '
           f'y: {cr*sp*cy + sr*cp*sy:.6f}, z: {cr*cp*sy - sr*sp*cy:.6f}}}')
    r = subprocess.run(["gz", "service", "-s", f"/world/{a.world}/set_pose",
                        "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                        "--timeout", "3000", "--req", req], capture_output=True, text=True)
    if "true" not in r.stdout:
        print("  set_pose failed:", (r.stdout + r.stderr).strip())
 
 
cx, cy, cz, cyaw = a.cam
tan_h = math.tan(a.hfov / 2)
try:
    while True:
        for i, (d, u, v, roll, pitch, yaw) in enumerate(POSES, 1):
            t = time.time()
            d *= a.scale
            left, up = u * d * tan_h, v * d * tan_h / a.aspect
            set_pose(cx + d * math.cos(cyaw) - left * math.sin(cyaw),
                     cy + d * math.sin(cyaw) + left * math.cos(cyaw),
                     cz + up,
                     math.radians(roll), math.radians(pitch), cyaw + math.radians(yaw))
            print(f"pose {i}/{len(POSES)}", flush=True)
            time.sleep(max(0, a.period - (time.time() - t)))
except KeyboardInterrupt:
    set_pose(-3, -5, -1, 0, 0, 0)
 