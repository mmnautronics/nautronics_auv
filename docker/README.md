# Running on the vehicle

The vehicle software runs in one Docker container on the Jetson (JetPack 6,
L4T R36.4). The image holds CUDA, PyTorch, TensorRT, ROS 2 Humble and the
camera and DVL drivers. Our code stays on the Jetson's disk and is mounted
into the container, so changing code never needs a new image.

## Every day

On the Jetson:

```bash
auv up        # start the container and build the workspace
auv shell     # terminal with ROS ready; open as many as you need
```

Then use ROS as usual. The mission launch files do not start the camera and
the DVL, so the gate mission on the real vehicle takes three terminals:

```bash
# 1: front camera, publishes /front_camera/image_raw
ros2 run gscam2 gscam_main --ros-args -r __ns:=/front_camera -r __node:=front_camera_node \
    --params-file $(ros2 pkg prefix --share auv_bringup)/config/front_camera_params.yaml

# 2: DVL
ros2 launch auv_hardware real_dvl.launch.py

# 3: Pixhawk, EKF, YOLO and the mission. The vehicle can move!
ros2 launch auv_bringup gate_mission.launch.py use_sim_time:=false mavlink_url:=/dev/ttyACM0 \
    image_topic:=/front_camera/image_raw camera_info_topic:=/front_camera/camera_info
```

Add `mission:=false` to the last one to run everything except the mission.

The container starts by itself when the Jetson boots. No node is started
automatically.

| After changing | Do this |
|---|---|
| Existing Python code | restart the node |
| A new file, launch, config, model or message | `auv build` |
| A dependency in a `package.xml`, `nautronics.repos`, or a file in `docker/` | `auv image`, `auv down`, `auv up` |

`auv test` checks the GPU, Python, ROS and camera software. `auv help` lists
every command.

## Changing code

The Jetson has its own git repository and needs no internet: commit there, and
let your computer carry the commits to GitHub over the ethernet cable.

1. **On the Jetson**: attach VS Code to the running container `auv`, open
   `/workspace/src/nautronics_auv`, edit and test. When it works, commit:
   ```bash
   git switch -c feat/my-change
   git add -A
   git commit -m "What changed"
   ```
2. **On your computer**, in the repository:
   ```bash
   docker/fetch.sh                      # brings the commits from the Jetson
   git push -u origin feat/my-change    # then open a pull request on GitHub
   ```
3. **After the merge**, on your computer:
   ```bash
   git switch main && git pull
   docker/deploy.sh                     # sends the current branch to the Jetson
   ```

Both scripts connect to `sye@192.168.1.10`; pass `user@host` for another one.
`deploy.sh` also copies the YOLO models, which are not in git. It never
overwrites work on the Jetson: with uncommitted or unknown commits there it
stops and tells you what to do.

## Where things are

| Jetson | Container | Content |
|---|---|---|
| `~/auv_ws/src/nautronics_auv` | `/workspace/src/nautronics_auv` | this repository |
| Docker volumes `auv_build`, `auv_install`, `auv_log` | `/workspace/{build,install,log}` | build results (`auv clean` removes them) |
| `~/auv_data` | `/data` | bags and other files to keep |

Anything written elsewhere in the container is lost on `auv down`. Record bags
in `/data`, for example `ros2 bag record -a -o /data/test1`.

## First setup on a new Jetson

Docker with the NVIDIA runtime is required. From your computer run
`docker/deploy.sh user@host`, then on the Jetson:

```bash
mkdir -p ~/.local/bin
ln -s ~/auv_ws/src/nautronics_auv/docker/auv ~/.local/bin/auv
# log out and in again, so that ~/.local/bin is in PATH
auv image
auv up
auv test
```

## Files

| File | Purpose |
|---|---|
| `Dockerfile` | the image; ROS dependencies come from the `package.xml` files |
| `requirements.txt`, `requirements-no-deps.txt` | pinned Python packages |
| `ros_env.sh` | the ROS environment, used everywhere |
| `entrypoint.sh` | runs a command in that environment |
| `auv` | the command above |
| `deploy.sh`, `fetch.sh` | send commits to the Jetson, bring them back |
| `smoke_test.py` | `auv test` |
