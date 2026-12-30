# shellcheck shell=bash
# The one place that defines the ROS environment, sourced by the entrypoint,
# by interactive shells and by the image build. Later lines win:
#   1. ROS packages installed with apt (robot_localization, xacro, ...)
#   2. ROS core built from source in the base image (NumPy 2, CUDA OpenCV)
#   3. external drivers built into the image (gscam2, DVL)
#   4. our workspace
for _setup in \
    /opt/ros/humble/setup.bash \
    /opt/ros/humble/install/setup.bash \
    /opt/drivers/install/local_setup.bash \
    /workspace/install/local_setup.bash
do
    # shellcheck disable=SC1090
    if [ -f "$_setup" ]; then source "$_setup"; fi
done
unset _setup
