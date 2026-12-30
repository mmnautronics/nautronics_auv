#!/bin/bash
# Runs any command with the ROS environment ready.
set -e
# shellcheck source=docker/ros_env.sh
source /opt/auv/ros_env.sh
exec "$@"
