#!/bin/bash
set -e

# Source ROS 2 and the project workspace, then run the given command.
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${ROS_WS}/install/setup.bash"

exec "$@"
