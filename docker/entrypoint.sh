#!/bin/bash
# Source ROS 2 and the workspace, then run the given command.
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
exec "$@"
