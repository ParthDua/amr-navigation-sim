# AMR navigation (Task 1): ROS 2 Humble + Gazebo Fortress + Nav2, headless-capable.
#
# Build (from the repo root):
#   docker build -f docker/Dockerfile -t amr_navsim .
# Run a task headless (results land in ./results on the host):
#   docker run --rm -it -v $PWD/results:/ws/results amr_navsim \
#     ros2 launch amr_bringup task_a_waypoints.launch.py headless:=true rviz:=false
# Or unattended until the mission ends:
#   docker run --rm -v $PWD/results:/ws/results amr_navsim \
#     bash scripts/run_headless.sh task_a_waypoints.launch.py docker_task_a mission_done 900
# Tests:
#   docker run --rm amr_navsim bash -c "python3 -m pytest src/*/test -q"
# With the Gazebo GUI / RViz on a Linux X11 host:
#   xhost +local:docker
#   docker run --rm -it --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#     amr_navsim ros2 launch amr_bringup task_a_waypoints.launch.py
#
# Status: written to match the packages used in the distrobox where the project was developed
# (Ubuntu 22.04, ROS 2 Humble, ign-gazebo 6). See README "Known limitations" for whether this
# image was build-tested.
FROM osrf/ros:humble-desktop

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-ros-gz \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-slam-toolbox \
      ros-humble-robot-localization \
      ros-humble-py-trees-ros \
      ros-humble-xacro \
      ros-humble-joint-state-publisher \
      ros-humble-teleop-twist-keyboard \
      python3-colcon-common-extensions \
      python3-pytest \
      python3-yaml \
      python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src/ src/
COPY scripts/ scripts/
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install

# Source both setups in every shell, and in `docker run ... <cmd>`.
RUN echo 'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash' >> /root/.bashrc
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
