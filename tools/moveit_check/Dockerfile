# OPTIONAL (appendix A4): ROS 2 Jazzy + MoveIt 2 + Universal Robots' UR5 description and MoveIt config, for
# tools/moveit_check/moveit_check.py. About 3.3 GB. Never used by the course or its CI.
FROM ros:jazzy-ros-base
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      ros-jazzy-moveit ros-jazzy-moveit-py ros-jazzy-moveit-planners-ompl \
      ros-jazzy-ur-description ros-jazzy-ur-moveit-config ros-jazzy-xacro python3-numpy python3-yaml \
    && rm -rf /var/lib/apt/lists/*
SHELL ["/bin/bash", "-c"]
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && exec \"$@\"", "--"]
