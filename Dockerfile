# Same environment for everyone in the team: ROS 2 Jazzy + Gazebo Harmonic + slam_toolbox + Nav2
FROM osrf/ros:jazzy-desktop
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-slam-toolbox \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
      ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
      python3-colcon-common-extensions python3-yaml \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /avt_ws
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "[ -f /avt_ws/install/setup.bash ] && source /avt_ws/install/setup.bash" >> /root/.bashrc
