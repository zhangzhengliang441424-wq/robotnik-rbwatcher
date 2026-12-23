FROM docker.io/osrf/ros:jazzy-desktop
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /ws
RUN apt-get update && apt-get install -y --no-install-recommends build-essential python3-colcon-common-extensions python3-rosdep ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox libgl1-mesa-dri && rm -rf /var/lib/apt/lists/*
COPY src/ /ws/src/
COPY .build-context/robotnik.sh /usr/local/bin/rb-workshop
RUN ["/bin/bash", "/usr/local/bin/rb-workshop", "_build_deps"]
RUN ["/bin/bash", "/usr/local/bin/rb-workshop", "_compile"]
ENTRYPOINT ["/bin/bash", "/usr/local/bin/rb-workshop"]
