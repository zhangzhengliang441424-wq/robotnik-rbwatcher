# syntax=docker/dockerfile:1
# Docker VFS copies the entire filesystem per layer, including the container's writable layers.
ARG ROS_IMAGE=docker.io/osrf/ros:jazzy-desktop
FROM ${ROS_IMAGE}
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /ws
RUN --mount=type=bind,target=/build-input,readonly \
    --mount=type=secret,id=build_ca \
    if [[ -s /run/secrets/build_ca ]]; then \
        export SSL_CERT_FILE=/run/secrets/build_ca REQUESTS_CA_BUNDLE=/run/secrets/build_ca \
               CURL_CA_BUNDLE=/run/secrets/build_ca GIT_SSL_CAINFO=/run/secrets/build_ca; \
        printf 'Acquire::https::CaInfo "/run/secrets/build_ca";\n' > /etc/apt/apt.conf.d/99-rb-build-ca; \
    fi && \
    python3 -c 'import urllib.request; urllib.request.urlopen("https://raw.githubusercontent.com/ros/rosdistro/master/index-v4.yaml", timeout=30).close()' && \
    mkdir -p /ws && cd /ws && \
    cp -a /build-input/src /ws/src && \
    cp /build-input/.build-context/robotnik.sh /usr/local/bin/rb-workshop && \
    apt-get update && apt-get install -y --no-install-recommends \
    build-essential git curl python3-pil fonts-dejavu-core \
    python3-colcon-common-extensions python3-rosdep python3-dev python3-vcstool \
    ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-rviz-default-plugins xauth \
    ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox libgl1-mesa-dri ros-jazzy-rmw-cyclonedds-cpp xvfb && \
    /bin/bash /usr/local/bin/rb-workshop _build_deps && \
    /bin/bash /usr/local/bin/rb-workshop _compile && \
    rm -rf /ws/build /ws/log /etc/apt/apt.conf.d/99-rb-build-ca && \
    find /ws/src -name .git -exec rm -rf {} + && \
    find /ws/src -type f -name '*.deb' -delete
ENTRYPOINT ["/bin/bash", "/usr/local/bin/rb-workshop"]
LABEL org.robotnik.oath.cyclone="1"
