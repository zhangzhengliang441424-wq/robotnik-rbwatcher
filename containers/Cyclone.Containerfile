ARG BASE_IMAGE=localhost/liang-rbwatcher:jazzy
FROM ${BASE_IMAGE}
RUN mkdir /tmp/rb-apt && \
    sed 's/^Types: deb deb-src/Types: deb/' /etc/apt/sources.list.d/ros2.sources > /tmp/rb-apt/ros2.sources && \
    sed 's/^Components:.*/Components: main/; s/ noble-backports//' /etc/apt/sources.list.d/ubuntu.sources > /tmp/rb-apt/ubuntu.sources && \
    apt-get update -o Dir::Etc::sourceparts=/tmp/rb-apt && \
    apt-get install -y --no-install-recommends ros-jazzy-rmw-cyclonedds-cpp xvfb && \
    rm -rf /var/lib/apt/lists/* /tmp/rb-apt
