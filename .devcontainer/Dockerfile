# Development and CI image: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + PX4 SITL.
# Build:  docker build -t dtp-dev -f .devcontainer/Dockerfile .
#         (or scripts/dtp_container.sh build, which also works with Podman)
# The registry is spelled out so Podman does not have to resolve a short name.
ARG BASE_IMAGE=docker.io/osrf/ros:jazzy-desktop
FROM ${BASE_IMAGE}

ARG PX4_VERSION=v1.17.0
ARG PX4_DIR=/opt/PX4-Autopilot
ARG BUILD_PX4=1
ENV DEBIAN_FRONTEND=noninteractive \
    PX4_VERSION=${PX4_VERSION} \
    PX4_DIR=${PX4_DIR}

# Base tools. PX4's ubuntu.sh calls sudo, so make sure it exists.
RUN apt-get update && apt-get install -y --no-install-recommends \
      sudo git curl wget ca-certificates lsb-release gnupg \
      python3-pip python3-vcstool python3-pytest python3-yaml \
      python3-opencv ros-jazzy-cv-bridge ros-jazzy-launch-testing-ament-cmake \
      ccache \
    && rm -rf /var/lib/apt/lists/*

# The base image ships a non-root `ubuntu` user (uid 1000); give it sudo and
# the PX4 directory.
# USER_UID/USER_GID let a rootful Docker host whose user is not uid 1000 own
# the files the container writes into the bind-mounted repo. Rootless Podman
# maps the host user onto uid 1000 instead, so it keeps the defaults.
ARG USER_UID=1000
ARG USER_GID=1000
RUN if [ "$USER_GID" != "$(id -g ubuntu)" ]; then groupmod -o -g "$USER_GID" ubuntu; fi \
    && if [ "$USER_UID" != "$(id -u ubuntu)" ]; then usermod -o -u "$USER_UID" -g "$USER_GID" ubuntu; fi \
    && chown -R ubuntu:ubuntu /home/ubuntu \
    && mkdir -p "$PX4_DIR" && chown ubuntu:ubuntu "$PX4_DIR" \
    && echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc \
    && echo '[ -f /workspaces/drone-testing-pipeline/drone_ws/install/setup.bash ] && source /workspaces/drone-testing-pipeline/drone_ws/install/setup.bash' >> /home/ubuntu/.bashrc

# PX4 source + simulation toolchain (installs Gazebo Harmonic from the OSRF repo).
# Run it as `ubuntu`, as on a workstation or the CI runner: PX4's ubuntu.sh
# then pip-installs into ~/.local. As root it tries to replace Debian's NumPy
# in /usr and fails ("Cannot uninstall numpy ... installed by debian").
COPY scripts/setup_px4.sh /tmp/setup_px4.sh
USER ubuntu
RUN if [ "$BUILD_PX4" = "1" ]; then \
      PX4_NO_BUILD=0 bash /tmp/setup_px4.sh "$PX4_DIR"; \
    else \
      PX4_NO_BUILD=1 bash /tmp/setup_px4.sh "$PX4_DIR"; \
    fi \
    && sudo rm -rf /var/lib/apt/lists/*

# ROS 2 <-> Gazebo Harmonic bridge (needs the OSRF repo added by ubuntu.sh above).
USER root
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
    && rm -rf /var/lib/apt/lists/*

USER ubuntu
WORKDIR /workspaces/drone-testing-pipeline
