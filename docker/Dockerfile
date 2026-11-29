#########################################################
# Development Image
#########################################################

# Full ROS 2 Jazzy desktop image on Ubuntu 24.04.
# Used for local development, including GUI tools like RViz/rqt.
FROM osrf/ros:jazzy-desktop AS dev

LABEL maintainer="UVic Robotics <uvic.robotics@gmail.com>"

# Avoid interactive prompts during apt installs.
ARG DEBIAN_FRONTEND=noninteractive

# Basic dev tools + C++ build tooling + ROS 2 build tooling
#
# nano / vim: terminal text editors.
# curl: downloads files/data from URLs.
# git / git-lfs: version control, including large file support.
# python3-pip: installs Python packages from requirements.txt.
# build-essential: compilers and build tools (gcc, g++, make).
# cmake: build system used by ament_cmake / C++ ROS 2 packages.
# gdb: debugger for C++ nodes.
# clang-format: C++ code formatting.
# lsb-release / gnupg2: needed for managing apt repo keys.
# sudo: allows the non-root dev user to run admin commands.
# x11-apps: GUI test tools like `xeyes`.
# mesa-utils: OpenGL test/debug tools like `glxinfo` and `glxgears`.
# libgl1-mesa-glx: OpenGL libraries needed by GUI tools such as RViz.
# python3-colcon-common-extensions: colcon build tool for ROS 2 workspaces.
RUN apt-get update && apt-get install -y \
    nano \
    vim \
    curl \
    git \
    git-lfs \
    python3-pip \
    build-essential \
    cmake \
    gdb \
    clang-format \
    lsb-release \
    gnupg2 \
    sudo \
    x11-apps \
    mesa-utils \
    libgl1 \
    python3-colcon-common-extensions \
    ros-jazzy-kdl-parser \
    ros-jazzy-orocos-kdl-vendor \
    && rm -rf /var/lib/apt/lists/*

# Install Python dependencies used by ROS Python nodes.
COPY requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --break-system-packages --no-cache-dir -r /tmp/requirements.txt

# Copy entrypoint file (sources the shell terminal)
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Create a non-root user for normal development.
# This avoids editing/building everything as root inside the container.
# The base image may already have a user/group at UID/GID 1000 (e.g. "ubuntu"),
# so we reuse it if it exists instead of failing on a collision.
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=$USER_UID

RUN if getent group $USER_GID > /dev/null 2>&1; then \
        EXISTING_GROUP=$(getent group $USER_GID | cut -d: -f1); \
        groupmod -n $USERNAME $EXISTING_GROUP; \
    else \
        groupadd --gid $USER_GID $USERNAME; \
    fi \
    && if getent passwd $USER_UID > /dev/null 2>&1; then \
        EXISTING_USER=$(getent passwd $USER_UID | cut -d: -f1); \
        usermod -l $USERNAME -d /home/$USERNAME -m $EXISTING_USER; \
        usermod -s /bin/bash $USERNAME; \
    else \
        useradd -s /bin/bash --uid $USER_UID --gid $USER_GID -m $USERNAME; \
    fi \
    && mkdir -p /home/$USERNAME/.config \
    && chown $USER_UID:$USER_GID /home/$USERNAME/.config \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL >> /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# Add the dev user to hardware-access groups.
# dialout: allows access to serial devices like /dev/ttyUSB0 and /dev/ttyACM0.
# plugdev: commonly used for removable/plugged-in device permissions.
RUN usermod -aG dialout,plugdev $USERNAME

# Configure every new terminal for ROS 2 development.
# This sources ROS 2 Jazzy, sources the workspace when it exists,
# and wraps colcon build so a successful build is immediately sourced
# in the current terminal. Needed for DEVCONTAINERS.
RUN { \
        echo ""; \
        echo "# ROS 2 auto-setup"; \
        echo "if [ -f /opt/ros/jazzy/setup.bash ]; then"; \
        echo "  source /opt/ros/jazzy/setup.bash"; \
        echo "fi"; \
        echo ""; \
        echo "export QT_X11_NO_MITSHM=1"; \
        echo ""; \
        echo "if [ -f /rover_ws/install/setup.bash ]; then"; \
        echo "  source /rover_ws/install/setup.bash"; \
        echo "fi"; \
        echo ""; \
        echo "# Install any missing ROS dependencies (once per container session)"; \
        echo "if [ -d /rover_ws/src ] && [ ! -f /tmp/.rosdep_done ]; then"; \
        echo "  sudo apt-get update -qq && rosdep update && rosdep install --from-paths /rover_ws/src --ignore-src -r -y && touch /tmp/.rosdep_done"; \
        echo "fi"; \
        echo ""; \
        echo "# Wrapper: after colcon build succeeds, source the workspace in this terminal"; \
        echo "colcon() {"; \
        echo "  command colcon \"\$@\""; \
        echo "  local status=\$?"; \
        echo "  if [ \"\$1\" = \"build\" ] && [ \$status -eq 0 ] && [ -f /rover_ws/install/setup.bash ]; then"; \
        echo "    source /rover_ws/install/setup.bash"; \
        echo "  fi"; \
        echo "  return \$status"; \
        echo "}"; \
        echo "export COLCON_DEFAULTS_FILE=/rover_ws/colcon_defaults.yaml"; \
    } >> /home/$USERNAME/.bashrc

# Switch to the non-root development user and create the workspace.
USER $USERNAME
WORKDIR /rover_ws

# Run entrypoint.sh first (sources the ROS 2 environment), then hand off to CMD. Sourcing for oneoff docker builds.
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]

#########################################################
# CI/CD Image
#########################################################

# Keep CI independent from the desktop development image.
FROM ros:jazzy-ros-base AS ci

LABEL maintainer="UVic Robotics <uvic.robotics@gmail.com>"

ARG DEBIAN_FRONTEND=noninteractive

# Install the ROS 2 build and test toolchain for both C++ and Python packages.
# GUI and interactive development tools remain in the dev stage above.
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    python3-colcon-common-extensions \
    python3-pip \
    python3-rosdep \
    python3-pytest \
    python3-pytest-cov \
    ros-jazzy-ament-cmake-gtest \
    ros-jazzy-ament-cmake-pytest \
    ros-jazzy-launch-testing \
    ros-jazzy-launch-testing-ament-cmake \
    ros-jazzy-launch-testing-ros \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /rover_ws
COPY requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --break-system-packages --no-cache-dir -r /tmp/requirements.txt

COPY src ./src

# Install dependencies then run tests
RUN if find src -name package.xml -print -quit | grep -q .; then \
        . /opt/ros/jazzy/setup.sh; \
        rosdep update --rosdistro jazzy; \
        rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y \
            --skip-keys "rviz2 rviz_common rviz_default_plugins"; \
        colcon build --cmake-args -DBUILD_TESTING=ON --event-handlers console_direct+; \
        colcon test --event-handlers console_direct+; \
        colcon test-result --verbose; \
    fi

CMD ["bash"]



#########################################################
# ZED 2i Development Image (ROS 2 Jazzy + ZED SDK 5.5)
#########################################################

# Prebuilt using Stereolabs' zed-ros2-wrapper Docker scripts.
# Desktop development only; Jetson requires an ARM64/JetPack image.
FROM zed_ros2_desktop_jazzy_u24.04_sdk5.5_cuda12.8:latest AS zed-dev

WORKDIR /rover_ws

# Camera synchronization testing dependencies.
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-numpy \
    && rm -rf /var/lib/apt/lists/*

CMD ["/bin/bash"]
