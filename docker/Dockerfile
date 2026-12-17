# syntax=docker/dockerfile:1
#
# MSF Localization - ROS 2 Humble image
# (project dependencies, rosbags converter and evo trajectory evaluation)
#
# Build context must be the repository root:
#   docker build -f docker/Dockerfile -t msf_localization:humble .
# or use docker/docker-compose.yml.

ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_WS=/ros2_ws

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ------------------------------------------------------------------------------
# Tools and runtime extras that are not declared in package.xml
#   - rmw_cyclonedds_cpp : alternative DDS middleware (RMW_IMPLEMENTATION)
#   - rosbag2 mcap       : play .mcap bags
#   - rosbags (pip)      : convert ROS 1 dataset bags (KITTI, FusionPortableV2,
#                          UrbanNav) to ROS 2: rosbags-convert --src x.bag --dst x
# ------------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-pip \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
        sudo \
    && pip3 install --no-cache-dir rosbags \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------------------------------
# Project dependencies from package.xml (Eigen3, GeographicLib, rclcpp, tf2,
# sensor/nav msgs, launch_ros, rviz2, ...). Only package.xml is copied here so
# this layer is rebuilt only when the dependencies change.
# ------------------------------------------------------------------------------
WORKDIR ${ROS_WS}

COPY msf_localization_ros2/package.xml src/msf_localization/msf_localization_ros2/package.xml

RUN apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------------------------------
# Development tools
#   - evo: trajectory evaluation for the saved TUM trajectories
#       evo_traj tum <file>.txt --plot
#       evo_ape tum <ground_truth>.txt <file>.txt --align --plot
#     python3-tk provides the matplotlib window for --plot (via X11).
#     numpy is kept < 2 for the apt-installed ROS 2 Python packages.
#   - libgtest-dev: unit tests of msf_localization_core
#       colcon test --packages-select msf_localization_core
# ------------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        libgtest-dev \
        python3-tk \
    && pip3 install --no-cache-dir evo "numpy<2" \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------------------------------
# Non-root user with the host user's UID/GID, so files written to mounted
# folders (e.g. saved trajectories) are owned by the host user.
# ------------------------------------------------------------------------------
RUN if ! getent group ${USER_GID} > /dev/null; then \
        groupadd --gid ${USER_GID} ${USERNAME}; \
    fi \
    && if ! getent passwd ${USER_UID} > /dev/null; then \
        useradd --uid ${USER_UID} --gid ${USER_GID} --create-home --shell /bin/bash ${USERNAME}; \
    fi \
    && echo "#${USER_UID} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/msf_user \
    && chmod 0440 /etc/sudoers.d/msf_user \
    && chown ${USER_UID}:${USER_GID} ${ROS_WS}

# ------------------------------------------------------------------------------
# Build the workspace
# ------------------------------------------------------------------------------
COPY --chown=${USER_UID}:${USER_GID} . src/msf_localization

USER ${USER_UID}:${USER_GID}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc \
    && echo "source ${ROS_WS}/install/setup.bash" >> ~/.bashrc

COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
