# ROS 1 Melodic reference environment for FAST_LIO_SAM 757d122 (P0.5)
FROM osrf/ros:melodic-desktop-full

ARG LIVOX_SDK_TAG=v2.3.1
ARG LIVOX_DRIVER_TAG=v2.6.0

SHELL ["/bin/bash", "-c"]

# GTSAM 4.0 (borglab PPA), GeographicLib, Python 2 for matplotlibcpp, APR for the Livox driver
RUN apt-get update && apt-get install -y --no-install-recommends \
        software-properties-common git cmake build-essential \
        libgeographic-dev python-dev python-matplotlib python-numpy libapr1-dev \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.0 \
    && apt-get update && apt-get install -y --no-install-recommends \
        libgtsam-dev libgtsam-unstable-dev \
    && rm -rf /var/lib/apt/lists/*

# Livox-SDK: static library the Livox driver links against
RUN git clone --depth 1 --branch ${LIVOX_SDK_TAG} https://github.com/Livox-SDK/Livox-SDK.git /tmp/livox_sdk \
    && mkdir -p /tmp/livox_sdk/build && cd /tmp/livox_sdk/build \
    && cmake .. && make -j"$(nproc)" && make install \
    && rm -rf /tmp/livox_sdk

# livox_ros_driver: only its CustomMsg type is used, but FAST_LIO_SAM always builds against it
RUN mkdir -p /opt/livox_ws/src \
    && git clone --depth 1 --branch ${LIVOX_DRIVER_TAG} https://github.com/Livox-SDK/livox_ros_driver.git /opt/livox_ws/src/livox_ros_driver \
    && source /opt/ros/melodic/setup.bash \
    && cd /opt/livox_ws && catkin_make -DCMAKE_BUILD_TYPE=Release

# Every shell, for any user, sees ROS and the Livox message package
RUN echo "source /opt/ros/melodic/setup.bash" >> /etc/bash.bashrc \
    && echo "source /opt/livox_ws/devel/setup.bash" >> /etc/bash.bashrc

# CMake fixes for building the fork unmodified (-DCMAKE_PROJECT_fast_lio_sam_INCLUDE=...)
COPY docker/reference_env.cmake /opt/fast_lio_sam_ref/reference_env.cmake

# Non-root user matching the host UID/GID, so mounted files keep their owner
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
RUN if ! getent group ${USER_GID} >/dev/null; then \
        groupadd --gid ${USER_GID} ${USERNAME}; \
    fi && \
    EXISTING_USER="$(getent passwd ${USER_UID} | cut -d: -f1 || true)" && \
    if id -u ${USERNAME} >/dev/null 2>&1; then \
        true; \
    elif [ -n "${EXISTING_USER}" ]; then \
        usermod -l ${USERNAME} -d /home/${USERNAME} -m -g ${USER_GID} "${EXISTING_USER}"; \
    else \
        useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME}; \
    fi && \
    apt-get update && apt-get install -y --no-install-recommends sudo && \
    rm -rf /var/lib/apt/lists/* && \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} && \
    chmod 0440 /etc/sudoers.d/${USERNAME}

ENV ROS_WS=/home/${USERNAME}/ws
RUN mkdir -p ${ROS_WS}/src && chown -R ${USER_UID}:${USER_GID} /home/${USERNAME}

USER ${USERNAME}
WORKDIR ${ROS_WS}

CMD ["/bin/bash"]
