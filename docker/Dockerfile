# syntax=docker/dockerfile:1
# Runtime environment of the vehicle (Jetson Orin NX, JetPack 6 / L4T R36.4).
#
# The image holds everything EXCEPT our own packages: CUDA, PyTorch, TensorRT,
# ROS 2 and the external drivers. Our code is mounted from the host and built
# by `auv build`, so a code change never needs a new image.
#
# Build with `auv image`; the context is the repository root.

# Built with jetson-containers: CUDA 12.6, PyTorch, TensorRT, OpenCV (CUDA),
# ROS 2 Humble from source in /opt/ros/humble/install, Python venv in /opt/venv.
ARG BASE_IMAGE=yusufeskin/nautronics_core_base2:r36.4.tegra-aarch64-cu126-22.04

# ---------------------------------------------------------------- manifests
# Only the package.xml files, so that the slow rosdep layer below is rebuilt
# when a dependency changes and not on every source edit.
FROM ${BASE_IMAGE} AS manifests
COPY . /tmp/repo
RUN mkdir -p /manifests \
    && cd /tmp/repo \
    && find . -name package.xml -exec cp --parents {} /manifests/ \;

# ---------------------------------------------------------------- runtime
FROM ${BASE_IMAGE} AS runtime
SHELL ["/bin/bash", "-c"]

# Same place in PATH for every way of entering the container.
ENV PATH="/opt/venv/bin:${PATH}" \
    PYTHONDONTWRITEBYTECODE=1

# --- System tools -----------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-bad \
        gstreamer1.0-tools \
        libgstreamer1.0-dev \
        libgstreamer-plugins-base1.0-dev \
        i2c-tools \
        iputils-ping \
        nano \
        python3-serial \
        python3-smbus \
        v4l-utils \
    && rm -rf /var/lib/apt/lists/*

# --- External drivers (sources) ---------------------------------------------
COPY nautronics.repos /tmp/nautronics.repos
RUN mkdir -p /opt/drivers/src && vcs import /opt/drivers/src < /tmp/nautronics.repos

# --- ROS dependencies, read from the package.xml files ----------------------
# With the source-built ROS sourced, rosdep skips what it already provides.
# Skipped keys: Python packages that live in the venv, and rviz2 (no display).
COPY --from=manifests /manifests /tmp/manifests
RUN source /opt/ros/humble/install/setup.bash \
    && apt-get update \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths /tmp/manifests /opt/drivers/src --ignore-src -y \
        --rosdistro humble --dependency-types=build --dependency-types=buildtool \
        --dependency-types=build_export --dependency-types=exec \
        --skip-keys "rviz2 python3-numpy python3-scipy python3-opencv python3-yaml \
                     python3-pymavlink-pip python3-bluerobotics-ping-pip" \
    && rm -rf /var/lib/apt/lists/* /tmp/manifests

# --- External drivers (build) -----------------------------------------------
COPY docker/ros_env.sh /opt/auv/ros_env.sh
RUN source /opt/auv/ros_env.sh \
    && cd /opt/drivers \
    && colcon build --merge-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# --- Python -----------------------------------------------------------------
# The TensorRT wheels ship with the base image but are not in its venv:
# https://github.com/dusty-nv/jetson-containers/issues/1576
# --no-deps on ultralytics: it would replace the CUDA OpenCV with the PyPI one.
COPY docker/requirements.txt docker/requirements-no-deps.txt /tmp/
RUN W=/usr/local/lib/python3.10/dist-packages \
    && pip install --no-cache-dir \
        "$W"/tensorrt-*-cp310-none-linux_aarch64.whl \
        "$W"/tensorrt_dispatch-*-cp310-none-linux_aarch64.whl \
        "$W"/tensorrt_lean-*-cp310-none-linux_aarch64.whl \
    && pip install --no-cache-dir -r /tmp/requirements.txt \
    && pip install --no-cache-dir --no-deps -r /tmp/requirements-no-deps.txt

# --- Entry ------------------------------------------------------------------
COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/smoke_test.py /opt/auv/smoke_test.py
RUN chmod +x /entrypoint.sh && echo 'source /opt/auv/ros_env.sh' >> /root/.bashrc
# The mounted repository belongs to the host user; git refuses that by default.
RUN git config --system --add safe.directory '*'

WORKDIR /workspace
ENTRYPOINT ["/entrypoint.sh"]
CMD ["sleep", "infinity"]
