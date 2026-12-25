# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 hudiwens
#
# Coco-LIC for ROS 2 Jazzy with the libraries of Ubuntu 24.04, except for Ceres: Coco-LIC needs a version before 2.2.
#
# usage: git submodule update --init && docker build -t coco-lic-ros2 .
ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}
ARG CERES_URL=https://github.com/ceres-solver/ceres-solver/archive/refs/tags/2.0.0.tar.gz
ARG PYPI_INDEX_URL=https://pypi.org/simple
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake curl git python3-colcon-common-extensions python3-pip python3-venv \
      libboost-all-dev libeigen3-dev libgflags-dev libgoogle-glog-dev libopencv-dev libpcl-dev libsuitesparse-dev \
      libyaml-cpp-dev ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

# Ceres 2.0.0 cannot read the version of oneTBB, and SuiteSparse 7 needs the two integer types of a call to be the same
RUN mkdir /tmp/ceres && cd /tmp/ceres && curl -fL --retry 5 -o ceres.tar.gz "${CERES_URL}" \
    && echo "2ab0348e0f65fdf43bebcd325a1c73f7e8999691ee75e2a2981281931c42e9fa  ceres.tar.gz" | sha256sum -c - \
    && tar -xzf ceres.tar.gz --strip-components=1 \
    && sed -i 's/cholmod_jacobian.ncol,$/static_cast<SuiteSparse_long>(cholmod_jacobian.ncol),/' \
      internal/ceres/covariance_impl.cc \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
      -DTBB_VERSION=2021 \
    && cmake --build build --parallel 4 && cmake --install build && ldconfig && rm -rf /tmp/ceres

# for scripts/convert_bags.py
RUN python3 -m venv /opt/rosbags && /opt/rosbags/bin/pip install --no-cache-dir --index-url "${PYPI_INDEX_URL}" rosbags==0.11.11

ARG BUILD_JOBS=4
ARG COCO_LIC_NATIVE=OFF
COPY . /ws/src/coco-lic-ros2
RUN source /opt/ros/jazzy/setup.bash && cd /ws \
    && MAKEFLAGS="-j${BUILD_JOBS}" colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DCOCO_LIC_NATIVE=${COCO_LIC_NATIVE} \
    && printf '%s\n' '#!/bin/bash' 'source /ws/install/setup.bash' 'exec "$@"' > /entrypoint.sh && chmod +x /entrypoint.sh
WORKDIR /data
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
