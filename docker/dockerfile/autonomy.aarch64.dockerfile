# Copyright 2025 The Autonomy Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# osrf/ros:humble-desktop is linux/amd64 only. Official ros:* tags publish arm64.
ARG BASE_IMAGE=ros:humble-ros-base
FROM ${BASE_IMAGE}

# Clash fake-ip (198.18.x) hijacks ports.ubuntu.com and often aliyun HTTP.
# Prefer Tsinghua HTTPS; override with AUTONOMY_UBUNTU_MIRROR / AUTONOMY_ROS2_MIRROR.
ARG UBUNTU_PORTS_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports
ARG ROS2_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu

ENV DEBIAN_FRONTEND=noninteractive

RUN set -eux; \
    printf '%s\n' \
      'Acquire::Retries "8";' \
      'Acquire::http::Timeout "60";' \
      'Acquire::https::Timeout "60";' \
      'Acquire::http::Pipeline-Depth "0";' \
      'Acquire::https::Pipeline-Depth "0";' \
      'Acquire::ForceIPv4 "true";' \
      > /etc/apt/apt.conf.d/99-autonomy-apt; \
    find /etc/apt -type f \( -name '*.list' -o -name '*.sources' \) -print0 \
      | xargs -0 -r sed -i \
        -e "s|https\?://ports.ubuntu.com/ubuntu-ports|${UBUNTU_PORTS_MIRROR}|g" \
        -e "s|https\?://mirrors.aliyun.com/ubuntu-ports|${UBUNTU_PORTS_MIRROR}|g" \
        -e "s|https\?://packages.ros.org/ros2/ubuntu|${ROS2_MIRROR}|g"; \
    if [ -f /etc/apt/sources.list.d/ros2.sources ]; then \
      sed -i \
        -e "s|https\?://packages.ros.org/ros2/ubuntu|${ROS2_MIRROR}|g" \
        -e 's/^Types:.*/Types: deb/' \
        /etc/apt/sources.list.d/ros2.sources; \
    fi; \
    find /etc/apt -type f -name '*.list' -print0 | xargs -0 -r sed -i '/^deb-src /d'; \
    if grep -Rqs 'packages.ros.org' /etc/apt; then \
      echo 'ROS2 apt still points at packages.ros.org' >&2; \
      grep -Rn 'packages.ros.org' /etc/apt >&2 || true; \
      exit 1; \
    fi; \
    apt-get update; \
    pkgs='sudo software-properties-common pkg-config autoconf automake cmake curl git unzip vim wget bc gdb libbz2-dev libceres-dev libblas-dev liblapack-dev liblua5.3-dev ninja-build python3-pip python3-dev python3-sphinx uuid-dev libsuitesparse-dev lsb-release libcairo2-dev libncurses5-dev libavcodec-dev libswscale-dev libflann-dev libqhull-dev libpcl-dev libtbb-dev bluez rfkill libmetis-dev libtool libtiff-dev libcurl4-openssl-dev libeigen3-dev liburdfdom-dev clang-format stow libegl1-mesa-dev libgles2-mesa-dev libgl1-mesa-dev'; \
    ok=0; \
    for attempt in 1 2 3 4 5; do \
      if apt-get install -y --no-install-recommends --fix-missing $pkgs; then \
        ok=1; \
        break; \
      fi; \
      echo "apt-get install failed (attempt ${attempt}), retrying..." >&2; \
      sleep $((attempt * 8)); \
      apt-get update || true; \
    done; \
    test "$ok" = 1; \
    rm -rf /var/lib/apt/lists/*


# # Setup entrypoint
# COPY scripts/workspace-entrypoint.sh /usr/local/bin/scripts/workspace-entrypoint.sh
# RUN chmod +x /usr/local/bin/scripts/workspace-entrypoint.sh
# ENTRYPOINT [ "/usr/local/bin/scripts/workspace-entrypoint.sh" ]

# Install autonomy dependencies (build context is docker/)
COPY install /tmp/install

# Setup GLOG environment variables in user home directory .bashrc
RUN touch /root/.bashrc && \
    echo '# GLOG environment variables' >> /root/.bashrc && \
    echo 'export GLOG_logtostderr=1' >> /root/.bashrc && \
    echo 'export GLOG_alsologtostderr=0' >> /root/.bashrc && \
    echo 'export GLOG_colorlogtostderr=1' >> /root/.bashrc && \
    echo 'export GLOG_minloglevel=0' >> /root/.bashrc

# thirdparty (world-writable so non-root dev containers can run install_*.sh)
RUN mkdir -p /thirdparty && chmod 1777 /thirdparty
RUN bash /tmp/install/install_gtest.sh
RUN bash /tmp/install/install_glog.sh
RUN bash /tmp/install/install_gflags.sh
RUN bash /tmp/install/install_protobuf.sh
RUN bash /tmp/install/install_grpc.sh
RUN bash /tmp/install/install_gperftools.sh
RUN bash /tmp/install/install_opencv.sh
RUN bash /tmp/install/install_ceres_solver.sh
RUN bash /tmp/install/install_fbow.sh
RUN bash /tmp/install/install_g2o.sh
RUN bash /tmp/install/install_behaviortree_cpp.sh
RUN bash /tmp/install/install_python_modules.sh
RUN bash /tmp/install/install_ipopt.sh
RUN chmod +x /tmp/install/install_habitat.sh && \
    HABITAT_WITH_CUDA=OFF bash /tmp/install/install_habitat.sh

# autonomy workspace
ENV AUTONOMY_WS=/workspace/autonomy

RUN mkdir -p $AUTONOMY_WS
WORKDIR $AUTONOMY_WS
