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

FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive

# install packages
RUN apt clean
RUN apt-get update && apt-get install -y sudo \
    software-properties-common \
    pkg-config \
    autoconf \
    automake \
    cmake \
    gcc-11-aarch64-linux-gnu \
    g++-11-aarch64-linux-gnu \
    gcc-12-arm-linux-gnueabihf \
    g++-12-arm-linux-gnueabihf \
    curl \
    git \
    unzip \
    vim \
    wget \
    bc \
    gdb \
    libblas-dev \
    liblapack-dev \
    liblua5.3-dev \
    ninja-build \
    sphinx \
    python3-pip \
    python3-dev \
    python3-sphinx \
    uuid-dev \
    libsuitesparse-dev \
    lsb-release \
    libcairo2-dev \
    libncurses5-dev \
    libavcodec-dev \
    libswscale-dev \
    libflann-dev \
    libqhull-dev \
    bluez \
    rfkill \
    libmetis-dev \
    libtool \
    libtiff-dev \
    libcurl4-openssl-dev \
    libeigen3-dev \
    uuid-dev \
    liburdfdom-dev \
    clang-format \
    stow && \
    ln -s /usr/bin/aarch64-linux-gnu-gcc-11 /usr/local/bin/aarch64-linux-gnu-gcc && \
    ln -s /usr/bin/aarch64-linux-gnu-g++-11 /usr/local/bin/aarch64-linux-gnu-g++ && \
    ln -s /usr/bin/arm-linux-gnueabihf-gcc-12 /usr/local/bin/arm-linux-gnueabihf-gcc && \
    ln -s /usr/bin/arm-linux-gnueabihf-g++-12 /usr/local/bin/arm-linux-gnueabihf-g++ && \
    rm -rf /var/lib/apt/lists/*


# # Setup entrypoint
# COPY scripts/workspace-entrypoint.sh /usr/local/bin/scripts/workspace-entrypoint.sh
# RUN chmod +x /usr/local/bin/scripts/workspace-entrypoint.sh
# ENTRYPOINT [ "/usr/local/bin/scripts/workspace-entrypoint.sh" ]

# Install autonomy dependencies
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
RUN bash /tmp/install/install_assimp.sh
RUN bash /tmp/install/install_ogre.sh
RUN bash /tmp/install/install_ipopt.sh

# autonomy workspace
ENV AUTONOMY_WS /workspace/autonomy

RUN mkdir -p $AUTONOMY_WS
WORKDIR $AUTONOMY_WS
