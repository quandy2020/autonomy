#!/usr/bin/env bash

###############################################################################
# Copyright 2024 The OpenRobotic Beginner Authors (duyongquan). All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################

# Fail on first error.
set -e

cd "$(dirname "${BASH_SOURCE[0]}")"
. ./installer_base.sh

# Atlas find_package(g2o 1.0 CONFIG). Tag 20241228_git sets G2O_VERSION 1.0.0
# and exports g2o::core / types_sba / types_sim3 / solver_*.
G2O_TAG=20241228_git

THIRDPARTY="$(autonomy_thirdparty_dir)"
INSTALL_PREFIX="$(autonomy_cmake_install_prefix)"
THREAD_NUM=$(nproc)

if [[ -f "${INSTALL_PREFIX}/lib/cmake/g2o/g2oConfig.cmake" ]]; then
    ok "g2o already installed under ${INSTALL_PREFIX}, skipping source build"
    exit 0
fi

info "Installing g2o ${G2O_TAG} -> ${INSTALL_PREFIX}"

cd "${THIRDPARTY}"
if [[ ! -d g2o ]]; then
    git_clone_with_retry https://github.com/RainerKuemmerle/g2o.git "${G2O_TAG}" g2o
fi

cd g2o
rm -rf build
mkdir build && cd build

cmake \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -DCMAKE_PREFIX_PATH="${INSTALL_PREFIX}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_STANDARD=17 \
    -DBUILD_SHARED_LIBS=ON \
    -DG2O_BUILD_APPS=OFF \
    -DG2O_BUILD_EXAMPLES=OFF \
    -DG2O_USE_OPENGL=OFF \
    -DG2O_BUILD_SBA_TYPES=ON \
    -DG2O_BUILD_SIM3_TYPES=ON \
    ..

make -j"${THREAD_NUM}"
autonomy_make_install
autonomy_ldconfig

cd ../.. && rm -rf g2o/build

ok "Successfully installed g2o ${G2O_TAG}"
