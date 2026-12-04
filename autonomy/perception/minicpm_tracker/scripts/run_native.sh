#!/usr/bin/env bash
# Run the native MiniCPM-RobotTrack component (DINOv3 + SigLIP + 0.5B policy).
#
# Requires the ONNX Runtime GPU SDK: the CPU package has no CUDA provider, and
# a mismatched core/provider pair crashes inside Ort::Session::Run.
set -euo pipefail
ORT_SDK="${ONNXRUNTIME_SDK:-/workspace/autonomy/.deps/onnxruntime-gpu-cpp}"
PERCEPTION_SHARE="${PERCEPTION_SHARE:-/workspace/autonomy/install/autonomy/share/autonomy/perception}"
MAINBOARD="${MAINBOARD:-/workspace/autonomy/install/autonomy/bin/mainboard}"

export LD_LIBRARY_PATH="${ORT_SDK}/lib:/workspace/autonomy/install/autonomy/lib:${LD_LIBRARY_PATH:-}"
cd "${PERCEPTION_SHARE}"
exec "${MAINBOARD}" -d dag/minicpm_tracker_native.dag "$@"
