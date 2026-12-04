#!/usr/bin/env bash
# End-to-end verification for center_point_detector.
#
# Runs the unit tests, the offline replay, the in-process component smoke and
# the mainboard + DAG wiring, all from the installed share directory so the
# relative model / testdata / conf paths resolve.
#
# Overridable: AUTONOMY_INSTALL, AUTONOMY_BUILD, ONNXRUNTIME_LIB,
#              CENTERPOINT_SCAN, CENTERPOINT_PROVIDER.

set -eo pipefail

ROOT=/workspace/autonomy/install/autonomy
if [ -n "$AUTONOMY_INSTALL" ]; then ROOT=$AUTONOMY_INSTALL; fi
BUILD=/workspace/autonomy/build/autonomy
if [ -n "$AUTONOMY_BUILD" ]; then BUILD=$AUTONOMY_BUILD; fi
ORT_LIB=/workspace/autonomy/.deps/onnxruntime-gpu-cpp/lib
if [ -n "$ONNXRUNTIME_LIB" ]; then ORT_LIB=$ONNXRUNTIME_LIB; fi
SCAN=center_point_detector/testdata/kitti_000000.bin
if [ -n "$CENTERPOINT_SCAN" ]; then SCAN=$CENTERPOINT_SCAN; fi
PROVIDER=cuda
if [ -n "$CENTERPOINT_PROVIDER" ]; then PROVIDER=$CENTERPOINT_PROVIDER; fi

if [ -n "$LD_LIBRARY_PATH" ]; then
  export LD_LIBRARY_PATH="$ORT_LIB:$ROOT/lib:$LD_LIBRARY_PATH"
else
  export LD_LIBRARY_PATH="$ORT_LIB:$ROOT/lib"
fi

cd "$ROOT/share/autonomy/perception"

echo "== unit tests =="
"$BUILD/bin/autonomy.perception.center_point_test"

echo "== offline replay ($PROVIDER) =="
"$BUILD/bin/autonomy.perception_center_point_replay" \
  --points "$SCAN" \
  --encoder center_point_detector/models/base/pts_voxel_encoder.onnx \
  --head center_point_detector/models/base/pts_backbone_neck_head.onnx \
  --out /tmp/center_point_bev.png \
  --provider "$PROVIDER"

echo "== component smoke (in-process) =="
"$BUILD/bin/autonomy.perception_center_point_stub" "$SCAN"

echo "== mainboard + DAG =="
GLOG_logtostderr=1 "$ROOT/bin/mainboard" \
  -d dag/center_point_detector.dag >/tmp/center_point_dag.log 2>&1 &
mb=$!
cleanup() {
  kill "$mb" 2>/dev/null || true
  wait "$mb" 2>/dev/null || true
}
trap cleanup EXIT
sleep 2
"$BUILD/bin/autonomy.perception_center_point_stub" "$SCAN" --publish-only

echo "== done: /tmp/center_point_bev.png, /tmp/center_point_dag.log =="
