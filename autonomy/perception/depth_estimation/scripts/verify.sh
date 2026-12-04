#!/usr/bin/env bash
# End-to-end verification for depth_estimation.
#
# Runs the unit tests, the offline replay, the in-process component smoke and
# the mainboard + DAG wiring from the installed share directory, where the
# relative model / testdata / conf paths resolve.
#
# Overridable: AUTONOMY_INSTALL, AUTONOMY_BUILD, ONNXRUNTIME_LIB,
#              DEPTH_TESTDATA, DEPTH_PROVIDER, EVAL_PYTHON.

set -eo pipefail

ROOT=/workspace/autonomy/install/autonomy
if [ -n "$AUTONOMY_INSTALL" ]; then ROOT=$AUTONOMY_INSTALL; fi
BUILD=/workspace/autonomy/build/autonomy
if [ -n "$AUTONOMY_BUILD" ]; then BUILD=$AUTONOMY_BUILD; fi
ORT_LIB=/workspace/autonomy/.deps/onnxruntime-gpu-cpp/lib
if [ -n "$ONNXRUNTIME_LIB" ]; then ORT_LIB=$ONNXRUNTIME_LIB; fi
TESTDATA=depth_estimation/testdata
if [ -n "$DEPTH_TESTDATA" ]; then TESTDATA=$DEPTH_TESTDATA; fi
PROVIDER=cuda
if [ -n "$DEPTH_PROVIDER" ]; then PROVIDER=$DEPTH_PROVIDER; fi

if [ -n "$LD_LIBRARY_PATH" ]; then
  export LD_LIBRARY_PATH="$ORT_LIB:$ROOT/lib:$LD_LIBRARY_PATH"
else
  export LD_LIBRARY_PATH="$ORT_LIB:$ROOT/lib"
fi

cd "$ROOT/share/autonomy/perception"

echo "== unit tests =="
"$BUILD/bin/autonomy.perception.depth_estimator_test"

echo "== offline replay ($PROVIDER) =="
"$BUILD/bin/autonomy.perception_depth_replay" \
  --rgb "$TESTDATA/rgb.png" \
  --depth "$TESTDATA/raw_depth.png" \
  --model depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx \
  --provider "$PROVIDER" \
  --out /tmp/depth_refined.png \
  --preview /tmp/depth_comparison.png

echo "== component smoke (in-process) =="
"$BUILD/bin/autonomy.perception_depth_stub" "$TESTDATA"

# Completion score needs numpy/opencv; point EVAL_PYTHON at a python that has
# them (e.g. /workspace/autonomy/.deps/lingbot/venv/bin/python).
if [ -n "$EVAL_PYTHON" ] && [ -x "$EVAL_PYTHON" ]; then
  echo "== sparse completion (5% valid) =="
  "$BUILD/bin/autonomy.perception_depth_replay" \
    --rgb "$TESTDATA/rgb.png" \
    --depth "$TESTDATA/raw_depth_sparse5.png" \
    --model depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx \
    --provider "$PROVIDER" --out /tmp/depth_sparse5.png \
    --raw-out /tmp/depth_sparse5.bin
  "$EVAL_PYTHON" depth_estimation/scripts/eval_completion.py \
    --sparse "$TESTDATA/raw_depth_sparse5.png" \
    --gt "$TESTDATA/raw_depth.png" \
    --refined /tmp/depth_sparse5.bin
fi

echo "== mainboard + DAG =="
GLOG_logtostderr=1 "$ROOT/bin/mainboard" \
  -d dag/depth_estimator.dag >/tmp/depth_estimation_dag.log 2>&1 &
mb=$!
cleanup() {
  kill "$mb" 2>/dev/null || true
  wait "$mb" 2>/dev/null || true
}
trap cleanup EXIT
sleep 3
"$BUILD/bin/autonomy.perception_depth_stub" "$TESTDATA" --publish-only

echo "== done: /tmp/depth_refined.png, /tmp/depth_comparison.png, /tmp/depth_estimation_dag.log =="
