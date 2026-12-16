#!/usr/bin/env bash
# Builds a TensorRT engine from an ONNX model, on THIS device (engines are
# hardware+TensorRT-version-specific -- never copy a .engine file between
# devices or even between TensorRT versions on the same device).
#
# Usage: edge/build_trt_engine.sh <model.onnx> <output.engine> [precision: fp16|fp32]
set -euo pipefail

onnx="$1"
engine="$2"
precision="${3:-fp16}"

TRTEXEC="$(find /usr/src/tensorrt/bin /usr/bin -iname trtexec 2>/dev/null | head -1)"
if [ -z "$TRTEXEC" ]; then
  echo "trtexec not found -- is TensorRT installed?" >&2
  exit 1
fi

precision_flag=""
if [ "$precision" = "fp16" ]; then
  precision_flag="--fp16"
elif [ "$precision" = "fp32" ]; then
  precision_flag=""
else
  echo "Unknown precision '$precision' (expected fp16 or fp32)" >&2
  exit 1
fi

echo "Building TensorRT engine ($precision): $onnx -> $engine"
"$TRTEXEC" --onnx="$onnx" --saveEngine="$engine" $precision_flag \
  --workspace=512 --verbose 2>&1 | tail -60
echo "Done: $engine"
