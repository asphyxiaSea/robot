set -eu
cd "$(dirname "$0")"
export PYTHONPATH="$PWD/trt/usr/lib/python3.12/dist-packages"
export LD_LIBRARY_PATH="$PWD/trt/usr/lib/aarch64-linux-gnu:$PWD/trt/usr/local/cuda-13.2/targets/sbsa-linux/lib"
.venv/bin/python gpu.py "${1:-models/yolo11n.onnx}"
