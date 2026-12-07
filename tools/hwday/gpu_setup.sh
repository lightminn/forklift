#!/usr/bin/env bash
# (c) GPU wheels for read_frame on the Jetson (plan docs/plans/2026-12-07-read-frame-speed.md 12, user approved
# 2026-12-08). Runs ON the Jetson in ~/forklift (from the laptop: tools/hwday/jetson_gpu.sh STEP), one step at a
# time; every step stops at its first failure.
#
#   bash tools/hwday/gpu_setup.sh check      # read only: L4T, system CUDA, venv numpy, wheels, memory
#   bash tools/hwday/gpu_setup.sh install    # the four pinned wheels into .venv, numpy kept at 2.5.5
#   bash tools/hwday/gpu_setup.sh smoke      # tools/hwday/gpu_smoke.py with 1 and then 3 processes
#   bash tools/hwday/gpu_setup.sh rollback   # uninstall the four wheels and CuPy's kernel cache
#
# The CTK wheels (NVRTC + runtime 13.2.86) are always installed: cuda-pathfinder finds pip wheels before a system
# toolkit, and the wheels carry the NVRTC builtins and the headers CuPy compiles against, whereas a system
# /usr/local/cuda may have the libraries without them (Codex GPU r1 P2-1). check still records the system toolkit.
set -euo pipefail
cd "${FORKLIFT_DIR:-$HOME/forklift}"
PY=.venv/bin/python
NUMPY_PIN=2.5.5
WHEELS=(cupy-cuda13x cuda-pathfinder nvidia-cuda-nvrtc nvidia-cuda-runtime)

numpy_version() { "$PY" -c 'import numpy; print(numpy.__version__)'; }

case "${1:-}" in
check)
  cat /etc/nv_tegra_release || echo "no /etc/nv_tegra_release"
  ls -ld /usr/local/cuda /usr/local/cuda-13.2 2>/dev/null || echo "no /usr/local/cuda*"
  if [ -f /usr/local/cuda/version.json ]; then grep -A2 '"cuda"' /usr/local/cuda/version.json; fi
  find /usr/local/cuda/ \( -name 'libnvrtc*.so*' -o -name 'libcudart.so*' -o -name cuda_runtime.h \
    -o -name cuda_fp16.h \) 2>/dev/null || true
  ldconfig -p | grep -E 'libcuda\.so|libnvrtc|libcudart' || echo "ldconfig: no CUDA libraries"
  "$PY" -c 'import sys, numpy; print("python", sys.version.split()[0], "numpy", numpy.__version__)'
  "$PY" -m pip list 2>/dev/null | grep -iE 'cupy|nvidia-cuda|cuda-pathfinder' || echo "no gpu wheels yet"
  free -m
  df -h "$HOME"
  ;;
install)
  before=$(numpy_version)
  [ "$before" = "$NUMPY_PIN" ] || { echo "numpy is $before, not $NUMPY_PIN: not installing" >&2; exit 1; }
  for f in requirements/jetson-gpu.txt requirements/jetson-gpu-ctk.txt; do
    "$PY" -m pip install --only-binary=:all: --no-deps --require-hashes -r "$f"
  done
  after=$(numpy_version)
  [ "$after" = "$NUMPY_PIN" ] || { echo "numpy changed to $after" >&2; exit 1; }
  checked=$("$PY" -m pip check 2>&1 || true)
  echo "$checked"
  if grep -iqE 'cupy|cuda-pathfinder|nvidia-cuda' <<<"$checked"; then
    echo "pip check: the gpu wheels are not consistent" >&2
    exit 1
  fi
  echo "installed; numpy $after"
  ;;
smoke)
  PYTHONPATH=src "$PY" tools/hwday/gpu_smoke.py --procs 1
  PYTHONPATH=src "$PY" tools/hwday/gpu_smoke.py --procs 3
  ;;
rollback)
  "$PY" -m pip uninstall -y "${WHEELS[@]}"
  rm -rf "$HOME/.cupy/kernel_cache"
  echo "numpy $(numpy_version)"
  ;;
*)
  echo "usage: $0 check|install|smoke|rollback" >&2
  exit 2
  ;;
esac
