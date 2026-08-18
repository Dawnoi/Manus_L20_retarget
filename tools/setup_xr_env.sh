#!/usr/bin/env bash
set -eo pipefail

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "请使用 source tools/setup_xr_env.sh" >&2
  exit 2
fi

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
xr_prefix="${XR_CONDA_PREFIX:-$HOME/.conda/envs/xr}"

if [[ ! -x "$xr_prefix/bin/python" ]]; then
  echo "找不到 xr Python：$xr_prefix/bin/python" >&2
  echo "请先创建环境：conda create -n xr python=3.10" >&2
  return 1
fi

if command -v conda >/dev/null 2>&1; then
  eval "$(conda shell.bash hook)"
  conda activate xr
else
  echo "当前 shell 没有 conda 命令，无法激活 xr。" >&2
  return 1
fi

source /opt/ros/humble/setup.bash
if [[ -f "$workspace_root/install/setup.bash" ]]; then
  source "$workspace_root/install/setup.bash"
fi

export XR_CONDA_PREFIX="$xr_prefix"
export CONDA_RETARGET_SITE="$xr_prefix/lib/python3.10/site-packages"
export PIN_CMEEL_PREFIX="$CONDA_RETARGET_SITE/cmeel.prefix"
export PYTHONNOUSERSITE=1
export PYTHONPATH="$PIN_CMEEL_PREFIX/lib/python3.10/site-packages:$CONDA_RETARGET_SITE:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$PIN_CMEEL_PREFIX/lib:$PIN_CMEEL_PREFIX/lib64:$xr_prefix/lib:${LD_LIBRARY_PATH:-}"
export MUJOCO_PYTHONPATH="$CONDA_RETARGET_SITE"
export WUJI_L20_ROOT="$workspace_root"
export L20_SDK_ROOT="$workspace_root/vendor/l20_sdk"
export L20_LEFT_URDF="$workspace_root/src/l20_description/urdf/linkerhand_L20v10.1_left_wuji_compatible.urdf"

"$xr_prefix/bin/python" - <<'PY'
import importlib.util
import sys

required = ("numpy", "scipy", "mujoco", "nlopt", "pinocchio", "wuji_retargeting")
missing = [name for name in required if importlib.util.find_spec(name) is None]
if missing:
    raise SystemExit("xr 环境缺少依赖: " + ", ".join(missing))
for name in required:
    __import__(name)
print("xr runtime ready:", sys.executable)
PY

echo "WUJI_L20_ROOT=$WUJI_L20_ROOT"
echo "L20_SDK_ROOT=$L20_SDK_ROOT"
echo "L20_LEFT_URDF=$L20_LEFT_URDF"
