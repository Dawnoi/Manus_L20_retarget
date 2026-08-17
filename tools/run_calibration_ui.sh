#!/usr/bin/env bash
# Start the MANUS Qt glove-calibration UI and save its .mcal output where the
# Wuji L20 launch files load it by default.
set -euo pipefail

workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
tool_root="${MANUS_L20_CALIBRATION_UI_ROOT:-$workspace_root/Manus_L20_retarget-pick}"
app_root="$tool_root/deploy/manus-calibration"
app_binary="$app_root/bin/CalibrationGUI.out"
sdk_library="$workspace_root/src/input_devices/manus_input/manus_ros2/ManusSDK/lib/libManusSDK_Integrated.so"
calibration_dir="${MANUS_CALIBRATION_DIR:-$workspace_root/src/input_devices/manus_input/manus_ros2/calibration}"

if [[ ! -x "$app_binary" ]]; then
  echo "MANUS Qt calibration UI not found: $app_binary" >&2
  echo "Set MANUS_L20_CALIBRATION_UI_ROOT to the project containing deploy/manus-calibration." >&2
  exit 1
fi
if [[ ! -f "$sdk_library" ]] || [[ "$(stat -c '%s' "$sdk_library")" -le 1000000 ]]; then
  echo "Usable MANUS Integrated SDK library not found: $sdk_library" >&2
  exit 1
fi

mkdir -p -- "$calibration_dir"
export MANUS_CALIBRATION_DIR="$calibration_dir"
export LD_LIBRARY_PATH="$(dirname -- "$sdk_library"):$app_root/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"

echo "MANUS Qt calibration output: $calibration_dir"
echo "After calibration, restart the MuJoCo or hardware launch so manus_data_publisher loads the new .mcal."
exec "$app_binary" "$@"
