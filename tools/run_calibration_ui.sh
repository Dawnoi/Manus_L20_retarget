#!/usr/bin/env bash
# Start the MANUS Qt glove-calibration UI and save its .mcal output where the
# Wuji L20 launch files load it by default.
set -euo pipefail

workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
tool_root="${MANUS_L20_CALIBRATION_UI_ROOT:-$workspace_root/Manus_L20_retarget-pick}"
app_root="$tool_root/deploy/manus-calibration"
app_binary="$app_root/bin/CalibrationGUI.out"
calibration_dir="${MANUS_CALIBRATION_DIR:-$workspace_root/src/input_devices/manus_input/manus_ros2/calibration}"
bundled_sdk="$app_root/lib/libManusSDK_Integrated.so"
workspace_sdk="$workspace_root/src/input_devices/manus_input/manus_ros2/ManusSDK/lib/libManusSDK_Integrated.so"

is_usable_sdk() {
  [[ -f "$1" ]] && [[ "$(stat -c '%s' "$1")" -gt 1000000 ]] &&
    ! grep -qF 'git-lfs.github.com/spec' "$1" 2>/dev/null
}

if [[ ! -x "$app_binary" ]]; then
  echo "MANUS Qt calibration UI not found: $app_binary" >&2
  echo "Set MANUS_L20_CALIBRATION_UI_ROOT to the project containing deploy/manus-calibration." >&2
  exit 1
fi
if [[ -n "${MANUS_SDK_LIBRARY:-}" ]]; then
  sdk_library="$MANUS_SDK_LIBRARY"
elif is_usable_sdk "$bundled_sdk"; then
  sdk_library="$bundled_sdk"
elif is_usable_sdk "$workspace_sdk"; then
  # The calibration package's copy can be a Git LFS pointer. Reuse the SDK
  # already installed for manus_ros2 in this workspace.
  sdk_library="$workspace_sdk"
else
  echo "Usable MANUS Integrated SDK library not found." >&2
  echo "Checked: $bundled_sdk" >&2
  echo "Checked: $workspace_sdk" >&2
  echo "Set MANUS_SDK_LIBRARY to a real libManusSDK_Integrated.so, or pull the Git LFS object." >&2
  exit 1
fi
if ! is_usable_sdk "$sdk_library"; then
  echo "MANUS_SDK_LIBRARY is not a usable Integrated SDK library: $sdk_library" >&2
  exit 1
fi

mkdir -p -- "$calibration_dir"
export MANUS_CALIBRATION_DIR="$calibration_dir"
export LD_LIBRARY_PATH="$(dirname -- "$sdk_library"):$app_root/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"

echo "MANUS Qt calibration output: $calibration_dir"
echo "After calibration, restart the MuJoCo or hardware launch so manus_data_publisher loads the new .mcal."
exec "$app_binary" "$@"
