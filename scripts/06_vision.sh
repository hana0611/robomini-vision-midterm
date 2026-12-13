#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/env.sh"
[[ -n "${NOVA_RUN_DIR:-}" ]] || { echo 'Create a new run first.'; exit 2; }
[[ ! -e "$NOVA_RUN_DIR/vision/vision.csv" ]] || { echo 'Vision CSV already exists. Create a new run; do not overwrite evidence.'; exit 3; }
# No --fire by default. Pass --fire only after the no-fire check succeeds.
# 无显示环境（SSH/纯终端）无法开 cv2 窗口：直接提示改用录制脚本，而不是抛异常。
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo 'No display detected (DISPLAY/WAYLAND_DISPLAY empty).'
  echo 'Option 1: run inside the Ubuntu desktop session (GUI terminal).'
  echo 'Option 2: headless run + recording:  /usr/bin/python3 scripts/run_and_record.py'
  exit 0
fi
/usr/bin/python3 "$NOVA_ROOT/代码/vision_node.py" "$@" --output "$NOVA_RUN_DIR/vision" \
  --ros-args -p use_sim_time:=true 2>&1 | tee "$NOVA_RUN_DIR/vision_console.log"
