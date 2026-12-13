#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/env.sh"
[[ -n "${NOVA_RUN_DIR:-}" ]] || { echo 'Create a new run first.'; exit 2; }
[[ ! -e "$NOVA_RUN_DIR/score/score.csv" ]] || { echo 'Score CSV already exists. Create a new run; do not overwrite evidence.'; exit 3; }
/usr/bin/python3 "$NOVA_ROOT/代码/score_watch.py" --output "$NOVA_RUN_DIR/score" \
  --ros-args -p use_sim_time:=true 2>&1 | tee "$NOVA_RUN_DIR/observer.log"
