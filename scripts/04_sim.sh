#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/env.sh"
[[ -n "${NOVA_RUN_DIR:-}" ]] || { echo 'Run bash scripts/03_new_run.sh first.'; exit 2; }
[[ ! -e "$NOVA_RUN_DIR/simulator.log" ]] || { echo 'This run already has a simulator log. Create a new run after stopping all nodes.'; exit 3; }
ros2 launch robomini_sim sim.launch.py gui:=false render_backend:=cpu \
  side:=blue control_mode:=auto ammo_mode:=unlimited auto_advance:=true \
  partition:=robomini_A "$@" 2>&1 | tee "$NOVA_RUN_DIR/simulator.log"
