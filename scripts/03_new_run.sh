#!/usr/bin/env bash
set -eo pipefail
NOVA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$NOVA_ROOT/复现结果"
run_dir="$(mktemp -d "$NOVA_ROOT/复现结果/run_$(date +%Y%m%d_%H%M%S)_XXXX")"
printf '%s\n' "$run_dir" > "$NOVA_ROOT/复现结果/当前轮次.txt"
echo "NEW RUN: $run_dir"
echo 'Start simulator, observer and vision in separate terminals. Never change run while they are running.'
