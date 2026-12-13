#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cmake -S 代码/cpp -B build -DCMAKE_BUILD_TYPE=Release -DNOVA_SIM=ON -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build --parallel 2
/usr/bin/python3 代码/selftest.py
