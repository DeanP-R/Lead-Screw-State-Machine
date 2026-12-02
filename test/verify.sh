#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
pio run -e nanoatmega328
pio test -e native
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s test -p 'test_*.py' -v
bash test/run-simulation.sh
