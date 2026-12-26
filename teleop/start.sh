#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1
if [ "$#" -eq 0 ]; then set -- simulate; fi
exec .venv/bin/python -B main.py "$@"
