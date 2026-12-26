#!/usr/bin/env bash
set -eu
base="$(cd -- "$(dirname -- "$0")" && pwd)"
umask 077
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
exec "$base/.venv/bin/python" -Bu "$base/record.py" "$@"
