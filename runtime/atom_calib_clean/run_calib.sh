#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://${ROOT}/config/cyclonedds.xml}"
export PYTHONPATH="${ROOT}:${ROOT}/idl_pkg${PYTHONPATH:+:${PYTHONPATH}}"
exec "${ROOT}/.venv/bin/python" -m atom_skill.tools.calibrate_a2 "$@"
