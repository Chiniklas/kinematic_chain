#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export MPLCONFIGDIR="${MPLCONFIGDIR:-${TMPDIR:-/tmp}/kinematic-chain-matplotlib}"
exec python3 "${project_dir}/src/analysis/run.py" "$@"
