#!/usr/bin/env bash
set -euo pipefail
toolkit_dir="$(cd "$(dirname "$0")/.." && pwd)"
preset="${1:-$toolkit_dir/params/params_const_velocity.json}"
if [ "$#" -gt 0 ]; then
  shift
fi
exec controller-trajectory -gp -ij "$preset" "$@"
