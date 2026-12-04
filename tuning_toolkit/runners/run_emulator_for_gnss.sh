#!/usr/bin/env bash
set -euo pipefail
if [ "$#" -lt 1 ]; then
  echo "Usage: $0 INPUT.mcap [GNSS_TOPIC] [TRAJECTORY_OPTIONS...]" >&2
  exit 2
fi
source="$1"
shift
gnss_topic="${1:-gnss}"
if [ "$#" -gt 0 ]; then
  shift
fi
exec controller-trajectory -im "$source" -gn "$gnss_topic" "$@"
