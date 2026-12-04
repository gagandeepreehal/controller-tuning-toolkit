#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
export ECAL_DATA="${ECAL_DATA:-$root/examples}"
output="${1:-controller_session.mcap}"
prefix="controller-tuning-$$"
trajectory="$prefix/trajectory"
gnss="$prefix/gnss"
controller="$prefix/controller"
topics=(--trajectory-topic "$trajectory" --gnss-topic "$gnss" --controller-topic "$controller")
native_args=()
scenario=()
if [ "$#" -ge 2 ]; then
  native_args=(--native-controller "$2")
fi
if [ "$#" -ge 3 ]; then
  native_args+=(--pursuit "$3")
  scenario=(-m smooth_path -tp circular -am 12 -de 45)
fi
recorder_pid=
controller_pid=

cleanup() {
  for pid in "$recorder_pid" "$controller_pid"; do
    if [ -n "$pid" ]; then
      kill "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

controller-record --output-path "$output" --start-timeout 20 "${topics[@]}" &
recorder_pid=$!
controller-simulate --dt 0.2 --frames 14 --discovery-timeout 8 "${topics[@]}" ${native_args[@]+"${native_args[@]}"} &
controller_pid=$!
controller-trajectory -gp -tf 5 -t 5 --topic "$trajectory" --discovery-timeout 9 ${scenario[@]+"${scenario[@]}"}
wait "$controller_pid"
controller_pid=
wait "$recorder_pid"
recorder_pid=
