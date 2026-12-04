#!/usr/bin/env bash
set -euo pipefail
if [ "$#" -gt 4 ]; then
  echo "Usage: $0 [OUTPUT_DIR [REFERENCE_MCAP_OR_ECAL_HDF5 [PURSUIT_BINARY [PID_BINARY]]]]" >&2
  exit 2
fi
output="${1:-tuning-output}"
mkdir -p "$output"
output="$(cd "$output" && pwd)"

source="${2:-}"
if [ -z "$source" ]; then
  source="$output/sample.mcap"
  controller-record --sample -o "$source"
else
  shopt -s nullglob
  parts=("$source"/*.hdf5)
  if [[ "$source" == *.hdf5 ]] || [ "${#parts[@]}" -gt 0 ]; then
    controller-convert-ecal -i "$source" -o "$output/reference.mcap" --combine
    source="$output/reference.mcap"
  fi
fi

controller-trajectory --offline -im "$source" -o "$output"
reference="$output/$(basename "$output")X_Y.csv"
if [ "$#" -ge 3 ]; then
  native=()
  if [ "$#" -ge 4 ]; then
    native=(--native-controller "$4")
  fi
  controller-track "$reference" --pursuit "$3" --csv "$output/controller-state.csv" ${native[@]+"${native[@]}"}
  controller-visualize -igc "$reference" -itc "$output/controller-state.csv" -o "$output/comparison.png"
else
  controller-visualize -igc "$reference" -itm "$source" -o "$output/comparison.png"
fi
