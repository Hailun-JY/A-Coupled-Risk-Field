#!/usr/bin/env bash
set -euo pipefail

data_root="${DATA_ROOT:-/data/datasets/trajdata}"
python_bin="${PYTHON_BIN:-python3}"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
output_root="${OUTPUT_ROOT:-${data_root}/ndd_pipeline/processed/urgent_vehicle_interactions/$(date -u +%Y%m%dT%H%M%SZ)}"

exec "$python_bin" -u "$script_dir/extract_urgent_interactions.py" \
  --data-root "$data_root" --output "$output_root" "$@"
