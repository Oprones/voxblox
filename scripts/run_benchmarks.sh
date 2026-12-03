#!/usr/bin/env bash
set -euo pipefail
OUT_JSON="${1:-bench_voxblox.json}"
BIN="${BUILD_DIR:-build/voxblox}/bench_tsdf_esdf"
if [ ! -x "$BIN" ]; then
  echo "Benchmark binary not found at $BIN. Build first with:"
  echo "  colcon build --packages-select minkindr voxblox --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON"
  exit 1
fi
"$BIN" --benchmark_format=json --benchmark_out="$OUT_JSON"
python3 - "$OUT_JSON" <<'PY'
import json, sys
data = json.load(open(sys.argv[1]))
print("\n| Benchmark | Mean (ms) | CPU (ms) | Blocks |")
print("|---|---:|---:|---:|")
for b in data.get("benchmarks", []):
    blocks = b.get("allocated_blocks", b.get("esdf_blocks", "-"))
    print(f"| `{b['name']}` | {b['real_time']:.2f} | {b['cpu_time']:.2f} | {blocks} |")
PY
