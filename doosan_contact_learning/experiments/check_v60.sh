#!/usr/bin/env bash
# From the project root. Never overwrite an earlier batch.
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
kit="$PWD/docs/V60/Doosan_V60_Research_Kit"
p="$PWD/.venv/bin/python"
q="$PWD/.venv-v60/bin/python"
d="$PWD/outputs/v60/${1:?supply a fresh run ID}"
mkdir -p outputs/v60
mkdir "$d"
sha256sum docs/V60/work/predictions.md configs/peg_factorial.json experiments/{check_v60.sh,v60_*.py,independent_endpoint.py} tests/test_v60*.py > "$d/inputs.sha256"
(
  cd "$kit"
  sha256sum -c SHA256SUMS > "$d/kit_hashes.log"
  "$q" verify_v60.py --out "$d/kit" > "$d/verify.log"
  "$q" frontier_menu.py menu_example.json > "$d/menu.log"
  "$q" -m unittest test_menu -v > "$d/menu_tests.log" 2>&1
)
"$p" -m unittest discover -s tests -p 'test_v60*.py' -v > "$d/regression.log" 2>&1
"$p" -m experiments.v60_static export "$d"
"$q" -m experiments.v60_static verify "$d" | tee "$d/independent.log"
if [[ ${2:-} == --archive ]]; then
  audit="$kit/audit_doosan_v54.py"
  run=$("$p" -c 'import json; print(json.load(open("docs/evidence/sequence/index.json"))["run"])')
  "$p" -m experiments.sequence_review > "$d/sequence.log"
  "$p" -m unittest discover -s tests -p test_yaw_sequence.py > "$d/tests.log" 2>&1
  "$p" -m experiments.sequence_review --raw > "$d/sequence_raw.log"
  "$p" "$audit" --self-test > "$d/self.log"
  "$p" "$audit" --out "$d/table" > "$d/table.log"
  "$p" "$audit" --archive "outputs/yaw_sequence/$run" --out "$d/raw" > "$d/raw.log"
  "$p" -m experiments.v60_flips "$d" > "$d/flips.log"
  "$p" -m experiments.v60_signatures extract "$d"
  "$q" -m experiments.v60_signatures compare "$d" | tee "$d/probe.log"
fi
(cd "$d" && find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
