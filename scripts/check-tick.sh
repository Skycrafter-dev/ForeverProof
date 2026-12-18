#!/bin/sh
# Whole-tick differential test and uber scan on the generated sets (harness/vtick_sets.sh).
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
lake build vtick
for d in harness/vtick_*/; do
  printf '%s ' "$d"; "$ROOT/.lake/build/bin/vtick" "$d/vtick_vectors.txt" | tail -1
done
