#!/bin/sh
# Whole-tick vectors: builds harness/vtick_vectors.cpp against the real ForeverValidator tree
# (CMake, Release, -ffp-contract=off like the tree's own targets) and runs it. The runtime's Step
# is intercepted with the linker (--wrap) to log the control ticks.
#
# Needs the game's packs (TMNF_PACKS: the TmUnitedForever/Packs directory) and either
#   MAP=<x.Challenge.Gbx> (+ SCRIPT, default harness/inputs/a10_base.txt)   a map driven by a script
#   REPLAY=<x.Replay.Gbx>                                                    a recorded replay
# STARTS=a,b,c   start ticks of the lines (default 100,200,...,900); OUT output directory.
# Writes OUT/vtick_map.txt (static world) and OUT/vtick_vectors.txt; replay them with
#   lake exe vtick OUT/vtick_vectors.txt
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
. "$HERE/env.sh"
export FV_ROOT
export VTICK_SRC=$HERE/vtick_vectors.cpp
B=${BUILD:-$HERE/../build/vtick}
mkdir -p "$B"
cp "$HERE/vtick_CMakeLists.txt" "$B/CMakeLists.txt"
if [ ! -f "$B/b/build.ninja" ]; then
  cmake -S "$B" -B "$B/b" -G Ninja -DCMAKE_BUILD_TYPE=Release > "$B/cfg.log"
fi
ninja -C "$B/b" ${JOBS:--j8} vtick_vectors
: "${TMNF_PACKS:?set TMNF_PACKS to the game's Packs directory}"
SCRIPT=${SCRIPT:-$HERE/inputs/a10_base.txt}
OUT=${OUT:-$HERE/vtick_out}
mkdir -p "$OUT"
"$B/b/vtick_vectors" "$TMNF_PACKS" "${MAP:-none}" "$SCRIPT" "$OUT"
wc -c "$OUT/vtick_map.txt" "$OUT/vtick_vectors.txt"
