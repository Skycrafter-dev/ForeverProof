#!/bin/sh
# Build the geometry-layer vector generator from ForeverValidator's real sources.
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -ffp-contract=off -I "$FV" gm_vectors.cpp \
  "$FV/engine/core/gm_vector.cpp" "$FV/engine/core/gm_matrix.cpp" \
  "$FV/engine/core/gm_quaternion.cpp" "$FV/engine/core/gm_transform.cpp" \
  "$FV/engine/physics/geometry/geometry_helpers.cpp" "$FV/engine/core/binary32_math.cpp" \
  -o gm_vectors
./gm_vectors "${1:-2000}" > gm_vectors.txt
wc -l gm_vectors.txt
