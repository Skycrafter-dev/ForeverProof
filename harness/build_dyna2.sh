#!/bin/sh
# Build the dynamics object-layer vector generator from ForeverValidator's real sources.
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
g++ -std=c++17 -O1 -ffp-contract=off -I "$FV" -I "$FV/../include" dyna2_vectors.cpp \
  "$FV/engine/physics/dynamics/dyna_core.cpp" \
  "$FV/engine/core/gm_vector.cpp" "$FV/engine/core/gm_matrix.cpp" \
  "$FV/engine/core/gm_quaternion.cpp" "$FV/engine/core/gm_transform.cpp" \
  "$FV/engine/physics/geometry/geometry_helpers.cpp" "$FV/engine/core/binary32_math.cpp" \
  -o dyna2_vectors
./dyna2_vectors "${1:-2000}" > dyna2_vectors.txt
wc -l dyna2_vectors.txt
