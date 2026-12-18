#!/bin/sh
# Build the rigid-body dynamics vector generator from ForeverValidator's real sources.
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -ffp-contract=off -I "$FV" dyna_vectors.cpp \
  "$FV/engine/physics/dynamics/dyna_core.cpp" \
  "$FV/engine/core/gm_vector.cpp" "$FV/engine/core/gm_matrix.cpp" \
  "$FV/engine/core/gm_quaternion.cpp" "$FV/engine/core/gm_transform.cpp" \
  "$FV/engine/physics/geometry/geometry_helpers.cpp" "$FV/engine/core/binary32_math.cpp" \
  -o dyna_vectors
./dyna_vectors "${1:-2000}" > dyna_vectors.txt
wc -l dyna_vectors.txt
