#!/bin/sh
# Build harness/vehtypes_defaults.cpp against ForeverValidator's real headers and the gm/support
# objects (same objects as build_vehtune.sh), and write its output to OUTFILE.
# Usage: harness/build_vehtypes.sh OUTFILE
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
BUILD=$(mktemp -d); trap 'rm -rf "$BUILD"' EXIT
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include -O1"
$CXX -c vehtypes_defaults.cpp -o "$BUILD/vehtypes_defaults.o"
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/binary32_math.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/core/cmw_nod.cpp \
         engine/core/mw_id.cpp engine/core/fast_string.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ -O1 -no-pie "$BUILD"/*.o -o "$BUILD/vehtypes_defaults" -Wl,--unresolved-symbols=ignore-all
"$BUILD/vehtypes_defaults" > "$1"
