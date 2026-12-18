#!/bin/sh
# Build the wheel vector generator from ForeverValidator's real scene_vehicle_car_wheels.cpp and
# write harness/vwheels_vectors.txt.
#   harness/vwheels_vectors.cpp  includes scene_vehicle_car_wheels.cpp and scene_vehicle_math.cpp;
#                                the callees of other modules are stand-ins defined there.
#   harness/vwheels_stubs.cpp    constructors / destructors of the car class chain.
#   Out-of-scope support (linked as objects): gm_vector, gm_matrix, gm_quaternion, gm_transform,
#   gm_bounds, gm_func, binary32_math, geometry_helpers, cmw_nod, mw_id, fast_string.
# Usage: harness/build_vwheels.sh [N]   (N cases per function, default 300)
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); trap 'rm -rf "$BUILD"' EXIT; fi
OPT="-O1"
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include $OPT"
$CXX -c vwheels_vectors.cpp -o "$BUILD/vwheels_vectors.o"
$CXX -c vwheels_stubs.cpp -o "$BUILD/vwheels_stubs.o"
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/gm_bounds.cpp engine/core/gm_func.cpp \
         engine/core/binary32_math.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/core/cmw_nod.cpp \
         engine/core/mw_id.cpp engine/core/fast_string.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ $OPT -no-pie "$BUILD"/*.o -o vwheels_vectors -Wl,--unresolved-symbols=ignore-all
./vwheels_vectors "${1:-300}" > vwheels_vectors.txt
wc -l vwheels_vectors.txt
