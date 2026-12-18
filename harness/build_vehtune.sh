#!/bin/sh
# Build the vehicle tuning / powertrain / vehicle-math vector generator from ForeverValidator's
# real sources, and write harness/vehtune_vectors.txt.
#   harness/vehtune_vectors.cpp  includes the module sources (scene_vehicle_car_tuning.cpp,
#                                scene_vehicle_car_powertrain.cpp, scene_vehicle_math.cpp,
#                                scene_vehicle_material.cpp, scene_vehicle_struct.cpp,
#                                func_keys_real.cpp) and defines the stand-ins for callees
#                                owned by other modules (wheels, collision, dynamics item).
#   Out-of-scope support (linked as objects): gm_vector, gm_matrix, gm_quaternion, gm_transform,
#   binary32_math, geometry_helpers, cmw_nod, mw_id, fast_string, and the constructor/vtable
#   stubs in vehtune_stubs.cpp.
# Usage: harness/build_vehtune.sh [N]   (N cases for cheap functions; tuning-sized ones N/10)
#        COV=1 harness/build_vehtune.sh  builds with --coverage -O0 (objects stay in $BUILD).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); if [ -z "$COV" ]; then trap 'rm -rf "$BUILD"' EXIT; fi; fi
if [ -n "$COV" ]; then OPT="-O0 --coverage"; else OPT="-O1"; fi
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include $OPT"
$CXX -c vehtune_vectors.cpp -o "$BUILD/vehtune_vectors.o"
$CXX -c vehtune_stubs.cpp -o "$BUILD/vehtune_stubs.o"
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/binary32_math.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/core/cmw_nod.cpp \
         engine/core/mw_id.cpp engine/core/fast_string.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ $OPT -no-pie "$BUILD"/*.o -o vehtune_vectors -Wl,--unresolved-symbols=ignore-all
./vehtune_vectors "${1:-2000}" > vehtune_vectors.txt
wc -l vehtune_vectors.txt
