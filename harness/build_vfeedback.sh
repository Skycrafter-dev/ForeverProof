#!/bin/sh
# Build the contact feedback / turbo / water / force-pipeline vector generator from
# ForeverValidator's real scene_vehicle_car_feedback.cpp, and write harness/vfeedback_vectors.txt.
#   harness/vfeedback_vectors.cpp  includes the module source (scene_vehicle_car_feedback.cpp) and
#                                  the support sources it needs (func_keys_real, scene_vehicle_math,
#                                  scene_vehicle_material, scene_vehicle_struct,
#                                  scene_vehicle_car_tuning) and defines the stand-ins for callees
#                                  owned by other modules (wheels, scene_vehicle, legacy models,
#                                  the dynamics item, the collision water zone).
#   Out-of-scope support (linked as objects): gm_vector, gm_matrix, gm_quaternion, gm_transform,
#   binary32_math, geometry_helpers, cmw_nod, mw_id, fast_string.
# Usage: harness/build_vfeedback.sh [N]   (N cases for cheap functions; the pipeline uses N/10)
#        COV=1 harness/build_vfeedback.sh  builds with --coverage -O0 (objects stay in $BUILD).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); if [ -z "$COV" ]; then trap 'rm -rf "$BUILD"' EXIT; fi; fi
if [ -n "$COV" ]; then OPT="-O0 --coverage"; else OPT="-O1"; fi
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include $OPT"
$CXX -c vfeedback_vectors.cpp -o "$BUILD/vfeedback_vectors.o"
for f in engine/core/gm_bounds.cpp engine/core/gm_func.cpp engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/binary32_math.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/core/cmw_nod.cpp \
         engine/core/mw_id.cpp engine/core/fast_string.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ $OPT -no-pie "$BUILD"/*.o -o vfeedback_vectors -Wl,--unresolved-symbols=ignore-all
./vfeedback_vectors "${1:-300}" > vfeedback_vectors.txt
wc -l vfeedback_vectors.txt
