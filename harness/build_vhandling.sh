#!/bin/sh
# Build the burnout / geared-drive / car-core vector generator from ForeverValidator's real sources,
# and write harness/vhandling_vectors.txt.
#   harness/vhandling_vectors.cpp  includes the module sources (scene_vehicle_car_handling.cpp,
#                                  scene_vehicle_car.cpp, scene_vehicle_car_tuning.cpp,
#                                  scene_vehicle_math.cpp, func_keys_real.cpp) and defines the
#                                  stand-ins for callees owned by other modules.
#   Out-of-scope support (linked as objects): as build_vehtune.sh, and the base-class stubs in
#   vhandling_stubs.cpp (constructors of CSceneVehicle / CSceneMobil / CHmsCorpus).
# Usage: harness/build_vhandling.sh [N]   (N cases for cheap functions; tuning-sized ones N/10)
#        COV=1 harness/build_vhandling.sh  builds with --coverage -O0 (objects stay in $BUILD).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); if [ -z "$COV" ]; then trap 'rm -rf "$BUILD"' EXIT; fi; fi
if [ -n "$COV" ]; then OPT="-O0 --coverage"; else OPT="-O1"; fi
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include $OPT"
$CXX -c vhandling_vectors.cpp -o "$BUILD/vhandling_vectors.o"
$CXX -c vhandling_stubs.cpp -o "$BUILD/vhandling_stubs.o"
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/binary32_math.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/core/cmw_nod.cpp \
         engine/core/mw_id.cpp engine/core/fast_string.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ $OPT -no-pie "$BUILD"/*.o -o vhandling_vectors -Wl,--unresolved-symbols=ignore-all
./vhandling_vectors "${1:-2000}" > vhandling_vectors.txt
wc -l vhandling_vectors.txt
