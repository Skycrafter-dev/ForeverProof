#!/bin/sh
# Build the legacy handling model vector generator from ForeverValidator's
# real sources (scene_vehicle_car_legacy_models.cpp), and write harness/vlegacy_vectors.txt.
#   harness/vlegacy_vectors.cpp  includes the module source (scene_vehicle_car_legacy_models.cpp)
#                                and the tuning / math sources it needs, and defines the logged
#                                stand-ins for callees owned by other modules (wheels, handling,
#                                scene vehicle forces, water, hms item, tick source).
#   Out-of-scope support (linked as objects): gm_vector, gm_matrix, gm_quaternion, gm_transform,
#   binary32_math, geometry_helpers, cmw_nod, mw_id, fast_string, and the constructor/vtable
#   stubs in vehtune_stubs.cpp.
# Usage: harness/build_vlegacy.sh [N]   (N cases per test)
#        COV=1 harness/build_vlegacy.sh  builds with --coverage -O0 (objects stay in $BUILD).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); if [ -z "$COV" ]; then trap 'rm -rf "$BUILD"' EXIT; fi; fi
if [ -n "$COV" ]; then OPT="-O0 --coverage"; else OPT="-O1"; fi
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include $OPT"
$CXX -c vlegacy_vectors.cpp -o "$BUILD/vlegacy_vectors.o"
$CXX -c vehtune_stubs.cpp -o "$BUILD/vehtune_stubs.o"
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/binary32_math.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/core/cmw_nod.cpp \
         engine/core/mw_id.cpp engine/core/fast_string.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ $OPT -no-pie "$BUILD"/*.o -o vlegacy_vectors -Wl,--unresolved-symbols=ignore-all
./vlegacy_vectors "${1:-2000}" > vlegacy_vectors.txt
wc -l vlegacy_vectors.txt
