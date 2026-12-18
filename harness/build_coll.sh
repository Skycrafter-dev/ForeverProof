#!/bin/sh
# Build the collision-lane vector generator from ForeverValidator's real sources.
#   harness/coll_vectors.cpp  #includes the 14 lane sources (collision/*.cpp, world/physics_step.cpp,
#                             world/hms_zone_*.cpp) so the real code runs, with private members public.
#   Dependency sources (dynamics, geometry, core math, scene vehicle math, command buffer, timer)
#   are compiled as separate units and linked for their real definitions.
#   harness/coll_stubs.cpp  stubs for the out-of-lane symbols listed in harness/COLL_STATUS.md.
# Usage: harness/build_coll.sh [N]    (N = cases per randomized group; default 40, about 9 MB)
#        COV=1 harness/build_coll.sh  builds with --coverage -O0 into $BUILD (objects kept).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); trap 'rm -rf "$BUILD"' EXIT; fi
if [ -n "$COV" ]; then OPT="-O0 --coverage"; else OPT="-O2"; fi
CXX="g++ -std=c++17 -ffp-contract=off -I $FV -I $FV/../include $OPT"
$CXX coll_vectors.cpp -o "$BUILD/coll_vectors.o" -c
$CXX coll_stubs.cpp -o "$BUILD/coll_stubs.o" -c
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/gm_bounds.cpp engine/core/gm_map2.cpp \
         engine/core/binary32_math.cpp engine/core/cmw_nod.cpp engine/core/mw_cmd.cpp \
         engine/core/mw_cmd_buffer_core.cpp engine/core/mw_timer.cpp engine/core/mw_id.cpp engine/core/fast_string.cpp \
         engine/physics/dynamics/compute_corpus_forces.cpp engine/physics/dynamics/dyna_core.cpp \
         engine/physics/dynamics/hms_corpus_callbacks.cpp engine/physics/dynamics/hms_corpus_registry.cpp \
         engine/physics/dynamics/hms_corpus_water.cpp engine/physics/dynamics/hms_item.cpp \
         engine/physics/dynamics/hms_item_collision_properties.cpp \
         engine/physics/dynamics/hms_item_corpuses.cpp engine/physics/dynamics/hms_poc.cpp \
         engine/physics/geometry/geometry_helpers.cpp engine/physics/geometry/surface_geometry_primitives.cpp \
         engine/physics/geometry/gmsurf_shape_intersections.cpp engine/physics/geometry/gmsurf_triangle_intersection.cpp \
         engine/physics/geometry/surface_shape_dispatch.cpp engine/physics/geometry/surface_mesh_invariants.cpp \
         engine/physics/geometry/mesh_octree.cpp engine/physics/geometry/mesh_collision_queries.cpp \
         engine/physics/geometry/plug_surface.cpp engine/physics/geometry/plug_surface_collision.cpp \
         engine/physics/geometry/plug_surface_geometry.cpp engine/physics/geometry/plug_surface_material.cpp \
         engine/physics/geometry/static_collision_octree.cpp engine/scene/scene_vehicle_math.cpp engine/scene/plug_physical_object.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(echo "$f" | tr / _ | sed 's/\.cpp$/.o/')"
done
$CXX "$BUILD"/*.o -o coll_vectors
./coll_vectors "${1:-40}" > coll_vectors.txt
wc -l coll_vectors.txt
