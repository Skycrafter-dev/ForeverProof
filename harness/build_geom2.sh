#!/bin/sh
# Build the mesh / surface / plug-surface geometry vector generator (geom2) from
# ForeverValidator's real sources, and write harness/geom2_vectors.txt.
#   harness/geom2_vectors.cpp  includes the module sources (mesh_octree.cpp,
#                              mesh_collision_queries.cpp, surface_mesh_invariants.cpp,
#                              surface_shape_dispatch.cpp, plug_surface*.cpp) and calls
#                              geom2StaticMain from harness/geom2_static.cpp, which includes
#                              static_collision_octree.cpp (separate unit: its helper names clash).
#   harness/geom2_stubs.cpp    constructors/vtable members of the CMwNod/CPlug bases.
#   Out-of-scope support (linked as objects): gm_vector, gm_matrix, gm_quaternion, gm_transform,
#   binary32_math, gm_bounds, geometry_helpers, surface_geometry_primitives,
#   gmsurf_shape_intersections, gmsurf_triangle_intersection.
#   GmBoxAligned::LongestAxis (collision_groups.cpp) is copied verbatim into geom2_vectors.cpp,
#   and GmCollision_Ellipsoid_Mesh_OptimizedCpu (optimized_cpu backend) is substituted there.
# Usage: harness/build_geom2.sh [N]   (N = vectors for the cheap cases; mesh cases use N/10)
#        COV=1 harness/build_geom2.sh  builds with --coverage -O0 (objects stay in $BUILD).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
if [ -n "$BUILD" ]; then mkdir -p "$BUILD"; else BUILD=$(mktemp -d); if [ -z "$COV" ]; then trap 'rm -rf "$BUILD"' EXIT; fi; fi
if [ -n "$COV" ]; then OPT="-O0 --coverage"; else OPT="-O2"; fi
CXX="g++ -std=c++17 -ffp-contract=off -I $FV $OPT"
$CXX -c geom2_vectors.cpp -o "$BUILD/geom2_vectors.o"
$CXX -c geom2_static.cpp -o "$BUILD/geom2_static.o"
$CXX -c geom2_stubs.cpp -o "$BUILD/geom2_stubs.o"
for f in engine/core/gm_vector.cpp engine/core/gm_matrix.cpp engine/core/gm_quaternion.cpp \
         engine/core/gm_transform.cpp engine/core/binary32_math.cpp engine/core/gm_bounds.cpp \
         engine/physics/geometry/geometry_helpers.cpp \
         engine/physics/geometry/surface_geometry_primitives.cpp \
         engine/physics/geometry/gmsurf_shape_intersections.cpp \
         engine/physics/geometry/gmsurf_triangle_intersection.cpp; do
  $CXX -c "$FV/$f" -o "$BUILD/$(basename "$f" .cpp).o"
done
g++ $OPT "$BUILD"/*.o -o geom2_vectors
./geom2_vectors "${1:-2000}" > geom2_vectors.txt
wc -l geom2_vectors.txt
