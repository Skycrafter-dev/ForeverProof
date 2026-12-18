#!/bin/sh
# Build the geometry-intersection vector generator from ForeverValidator's real sources.
# The three module .cpp files are #included by geom_vectors.cpp (for their file-local helpers),
# so they are not linked separately. The remaining FV objects are linked for their real definitions.
# Three out-of-scope bodies (LocatedGmSurf::Surface, GmCollision::Neg, GmBoxAligned::LongestAxis)
# are copied verbatim into geom_vectors.cpp: their source files drag in the whole plug/collision system.
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -ffp-contract=off -I "$FV" geom_vectors.cpp \
  "$FV/engine/core/gm_vector.cpp" "$FV/engine/core/gm_matrix.cpp" \
  "$FV/engine/core/gm_quaternion.cpp" "$FV/engine/core/gm_transform.cpp" \
  "$FV/engine/physics/geometry/geometry_helpers.cpp" "$FV/engine/core/binary32_math.cpp" \
  "$FV/engine/physics/geometry/surface_shape_dispatch.cpp" \
  "$FV/engine/physics/geometry/surface_mesh_invariants.cpp" \
  "$FV/engine/physics/geometry/mesh_octree.cpp" \
  "$FV/engine/physics/geometry/mesh_collision_queries.cpp" \
  "$FV/engine/core/gm_bounds.cpp" \
  -o geom_vectors
./geom_vectors "${1:-2000}" > geom_vectors.txt
wc -l geom_vectors.txt
