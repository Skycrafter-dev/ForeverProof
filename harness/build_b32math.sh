#!/bin/sh
# Reference vectors of ForeverValidator's binary32_math.cpp (the engine's transcendentals).
set -e
. "$(dirname "$0")/env.sh"
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -ffp-contract=off -I "$FV" b32math_vectors.cpp "$FV/engine/core/binary32_math.cpp" -o b32math_vectors
./b32math_vectors > b32math_vectors.txt
wc -l b32math_vectors.txt
