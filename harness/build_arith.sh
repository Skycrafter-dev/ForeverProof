#!/bin/sh
# Exact SSE results of float/double arithmetic and conversions (NaN encodings included).
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -ffp-contract=off arith_vectors.cpp -o arith_vectors
./arith_vectors > arith_vectors.txt
wc -l arith_vectors.txt
