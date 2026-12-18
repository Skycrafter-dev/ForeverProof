#!/bin/sh
# Remove generated vectors and generator binaries (all reproducible).
cd "$(dirname "$0")"
rm -f ./*_vectors.txt ./*_vectors ./b32math_vectors ./arith_vectors
rm -rf ./vtick_*/ ./vtick_out
