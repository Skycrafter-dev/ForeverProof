#!/bin/sh
# Builds everything (every proof is checked by the build) and runs every differential test that
# needs no game files: floats against the hardware and an SSE oracle, then each engine module
# against ForeverValidator's C++ (generators compiled from its real sources, scripts/fetch-fv.sh).
# A test passes with 0 mismatches and nothing on stderr (an out-of-range array read in Lean prints
# a panic and continues with a default value, which could match by luck).
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
lake build
lake build floatdiff arithvectors mathvectors gmvectors geomvectors geom2vectors dynavectors \
  dyna2vectors collvectors vehtunevectors vwheels vhandling vfeedback vlegacy vtick
BIN=$ROOT/.lake/build/bin
fail=0
# the proofs: only the standard axioms (propext, Classical.choice, Quot.sound), no sorryAx
ax=$(lake env lean scripts/axioms.lean)
if printf '%s\n' "$ax" | grep -v "depends on axioms: \[propext, Classical.choice, Quot.sound\]" | grep -q .; then
  echo "FAIL  axioms:"; printf '%s\n' "$ax"; fail=1
else
  echo "ok    axioms: $(printf '%s\n' "$ax" | wc -l) theorems, standard axioms only"
fi
run() {  # run NAME VECTORS...
  name=$1; shift
  out=$("$BIN/$name" "$@" 2>"$ROOT/build/$name.err") || true
  bad=$(printf '%s\n' "$out" | grep "mismatches" | grep -vc " 0 mismatches" || true)
  groups=$(printf '%s\n' "$out" | grep -c "mismatches" || true)
  errs=$(wc -c < "$ROOT/build/$name.err")
  if [ "$bad" = 0 ] && [ "$errs" = 0 ] && [ "$groups" -gt 0 ]; then
    echo "ok    $name: $groups groups, 0 mismatches"
  else
    echo "FAIL  $name: $bad failing of $groups groups, $errs bytes on stderr"; fail=1
  fi
}
mkdir -p build
run floatdiff 200000
sh harness/build_arith.sh >/dev/null && run arithvectors harness/arith_vectors.txt
sh harness/build_b32math.sh >/dev/null && run mathvectors harness/b32math_vectors.txt
for m in gm geom geom2 dyna dyna2 coll vehtune; do
  sh harness/build_$m.sh >/dev/null && run ${m}vectors harness/${m}_vectors.txt
done
for m in vwheels vhandling vfeedback vlegacy; do
  sh harness/build_$m.sh >/dev/null && run $m harness/${m}_vectors.txt
done
exit $fail
