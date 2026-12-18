# Working on ForeverProof

- The engine follows ForeverValidator file by file and line by line: same
  operations, same order, same branches. A port change goes with the matching
  C++ reference in its doc comment.
- Every change to `Core` passes `scripts/check.sh`, and the whole-tick
  sets (`scripts/check-tick.sh`) if you have the game files: 0 differing words,
  nothing on stderr.
- `Core` and the tests use Lean core and Std only.
- Proofs: no `sorry`, standard axioms only (`scripts/axioms.lean`).
