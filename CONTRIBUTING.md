# Contributing

## The engine (`Core`)

- The port follows ForeverValidator file by file and line by line: the same
  operations, in the same order, with the same branches. Each definition names
  the C++ function it ports in its doc comment.
- Every change passes `scripts/check.sh`, and the whole-tick sets
  (`scripts/check-tick.sh`) when you have the game files: 0 differing words and
  nothing on stderr.
- The engine and the tests use Lean core and Std only.

## Theorems (`Uberbug` and future libraries)

- No `sorry`, and only the standard axioms: add each new theorem to
  `scripts/axioms.lean`, which `scripts/check.sh` runs.
- Statements about the game go through the engine's own functions or its
  observation log, never through a separate re-implementation.
- What is proved and what is only tested stay separate in the docs.

## A new mechanic

A study of another mechanic (a noseboost, a wall bug, ...) gets its own
library next to `Uberbug`: its definitions on the engine, the facts it
relies on, proved against the engine functions, and a check on recorded runs.
