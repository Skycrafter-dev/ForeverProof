# How the engine is verified

The engine (`Core/`) is a port, so its correctness claim is an equivalence: the Lean
tick computes exactly what ForeverValidator's Reference tick computes, bit for
bit. That equivalence is **tested, not proved**: it is the one link between the
proofs and the game that rests on testing, so the testing is meant to be
thorough, reproducible and able to fail. The port is written so that it can be
tested this way at every level.

## Floats

`Core/Float` defines IEEE binary32 and binary64 generically: every
operation rounds its exact result once, to nearest-even. The exact result of
`+ − ×` is a dyadic number and that of `÷` and `√` a quotient, so every
operation is integer arithmetic followed by one rounding step (`roundScaled`).
Special values, NaN propagation and payloads follow x86 SSE, which is what
ForeverValidator compiles to (`-ffp-contract=off`, no fused multiply-add).

- `floatdiff` compares every operation with the machine's own floats on random
  and edge-case operands.
- `arithvectors` compares with an SSE oracle (`harness/arith_vectors.cpp`),
  NaN encodings and float↔double conversions included.
- `mathvectors` compares the engine's transcendentals
  (`binary32_math.cpp`: `sqrt`, `exp`, `sin`, `cos`, `tan`, `atan2`, `asin`,
  `acos`) with their C++ implementation.

## Engine modules

Each Lean module has a C++ generator in `harness/` that `#include`s
ForeverValidator's real sources, draws random inputs, calls the real
functions and prints inputs and outputs as hex words. The Lean test replays
the inputs and compares the outputs word by word. Code outside a module's
scope is replaced by stand-ins that are identical on both sides.

A test passes with **0 differing words and nothing on stderr**: in Lean, an
out-of-range array read prints a panic and continues with a default value,
which could match the C++ by luck.

| Suite | Scope | Groups |
|---|---|---|
| `gmvectors` | vectors, matrices, quaternions, transforms | 99 |
| `geomvectors`, `geom2vectors` | surfaces, shape intersections, meshes, octrees | 62 + 83 |
| `dynavectors`, `dyna2vectors` | rigid-body dynamics, items, corpora, force fields | 55 + 94 |
| `collvectors` | collision manager: groups, detection, response, physics step | 123 |
| `vehtunevectors` | vehicle tuning and curves | 78 |
| `vwheels`, `vhandling`, `vfeedback`, `vlegacy` | wheels, handling (burnout, donut), force feedback, handling models | 48 + 61 + 26 + 4 |

`scripts/check.sh` regenerates every vector set from the pinned ForeverValidator
commit and runs all suites.

## The whole tick

`harness/vtick_vectors.cpp` builds against the whole ForeverValidator tree. It
loads a map (driven by an input script) or a recorded replay into the physics
sandbox, Reference backend, and intercepts `ReplaySimulationRuntime::Step` with
the linker to log the exact control ticks. It writes:

- the static world once: every item, corpus, solid, collision tree, octree,
  trigger, the tuning, the vehicle struct, the vehicle materials and their
  fake-contact textures;
- for each chosen start tick, the complete dynamic state (the physics heap, the
  car's runtime state, the tuning's mutable curves, the race), the next 100
  control ticks, and the state after 1, 10 and 100 of them.

`lake exe vtick` decodes a start state, runs the Lean tick, encodes the result
the same way and compares every word. A run that ends (at the finish line)
leaves the later horizons empty.

Sets used so far:

| Set | Ticks covered |
|---|---|
| A10, scripted drive (driving, ramp, flight) | 9 × 100 |
| A10, 8.80 replay through the finish (finish-time estimate) | whole run |
| A01, 17.61 TAS (bugslides, uber at 1022, high-speed pulls) | whole run (1,760) |
| 58 TAS replays, 28 maps of all five series | whole runs, a start state every 100 ticks (1,872 start states, about 187,000 ticks) |

All of them: 0 differing words.

**Mutation checks.** A test that cannot fail proves nothing, so the whole-tick
test was checked against deliberate bugs: a tick that does nothing (1,193
differing words), a ×1.001 error in one line of the motion integration (454
words, first in the car's position), a broken finish-time estimate (4 words, in
the finish time).

## Bugs these tests found

- The finish-time estimate in C++ re-runs part of the tick on the live state and
  restores only what each `RuntimeClone` holds; leftovers of the last probe
  substep stay. The port first restored everything. It now restores clone
  members only (`restoreClone`), threads the state through the probes, and
  probes into a local collision buffer, as the C++ does.
- Fake-contact surfaces (11 of the 58 replays, on B and D maps; not on A01 or A10): the vehicle
  samples a texture under each wheel to fake bumps. The textures were not part
  of the dumped world, so the port skipped the contacts; found on B11, localized
  to `CreateFakeContacts` by comparing every collision call and every substep
  of one tick, and fixed by dumping the textures.

## What is not covered

- `ReplaySimulationRuntime::Start` and the 2.6 s countdown before race tick 0:
  runs are compared from states after the countdown.
- Water (`waterZone` is not wired): none of the tested maps has any.
- The scene, mobil and solid code outside the tick path
  (`SceneExtWiring`, `PlugSolid`, `SceneMobil`, `SceneVehicle`): ported, not
  differential-tested.
- `partial def`s (mesh-mesh tree traversal, octree builders): executable, but
  a proof that unfolds them needs a version with a termination measure.
