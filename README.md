<picture>
  <source media="(prefers-color-scheme: dark)" srcset=".github/readme/hero-dark.svg">
  <img src=".github/readme/hero-light.svg" alt="ForeverProof: TrackMania United Forever physics in Lean 4. The A01 TAS uberbug at race tick 1022 drawn substep by substep from the Lean engine's log: the hit, the donut start, and the pull that throws the car from 173 to 1092 km/h" width="100%">
</picture>

[![CI](https://img.shields.io/github/actions/workflow/status/Skycrafter-dev/ForeverProof/ci.yml?style=flat-square&color=141a22&label=proofs%20%2B%20tests)](.github/workflows/ci.yml)
[![Lean 4](https://img.shields.io/badge/Lean-v4.37.0-141a22?style=flat-square)](lean-toolchain)
[![License: MIT](https://img.shields.io/badge/license-MIT-141a22?style=flat-square)](LICENSE)

# ForeverProof

The physics of TrackMania United Forever in **Lean 4**, bit for bit, and the
**uberbug** stated and reasoned about as mathematics.

ForeverProof is a port of [ForeverValidator](https://github.com/Skycrafter-dev/ForeverValidator)'s
Reference engine: one 10 ms game tick (forces, wheels, donuts, collisions,
checkpoints, the finish line and its sub-tick finish time), written in Lean,
on IEEE-754 floats defined from first principles. On top of it sits a formal
model of the uberbug, the donut pull that turns a hit into hundreds of km/h,
with machine-checked facts about when the game can produce one.

| | |
|---|---|
| **Core** | IEEE binary32/binary64 + the whole Reference tick (~18,000 lines) |
| **Uberbug** | the uberbug model: definitions and proofs about the core |

## What is proven, what is tested, what is trusted

| Claim | How it is established |
|---|---|
| Every float operation is IEEE-754 round-to-nearest-even, x86 SSE semantics (NaNs included) | definition in Lean; checked against hardware and an SSE oracle (`floatdiff`, `arithvectors`) |
| The Lean tick computes exactly what ForeverValidator's Reference tick computes | **differential tests**: 0 differing bits over the complete dynamic state, on every module and on whole runs (below) |
| An uber observation is recorded only under the game's conditions, and carries the game's formula | **proved** in Lean (`Uberbug/EngineFacts.lean`) |
| A speed gain in the situation, above the stage budgets, is a donut pull explained by the kernel | **proved** from the stage budgets (`Uberbug/Theorem.lean`); budgets checked exactly on recorded runs, their proof on the vehicle code open |
| The uber model finds the real ubers | **checked** on all 63 ubers of a reviewed TAS catalog (below) |
| ForeverValidator Reference is the game | ForeverValidator's own replay validation (outside this project) |

Proofs use no `sorry` and no axioms beyond Lean's standard three.

## Results

**Bit-exact against ForeverValidator.** Each Lean module replays vectors
written by a C++ generator compiled from ForeverValidator's real sources
(761 test groups). The whole tick is then compared word by word: every
item, corpus, collision zone, contact buffer and tree of the physics world, the
car's complete state, the tuning and the race, after 1, 10 and 100 ticks from
states of real runs:

- A10-Acrobatic: a scripted drive, and an 8.80 run through the finish line
  (the sub-tick finish-time estimate included);
- A01: the full 17.61 TAS, 1,760 ticks, bugslides and uber included;
- the 58 replays of a reviewed TAS uber catalog, on 28 maps of all five
  series (36,500 ticks).

Every one: **0 differing bits**.

**The uber model on real ubers.** The model reports all 63 accepted ubers of
the catalog at their exact tick. It also catches the 6 candidates the
catalog's review had rejected because the donut looked inactive at the tick
boundary: at uber speeds a donut starts, pulls and ends inside one tick, and
the model sees substeps. On A10, a full 8.80 run has no donut start at all.

**Where speed comes from.** Over the same 58 runs from start to finish, of the
93,709 ticks between 150 and 400 km/h that neither climb nor fall faster than
half their speed, none gains more than 2.4 km/h without a donut pull, and every
tick that gains more than 3 km/h contains one. `near_speed_gain_is_pull` proves
the general form: under per-stage budgets on the engine (checked exactly on
every substep of those ticks), a gain above the budgets is a pull, explained by
the two-line kernel `t²/r · e^((r − R) − 0.2·v_r)`. Proving the budgets
themselves on the vehicle code is the open part ([docs/uber-model.md](docs/uber-model.md)).

**Speed.** The tick runs on the specification itself (no hardware floats):
about 5 ms per tick; the A10 vector set (900 ticks) replays in 5 s.

## The uberbug, formally

```
substep k      the donut starts: EnterCircularBurnout places the centre R from
               the body, at a right angle to the velocity (gas + brake + steer,
               wheels down, nose speed in (10.8, 75) km/h)
               the hit: that substep's contacts push the car off the circle
substep k+1    the pull: ApplyCircularBurnoutForces, force toward the centre
               t²/r · e^((r − R) − 0.2·v_r)
               an uber: speed after substep k+1 > speed when the donut started
```

`Uberbug/Model.lean` defines this on the engine itself (`UberAt`), and
`Uberbug/EngineFacts.lean` proves the observations it uses come from the
game's own code paths: [docs/uber-model.md](docs/uber-model.md).

## Build and test

```sh
lake build                 # the core, the uber model, and every proof
scripts/fetch-fv.sh        # ForeverValidator at the verified commit (MIT, C++)
scripts/check.sh           # floats + every engine module vs ForeverValidator
```

Whole-tick tests need the game's files (your own install):

```sh
export TMNF_PACKS=".../TmUnitedForever/Packs"
export A10_MAP=... A10_REPLAY=... A01_REPLAY=...
harness/vtick_sets.sh      # generates the vector sets
scripts/check-tick.sh      # replays them in Lean
lake exe vtick harness/vtick_a01full/vtick_vectors.txt --uber   # list the donut pulls of a run
```

How the differential testing works, and its limits:
[docs/verification.md](docs/verification.md). Where this is going:
[ROADMAP.md](ROADMAP.md).

## Layout

```
Core/Float/         IEEE floats: exact-result-then-round definitions
Core/Engine/        the tick: Gm math, geometry, dynamics, collision,
                           vehicle, runtime (one Lean file per C++ file)
Uberbug/               the uberbug model and the facts it relies on
Tests/                     Lean replays of the differential vectors
harness/                   C++ generators (ForeverValidator sources) + scripts
```

## License

MIT. Core is a port of ForeverValidator (MIT, Skycrafter-dev
contributors). Game files are not part of this repository.
