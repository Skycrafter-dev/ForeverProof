<picture>
  <source media="(prefers-color-scheme: dark)" srcset=".github/readme/hero-dark.svg">
  <img src=".github/readme/hero-light.svg" alt="ForeverProof: TrackMania United Forever physics in Lean 4. The A01 TAS uberbug at race tick 1022 drawn substep by substep from the Lean engine's log: the hit, the donut start, and the pull that throws the car from 173 to 1092 km/h" width="100%">
</picture>

[![CI](https://img.shields.io/github/actions/workflow/status/Skycrafter-dev/ForeverProof/ci.yml?style=flat-square&color=141a22&label=proofs%20%2B%20tests)](.github/workflows/ci.yml)
[![Lean 4](https://img.shields.io/badge/Lean-v4.37.0-141a22?style=flat-square)](lean-toolchain)
[![License: MIT](https://img.shields.io/badge/license-MIT-141a22?style=flat-square)](LICENSE)

# ForeverProof

TrackMania United Forever's physics in **Lean 4**, bit for bit, and theorems
about how the game behaves: when an uberbug can happen, and where a car's speed
can come from.

Simulation and search can show what *does* happen in the game. They cannot show
that something *can't*: that no input, from no state, makes a car go faster
some other way. That takes a proof over every case, and a proof needs the
physics written down exactly. ForeverProof does both: it ports the game's tick
to Lean, checks the port against the game's engine bit for bit, and proves
statements about it that Lean's kernel checks.

## Goals

1. **The physics, exactly.** One 10 ms tick of the game (forces, wheels,
   donuts, collisions, checkpoints, the finish line and its sub-tick finish
   time) as a Lean function on IEEE-754 floats, identical to
   [ForeverValidator](https://github.com/Skycrafter-dev/ForeverValidator)'s
   Reference engine.
2. **Where speed comes from.** A car driving at a given speed, turning and
   climbing within reasonable limits, can only gain more than a few km/h in a
   tick through the uberbug, and the gain comes from two lines of the game's
   code. Stated as `near_speed_gain_is_pull`.
3. **Theorems about real maps.** The first target: on A10-Acrobatic, no run
   that uses an uberbug beats the 8.71 TAS.

## Status

**Proven** (checked by Lean's kernel, no `sorry`, standard axioms only):

- the uberbug model's observations come from the game's own code paths, under
  the game's conditions: a donut starts only with gas, brake and steering held,
  the wheels down and the nose speed between 10.8 and 75 km/h; a pull happens
  only in an active donut, with the game's formula
  (`Uberbug/EngineFacts.lean`);
- every pull the engine applies is the two-line kernel
  `(t²/r) · e^((r − R) − 0.2·v_r)` (`Uberbug/Kernel.lean`);
- the speed-gain reduction: if each stage of a physics substep adds at most a
  small budget of speed, the pull excepted, then any larger gain is a pull, and
  the kernel accounts for all of it but the budgets
  (`Uberbug/SpeedGain.lean`, `Uberbug/Theorem.lean`);
- two of those stages, on the engine code: the post-collision correction never
  changes the velocity, and the integration adds exactly `(F/m)·dt`
  (`Uberbug/StageFacts.lean`).

**Tested, not proven:**

- the Lean tick equals ForeverValidator's Reference tick: 0 differing bits on
  every engine module and on whole recorded runs (below);
- the floats equal the hardware's (x86 SSE), NaN encodings included;
- the remaining stage budgets (car code, other forces, collisions) hold on
  every substep of the recorded runs, checked in exact arithmetic.

**Assumed:** that ForeverValidator's Reference engine is the game, which is
ForeverValidator's own claim, backed by its replay validation.

**Open:** proving the remaining stage budgets on the vehicle code, then the
A10 theorem. The plan, with estimates and risks: [ROADMAP.md](ROADMAP.md).

## Results

**Bit-exact against ForeverValidator.** Each Lean module replays vectors
written by a C++ generator compiled from ForeverValidator's real sources (761
test groups). The whole tick is then compared word by word, including every
item, corpus, collision zone, contact buffer and tree of the physics world, the
car's complete state, the tuning and the race, after 1, 10 and 100 ticks from
states of real runs:

- A10-Acrobatic: a scripted drive, and an 8.80 run through the finish line,
  with the sub-tick finish-time estimate;
- A01: the full 17.61 TAS, bugslides and uber included;
- 58 TAS replays on 28 maps of all five series, from start to finish (about
  187,000 ticks).

Every one: **0 differing bits**. Two port bugs were found and fixed this way
([docs/verification.md](docs/verification.md)).

**The uberbug model on real ubers.** On a reviewed catalog of TAS ubers (69
candidates in those 58 replays), the model reports all 63 accepted ubers at
their exact tick. It also catches the 6 candidates the review rejected because
the donut looked inactive at the tick boundary: at uber speeds a donut starts,
pulls and ends inside one tick, and the model sees the substeps. On A10, a full
8.80 run has no donut start at all.

**Where speed comes from, on data.** Across the 58 runs, take every tick that
starts between 150 and 400 km/h and neither climbs nor falls faster than half
its speed: 93,709 ticks. Without a donut pull, none gains more than 2.4 km/h.
Every one that gains more than 3 km/h contains a pull (63 ticks, up to
+623 km/h).

**Speed.** The tick runs on the float definitions themselves, with no hardware
floats: about 5 ms per tick.

## The uberbug in four substeps

```
substep k      the donut starts: EnterCircularBurnout places the centre about
               5.27 m from the body, at a right angle to the velocity
               the hit: that substep's contacts push the car off the circle
substep k+1    the pull: ApplyCircularBurnoutForces pulls toward the centre with
               (t²/r) · e^((r − R) − 0.2·v_r)
               an uber: the speed after substep k+1 beats the speed when the
               donut started
```

Each m/s the car moves away from the centre multiplies the pull by e^0.2 ≈ 1.22.
The full model, its theorems and its checks: [docs/uber-model.md](docs/uber-model.md).

## Build and test

```sh
lake build                 # the engine, the models, and every proof
scripts/fetch-fv.sh        # ForeverValidator (MIT, C++) at the verified commit
scripts/check.sh           # axioms, floats, and every engine module vs ForeverValidator
```

The whole-tick tests and the scans need game files from your own install:

```sh
export TMNF_PACKS=".../TmUnitedForever/Packs"
export A10_MAP=... A10_REPLAY=... A01_REPLAY=...
harness/vtick_sets.sh      # writes the vector sets
scripts/check-tick.sh      # replays them in Lean
lake exe vtick harness/vtick_a01full/vtick_vectors.txt --uber    # the run's donut pulls
lake exe vtick harness/vtick_a01full/vtick_vectors.txt --gains   # its speed gains, by stage
```

## Layout

```
Core/Float/     IEEE floats: each operation rounds its exact result once
Core/Engine/    the tick, one Lean file per ForeverValidator source file
Uberbug/           the uberbug model, the speed-gain theorem, their proofs
Tests/                 Lean replays of the differential test vectors
harness/               C++ vector generators and their build scripts
scripts/               fetching ForeverValidator, checks
docs/                  the uber model; how the port is verified
```

## License

MIT. The engine (`Core/`) is a port of ForeverValidator (MIT, Skycrafter-dev
contributors). No game files are included; the tests that need them read your
own install.
