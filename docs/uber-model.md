# The uberbug model

An uberbug is the game's own donut pull acting on a car that a hit has pushed
off the donut's circle. The pull corrects the radius with a force that grows
exponentially with how far, and how fast, the car is moving away from the
centre, so a car knocked outward on the right substep is thrown at hundreds of
km/h. This document states the model as `Uberbug` defines it, what is
proved about it, and how it was checked on real runs.

## The mechanism, in engine order

A tick of 10 ms is split into substeps so the car never moves more than 0.3 m
in one (`ComputeSubstepCount`: `trunc((|v| + |ω|) · 0.01 / 0.3) + 1`). Within a
substep the car computes its forces (`CSceneVehicleCar::ComputeForces`), the
body integrates, collisions are detected and answered.

1. **The donut starts** on substep *k*. In the ground forces,
   `TryEnterForwardBurnout` calls `EnterCircularBurnout` when no low-speed
   friction is forced, the wheels are on a ground material, gas and brake are
   held (both low-speed gates), the nose speed is strictly between
   `donutSpeedLow` and `donutSpeedHigh` (10.8 and 75 km/h) and the steering is
   held. The donut then really starts (phase `CircularDrift`) if the wheels'
   average contact normal, in world space, has `y ≥ 0.75` and the tangent is
   inside the angle limits. The centre is placed `R = BurnoutRadiusFromSpeed(nose speed) + baseRadius`
   metres (about 5.27 m) from the body centre, along the tangent: at a right
   angle to the velocity, on the steering side.
2. **The hit.** The contacts of that same substep *k* move the car: in an uber,
   away from the centre.
3. **The pull** on the car's next substep, *k + 1*. Because the donut is active,
   `ApplyCircularBurnoutForces` runs first (the ground forces are skipped) and,
   if its checks pass and the radius needs correcting, applies toward the
   centre the force

   ```
   radialDir · (t² / r) · e^exponent,   exponent = (r − R)·1 − v_r·0.2
   ```

   with `r` the distance to the centre, `t` the tangential speed and `v_r` the
   speed toward the centre (negative when moving away). Each m/s of outward
   speed multiplies the pull by e^0.2 ≈ 1.22.
4. **The result**: the car's speed at the end of substep *k + 1*.

**Uber**: the result is greater than the car's speed at the start of substep
*k*, when the donut started. The comparison is exact (on the rational values
of the floats), so the pull has more than made up for what the hit, the
contacts and the braking took.

## In Lean

The engine records what the model needs as it runs, at the places where the
C++ runs the corresponding code (a Lean-only log that the engine never reads;
recording it changes no compared bit):

| Observation | Recorded by |
|---|---|
| `substepBegin` / `substepEnd`: duration, position, velocity | `PhysicsStep2`'s substep loop |
| `donutEntry`: arguments, kept normal, centre, radii, `started` | `EnterCircularBurnout` |
| `correction`: radius, target, speeds, exponent, magnitude, force | `ApplyCircularBurnoutForces` (`radiusCorrection`) |

`Uberbug/Model.lean` cuts a run's log into substeps and defines:

- `donutPulls`: every substep with a started donut followed, on the corpus'
  next substep, by a pull;
- `UberEvent.isUber`: the pull's result is faster than the start;
- `UberAt s inputs t`: in the engine run from state `s` on `inputs`, the pull
  of an uber happens during tick `t`.

`Uberbug/EngineFacts.lean` proves, about the engine functions themselves:

| Theorem | Statement |
|---|---|
| `tryEnterForwardBurnout_uberEvents` | a donut-start observation is recorded only when the start conditions hold (forced friction off, ground, gas and brake gates, nose speed in the band, steering) |
| `enterCircularBurnout_uberEvents` | `EnterCircularBurnout` records exactly one observation, from its own result |
| `enterCircularBurnoutPlace_started` | a donut that started passed the `y < 0.75` normal check and the angle checks; its target radius and centre are the game's |
| `applyCircularBurnoutForces_uberEvents` | the pass records exactly the correction it applies (`radiusCorrection`), and nothing otherwise |
| `radiusCorrection_spec` | a pull happens only in an active donut whose checks pass, whose normal has not drifted past the limit and whose radius needs correcting; its exponent, magnitude and force are the game's formula |
| `circularPullChecksPass_iff` | the pull's checks spelled out: gas, brake and steering held in the donut's direction, no body contact, no lateral slow-down contact, ground, no water |

The engine's pass calls `radiusCorrection` for its correction, so the
model's pull and the engine's are the same function, and the differential
tests check it bit for bit against the C++.

## Checked on real runs

`lake exe vtick <vectors> --uber` runs the engine over recorded runs and lists
every donut start followed by a pull.

- **A01, 17.61 TAS, tick 1022** (the uber studied in DonutStudy): the model
  reports exponent 6.1, radial speed −29.9 m/s and a result of 1091.7 km/h,
  ForeverValidator's numbers.
- **A01 before the uber** (ticks 981–1018): a 300 km/h bugslide. Its pulls run
  at exponent ≈ 1 and each loses 1–2 km/h: no uber.
- **A01 after the uber** (600–1000 km/h): every donut start gains speed, with no
  hit. At such speeds the drift alone, `v² · dt / R`, gives enough outward speed
  for `e^(0.2 · v_out)` to win.
- **A10, an 8.80 run**: no donut starts at all.
- **A reviewed TAS uber catalog** (DonutStudy: 69 candidates in 58 replays on
  28 maps, 63 accepted by review): the model reports all 63 accepted ubers at
  their exact tick. It also reports the 6 the review rejected, mostly because
  "the circular burnout phase is inactive": that check looked at tick
  boundaries, while at uber speeds a donut starts, pulls and ends inside one
  tick. Each is a real start → pull with a large exponent (for example D06:
  267 → 1025 km/h, exponent 5.3).

## Where speed comes from: the speed-gain theorem

The question the model has to answer for any study (A10 included) is the
converse: when the car gains speed, *was it* the uber? `Uberbug/SpeedGain.lean`,
`Kernel.lean` and `Theorem.lean` state and prove it in this form.

**The situation** (`GainSituation`): a tick that starts at a speed in
`[lo, hi]`, with a rotation speed of at most `Ω`, that neither climbs nor falls
faster than half its speed at either end (`4·v_y² ≤ |v|²`), and that gains at
least `G`. All with squared speeds, on the exact values of the floats.

**The stages.** Each collision substep changes the velocity at four stages: the
car code before the integration, the integration of the forces, the collision
response, the post-collision replacement. The engine records the velocity at
each (`UberObs.substepStage`).

**The kernel** (`Kernel.lean`): the pull is two lines of floats,

```
exponent  = (r − R)·a − v_r·b                 (a = 1, b = 0.2)
magnitude = (t² / r) · e^exponent
```

and over a substep it adds at most `K = |magnitude|·dt/m` to the speed, hence at
most `2·V·K + K²` to the squared speed (V the speed it acts on, at most the cap).
`radiusCorrection_is_kernel`: every pull the engine applies is exactly this.

**The theorem** (`near_speed_gain_is_pull`): if every stage of every substep
raises the squared speed by at most its budget, the pull excepted, then a tick
in the situation whose gain exceeds the budgets contains a pull, and the pulls'
kernel terms account for the whole gain but the budgets.

| Piece | Status |
|---|---|
| The reduction (budgets + kernel ⇒ pull; kernel explains the gain) | proved |
| The kernel is the engine's pull | proved |
| Post-collision changes no velocity (budget 0) | proved, on `DoPostCollisionDynamic` |
| The integration adds exactly `(F·1/m)·dt` per component | proved, on `DoPreCollisionDynamic` |
| Budgets of the car code, the non-pull forces, the collision response | open: bounds on the vehicle's `ComputeForces` and `AbsorbContact` |
| Each logged substep is chained to the next; each record comes from the substep code | open: a property of `PhysicsStep2`'s loop |

**On recorded runs** (`lake exe vtick <vectors> --gains`), the 58 catalog replays
from start to finish (about 187,000 ticks, all bit-exact against ForeverValidator):

- 93,709 ticks are in the situation (start between 150 and 400 km/h, climb at
  most half the speed at both ends). The 92,931 without a pull gain at most
  **2.4 km/h** in a tick (1.6 km/h from 250–290 km/h). **Every tick that gains more
  than 3 km/h contains a pull** (63 ticks, up to +623 km/h).
- From 250–290 km/h, 8 ubers (D06, A09 ×2, B15, C14, D13, A12, C07), exponents
  4.1 to 6.5.
- The stage bounds are checked **exactly** (rational arithmetic, the same
  `StageBounded` the theorem uses) on every substep of every tick in the
  situation: 0 violations, with budgets car code 0.05 m/s (fake contacts, float
  rounding), forces 100 m/s² besides the pull, collisions 0.1 m/s,
  post-collision 0, V = 278 m/s. Outside the situation the car code exceeds
  0.05 m/s on fake-contact maps; the theorem does not need those ticks.

Per substep, in the situation, the largest gains measured: car code 0.1 km/h,
forces besides the pull 1.2 km/h, collisions 0.1 km/h, post-collision 0.
