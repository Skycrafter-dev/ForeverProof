# Roadmap

Three tracks: the engine's coverage, the speed-gain theorem, and the first
theorem about a map. Estimates are in working sessions at the pace the project
has had so far.

## Track 1: the engine

The tick is ported and bit-exact on every tested run. Not yet covered:

| Item | What it takes |
|---|---|
| `ReplaySimulationRuntime::Start` and the 2.6 s countdown before race tick 0 | dump the state before `Start` and replay the countdown ticks; runs are compared from race tick 0 today |
| Water | wire `waterZone` and test on a map with water |
| Scene, mobil and solid code outside the tick path (`SceneExtWiring`, `PlugSolid`, `SceneMobil`, `SceneVehicle`) | module-level differential tests |
| `partial def`s (mesh-mesh tree traversal, octree builders) | versions with a termination measure, needed before a proof unfolds them |

## Track 2: the speed-gain theorem

**Goal.** A tick that starts near a given speed, with a bounded rotation, and
neither climbs nor falls faster than half its speed, can only gain more than a
small budget through a donut pull, and the pull's two-line kernel accounts for
the gain.

**Done** (proved): the reduction from per-stage budgets to the theorem
(`near_speed_gain_is_pull`); every engine pull is the kernel; the
post-collision stage never changes the velocity; the integration adds exactly
`(F/m)·dt`. The budgets hold, in exact arithmetic, on every substep of 58 whole
TAS runs.

**Left**: proving the budgets on the engine, and linking the engine's
per-substep log to its code. Both appear as hypotheses of the theorem today
(`EngineStageBounds`, `EngineChained`).

| | Piece | Size | Estimate |
|---|---|---|---|
| A | Float bounds: rounding error at most half an ulp, monotonicity, bounds for sums and products, on `roundScaled` | 800–1,500 lines, core Lean | 1 day |
| B | Forces besides the pull: the dozen places where the StadiumCar's force model pushes on the body, friction, gravity. Each is a product of tuning-curve outputs, gates and speeds; curve outputs are bounded by their keys, speeds by the situation | about 12 lemma chains, independent of each other | 1–2 days |
| C | Collisions: the car's contact absorption adds at most 0.1 m/s | one subsystem | 1–2 days |
| D | Car code before the integration: fake contacts (same code as C) and the speed cap (which only lowers the speed) | small once C is done | half a day |
| E | The log: each substep begins where the previous one ended, and each record comes from the substep code | proof-carrying records, or lemmas on the physics step's loop | half a day to a day |

About a week in total; B parallelizes well once A exists.

**Risks**

1. **State the code never clamps.** The budgets must hold for every state in
   the theorem's set, and some forces may read internal values the code never
   bounds (suspension compression, accumulated feedback). Either those ranges
   become part of the set, as explicit and checkable conditions, or they need
   invariants proved over whole runs, which costs more.
2. **Collisions on arbitrary geometry.** "Contact handling adds at most
   0.1 m/s" may hold for the map's real contacts and not for every conceivable
   one. The theorem would then need a condition on contacts, which is a finding
   in itself.

**First step**, before committing to the plan: survey which force terms read
unclamped state, and read the contact-impulse code for anything that can add
speed. About an hour; it settles both risks.

## Track 3: A10-Acrobatic

**Goal.** No run on A10-Acrobatic that contains an uberbug finishes before the
8.71 TAS (a normal jump through the hole). For every input sequence and every
tick `t`:

```
UberAt start inputs t  →  finishTime (run start inputs) ≥ 8.71 s   (or the run never finishes)
```

The argument: the uberbug's conditions only hold at places of the map the car
cannot reach early enough, or from which the finish is too far at the speed
cap. With Track 2 done, the hypothesis can widen from "contains an uber" to
"gains speed beyond the budgets".

| # | Phase | Depends on |
|---|---|---|
| 1 | Feasibility numbers: the smallest exponent that gains speed, the push it needs, and for each place an uber can happen, the earliest arrival and the shortest time to the finish | |
| 2 | Gain lemmas: an uber needs an exponent of at least E*, hence a push of at least δ in one substep | Track 2, A |
| 3 | Map lemma: over A10's triangles, the places that allow that push | 2 |
| 4 | Time lemma: from each of those places, the speed cap bounds the time to the finish; an earliest-arrival bound before the uber | 3 |
| 5 | The theorem, standard axioms only | 4 |
| 6 | Audit: everything rerun from a clean checkout, the definitions reviewed against the game | 5 |

The open risk is phase 4: if a coarse earliest-arrival bound does not suffice,
it becomes a reachability analysis of the run before the uber. Phase 1
measures this before any proof work starts.
