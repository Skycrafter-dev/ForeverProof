# Roadmap

The long-term goal is a theorem about a real map: that on A10-Acrobatic no run
containing an uberbug finishes faster than the 8.71 TAS (a normal jump through
the hole). Formally, for every input sequence `inputs` and tick `t`:

```
UberAt start inputs t  →  finishTime (run start inputs) ≥ 8.71 s   (or the run never finishes)
```

Its shape: by the first uber tick, the uber's conditions (proved in
`Uberbug`) only hold at places of the map where the car cannot be early
enough, or from which the finish is too far at the speed cap.

| # | Phase | Status |
|---|---|---|
| 1 | IEEE floats, the engine port, whole-tick differential tests | done |
| 2 | Whole-tick coverage: donuts, ubers, finish line, fake contacts, 28 maps | done; `Start`/countdown and water open |
| 3 | The uberbug model on the engine; the entry and pull facts | done |
| 3b | Speed-gain theorem: a gain near a speed, above the stage budgets, is a donut pull, explained by the kernel | reduction, kernel, post-collision and integration proved; open: vehicle force and contact budgets (`ComputeForces`, `AbsorbContact` under the situation), substep chaining of the log |
| 4 | Feasibility numbers: the minimum exponent for a gain, the push it needs, earliest arrival and minimum time to the finish from each place an uber can happen on A10 | next |
| 5 | Float proof base: rounding-error bounds and monotonicity of every operation; an interval domain proved sound | |
| 6 | Gain and mechanism lemmas: an uber needs exponent ≥ E*, hence a wheel-contact push of at least δ within one substep | |
| 7 | Map lemma: over A10's triangles, the places that allow that push | |
| 8 | Time lemma: from each such place, the speed cap bounds the time to the finish; an earliest-arrival bound before the uber | |
| 9 | The theorem, with only the standard axioms | |
| 10 | Audit: rerun everything from clean, independent review of the definitions against the game | |

The open risk is phase 8: if a coarse earliest-arrival bound does not suffice,
it becomes a reachability analysis over the run before the uber. Phase 4
measures this before any proof work starts.
