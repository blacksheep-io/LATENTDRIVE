# Phase P2 Results — safety-threshold sweep, multi-seed replication, recovery mode
*Source data: `results/sweep_results.json` (seeds 42/43/44 for replication; seed 42 for sweep/recovery). Lightweight simulator, this machine. Baselines only.*

## 1. Threshold sweep — a negative result, diagnosed
Sweeping `min_ttc` ∈ {0.5, 1.0, 1.5, 2.0} s and collision clearance ∈ {0.6, 1.1} m changed **nothing**: static_obstacle stayed at 41/45 rejections and no completion at every setting; lead_vehicle_braking stayed at 19 rejections and no collision at every setting.

Diagnosis (instrumented run): **41/41 rejections were the predicted-collision term** — never TTC, curvature, or acceleration. Rejected plans pass < 1.8 m from the obstacle centre, so both swept clearances (thresholds 1.8 m and 2.3 m from centre, incl. obstacle radius) reject them identically, and TTC (3.3–4.2 s in samples) never binds. Lesson recorded: a sweep only informs if it crosses the binding constraint; here the binding constraint is the collision geometry of the plan itself.

## 2. Structural finding — fallback-only rejection deadlocks
With fallback = controlled stop, a rejected plan leaves the vehicle stopped with the obstacle still ahead; every subsequent replan is rejected for the same reason (41 of 45 plans). **A safety layer that can only say "stop" converts some hazards into permanent deadlock.** This is a property of the design, not of the thresholds.

## 3. Recovery mode (trajectory repair) — measured fix
On rejection, the runner now tries lateral-shift candidates (±2.5 m, ±4 m, ramped over the horizon), each re-checked by the **same independent monitor**; the first accepted candidate is executed, otherwise the stop fallback applies.

| Scenario | Planner | Before (fallback only) | With recovery |
|---|---|---|---|
| static_obstacle | pure_pursuit | 41 rej, not completed, no collision | **5 rej, 3 recoveries, completed, no collision** |
| static_obstacle | mpc_rollout | 4 rej, not completed | 4 rej, 0 recoveries, not completed |
| lead_vehicle_braking | pure_pursuit | 19 rej, no collision, not completed | 6 rej, 5 recoveries, no collision, not completed* |
| pedestrian_crossing | pure_pursuit | 2 rej, completed | 3 rej, 1 recovery, completed |

\* Not completing behind a slower lead vehicle is arguably correct following behaviour; route completion is the wrong success metric for that scenario — flagged for the paper's limitations.

## 4. Multi-seed replication (42/43/44)
Full matrix replicated across 3 seeds with 95% CIs (`results/sweep_results.json`, `multiseed`). Headline P0 findings replicate: pure-pursuit completion is 1.0 across seeds on clear/curve/intersection scenarios with and without safety; the lead-vehicle collision pattern is seed-stable. Note the simulator is near-deterministic per scenario (seeds mainly affect the narrow_irregular route), so CIs are narrow — multi-seed here checks implementation stability more than environmental variance. Stated plainly so nobody over-reads it.
