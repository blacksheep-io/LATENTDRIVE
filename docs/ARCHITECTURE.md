# Architecture
Modular, one-student-maintainable, explicit contracts between subsystems (brief Sec. 4/14).

```
Scenario (JSON/py) ─► Simulator (sim/world.py: routes, bicycle model, obstacles)
                          │  state, route, obstacles
                          ▼
   Planners (same output contract [40,3] @0.1 s)
     ├─ PurePursuitPlanner      (new, baseline)
     ├─ MPCPlanner              (new, rollout-search baseline)
     └─ LatentDriveRunner       (original model, ONNX, contract-verified;
                                   raises ModelNotAvailable without weights)
                          │  proposed trajectory
                          ▼
   Safety monitor (safety/monitor.py, independent, non-learned)
        accept ─► execute 1 s ─► replan
        reject ─► fallback_trajectory (controlled stop) + rejection logged
                          │
                          ▼
   Experiment runner ─► metrics (ADE/FDE/jerk/TTC/collision/completion/latency)
                     ─► results/*.json + CSV ─► Lab UI / paper workspace
   Side channels: corruptions.py (distribution shift), uncertainty/
   (disagreement, Mahalanobis OOD, ECE calibration)
```

## Subsystem map (brief Sec. 4)
A Simulation — `sim/world.py` (+ CARLA as documented external target) · B Observation — `preprocess_frame/build_video` in the contract module · C World representation — original V-JEPA encoder inside the ONNX model (not reimplemented) · D Planning — `planners/` · E Safety & uncertainty — `safety/`, `uncertainty/` · F Control — bicycle model execution in the runner · G Experiment engine — `experiments/runner.py` · H Data/evaluation — `metrics.py`, `results/` · I Interface — `web/index.html` · J Reproducibility — fixed seeds, `configs/`, tests, this documentation.

## Key design decisions
- **One trajectory contract for every planner** (`[40,3]`, 0.1 s, ego frame) so comparisons are fair and the safety monitor is planner-agnostic.
- **Safety independence:** the monitor imports nothing from planners and has no learned parameters.
- **No fabricated inference:** the neural path refuses to run without the real 1.24 GB ONNX file.
- **Latency honesty:** every latency field is suffixed `_local` and describes only the machine that produced the JSON.
