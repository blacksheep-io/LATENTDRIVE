# Paper workspace — Uncertainty-Aware Planning Under Distribution Shift
*Rule: a section may only move from "hypothesis" to "finding" when a results JSON in ../results/ supports it. Nothing here is a fabricated conclusion.*

1. **Abstract** — [to write last, from measured results only]
2. **Introduction** — world models for planning; the open problem: planners that cannot say "I don't know". RQ1–RQ7 (see ../docs/FEASIBILITY.md §5 for the narrowed primary RQ).
3. **Related Work** — LatentDrive/Autoware (HF model card v1.0.0), V-JEPA 2 (arXiv:2506.09985), JEPA line, MPC & pure-pursuit baselines, uncertainty/OOD/calibration literature [verify each entry in ../docs/BIBLIOGRAPHY.md before citing].
4. **Methodology** — one trajectory contract for all planners; independent non-learned safety monitor + controlled-stop fallback; corruption suite (severity 1–5); Mahalanobis OOD; disagreement; ECE.
5. **System Architecture** — summarise ../docs/ARCHITECTURE.md with the subsystem diagram.
6. **Experimental Setup** — lightweight simulator, 8 scenarios, seed 42, safety thresholds from ../configs/demo_experiment.json; hardware stated exactly; LatentDrive neural runs only after Phase P1.
7. **Results** — populate ONLY from ../results/*.json. Current results: safety layer prevented the pure-pursuit collision in lead_vehicle_braking (completion cost), over-rejected in static_obstacle (41 rejections); P2 (docs/RESULTS_P2.md) shows the over-rejection is a predicted-collision/deadlock effect, fixed by monitor-checked trajectory repair (41→5 rejections, completion restored); P1 (docs/RESULTS_P1.md) verifies the real LatentDrive model end-to-end (checksum + [1,40,3] output) on synthetic inputs only. MPC-rollout incompletes on s-curve/intersection.
8. **Ablation Studies** — planned: TTC threshold sweep; curvature threshold sweep; corruption severity × planner; OOD detector on/off.
9. **Limitations** — 2-D kinematic simulator (no tyre dynamics, no real camera pipeline in baseline runs); LatentDrive training data non-public and no published accuracy, so no SOTA comparison is possible; single seed so far — multi-seed CIs required before any claim; Bangladeshi-domain scenario is a synthetic proxy, not field evidence.
10. **Conclusion** — [blocked until Results are final]
11. **References** — from ../docs/BIBLIOGRAPHY.md (verified section only).
