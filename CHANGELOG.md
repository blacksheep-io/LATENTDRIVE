# Changelog
## 0.2.0 — 2026-11-29
- Published to GitHub: blacksheep-io/LATENTDRIVE, branch research/latentdrive-platform.
- P1 complete: official 1-cam ONNX downloaded, SHA-256 verified against official SHA256SUMS, real inference run — output [1,40,3], finite, plausible straight-line plan on synthetic input; CPU-VM latency ~7.9–10.7 s/plan recorded as pipeline verification only (docs/RESULTS_P1.md).
- P2 complete: TTC/clearance sweep (no effect — diagnosed: predicted-collision term binds), fallback-deadlock finding, recovery/trajectory-repair mode (static_obstacle: 41→5 rejections, completion restored), 3-seed replication with CIs (docs/RESULTS_P2.md). 15 tests passing.
## 0.1.0 — 2026-11-29
- Phase 0 audit: LatentDrive contract verified against HF model card v1.0.0; hardware feasibility; GitHub access inspection (only Ecocircuit & SHERLOCKED accessible — push blocked, see docs/FEASIBILITY.md §4).
- Lightweight simulator, pure-pursuit + MPC-rollout baselines, independent safety monitor + fallback, corruption suite, uncertainty estimators (disagreement, Mahalanobis OOD, ECE), metrics, reproducible runner.
- 14 unit tests passing. First measured matrix in results/demo_results.json (seed 42).
- Fixes found by testing: pure-pursuit closed-loop rollout; removed invalid ego-frame off-road check from safety monitor.
- Lab UI (web/index.html). Paper workspace. Handbook PDF (delivered alongside the portable ZIP).
