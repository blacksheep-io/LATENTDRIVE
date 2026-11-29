# Changelog
## 0.1.0 — 2026-11-29
- Phase 0 audit: LatentDrive contract verified against HF model card v1.0.0; hardware feasibility; GitHub access inspection (only Ecocircuit & SHERLOCKED accessible — push blocked, see docs/FEASIBILITY.md §4).
- Lightweight simulator, pure-pursuit + MPC-rollout baselines, independent safety monitor + fallback, corruption suite, uncertainty estimators (disagreement, Mahalanobis OOD, ECE), metrics, reproducible runner.
- 14 unit tests passing. First measured matrix in results/demo_results.json (seed 42).
- Fixes found by testing: pure-pursuit closed-loop rollout; removed invalid ego-frame off-road check from safety monitor.
- Lab UI (web/index.html). Paper workspace. Handbook PDF (delivered alongside the portable ZIP).
