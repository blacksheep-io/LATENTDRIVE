# Phase 0 — Research Audit & Feasibility Report
*LATENTDRIVE · compiled 2026-11-29 · all model facts verified against primary sources listed in BIBLIOGRAPHY.md*

## 1. What the original LatentDrive actually is (verified)
From the official Hugging Face model card `AutowareFoundation/latent_drive` v1.0.0:
- Camera-only, mapless, end-to-end **ego-trajectory planning** — output is a trajectory, **not** generated future video.
- Encoder: V-JEPA ViT-L video encoder, **304M** parameters, run once per camera view with shared weights. Planning head: **6M**. Total **310M**.
- Inputs: **4 frames per camera, 0.5 s apart** (last 2 s); **6 route points** at 5/10/15/20/30/50 m arc length, ego frame, divided by 10; ego velocity + acceleration. Status vector `[B,16]`.
- Video tensors: 1-cam `[B,3,4,256,512]`, 3-cam `[B,3,3,4,256,512]` (front, front-left, front-right). Frames centre-cropped 2:1, resized 512×256, ImageNet-normalised.
- Output: `plan` float32 `[B,40,3]` — x forward, y left [m], dyaw [rad], 0.1 s steps, **4 s horizon, 10 Hz**.
- Format ONNX opset 18 fp32; runtime TensorRT (encoder fp16, head fp32). Files 1.24 GB (1-cam) / 1.25 GB (3-cam), **Apache-2.0**.
- Latency on an **RTX 4090**: ~14 ms/plan (3-cam). On the TIER IV test vehicle: ~11–12.5 ms/tick (1-cam). **These numbers must not be quoted as RTX 3060 expectations.**
- Training: TIER IV camera data recorded in **Japan, not public**. **No accuracy figures are published** (internal validation only).
- Stated limitations: research model, not certified; no traffic-light recognition or tracked objects (camera only); trained for Japanese left-hand traffic and one camera layout; demos are **open-loop replays**, not executed plans; known route-doubling-back cut-in behaviour; slight creep at standstill.

## 2. Hardware feasibility — Ryzen 5 5600 / RTX 3060 12 GB / 32 GB
| Item | Verdict |
|---|---|
| 1-cam ONNX (1.24 GB fp32) | Fits easily. Start here, as specified. |
| TensorRT engine build | Engine is GPU/TensorRT-version specific, built locally (~1.5 min for 1-cam per upstream). Feasible in the upstream Docker (ROS 2 Humble, CUDA 12, TRT 10.8). |
| ONNX Runtime fallback | Implemented (`LatentDriveRunner`, CPU EP; add `onnxruntime-gpu` locally). Slower; fine for correctness checks, not for 10 Hz claims. |
| Full V-JEPA training | **Out of scope** — correctly excluded. Pretrained weights + lightweight auxiliary models only. |
| CARLA | Server + client is heavy for 12 GB alongside a 310M model; use CARLA *or* the neural model per run, at low resolution, or keep CARLA as a Phase-6 integration target. The lightweight simulator in this repo is the default experiment engine. |
| Deep ensembles | 3–5 members of the *auxiliary* heads only; ensembling the 310M model ×5 is not a local default. |

## 3. Data availability
- LatentDrive's own training data: **not public** — reproduction of training is impossible; reproduction of *inference contract + evaluation methodology* is possible.
- Public evaluation candidates (verify licence/access before use): nuScenes (non-commercial, registration), Waymo Open (licence + registration), KITTI (CC BY-NC-SA), BDD100K, Argoverse 2. None is downloaded by this repo.
- Bangladeshi-domain data: no suitably licensed public set was verified during this audit. Treated strictly as an **unvalidated target domain**; the `narrow_irregular` scenario is a synthetic proxy, not evidence about real Bangladeshi roads.

## 4. GitHub inspection (2026-11-29)
Connected account: `blacksheep-io`. Repositories the Muse GitHub App can access: **Ecocircuit** and **SHERLOCKED** only. Neither is a suitable host for LATENTDRIVE (unrelated projects; overwriting them is prohibited by the brief). Therefore this build is delivered as a complete local repository + portable ZIP, and the push step is blocked on one user action: create/select a `LATENTDRIVE` repository for the GitHub App, then the branch `research/latentdrive-platform` can be pushed as-is.

## 5. Realistic original research question (narrowed)
The brief's RQ1–RQ7 are retained, but sequenced honestly. The tractable, defensible core for one student on this hardware:
> **RQ4/RQ7 (primary):** Can an independent, non-learned safety monitor + calibrated rejection rule reduce collisions of a planner under degraded/unfamiliar conditions, and what does it cost in route completion and false rejections?
> Supporting: RQ2/RQ3 via the corruption suite + Mahalanobis OOD + disagreement score, first on the baselines and the auxiliary heads, then on LatentDrive once weights are integrated (Phase 3).

## 6. Prioritised roadmap
- **P0 (done in this build):** contract module + shape tests; lightweight simulator; pure-pursuit & MPC-rollout baselines; independent safety monitor + fallback; corruption suite; OOD/calibration/disagreement estimators; metrics; reproducible runner; first measured baseline×safety matrix (`results/demo_results.json`); Lab UI; paper workspace.
- **P1:** Download 1-cam ONNX (user-approved 1.24 GB), run `LatentDriveRunner` correctness pass on synthetic frames; record RTX 3060 latency/memory *as measured*.
- **P2:** Corruption-severity sweep (RQ2) + OOD AUROC/AUPRC and ECE reporting (RQ3); safety-threshold sweep (TTC/curvature) to map the collision-vs-completion trade-off found in P0.
- **P3:** nuScenes-mini open-loop evaluation of the real model (licence-checked); CARLA bridge spike.
- **P4:** Paper draft populated only from recorded experiment JSONs.

## 7. Implementation log (evidence of real debugging)
1. First closed-loop run: pure-pursuit diverged on curves (lateral error 7.5 m). Cause: constant-steer open-loop rollout inside the planner. Fix: recompute control at each rollout step. Re-ran: curve/s-curve/intersection complete.
2. First safety run: monitor rejected ~95% of plans on curves. Cause: an ego-frame lateral-excursion "off-road" check, invalid on curving roads. Fix: removed; off-road is measured against the route in the runner.
3. Current measured behaviour (this machine, lightweight sim, seed 42 — see `results/demo_results.json`): safety layer **prevented the pure-pursuit collision** in `lead_vehicle_braking` (collision → no collision) at the cost of route completion; it **over-rejects** in `static_obstacle` (41 rejections, completion lost) — a genuine false-positive cost to be tuned in P2, not hidden. MPC-rollout fails to complete s-curve/intersection scenarios — a baseline limitation (constant-control primitives), documented, not patched over.
