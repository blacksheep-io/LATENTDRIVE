# Roadmap — Phase P3 and beyond
*Status as of v0.2.0 (2026-11-29): P0–P2 complete and measured. This page is the honest forward plan.*

## P3 — Real-data open-loop evaluation of LatentDrive (first quality evidence)
1. Licence-check and register for nuScenes (mini split first); record the licence terms here before downloading anything.
2. Build the frame/route/status extraction pipeline against the verified contract (`latentdrive/planners/latentdrive_contract.py`).
3. Evaluate ADE/FDE of the real model, clean vs corrupted (severity 1–5), with the corruption suite in `latentdrive/corruptions.py`.
4. RQ3: Mahalanobis OOD AUROC/AUPRC + ECE on clean vs shifted inputs.
5. Safety layer on neural trajectories: rejection/recovery rates, same monitor, no retraining.

## P4 — RTX 3060 TensorRT measurement (owner's hardware)
Build the engine via upstream `autoware_latent_drive/scripts/build.sh` (mixed fp16/fp32), measure latency/VRAM at 1-cam, record in `docs/RESULTS_P1.md` format. Never transplant numbers across hardware.

## P5 — CARLA bridge spike
One scenario (straight + static obstacle) through CARLA's Python API, camera frames into the same contract; compare against the lightweight simulator's behaviour qualitatively. CARLA remains optional; the fast simulator stays the default engine.

## P6 — Paper
Populate `paper/PAPER_OUTLINE.md` strictly from `results/*.json`. Bangladeshi-domain study stays labelled *unvalidated target domain* until licensed real data exists.
