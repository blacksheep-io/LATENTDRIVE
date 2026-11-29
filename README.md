# LATENTDRIVE
**Uncertainty-Aware World-Model-Based Autonomous Planning Under Distribution Shift** — an independent research platform built around Autoware's LatentDrive (V-JEPA world model + planning head).

> Honesty first: this repo **integrates** the original LatentDrive model through its published ONNX contract; it does not rebrand it. Baselines, simulator, safety monitor, uncertainty estimators and experiment engine are **newly implemented here**. The neural model weights (1.24 GB) are **not bundled** and no neural prediction is ever fabricated — see `docs/FEASIBILITY.md`.

## Quick start (no GPU, no downloads)
```bash
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python -m pytest tests/ -q                          # 14 tests
python -m latentdrive.experiments.demo              # baseline x scenario x safety matrix
open web/index.html                                 # LATENTDRIVE Lab (interactive simulator)
```
Results land in `results/demo_results.json` — measured on *your* machine.

## Use the real LatentDrive model (optional, Phase 3)
```bash
pip install onnxruntime   # or onnxruntime-gpu
hf download AutowareFoundation/latent_drive --revision v1.0.0 --include "camfront-*" --local-dir models/
```
Then use `latentdrive.planners.latentdrive_contract.LatentDriveRunner("models/camfront-rptw-lane2-e1.onnx")`. Contract (verified 2026-11-29): video `[B,3,4,256,512]`, status `[B,16]`, plan `[B,40,3]` @ 0.1 s. Full details in the module docstring. For the validated TensorRT path use the upstream C++ library: https://github.com/autowarefoundation/autoware_latent_drive

## What is measured already
Baseline × scenario × safety-layer matrix (lightweight simulator, seed 42) in `results/demo_results.json`, including a real trade-off: the safety layer prevented a collision in `lead_vehicle_braking` and over-rejected in `static_obstacle`. Both are documented in `docs/FEASIBILITY.md` §7 — negative results included by design.

## Layout
`latentdrive/sim` simulator · `latentdrive/planners` baselines + LatentDrive contract · `latentdrive/safety` independent monitor · `latentdrive/uncertainty` disagreement / Mahalanobis OOD / ECE · `latentdrive/corruptions.py` distribution-shift suite · `latentdrive/metrics.py` · `latentdrive/experiments` runner + demo · `web/` Lab UI · `docs/` feasibility, architecture, bibliography · `paper/` paper workspace · `configs/` experiment configs.

## Hardware target
Ryzen 5 5600 · RTX 3060 12 GB · 32 GB RAM. One-camera inference first; CPU fallback; no foundation-model training. See feasibility report before quoting any latency.

## Attribution & licence
Original LatentDrive model/code: Autoware Foundation / TIER IV, Apache-2.0 (https://huggingface.co/AutowareFoundation/latent_drive). V-JEPA / V-JEPA 2: Meta AI (arXiv:2506.09985). This platform's own code: Apache-2.0 (see LICENSE). Not a certified driving system; simulation and research use only.
