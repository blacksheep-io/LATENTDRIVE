# Phase P1 Results — real LatentDrive model, verified inference
*Source: `results/model_check.json` · Model: `camfront-rptw-lane2-e1.onnx`, v1.0.0*

## Authenticity
- Size: 1,242,142,104 bytes.
- SHA-256: `8aa2f982fd0b07aac305d75a6522236c9b307ede7ca09223bb92381035c21659` — **matches the official `SHA256SUMS`** published in `AutowareFoundation/latent_drive` at revision v1.0.0.

## Contract verification (synthetic inputs)
- Inputs accepted at the published shapes: video `[1,3,4,256,512]`, status `[1,16]` (route points built by this repo's `Route.route_points_ego`, ego at 8 m/s on a straight route).
- Output: plan `[1,40,3]`, all values finite.
- First pose: (x 0.60 m, y −0.01 m, dyaw −0.058 rad). Last pose (4.0 s): (x 30.42 m, y 1.09 m, dyaw ≈ 0). For an ego state of 8 m/s straight ahead, a ~30 m 4-second plan is physically plausible; the small lateral/yaw values are the model's response to a *synthetic* image and are not evidence about driving quality.

## Latency — read carefully
- ONNX Runtime **CPU**, shared cloud VM (1.5 vCPU): **10,669 / 10,569 / 7,902 ms** per plan over 3 runs.
- This is ~100× slower than the 10 Hz planning rate. It verifies the pipeline, nothing else. It is **not** an RTX 3060 measurement and must never be quoted as one.
- Next step (user's hardware): build the TensorRT engine with the upstream `scripts/build.sh` (mixed fp16 encoder / fp32 head) and measure on the RTX 3060; the model card's ~11–12.5 ms/tick figure is from TIER IV's test vehicle, and ~14 ms/plan (3-cam) from an RTX 4090.

## What P1 does NOT establish
Driving quality, robustness, or safety of the neural planner. That requires real camera data (P3, licence-checked datasets) — synthetic frames cannot provide it.
