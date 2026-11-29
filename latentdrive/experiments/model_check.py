"""Phase P1 — real-model correctness check (NOT a driving evaluation).

Loads the official 1-cam ONNX, feeds it contract-shaped synthetic frames
(a static synthetic road-like image — chosen only so preprocessing runs on
plausible pixel values), verifies the output contract [1,40,3], and times
inference on THIS machine. A synthetic-input plan proves the pipeline runs;
it says nothing about driving quality. Quality evaluation needs real data
(Phase P3, licence-checked).

CLI: python -m latentdrive.experiments.model_check models/camfront-rptw-lane2-e1.onnx
"""
import json, platform, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import numpy as np
from latentdrive.planners.latentdrive_contract import LatentDriveRunner, build_video, build_status
from latentdrive.sim.world import VehicleState, make_route

def synthetic_frame(seed: int) -> np.ndarray:
    """Grey road trapezoid on dark background + sky gradient. Synthetic."""
    rng = np.random.default_rng(seed)
    img = np.zeros((480, 640, 3), np.uint8)
    img[:240] = np.linspace(90, 140, 240)[:, None, None]          # sky
    img[240:] = 45                                                # asphalt
    for i in range(240, 480):                                     # road trapezoid
        w = int(60 + (i - 240) * 1.1)
        img[i, 320 - w:320 + w] = 70
    img[250:480:24, 318:322] = 200                                # centre dashes
    return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)

def main(path: str):
    runner = LatentDriveRunner(path)
    route = make_route("straight")
    status = build_status(route.route_points_ego(VehicleState(v=8.0)), 8.0, 0.0, 0.0, 0.0)
    frames = [synthetic_frame(i) for i in range(4)]
    video = build_video(frames)
    assert video.shape == (1, 3, 4, 256, 512) and status.shape == (1, 16)
    times, plan = [], None
    for _ in range(3):
        t0 = time.perf_counter(); plan = runner.plan(video, status)
        times.append((time.perf_counter() - t0) * 1000)
    out = {"model_file": Path(path).name, "model_size_bytes": Path(path).stat().st_size,
           "onnx_inputs": {k: list(v) for k, v in runner.inputs.items()},
           "input_video_shape": list(video.shape), "input_status_shape": list(status.shape),
           "output_plan_shape": list(plan.shape),
           "plan_first_pose": plan[0, 0].tolist(), "plan_last_pose": plan[0, -1].tolist(),
           "plan_finite": bool(np.isfinite(plan).all()),
           "latency_ms_this_machine": [round(t, 1) for t in times],
           "machine": platform.platform(), "processor": platform.processor() or "unknown",
           "note": "CPU ONNX Runtime in a shared cloud VM. Synthetic inputs: pipeline correctness only, NOT driving quality, NOT RTX 3060 performance."}
    Path("results/model_check.json").write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "models/camfront-rptw-lane2-e1.onnx")
