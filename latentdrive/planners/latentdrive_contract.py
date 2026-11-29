"""Official Autoware LatentDrive contract — VERIFIED 2026-11-29 against the
Hugging Face model card AutowareFoundation/latent_drive, revision v1.0.0.

Source: https://huggingface.co/AutowareFoundation/latent_drive
Code:   https://github.com/autowarefoundation/autoware_latent_drive

Contract (do not change without re-verifying against the model card):
  video  1-cam : float32 [B, 3, 4, 256, 512]   (RGB x 4 frames, 0.5 s apart)
  video  3-cam : float32 [B, 3, 3, 4, 256, 512] (views: front, front-left, front-right)
  status       : float32 [B, 16] = [p1x,p1y,...,p6x,p6y, v_fwd,v_left,a_fwd,a_left]
                 route points at 5,10,15,20,30,50 m arc length, ego frame, /10
  plan (out)   : float32 [B, 40, 3] = [x fwd, y left (m), dyaw (rad)], 0.1 s steps, 4 s
  Encoder: V-JEPA ViT-L, 304M params. Planning head: 6M. Total 310M.
  Format: ONNX opset 18, fp32, dynamic batch. Runtime: TensorRT
          (encoder fp16, head fp32 — the validated 'mixed' recipe).
  Model files: camfront-rptw-lane2-e1.onnx (1.24 GB), camfront3-... (1.25 GB), Apache-2.0.
  Training data: TIER IV camera data recorded in Japan, NOT public.
  Published accuracy: NONE — internal validation figures are not published.
  Limitations (model card): research model, not certified; camera-only
  (no traffic-light recognition, no tracked objects); trained for Japanese
  left-hand traffic / camera placement; open-loop replay only in the demo.

This module implements preprocessing + shape validation + an ONNX Runtime
runner. It does NOT contain weights and never fabricates a prediction:
without a real .onnx file, LatentDriveRunner raises ModelNotAvailable.
"""
from __future__ import annotations
import numpy as np

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
ROUTE_DISTANCES_M = (5, 10, 15, 20, 30, 50)
N_FRAMES, FRAME_H, FRAME_W = 4, 256, 512

class ModelNotAvailable(RuntimeError):
    pass

def preprocess_frame(frame_rgb_uint8: np.ndarray) -> np.ndarray:
    """Centre-crop to 2:1 over full width, resize to 512x256, ImageNet-normalise.
    Resize is nearest-neighbour via numpy indexing (documented simplification;
    the reference pipeline's interpolation differs slightly — record this in
    any experiment that compares against the ROS 2 node)."""
    h, w, _ = frame_rgb_uint8.shape
    crop_h = min(h, w // 2); y0 = (h - crop_h) // 2
    img = frame_rgb_uint8[y0:y0 + crop_h]
    yi = (np.linspace(0, img.shape[0] - 1, FRAME_H)).astype(int)
    xi = (np.linspace(0, img.shape[1] - 1, FRAME_W)).astype(int)
    img = img[yi][:, xi].astype(np.float32) / 255.0
    return ((img - IMAGENET_MEAN) / IMAGENET_STD).transpose(2, 0, 1)  # [3,256,512]

def build_video(frames: list[np.ndarray], n_cameras: int = 1) -> np.ndarray:
    """frames: exactly 4 uint8 RGB frames (1-cam) oldest first."""
    assert len(frames) == N_FRAMES, f"need {N_FRAMES} frames, got {len(frames)}"
    v = np.stack([preprocess_frame(f) for f in frames], axis=1)  # [3,4,256,512]
    if n_cameras == 1:
        return v[None].astype(np.float32)                       # [1,3,4,256,512]
    raise NotImplementedError("3-cam assembly: stack per-view [3,4,256,512] on a new axis 1 -> [B,3,3,4,256,512]; side views time-matched within 50 ms")

def build_status(route_points_ego_div10: list[float], v_fwd, v_left, a_fwd, a_left) -> np.ndarray:
    assert len(route_points_ego_div10) == 12, "6 route points x 2 coords"
    s = np.array(list(route_points_ego_div10) + [v_fwd, v_left, a_fwd, a_left], dtype=np.float32)
    return s[None]  # [1,16]

def validate_output(plan: np.ndarray) -> np.ndarray:
    plan = np.asarray(plan, dtype=np.float32)
    assert plan.ndim == 3 and plan.shape[1:] == (40, 3), f"plan must be [B,40,3], got {plan.shape}"
    return plan

class LatentDriveRunner:
    """ONNX Runtime runner for the real model file. CPU fallback supported;
    TensorRT execution is via the upstream C++ library, not this wrapper."""
    def __init__(self, onnx_path: str | None):
        if not onnx_path:
            raise ModelNotAvailable(
                "No LatentDrive .onnx supplied. Download (1.24 GB, Apache-2.0): "
                "hf download AutowareFoundation/latent_drive --revision v1.0.0 "
                "--include 'camfront-*'. Predictions are never fabricated.")
        try:
            import onnxruntime as ort
        except ImportError as e:
            raise ModelNotAvailable("onnxruntime not installed: pip install onnxruntime") from e
        self.session = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
        self.inputs = {i.name: i.shape for i in self.session.get_inputs()}
    def plan(self, video: np.ndarray, status: np.ndarray) -> np.ndarray:
        names = list(self.inputs)
        feed = {names[0]: video, names[1]: status}
        return validate_output(self.session.run(None, feed)[0])
