import sys; from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from latentdrive.planners import latentdrive_contract as C
from latentdrive.planners.baselines import PurePursuitPlanner, MPCPlanner
from latentdrive.sim.world import VehicleState, make_route, default_scenarios
from latentdrive.safety.monitor import check_trajectory, fallback_trajectory
from latentdrive.uncertainty.estimators import MahalanobisOOD, expected_calibration_error, trajectory_disagreement
from latentdrive import metrics, corruptions
from latentdrive.experiments.runner import run_scenario

def test_status_shape():
    s = C.build_status([0.5,0,1,0,1.5,0,2,0,3,0,5,0], 8.0, 0.0, 0.5, 0.0)
    assert s.shape == (1,16) and s.dtype == np.float32
def test_video_shape():
    frames = [np.zeros((480,640,3), np.uint8) for _ in range(4)]
    assert C.build_video(frames).shape == (1,3,4,256,512)
def test_output_validation_rejects_wrong_shape():
    try: C.validate_output(np.zeros((1,39,3), np.float32)); assert False
    except AssertionError: pass
def test_baselines_output_contract():
    route = make_route("straight"); st = VehicleState(v=5.0)
    for p in (PurePursuitPlanner(), MPCPlanner()):
        tr = p.plan(st, route, []); assert tr.shape == (40,3) and np.isfinite(tr).all()
def test_route_points_divided_by_10():
    route = make_route("straight"); rp = route.route_points_ego(VehicleState())
    assert abs(rp[0] - 0.5) < 0.15  # 5 m ahead / 10
def test_safety_rejects_collision_course():
    traj = np.stack([np.linspace(1,20,40), np.zeros(40), np.zeros(40)],1)
    rep = check_trajectory(traj, [(10.0,0.0,1.2)], v0=8.0)
    assert not rep.accepted
def test_safety_accepts_clear_straight():
    traj = np.stack([np.linspace(0.5,20,40), np.zeros(40), np.zeros(40)],1)
    assert check_trajectory(traj, [], v0=8.0).accepted
def test_fallback_stops():
    tr = fallback_trajectory(10.0); steps = np.diff(tr[:,0])
    assert steps[-1] < steps[0] and tr[-1,0] < 25
def test_metrics_known_values():
    a = np.zeros((40,2)); assert metrics.ade(a,a)==0 and metrics.fde(a,a)==0
    assert metrics.mean_ci([1,1,1]) == (1.0, 0.0)
def test_corruptions_preserve_shape_and_dtype():
    img = np.full((64,128,3), 120, np.uint8)
    for name in ("noise","fog","rain","occlusion","night"):
        out = corruptions.apply(img, name, 3, seed=1)
        assert out.shape == img.shape and out.dtype == np.uint8
def test_ood_detector_separates_shifted_features():
    rng = np.random.default_rng(0)
    det = MahalanobisOOD().fit(rng.normal(0,1,(500,8)))
    au = MahalanobisOOD.auroc(det.score(rng.normal(0,1,(200,8))), det.score(rng.normal(3,1,(200,8))))
    assert au > 0.9
def test_ece_perfect_calibration_is_low():
    conf = np.repeat([0.1,0.5,0.9], 100)
    corr = np.concatenate([np.random.default_rng(1).random(100)<0.1, np.random.default_rng(2).random(100)<0.5, np.random.default_rng(3).random(100)<0.9])
    assert expected_calibration_error(conf, corr) < 0.15
def test_disagreement_zero_for_identical_plans():
    p = np.zeros((3,40,3)); assert trajectory_disagreement(p)["score"] == 0.0
def test_closed_loop_runs():
    sc = default_scenarios()[0]
    r = run_scenario(PurePursuitPlanner(target_speed=sc.target_speed), sc, use_safety=True, seed=42)
    assert r["plans"] > 0 and r["steps"] > 0
def test_recovery_restores_static_obstacle_completion():
    sc = next(s for s in default_scenarios() if s.name == "static_obstacle")
    r = run_scenario(PurePursuitPlanner(target_speed=sc.target_speed), sc,
                     use_safety=True, use_recovery=True, seed=42)
    assert r["route_completed"] and not r["collision"] and r["safety_recoveries"] > 0
