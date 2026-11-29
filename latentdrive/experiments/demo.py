"""CLI: python -m latentdrive.experiments.demo --out results/demo_results.json
Runs both baselines x all default scenarios x safety on/off, on THIS machine.
Latencies therefore describe this machine only — never transplant them."""
import argparse, json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from latentdrive.sim.world import default_scenarios
from latentdrive.planners.baselines import PurePursuitPlanner, MPCPlanner
from latentdrive.experiments.runner import run_matrix

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/demo_results.json")
    ap.add_argument("--seed", type=int, default=42); a = ap.parse_args()
    planners = [PurePursuitPlanner(), MPCPlanner()]
    for p in planners: pass
    rows = []
    for sc in default_scenarios():
        for make in (PurePursuitPlanner, MPCPlanner):
            p = make(); p.vt = sc.target_speed if hasattr(p, "vt") else p.target_speed if hasattr(p, "target_speed") else sc.target_speed
            if hasattr(p, "vt"): p.vt = sc.target_speed
            if hasattr(p, "target_speed"): p.target_speed = sc.target_speed
            from latentdrive.experiments.runner import run_scenario
            for safety in (False, True):
                r = run_scenario(p, sc, use_safety=safety, seed=a.seed); rows.append(r)
                print(f"{r['scenario']:22s} {r['planner']:14s} safety={safety!s:5s} "
                      f"complete={r['route_completed']!s:5s} collision={r['collision']!s:5s} "
                      f"offroad={r['offroad']!s:5s} rej={r['safety_rejections']} "
                      f"lat={r['mean_plan_latency_ms_local']:.1f}ms")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps({"seed": a.seed, "note": "Local lightweight-simulator results. Baselines only; LatentDrive neural model NOT run (weights not bundled).", "rows": rows}, indent=2))
    print("wrote", a.out)
if __name__ == "__main__": main()
