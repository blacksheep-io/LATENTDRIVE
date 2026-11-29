"""Phase P2: safety-threshold sweep + multi-seed replication.

Sweep: on the two scenarios where P0 showed the safety layer mattering
(static_obstacle: over-rejection; lead_vehicle_braking: collision prevented),
vary min_ttc and the collision clearance (ego_radius) and record the
collision / completion / rejection trade-off. Hypothesis-neutral: the table
is the result, whatever it shows.

Replication: full matrix at seeds 42/43/44 with mean + 95% CI per cell
(metrics.mean_ci) so single-seed claims from P0 can be checked.

CLI: python -m latentdrive.experiments.sweep
"""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import numpy as np
from latentdrive.sim.world import default_scenarios
from latentdrive.planners.baselines import PurePursuitPlanner, MPCPlanner
from latentdrive.experiments.runner import run_scenario
from latentdrive import metrics

def get_scenario(name):
    return next(s for s in default_scenarios() if s.name == name)

def sweep():
    rows = []
    for scen_name in ("static_obstacle", "lead_vehicle_braking"):
        sc = get_scenario(scen_name)
        for min_ttc in (0.5, 1.0, 1.5, 2.0):
            for clearance in (0.6, 1.1):
                p = PurePursuitPlanner(target_speed=sc.target_speed)
                r = run_scenario(p, sc, use_safety=True, seed=42,
                                 safety_kwargs={"min_ttc": min_ttc, "ego_radius": clearance})
                rows.append({"scenario": scen_name, "min_ttc_s": min_ttc, "clearance_m": clearance,
                             "collision": r["collision"], "route_completed": r["route_completed"],
                             "rejections": r["safety_rejections"], "plans": r["plans"]})
                print(rows[-1])
    return rows

def multiseed(seeds=(42, 43, 44)):
    cells = {}
    for seed in seeds:
        for sc in default_scenarios():
            for make in (PurePursuitPlanner, MPCPlanner):
                p = make(target_speed=sc.target_speed)
                for safety in (False, True):
                    r = run_scenario(p, sc, use_safety=safety, seed=seed)
                    key = (r["planner"], sc.name, safety)
                    cells.setdefault(key, []).append(r)
    summary = []
    for (planner, scen, safety), rs in sorted(cells.items()):
        comp = [r["route_completed"] for r in rs]; coll = [r["collision"] for r in rs]
        m, ci = metrics.mean_ci([float(c) for c in comp])
        summary.append({"planner": planner, "scenario": scen, "safety": safety, "n_seeds": len(rs),
                        "completion_rate": m, "completion_ci95": ci,
                        "collisions_total": int(sum(coll)),
                        "mean_rejections": float(np.mean([r["safety_rejections"] for r in rs]))})
    return summary

if __name__ == "__main__":
    out = {"sweep": sweep(), "multiseed": multiseed()}
    Path("results/sweep_results.json").write_text(json.dumps(out, indent=2))
    print("wrote results/sweep_results.json")
