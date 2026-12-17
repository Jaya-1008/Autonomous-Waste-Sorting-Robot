"""
data_logger.py  -  CSV logging and performance metrics.
No numpy needed (works inside Webots' Python).
"""
import csv
import math
import os

FIELDS = ["time_s", "actual_x", "actual_y", "actual_heading_deg",
          "measured_x", "measured_y", "measured_heading_deg",
          "planned_x", "planned_y", "planned_heading_deg",
          "position_error_m", "heading_error_deg", "distance_travelled_m",
          "collisions", "replans", "replan_time_ms", "min_clearance_m", "optimal_length_m",
          "navigation_status", "sorting_result"]

MODE_FILES = {"IDEAL": "ideal_results.csv",
              "NON_IDEAL_NO_PID": "nonideal_no_pid_results.csv",
              "NON_IDEAL_WITH_PID": "nonideal_pid_results.csv"}
MODE_TAG = {"IDEAL": "ideal", "NON_IDEAL_NO_PID": "nonideal_no_pid", "NON_IDEAL_WITH_PID": "nonideal_pid"}
OBJECT_KEYS = {"PLASTIC_BOTTLE": "bottle", "CRUMPLED_PAPER": "paper", "ALUMINIUM_CAN": "can"}


def carry_files():
    """Same three tests, performed while CARRYING each object to its bin."""
    return {(m, o): f"carry_{OBJECT_KEYS[o]}_{MODE_TAG[m]}_results.csv"
            for m in MODE_TAG for o in OBJECT_KEYS}
SUMMARY_FIELDS = ["mode", "object", "mean_position_error_m", "rmse_position_error_m",
                  "max_position_error_m", "mean_heading_error_deg",
                  "max_heading_error_deg", "mean_cross_track_error_m",
                  "final_position_error_m", "execution_time_s", "time_to_goal_s",
                  "distance_travelled_m", "optimal_length_m", "path_efficiency", "collisions", "replans",
                  "replan_time_ms", "min_clearance_m", "task_completion", "sorting_result"]


class RunLogger:
    def __init__(self):
        self.rows = []

    def add(self, **kw):
        self.rows.append(kw)

    def save(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            w.writeheader()
            for r in self.rows:
                w.writerow({k: (f"{r.get(k, ''):.6f}" if isinstance(r.get(k, ""), float) else r.get(k, "")) for k in FIELDS})


def summarize_csv(path, mode, goal_tol=0.10, obj=""):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    n = len(rows)
    pe = [float(r["position_error_m"]) for r in rows]
    he = [abs(float(r["heading_error_deg"])) for r in rows]
    ax = [(float(r["actual_x"]), float(r["actual_y"])) for r in rows]
    pp = [(float(r["planned_x"]), float(r["planned_y"])) for r in rows]
    # cross-track error: distance from the actual position to the NEAREST planned point
    ct = [min(math.hypot(a[0] - p[0], a[1] - p[1]) for p in pp[::2]) for a in ax[::5]]
    gx, gy = pp[-1]
    t_goal = ""
    for r in rows:
        if math.hypot(float(r["actual_x"]) - gx, float(r["actual_y"]) - gy) <= goal_tol:
            t_goal = float(r["time_s"])
            break
    final_err = math.hypot(ax[-1][0] - gx, ax[-1][1] - gy)
    opt = float(rows[-1].get("optimal_length_m", 0) or 0)
    dist_total = float(rows[-1]["distance_travelled_m"])
    done = rows[-1]["navigation_status"] == "COMPLETED"
    eff = min(opt / dist_total, 1.0) if (done and opt > 0 and dist_total > 0) else ""
    clears = [float(r.get("min_clearance_m", 99) or 99) for r in rows]
    min_clear = min(clears) if min(clears) < 90 else ""
    return {
        "mode": mode,
        "object": obj,
        "mean_position_error_m": sum(pe) / n,
        "rmse_position_error_m": math.sqrt(sum(e * e for e in pe) / n),
        "max_position_error_m": max(pe),
        "mean_heading_error_deg": sum(he) / n,
        "max_heading_error_deg": max(he),
        "mean_cross_track_error_m": sum(ct) / len(ct),
        "final_position_error_m": final_err,
        "execution_time_s": float(rows[-1]["time_s"]) - float(rows[0]["time_s"]),
        "time_to_goal_s": t_goal,
        "distance_travelled_m": float(rows[-1]["distance_travelled_m"]),
        "optimal_length_m": opt,
        "path_efficiency": eff,
        "collisions": int(rows[-1]["collisions"]),
        "replans": int(float(rows[-1].get("replans", 0) or 0)),
        "replan_time_ms": float(rows[-1].get("replan_time_ms", 0) or 0),
        "min_clearance_m": min_clear,
        "task_completion": rows[-1]["navigation_status"],
        "sorting_result": rows[-1].get("sorting_result", ""),
    }


def write_summary(results_dir, summaries, out_name="performance_summary.csv"):
    path = os.path.join(results_dir, out_name)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
        w.writeheader()
        for s in summaries:
            w.writerow({k: (f"{s[k]:.5f}" if isinstance(s[k], float) else s[k]) for k in SUMMARY_FIELDS})
    return path


def rebuild_summary(results_dir, goal_tol=0.10, files=None, out_name="performance_summary.csv"):
    """Summarise every run whose CSV exists. `files` maps mode -> name, or (mode, object) -> name."""
    out = []
    for key, fn in (files or MODE_FILES).items():
        mode, obj = key if isinstance(key, tuple) else (key, "")
        p = os.path.join(results_dir, fn)
        if os.path.exists(p):
            out.append(summarize_csv(p, mode, goal_tol, obj))
    return write_summary(results_dir, out, out_name), out
