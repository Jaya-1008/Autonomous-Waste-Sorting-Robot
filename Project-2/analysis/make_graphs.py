"""
make_graphs.py  -  run with normal Python (NOT inside Webots), in the analysis folder:

    python make_graphs.py            graphs for the empty-route tests   -> results/graphs/
    python make_graphs.py carry      graphs for the carry tests, one folder per object
                                                                         -> results/graphs_carry/<object>/

Reads the CSV files written by the Webots experiments, rebuilds the summary CSV
and draws the graphs.  Everything is computed from the recorded data.
"""
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.abspath(os.path.join(HERE, ".."))
RESULTS = os.environ.get("WASTE_RESULTS_DIR", os.path.join(PROJECT, "results"))
sys.path.insert(0, os.path.join(PROJECT, "controllers", "waste_collection_controller"))
from data_logger import MODE_FILES, MODE_TAG, OBJECT_KEYS, carry_files, rebuild_summary   # noqa: E402
from config import OBSTACLES, BINS                                                      # noqa: E402

LABEL = {"IDEAL": "Ideal (no disturbance, no PID)",
         "NON_IDEAL_NO_PID": "Non-ideal, no PID",
         "NON_IDEAL_WITH_PID": "Non-ideal, with PID"}
COLOUR = {"IDEAL": "tab:blue", "NON_IDEAL_NO_PID": "tab:red", "NON_IDEAL_WITH_PID": "tab:green"}
WASTE = [(-2, 0, .04, "bottle"), (-1, 0, .04, "paper"), (0, 1, .035, "can")]


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0] if k not in ("navigation_status", "sorting_result")}


def load_obstacles(csv_path):
    p = csv_path.replace('.csv', '.obstacles.json')
    return json.load(open(p)) if os.path.exists(p) else []


def make_all(data, summaries, out, tag, show_waste, obstacles=()):
    """data: mode -> columns; summaries: list of summary dicts for these runs."""
    os.makedirs(out, exist_ok=True)
    modes = [s["mode"] for s in summaries]
    # 1 --- paths
    fig, ax = plt.subplots(figsize=(10, 6.5))
    ref = next(iter(data.values()))
    for ox, oy, oh in list(OBSTACLES) + [tuple(o) for o in obstacles]:
        ax.add_patch(Rectangle((ox - oh, oy - oh), 2 * oh, 2 * oh, color="darkorange", alpha=0.9))
    if obstacles:
        ax.add_patch(Rectangle((9, 9), 0, 0, color="darkorange", label="Unexpected obstacles (cases 2 and 3)"))
    if show_waste:
        for (x, y, r, n) in WASTE:
            ax.add_patch(Circle((x, y), r + 0.30, color="orange", alpha=0.15))
            ax.add_patch(Circle((x, y), r, color="orange"))
    for bx in sorted(v[0] for v in BINS.values()):
        ax.add_patch(Rectangle((bx - .325, -3.5 - .325), .65, .65, color="grey", alpha=.5))
    ax.plot(ref["planned_x"], ref["planned_y"], "k--", lw=2, label="Planned (A*) trajectory")
    for m, d in data.items():
        ax.plot(d["actual_x"], d["actual_y"], color=COLOUR[m], lw=1.6, label=LABEL[m])
    ax.plot(ref["planned_x"][0], ref["planned_y"][0], "ko", ms=9, label="Start")
    ax.plot(ref["planned_x"][-1], ref["planned_y"][-1], "k*", ms=15, label="Goal")
    ax.set_aspect("equal"); ax.set_xlim(-5, 5); ax.set_ylim(-5, 5); ax.grid(alpha=.3)
    ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)")
    ax.set_title("Planned path versus actual path" + tag)
    ax.legend(loc="upper left", fontsize=8)
    fig.savefig(os.path.join(out, "1_planned_vs_actual_path.png"), dpi=150, bbox_inches="tight"); plt.close(fig)
    # 2 + 3 --- errors vs time
    for key, ylabel, title, fn in (("position_error_m", "Position error (m)", "Position error versus time", "2_position_error_vs_time.png"),
                                   ("heading_error_deg", "Heading error (deg)", "Heading error versus time", "3_heading_error_vs_time.png")):
        fig, ax = plt.subplots(figsize=(10, 4.5))
        for m, d in data.items():
            ax.plot(d["time_s"], d[key], color=COLOUR[m], label=LABEL[m])
        ax.set_xlabel("Simulation time (s)"); ax.set_ylabel(ylabel); ax.set_title(title + tag)
        ax.grid(alpha=.3); ax.legend()
        fig.savefig(os.path.join(out, fn), dpi=150, bbox_inches="tight"); plt.close(fig)
    # 4 --- metric comparison
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8))
    w = 0.25
    for ax, keys, title, unit in (
            (axes[0], ["mean_position_error_m", "rmse_position_error_m", "max_position_error_m", "mean_cross_track_error_m"],
             "Position metrics", "metres"),
            (axes[1], ["mean_heading_error_deg", "max_heading_error_deg"], "Heading metrics", "degrees")):
        for i, s in enumerate(summaries):
            vals = [s[k] for k in keys]
            xs = [j + (i - (len(summaries) - 1) / 2) * w for j in range(len(keys))]
            bars = ax.bar(xs, vals, w, color=COLOUR[s["mode"]], label=LABEL[s["mode"]])
            for b, v in zip(bars, vals):
                ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.3f}", ha="center", va="bottom", fontsize=7)
        ax.set_xticks(range(len(keys)))
        ax.set_xticklabels([k.replace("_m", "").replace("_deg", "").replace("_", "\n") for k in keys], fontsize=8)
        ax.set_title(title + tag); ax.set_ylabel(unit); ax.grid(axis="y", alpha=.3)
    axes[0].legend(fontsize=8)
    fig.savefig(os.path.join(out, "4_performance_metrics.png"), dpi=150, bbox_inches="tight"); plt.close(fig)
    # 5 --- time to goal / distance / final error / path efficiency (+ sorting result and re-plans)
    fig, axes = plt.subplots(1, 4, figsize=(17, 4.4))
    labels = [LABEL[s["mode"]].replace(", ", "\n") + (f"\n[{s['sorting_result']}]" if s.get("sorting_result") else "")
              + f"\nre-plans: {s.get('replans', 0)}" for s in summaries]
    for ax, key, title, scale, fmt in (
            (axes[0], "time_to_goal_s", "Time to reach the goal (s)", 1.0, "{:.1f}"),
            (axes[1], "distance_travelled_m", "Distance travelled (m)", 1.0, "{:.2f}"),
            (axes[2], "final_position_error_m", "Final position error (cm)", 100.0, "{:.1f}"),
            (axes[3], "path_efficiency", "Path efficiency (% of optimal)", 100.0, "{:.0f}")):
        vals, texts = [], []
        for s in summaries:
            v = s.get(key, "")
            if v == "" or v is None:
                vals.append(0.0); texts.append("goal not\nreached" if key != "path_efficiency" else "n/a")
            else:
                vals.append(float(v) * scale); texts.append(fmt.format(float(v) * scale))
        bars = ax.bar(range(len(summaries)), vals, color=[COLOUR[m] for m in modes])
        for b_, t_ in zip(bars, texts):
            ax.text(b_.get_x() + b_.get_width() / 2, b_.get_height(), t_, ha="center", va="bottom", fontsize=8)
        ax.set_xticks(range(len(summaries))); ax.set_xticklabels(labels, fontsize=6.5)
        ax.set_title(title); ax.grid(axis="y", alpha=.3)
    fig.savefig(os.path.join(out, "5_time_distance_final_error.png"), dpi=150, bbox_inches="tight"); plt.close(fig)
    print("  graphs saved in", out)


def write_table(summ, path):
    """Markdown tables of the real results (copy them into the report)."""
    f = lambda v, sc=1.0, d=2: "-" if v in ("", None) else f"{float(v) * sc:.{d}f}"
    lines = ["# Carry experiment results (generated by analysis/make_graphs.py from the CSV files)", "",
             "| Object | Case | Mean err (cm) | RMSE (cm) | Max err (cm) | Mean hdg err (deg) | Max hdg err (deg) | "
             "Final err (cm) | Time to goal (s) | Distance (m) | Path eff. | Collisions | Re-plans | Min clearance (m) | Result |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for o in OBJECT_KEYS:
        for m in MODE_TAG:
            s_ = next((x for x in summ if x["object"] == o and x["mode"] == m), None)
            if s_ is None:
                continue
            lines.append(f"| {OBJECT_KEYS[o]} | {LABEL[m]} | {f(s_['mean_position_error_m'], 100)} | "
                         f"{f(s_['rmse_position_error_m'], 100)} | {f(s_['max_position_error_m'], 100)} | "
                         f"{f(s_['mean_heading_error_deg'])} | {f(s_['max_heading_error_deg'])} | "
                         f"{f(s_['final_position_error_m'], 100)} | {f(s_['time_to_goal_s'], 1, 1)} | "
                         f"{f(s_['distance_travelled_m'])} | {f(s_['path_efficiency'], 100, 1) + ' %' if s_['path_efficiency'] != '' else '-'} | "
                         f"{s_['collisions']} | {s_['replans']} | {f(s_['min_clearance_m'])} | "
                         f"{s_['sorting_result']} ({s_['task_completion']}) |")
    lines += ["", "Path efficiency = optimal path length (obstacles known from the start) / distance travelled; "
              "only defined when the goal was reached."]
    with open(path, "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("  table ->", path)


def overview(summ, out):
    """One figure for the report: the three cases side by side for all three objects."""
    os.makedirs(out, exist_ok=True)
    objs = [o for o in OBJECT_KEYS if any(s["object"] == o for s in summ)]
    modes = [m for m in MODE_TAG if any(s["mode"] == m for s in summ)]
    get = lambda o, m, k: next((s[k] for s in summ if s["object"] == o and s["mode"] == m), "")
    fig, axes = plt.subplots(1, 4, figsize=(19, 4.8))
    w = 0.26
    for ax, key, title, scale, log in (
            (axes[0], "mean_position_error_m", "Mean position error (cm)", 100.0, True),
            (axes[1], "final_position_error_m", "Final position error (cm)", 100.0, True),
            (axes[2], "max_heading_error_deg", "Max heading error (deg)", 1.0, True),
            (axes[3], "collisions", "Collisions", 1.0, False)):
        for i, m in enumerate(modes):
            vals = [float(get(o, m, key) or 0) * scale for o in objs]
            xs = [j + (i - (len(modes) - 1) / 2) * w for j in range(len(objs))]
            bars = ax.bar(xs, [max(v, 1e-3) if log else v for v in vals], w, color=COLOUR[m], label=LABEL[m])
            for b_, v in zip(bars, vals):
                ax.text(b_.get_x() + b_.get_width() / 2, max(v, 1e-3) if log else v,
                        f"{v:.2f}" if key != "collisions" else f"{int(v)}", ha="center", va="bottom", fontsize=7)
        if log:
            ax.set_yscale("log")
        ax.set_xticks(range(len(objs)))
        ax.set_xticklabels([OBJECT_KEYS[o] for o in objs])
        ax.set_title(title); ax.grid(axis="y", alpha=.3)
    h_, l_ = axes[0].get_legend_handles_labels()
    fig.legend(h_, l_, loc="lower center", ncol=3, fontsize=9, bbox_to_anchor=(0.5, -0.06))
    fig.suptitle("Three test cases, real task (pick -> carry -> sort), all objects", fontsize=12)
    fig.savefig(os.path.join(out, "overview_all_objects.png"), dpi=150, bbox_inches="tight"); plt.close(fig)
    # outcome table
    fig, ax = plt.subplots(figsize=(11, 2.4))
    ax.axis("off")
    rows = [[LABEL[m]] + [f"{get(o, m, 'sorting_result')} / {get(o, m, 'task_completion')}" for o in objs] for m in modes]
    tb = ax.table(cellText=rows, colLabels=["Case"] + [OBJECT_KEYS[o] for o in objs], loc="center", cellLoc="center")
    tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 1.6)
    for (r, c), cell in tb.get_celld().items():
        txt = cell.get_text().get_text()
        if r > 0 and c > 0:
            cell.set_facecolor("#d4edda" if txt.startswith("INSIDE_BIN") else "#f8d7da")
    ax.set_title("Sorting result / navigation completion", fontsize=11)
    fig.savefig(os.path.join(out, "overview_outcomes.png"), dpi=150, bbox_inches="tight"); plt.close(fig)
    print("  overview graphs saved in", out)


carry = len(sys.argv) > 1 and sys.argv[1].lower() == "carry"
if not carry:
    files = {(m, ""): fn for m, fn in MODE_FILES.items()}
    path, summ = rebuild_summary(RESULTS, files=files)
    data = {m: load(os.path.join(RESULTS, fn)) for (m, _), fn in files.items() if os.path.exists(os.path.join(RESULTS, fn))}
    if not data:
        sys.exit(f"No result CSV files found in {RESULTS}. Run the three Webots experiments first.")
    print("summary ->", path)
    obs = []
    for (m, _), fn in files.items():
        obs = obs or load_obstacles(os.path.join(RESULTS, fn))
    make_all(data, summ, os.path.join(RESULTS, "graphs"), "", True, obs)
else:
    files = carry_files()
    path, summ = rebuild_summary(RESULTS, files=files, out_name="carry_performance_summary.csv")
    if not summ:
        sys.exit(f"No carry_*.csv files found in {RESULTS}. Run the CARRY_EXPERIMENT tests first.")
    print("summary ->", path)
    for obj, key in OBJECT_KEYS.items():
        s_obj = [s for s in summ if s["object"] == obj]
        data = {s["mode"]: load(os.path.join(RESULTS, files[(s["mode"], obj)])) for s in s_obj}
        if data:
            print(f"{key}: modes found {list(data)}")
            obs = []                     # all obstacles seen in cases 2 and 3 (same, except when one was skipped)
            for s in s_obj:
                for o in load_obstacles(os.path.join(RESULTS, files[(s["mode"], obj)])) or []:
                    if not any(abs(o[0] - k[0]) < 0.05 and abs(o[1] - k[1]) < 0.05 for k in obs):
                        obs.append(o)
            make_all(data, s_obj, os.path.join(RESULTS, "graphs_carry", key), f" - {key} carried to its bin", False, obs)
    overview(summ, os.path.join(RESULTS, "graphs_carry"))
    write_table(summ, os.path.join(RESULTS, "carry_results_table.md"))
