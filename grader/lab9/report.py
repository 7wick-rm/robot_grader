"""Build report.md + plots from a batch folder (report.csv, runs/*/results.json, verdict.json).
   python3 grader/lab9/report.py --out work/runs/l9_batch --world work/lab9_world"""
import argparse, csv, json, sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lab9_map import cell_xy       # noqa: E402

REASONS = [("path_valid", "printed path is not a valid path"), ("path_optimal", "path is not the cheapest"),
           ("reached_goal", "did not stop at the goal"), ("on_line", "left the planned line")]


def why(r):
    if r["status"] == "no_result":
        return "no result (crashed or never started)"
    bad = [text for key, text in REASONS
           if not (float(r["on_line_fraction"] or 0) >= 0.9 if key == "on_line" else r[key] == "True")]
    if r["status"] == "timeout":
        bad.append("ran out of time")
    return "; ".join(bad) or "ok"


def plot(run, track, row, path):
    res = json.loads((run / "results.json").read_text())
    verdict = json.loads((run / "verdict.json").read_text())
    xy = np.array(res["poses"])[:, 1:3]
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.imshow(track, extent=(-0.6, 0.6, -0.4, 0.4), cmap="gray", alpha=0.45)
    plan = np.array([cell_xy(tuple(c)) for c in verdict["printed_path"] or []]) if verdict["printed_path"] else None
    if plan is not None:
        ax.plot(plan[:, 0], plan[:, 1], "--", color="tab:blue", lw=2, label="planned path")
    ax.plot(xy[:, 0], xy[:, 1], color="tab:red", lw=1.5, label="robot")
    ax.plot(*xy[0], "go", ms=8, label="start")
    ax.plot(*cell_xy(tuple(int(v) for v in row["goal"].split(","))), "k*", ms=12, label="goal")
    ax.set_title(f'{row["controller"]}  {row["start"]} -> {row["goal"]}   {"OK" if row["success"] == "True" else "FAIL"}', fontsize=9)
    ax.set_xlim(-0.6, 0.6); ax.set_ylim(-0.4, 0.4); ax.set_aspect("equal"); ax.axis("off")
    ax.legend(loc="lower left", fontsize=6)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)


def make_report(out, world, points):
    out = Path(out)
    rows = list(csv.DictReader(open(out / "report.csv")))
    grades = list(csv.DictReader(open(out / "grades.csv")))
    track = np.array(Image.open(Path(world) / "worlds/textures/RaFLite_track.png").convert("L"))
    (out / "plots").mkdir(exist_ok=True)
    ref_time = {r["case"]: float(r["drive_time_s"]) for r in rows if r["controller"] == "reference" and r["drive_time_s"]}
    md = ["# Lab 9 grading report: Dijkstra path planning + line following", "",
          "Each controller is run on the same routes in Webots (e-puck, RaFLite track). Ground truth comes from the "
          "supervisor (true robot pose), the planned path from the controller's own `Shortest Path:` print.", "",
          "## Grades", "", "| Controller | Routes passed | Grade /100 |", "|---|---|---|"]
    md += [f'| {g["controller"]} | {g["cases_passed"]} | {g["grade"]} |' for g in grades]
    md += ["", "Grade = " + " + ".join(f"{v} {k.replace('_', ' ')}" for k, v in points.items()) +
           " (each criterion scaled by the share of routes that satisfy it). Success on a route = valid optimal path, "
           "robot ends within 7.5 cm of the goal cell, and stays on the planned line for >= 90% of the run.", ""]
    for g in grades:
        name = g["controller"]
        md += [f"## {name}", "", "| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |",
               "|---|---|---|---|---|---|---|"]
        for r in (r for r in rows if r["controller"] == name):
            ok = r["success"] == "True"
            md.append(f'| {r["start"]} -> {r["goal"]} | {"pass" if ok else "FAIL"} | {r["final_error_m"] or "-"} | '
                      f'{float(r["on_line_fraction"] or 0):.0%} | {r["drive_time_s"] or "-"} | {ref_time.get(r["case"], "-")} | {"" if ok else why(r)} |')
            run = out / "runs" / f'{name}_{r["case"]}'
            if (run / "verdict.json").exists():
                plot(run, track, r, out / "plots" / f'{name}_{r["case"]}.png')
        md += [""] + [f'![{name} route {r["case"]}](plots/{name}_{r["case"]}.png)' for r in rows
                      if r["controller"] == name and (out / "plots" / f'{name}_{r["case"]}.png').exists()] + [""]
    (out / "report.md").write_text("\n".join(md))
    print("report:", out / "report.md")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--world", required=True)
    a = ap.parse_args()
    from run_batch import POINTS
    make_report(a.out, a.world, POINTS)
