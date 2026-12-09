"""Run Lab 7 controllers on the original maze and seeded mutations, judge each run, write report.csv, grades.csv, report.md.
   python3 grader/lab7/run_batch.py --project work/lab7_maze/webots-maze --out work/runs/l7_batch --variants [--quick] [student.py ...]"""
import argparse, csv, json, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from check import judge, POINTS            # noqa: E402
from variants import write_all, VARIANTS  # noqa: E402

GRADER = HERE.parent


ADVICE = {   # what to work on, per failed check
    "mission": "The robot did not reach the centre of the tunnel. Check the search for the tunnel (does the robot look for it, and from several places along the walls?) and the docking manoeuvre.",
    "stuck": "The robot got stuck against a wall. Add a recovery (back off and turn) and keep a safe distance from walls while following them.",
    "no_progress": "The robot kept going over the same ground without reaching new areas. It needs to leave wall loops, for example by scanning for the tunnel or changing the wall it follows.",
    "slow": "The robot ran out of time. Look for long pauses or loops, and a wall-following speed that is too low.",
    "pose_printed": "The robot's pose (x, y and heading) is not printed to the console as the lab asks. Print it regularly while the robot moves.",
    "pose_plausible": "The printed pose does not follow the real motion. Check the wheel radius and axle length used by the odometry, and that the heading is updated at every step.",
    "state_printed": "The active state is not printed. The lab asks the controller to report which state it is in (for example follow wall, turn, go to goal).",
    "wall_following": "The robot does not follow walls. Use the proximity sensors to hold a steady distance to a wall and follow it while searching.",
    "go_to_goal": "No go-to-goal controller was found. The lab asks for a controller that steers the robot to a target point using the heading error (a PID on the bearing to the goal).",
}
STATUS_KEY = {"timeout": "slow", "wall_timeout": "slow", "stuck": "stuck", "no_progress": "no_progress"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--project", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--reference", default=str(GRADER.parent / "reference/lab7/lab7_reference.py"))
    ap.add_argument("--variants", action="store_true", help="also run the flawed variants of the reference")
    ap.add_argument("--quick", action="store_true", help="original maze and seeds 6 and 10 only")
    ap.add_argument("--seeds", default="0,1,2,3,4,5,6,7,8,9,10", help="0 = the original maze")
    ap.add_argument("controllers", nargs="*")
    a = ap.parse_args()
    seeds = [0, 6, 10] if a.quick else [int(s) for s in a.seeds.split(",")]
    out = Path(a.out)
    files = {"reference": a.reference}
    if a.variants:
        write_all(a.reference, out / "variants")
        files.update({p.stem: str(p) for p in sorted((out / "variants").glob("*.py"))})
    files.update({Path(c).stem: c for c in a.controllers})

    rows = []
    for name, ctrl in files.items():
        for seed in seeds:
            run = out / "runs" / f"{name}_s{seed}"
            cmd = [sys.executable, str(GRADER / "run_one.py"), "--project", a.project, "--controller", ctrl, "--out", str(run),
                   "--sim-time", "700", "--wall-timeout", "600"] + (["--seed", str(seed)] if seed else [])
            subprocess.run(cmd, stdout=subprocess.DEVNULL)
            if not (run / "results.json").exists():
                rows.append({"controller": name, "seed": seed, "status": "no_result", "goal_time": None, "score": 0, "failed": "no result"})
                print(name, seed, "NO RESULT", flush=True)
                continue
            subprocess.run([sys.executable, str(GRADER / "plot_run.py"), str(run)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            v = judge(run)
            failed = "; ".join(i["key"] for i in v["items"] if not i["ok"])
            rows.append({"controller": name, "seed": seed, "status": v["status"], "goal_time": v["goal_time"], "score": v["score"], "failed": failed})
            print(name, "seed", seed, v["status"], "score", v["score"], "failed:", failed or "-", flush=True)

    out.mkdir(parents=True, exist_ok=True)
    with open(out / "report.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    grades = []
    for name in files:
        rs = [r for r in rows if r["controller"] == name]
        grades.append({"controller": name, "missions_passed": f"{sum(r['status'] == 'success' for r in rs)}/{len(rs)}",
                       "grade": round(sum(r["score"] for r in rs) / len(rs), 1)})
    with open(out / "grades.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["controller", "missions_passed", "grade"])
        w.writeheader()
        w.writerows(grades)

    md = ["# Lab 7 grading report: maze, tunnel and the lab's requirements", "",
          "Every controller runs on the original maze (seed 0) and seeded mutations. Each run is scored out of "
          f"{sum(POINTS.values())}: " + ", ".join(f"{k.replace('_', ' ')} {v}" for k, v in POINTS.items()) + ". The grade is the mean over runs.", "",
          "## Grades", "", "| Controller | Missions passed | Grade /100 |", "|---|---|---|"]
    md += [f'| {g["controller"]} | {g["missions_passed"]} | {g["grade"]} |' for g in grades]
    for name in files:
        md += ["", f"## {name}" + (f": {VARIANTS[name]}" if name in VARIANTS else ""), "",
               "| Seed | Status | Goal time (s) | Score | Failed checks |", "|---|---|---|---|---|"]
        for r in (r for r in rows if r["controller"] == name):
            gt = f'{float(r["goal_time"]):.1f}' if r["goal_time"] not in (None, "") else "-"
            md.append(f'| {r["seed"]} | {r["status"]} | {gt} | {r["score"]} | {r["failed"] or "-"} |')
        todo = list(dict.fromkeys(k for r in rows if r["controller"] == name for k in (r["failed"] or "").split("; ") + [STATUS_KEY.get(r["status"], "")] if k in ADVICE))
        md += ["", "**What to work on:** " + ("nothing, every run passed." if not todo else "")] + [f"- {ADVICE[k]}" for k in todo]
        md += [""] + [f"![{name} seed {s}](runs/{name}_s{s}/path.png)" for s in seeds if (out / "runs" / f"{name}_s{s}" / "path.png").exists()]
    (out / "report.md").write_text("\n".join(md))
    print("report:", out / "report.md")
    for g in grades:
        print(g)


if __name__ == "__main__":
    main()
