"""Run controllers x test cases, write report.csv (every run) and grades.csv (one row per controller).
   python3 grader/lab9/run_batch.py --world work/lab9_world --out work/runs/l9_batch  [--variants] [--challenge] [files.py ...]
   --challenge also runs the obstacle routes (Challenge 1: replan) and reports whether the code is NumPy-free (Challenge 2)."""
import argparse, csv, json, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from variants import write_all          # noqa: E402

CASES = [("8,16,N", "12,16"), ("8,16,N", "2,8"), ("4,0,S", "4,8"), ("0,0,S", "12,16")]   # start (row,col,heading), goal
OBST_CASES = [("8,16,N", "6,8", "6,12"), ("2,16,W", "2,8", "2,12"), ("4,16,W", "4,8", "4,12")]   # (start, goal, cell of a 3 cm cube on the planned route)
CHALLENGE1 = {"replan_printed": 20, "replan_optimal": 30, "reached_goal": 30, "no_collision": 20}  # points of the replanning challenge (own score, /100)
POINTS = {"path_valid": 10, "path_optimal": 20, "reached_goal": 40, "on_line": 30}          # = 100 (provisional, until the mentor confirms)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--reference", default=str(HERE.parent.parent / "reference/lab9/lab9_reference.py"))
    ap.add_argument("--variants", action="store_true", help="also run the flawed variants of the reference")
    ap.add_argument("--challenge", action="store_true", help="also run the obstacle routes (Challenge 1) and the NumPy-free check (Challenge 2)")
    ap.add_argument("controllers", nargs="*")
    a = ap.parse_args()
    out = Path(a.out)
    files = {"reference": a.reference}
    if a.variants:
        write_all(a.reference, out / "variants")
        files.update({p.stem: str(p) for p in sorted((out / "variants").glob("*.py"))})
    files.update({Path(c).stem: c for c in a.controllers})

    cases = [(st, go, "") for st, go in CASES] + (OBST_CASES if a.challenge else [])
    rows = []
    for name, ctrl in files.items():
        for k, (start, goal, obst) in enumerate(cases):
            run = out / "runs" / f"{name}_{k}"
            subprocess.run([sys.executable, str(HERE / "run_lab9.py"), "--world", a.world, "--controller", ctrl,
                            "--out", str(run), "--start", start, "--goal", goal] + (["--obstacle", obst] if obst else []),
                           stdout=subprocess.DEVNULL)
            vf = run / "verdict.json"
            v = json.loads(vf.read_text()) if vf.exists() else {"status": "no_result"}
            rows.append({"controller": name, "case": k, "start": start, "goal": goal, "obstacle": obst, **{
                key: v.get(key) for key in ("status", "path_valid", "path_optimal", "reached_goal", "final_error_m",
                                            "on_line_fraction", "drive_time_s", "success", "replan_printed", "replan_valid",
                                            "replan_optimal", "no_collision", "min_clearance_m", "micropython_ok")}})
            print(name, start, "->", goal, f"(obstacle {obst})" if obst else "", "success" if v.get("success") else "FAIL", flush=True)

    out.mkdir(parents=True, exist_ok=True)
    with open(out / "report.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    grades = []
    for name in files:
        mine = [r for r in rows if r["controller"] == name]
        rs, ob = [r for r in mine if not r["obstacle"]], [r for r in mine if r["obstacle"]]
        share = lambda key: sum(bool(r[key]) for r in rs) / len(rs)
        pts = (POINTS["path_valid"] * share("path_valid") + POINTS["path_optimal"] * share("path_optimal")
               + POINTS["reached_goal"] * share("reached_goal")
               + POINTS["on_line"] * sum((r["on_line_fraction"] or 0) >= 0.9 for r in rs) / len(rs))
        g = {"controller": name, "cases_passed": f"{sum(bool(r['success']) for r in rs)}/{len(rs)}", "grade": round(pts, 1)}
        if ob:
            g["challenge1_replan"] = round(sum(w * sum(bool(r[k]) for r in ob) / len(ob) for k, w in CHALLENGE1.items()), 1)
            g["challenge2_numpy_free"] = bool(mine[0]["micropython_ok"])
        grades.append(g)
    with open(out / "grades.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(grades[0]))
        w.writeheader()
        w.writerows(grades)
    for g in grades:
        print(g)
    from report import make_report
    make_report(out, a.world, POINTS)


if __name__ == "__main__":
    main()
