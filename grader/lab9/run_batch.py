"""Run controllers x test cases, write report.csv (every run) and grades.csv (one row per controller).
   python3 grader/lab9/run_batch.py --world work/lab9_world --out work/runs/l9_batch  [--variants]  [files.py ...]"""
import argparse, csv, json, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from variants import write_all          # noqa: E402

CASES = [("8,16,N", "12,16"), ("8,16,N", "2,8"), ("4,0,S", "4,8"), ("0,0,S", "12,16")]   # start (row,col,heading), goal
POINTS = {"path_valid": 10, "path_optimal": 20, "reached_goal": 40, "on_line": 30}          # = 100 (provisional, until the mentor confirms)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--reference", default=str(HERE.parent.parent / "reference/lab9/lab9_reference.py"))
    ap.add_argument("--variants", action="store_true", help="also run the flawed variants of the reference")
    ap.add_argument("controllers", nargs="*")
    a = ap.parse_args()
    out = Path(a.out)
    files = {"reference": a.reference}
    if a.variants:
        write_all(a.reference, out / "variants")
        files.update({p.stem: str(p) for p in sorted((out / "variants").glob("*.py"))})
    files.update({Path(c).stem: c for c in a.controllers})

    rows = []
    for name, ctrl in files.items():
        for k, (start, goal) in enumerate(CASES):
            run = out / "runs" / f"{name}_{k}"
            subprocess.run([sys.executable, str(HERE / "run_lab9.py"), "--world", a.world, "--controller", ctrl,
                            "--out", str(run), "--start", start, "--goal", goal], stdout=subprocess.DEVNULL)
            vf = run / "verdict.json"
            v = json.loads(vf.read_text()) if vf.exists() else {"status": "no_result"}
            rows.append({"controller": name, "case": k, "start": start, "goal": goal, **{
                key: v.get(key) for key in ("status", "path_valid", "path_optimal", "reached_goal", "final_error_m",
                                            "on_line_fraction", "drive_time_s", "success")}})
            print(name, start, "->", goal, "success" if v.get("success") else "FAIL", flush=True)

    out.mkdir(parents=True, exist_ok=True)
    with open(out / "report.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    grades = []
    for name in files:
        rs = [r for r in rows if r["controller"] == name]
        share = lambda key: sum(bool(r[key]) for r in rs) / len(rs)
        pts = (POINTS["path_valid"] * share("path_valid") + POINTS["path_optimal"] * share("path_optimal")
               + POINTS["reached_goal"] * share("reached_goal")
               + POINTS["on_line"] * sum((r["on_line_fraction"] or 0) >= 0.9 for r in rs) / len(rs))
        grades.append({"controller": name, "cases_passed": f"{sum(bool(r['success']) for r in rs)}/{len(rs)}",
                       "grade": round(pts, 1)})
    with open(out / "grades.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["controller", "cases_passed", "grade"])
        w.writeheader()
        w.writerows(grades)
    for g in grades:
        print(g)
    from report import make_report
    make_report(out, a.world, POINTS)


if __name__ == "__main__":
    main()
