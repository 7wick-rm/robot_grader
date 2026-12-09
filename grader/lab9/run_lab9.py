"""Run one Lab 9 controller in Webots (headless / GPU) and judge it.
   python3 grader/lab9/run_lab9.py --world work/lab9_world --controller X.py --out work/runs/l9 --start 8,16,N --goal 12,16"""
import argparse, json, os, re, shutil, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from lab9_map import cell_xy, HEADING_YAW          # noqa: E402
from check import judge, micropython_check                            # noqa: E402
sys.path.insert(0, str(HERE.parent))
from webots_runner import launch                    # noqa: E402

SUPERVISOR_NODE = '\nRobot {\n  name "grader"\n  controller "lab9_supervisor"\n  supervisor TRUE\n}\n'
OBSTACLE_NODE = ('\nSolid {\n  translation %.4f %.4f 0.03\n  name "obstacle"\n  children [ Shape { appearance PBRAppearance { baseColor 1 1 1 roughness 1 metalness 0 } '
                 'geometry Box { size 0.03 0.03 0.06 } } ]\n  boundingObject Box { size 0.03 0.03 0.06 }\n}\n')   # a 3 x 3 x 6 cm block the proximity sensors can see


def cell(s):
    return tuple(int(v) for v in s.split(","))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True, help="folder with worlds/RaFLite.wbt and textures")
    ap.add_argument("--controller", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", default="8,16,N", help="row,col,heading the robot starts on (N = up in the image)")
    ap.add_argument("--goal", default="12,16", help="row,col; patched into the controller if it has a GOAL line")
    ap.add_argument("--obstacle", action="append", default=[], help="row,col of a grid cell to put a 3 x 3 x 6 cm block on (Challenge 1); can be repeated")
    ap.add_argument("--sim-time", type=float, default=120)
    ap.add_argument("--wall-timeout", type=int, default=300)
    ap.add_argument("--real-display", action="store_true", default=bool(os.environ.get("GRADER_REAL_DISPLAY")))
    ap.add_argument("--gui", action="store_true")
    a = ap.parse_args()

    r, c, h = a.start.split(",")
    start, goal = (int(r), int(c)), cell(a.goal)
    out = Path(a.out).resolve()
    if out.exists():
        shutil.rmtree(out)
    run = out / "project"
    shutil.copytree(a.world, run, ignore=shutil.ignore_patterns("controllers"))
    for name, src in (("lab9_supervisor", HERE / "supervisor" / "lab9_supervisor.py"), ("solver", Path(a.controller))):
        d = run / "controllers" / name
        d.mkdir(parents=True)
        text = src.read_text()
        if name == "solver":                                   # the reference keeps start / goal in one line
            text = re.sub(r"^START, START_HEADING, GOAL = .*$", f"START, START_HEADING, GOAL = {start}, '{h}', {goal}", text, flags=re.M)
        (d / f"{name}.py").write_text(text)

    world = run / "worlds" / "RaFLite.wbt"
    t = world.read_text()
    t = re.sub(r'controller "[^"]*"', 'controller "solver"', t, count=1)
    t = re.sub(r'^\s*window "[^"]*"\n', "", t, flags=re.M)
    x, y = cell_xy(start)
    x, y = max(-0.56, min(0.56, x)), max(-0.36, min(0.36, y))      # a line end lies at the arena wall: keep the robot body inside
    t = re.sub(r"(DEF E_PUCK E-puck \{\s*\n\s*)translation [^\n]*\n\s*rotation [^\n]*",
               rf"\1translation {x:.5f} {y:.5f} 0\n  rotation 0 0 1 {HEADING_YAW[h]:.5f}", t, count=1)
    blocked = [cell(o) for o in a.obstacle]
    world.write_text(t + SUPERVISOR_NODE + "".join(OBSTACLE_NODE % cell_xy(b) for b in blocked))

    results, log = out / "results.json", out / "webots_output.txt"
    env = dict(os.environ, GRADER_RESULTS=str(results), GRADER_MAX_TIME=str(a.sim_time),
               GRADER_PAUSE_AT_END="1" if a.gui else "0")
    if launch(world, log, env, a.wall_timeout, a.gui, a.real_display) == "wall_timeout":
        print("wall timeout")
    if not results.exists():
        print("NO RESULT FILE, see", log)
        return
    verdict = judge(json.loads(results.read_text()), log.read_text(errors="replace"), start, goal, blocked)
    verdict.update(micropython_check(Path(a.controller).read_text()))
    (out / "verdict.json").write_text(json.dumps(verdict, indent=1, default=list))
    print(json.dumps(verdict, default=list))
    print("RESULT:", "success" if verdict["success"] else "fail")


if __name__ == "__main__":
    main()
