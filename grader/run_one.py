import re
import argparse, json, os, shutil, subprocess, signal
from pathlib import Path

SUPERVISOR_NODE = '''
Robot {
  name "grader"
  controller "grader_supervisor"
  supervisor TRUE
}
'''

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--project", required=True, help="webots-maze folder")
    ap.add_argument("--controller", required=True, help="student .py file")
    ap.add_argument("--out", required=True, help="output folder for this run")
    ap.add_argument("--wall-timeout", type=int, default=300)
    ap.add_argument("--sim-time", type=float, default=120)
    ap.add_argument("--start", default=None, help="x,y,yaw start pose, e.g. 0.9,0,0")
    a = ap.parse_args()

    here = Path(__file__).resolve().parent
    out = Path(a.out).resolve()
    if out.exists():
        shutil.rmtree(out)
    run = out / "project"
    shutil.copytree(a.project, run)

    # supervisor controller
    sdir = run / "controllers" / "grader_supervisor"
    sdir.mkdir(parents=True, exist_ok=True)
    shutil.copy(here / "supervisor" / "grader_supervisor.py", sdir)

    # student controller
    cdir = run / "controllers" / "maze_solver"
    cdir.mkdir(parents=True, exist_ok=True)
    shutil.copy(a.controller, cdir / "maze_solver.py")

    # world: name the e-puck and add the supervisor robot
    world = run / "worlds" / "e-puck_maze.wbt"
    text = world.read_text()
    assert "E-puck {" in text, "E-puck node not found"
    text = text.replace("E-puck {", "DEF E_PUCK E-puck {", 1) + SUPERVISOR_NODE
    if a.start:
        sx, sy, syaw = a.start.split(",")
        old = "translation -1.5 0 0.001"
        assert old in text, "start translation not found"
        text = text.replace(old, f"translation {sx} {sy} 0.001\n  rotation 0 0 1 {syaw}", 1)
    world.write_text(text)

    results = out / "results.json"
    log = out / "webots_output.txt"
    env = dict(os.environ, GRADER_RESULTS=str(results), GRADER_MAX_TIME=str(a.sim_time))
    cmd = ["xvfb-run", "-a", "webots", "--mode=fast", "--no-rendering",
           "--batch", "--stdout", "--stderr", str(world)]

    with open(log, "w") as lf:
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT,
                             env=env, start_new_session=True)
        try:
            p.wait(timeout=a.wall_timeout)
            run_status = "finished"
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            run_status = "killed_wall_timeout"

    log_text = log.read_text(errors="replace")
    crashed = bool(re.search(r"exited with status:\s*[1-9]", log_text)) or "Traceback" in log_text

    if results.exists():
        data = json.loads(results.read_text())
        if crashed and data["status"] != "success":
            data["status"] = "crashed"
            results.write_text(json.dumps(data))
        print("RESULT:", data["status"], "| time:", data["goal_time"],
              "| path:", data["path_length_m"], "m | poses:", len(data["poses"]))
    else:
        print("NO RESULT FILE:", "crashed" if crashed else run_status)
    print("Console log:", log)

if __name__ == "__main__":
    main()
