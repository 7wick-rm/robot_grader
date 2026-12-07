"""Run one submission headless in Webots and collect ground-truth results."""
import argparse, json, os, re, shutil, signal, subprocess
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
    ap.add_argument("--wall-timeout", type=int, default=600, help="real seconds")
    ap.add_argument("--real-display", action="store_true", default=bool(os.environ.get("GRADER_REAL_DISPLAY")),
                    help="run on the real X display (GPU) instead of xvfb: Mesa llvmpipe can stall for minutes on some camera views")
    ap.add_argument("--sim-time", type=float, default=120, help="simulated seconds")
    ap.add_argument("--stuck-s", type=float, default=30, help="simulated seconds")
    ap.add_argument("--no-progress-s", type=float, default=240,
                    help="end the run if no new area is visited for this many simulated seconds")
    ap.add_argument("--seed", type=int, default=None, help="modify the maze walls (seeded)")
    ap.add_argument("--gui", action="store_true", help="open the Webots window (close it to finish)")
    ap.add_argument("--start", default=None,
                    help="x,y,yaw start pose; for negatives use --start=-1.5,0,0")
    a = ap.parse_args()

    here = Path(__file__).resolve().parent
    out = Path(a.out).resolve()
    if out.exists():
        shutil.rmtree(out)
    run = out / "project"
    shutil.copytree(a.project, run)

    sdir = run / "controllers" / "grader_supervisor"
    sdir.mkdir(parents=True, exist_ok=True)
    shutil.copy(here / "supervisor" / "grader_supervisor.py", sdir)
    cdir = run / "controllers" / "maze_solver"
    cdir.mkdir(parents=True, exist_ok=True)
    shutil.copy(a.controller, cdir / "maze_solver.py")

    world = run / "worlds" / "e-puck_maze.wbt"
    text = world.read_text()
    assert "E-puck {" in text, "E-puck node not found"
    text = text.replace("E-puck {", "DEF E_PUCK E-puck {", 1) + SUPERVISOR_NODE
    if a.start:
        sx, sy, syaw = a.start.split(",")
        old = "translation -1.5 0 0.001"
        assert old in text, "start translation not found"
        text = text.replace(old, f"translation {sx} {sy} 0.001\n  rotation 0 0 1 {syaw}", 1)
    if a.seed is not None:
        from mutate_maze import mutate_world
        text, notes = mutate_world(text, a.seed)
        (out / "maze_mutations.txt").write_text("\n".join(notes) + "\n")
        print("maze seed", a.seed, "->", "; ".join(notes))
    world.write_text(text)

    results = out / "results.json"
    log = out / "webots_output.txt"
    env = dict(os.environ, GRADER_RESULTS=str(results),
               GRADER_MAX_TIME=str(a.sim_time), GRADER_STUCK_S=str(a.stuck_s),
               GRADER_NOPROGRESS_S=str(a.no_progress_s),
               GRADER_PAUSE_AT_END="1" if a.gui else "0")
    cmd = ["xvfb-run", "-a", "webots", "--mode=fast", "--no-rendering",
           "--batch", "--stdout", "--stderr", str(world)]
    if a.gui:
        cmd = ["webots", "--mode=fast", "--batch", "--stdout", "--stderr", str(world)]
    elif a.real_display:
        cmd = ["webots", "--mode=fast", "--no-rendering", "--minimize", "--batch", "--stdout", "--stderr", str(world)]
    with open(log, "w") as lf:
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT,
                             env=env, start_new_session=True)
        try:
            p.wait(timeout=None if a.gui else a.wall_timeout)
            run_status = "finished"
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            run_status = "wall_timeout"

    log_text = log.read_text(errors="replace")
    crashed = bool(re.search(r"exited with status:\s*[1-9]", log_text)) or "Traceback" in log_text

    if results.exists():
        data = json.loads(results.read_text())
        status = data["status"]
        if status == "running":                      # the supervisor never finished
            status = "crashed" if crashed else ("wall_timeout" if run_status != "finished" else "aborted")
        elif crashed and status != "success":
            status = "crashed"
        data["status"] = status
        results.write_text(json.dumps(data))
        print("RESULT:", status, "| goal_time:", data["goal_time"], "| end:", data["end_time"],
              "| path:", data["path_length_m"], "m")
    else:
        print("NO RESULT FILE:", "crashed" if crashed else run_status)
    print("Console log:", log)


if __name__ == "__main__":
    main()
