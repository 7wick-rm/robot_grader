"""Judge one Lab 7 run: the mission (from the supervisor) and the requirements of the lab ReadMe
(from the console output, the true path and the source code).  python3 grader/lab7/check.py <run folder>"""
import math, json, math, re, sys
from pathlib import Path
import numpy as np

ARENA = (-2.0, -1.0, 2.0, 1.0)
POINTS = {"mission": 50, "pose_printed": 5, "pose_plausible": 10, "state_printed": 10, "wall_following": 15, "go_to_goal": 10}
NEAR_WALL, WALL_SHARE = 0.12, 0.5          # m, share of the moving time spent within NEAR_WALL of a wall
POSE_RATIO, POSE_EARLY_S, POSE_EARLY_ERR = (0.5, 2.0), 30.0, 0.2   # printed path length vs true; first seconds must match (odometry drifts later)

NUM = r"(-?\d+(?:\.\d+)?(?:e-?\d+)?)"


def wall_segments(world_text):
    segs = [((ARENA[0], ARENA[1]), (ARENA[2], ARENA[1])), ((ARENA[2], ARENA[1]), (ARENA[2], ARENA[3])),
            ((ARENA[2], ARENA[3]), (ARENA[0], ARENA[3])), ((ARENA[0], ARENA[3]), (ARENA[0], ARENA[1]))]
    for m in re.finditer(r"^Wall \{\n(.*?)^\}", world_text, re.M | re.S):
        b = m.group(1)
        tx, ty, _ = map(float, re.search(r"translation\s+(\S+)\s+(\S+)\s+(\S+)", b).groups())
        mr = re.search(r"rotation\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)", b)
        ang = float(mr.group(3)) * float(mr.group(4)) if mr else 0.0
        sy = float(re.search(r"size\s+(\S+)\s+(\S+)\s+(\S+)", b).group(2))
        dx, dy = -math.sin(ang) * sy / 2, math.cos(ang) * sy / 2
        segs.append(((tx - dx, ty - dy), (tx + dx, ty + dy)))
    return segs


def dist_to_walls(P, segs):
    best = np.full(len(P), 1e9)
    for a, b in segs:
        a, b = np.array(a), np.array(b)
        ab = b - a
        s = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1)
        best = np.minimum(best, np.linalg.norm(P - (a + s[:, None] * ab), axis=1))
    return best


def parse_console(text):
    poses, states = [], []
    for line in text.splitlines():
        mx, my = re.search(r"\bx\s*[=:]\s*" + NUM, line), re.search(r"\by\s*[=:]\s*" + NUM, line)
        if mx and my:
            mt = re.search(r"\bt\s*[=:]\s*" + NUM, line)
            poses.append((float(mt.group(1)) if mt else None, float(mx.group(1)), float(my.group(1))))
        elif (mp := re.search(r"\b(?:pose|pos|position|odom\w*)\s*[:=]\s*[\(\[]?\s*" + NUM + r"\s*[,;\s]\s*" + NUM, line, re.I)):
            mt = re.search(r"\bt\s*[=:]\s*" + NUM, line)             # pose written as a tuple: pose: (x, y, theta)
            poses.append((float(mt.group(1)) if mt else None, float(mp.group(1)), float(mp.group(2))))
        for m in re.finditer(r"(?:state|mode|behaviou?r|phase)\w*\s*[:=]\s*([A-Za-z_][\w+\-]*)", line, re.I):
            states.append(m.group(1))
        for m in re.finditer(r"([A-Za-z_][\w+\-]*)\s*->\s*([A-Za-z_][\w+\-]*)", line):
            states += [m.group(1), m.group(2)]
    return poses, [s for s in states if s.lower() not in ("change", "changes")]


def judge(run):
    run = Path(run)
    res = json.loads((run / "results.json").read_text())
    text = (run / "webots_output.txt").read_text(errors="replace")
    world = next((run / "project" / "worlds").glob("*.wbt")).read_text()
    src_files = list((run / "project" / "controllers" / "maze_solver").glob("*.py"))
    src = src_files[0].read_text() if src_files else ""
    P = np.array(res["poses"])
    xy = P[:, 1:3]
    poses, states = parse_console(text)
    items = []

    def add(key, label, ok, detail, kind="auto"):
        items.append({"key": key, "label": label, "ok": bool(ok), "detail": detail, "kind": kind,
                      "points": POINTS.get(key, 0) if ok else 0})

    add("mission", "completes the mission (centre of the tunnel reached)", res["status"] == "success",
        f'status {res["status"]}, goal time {res.get("goal_time")}')

    add("pose_printed", "robot pose printed to the console", len(poses) >= 20, f"{len(poses)} pose lines")
    ok_pl, det = False, "no pose lines"
    if len(poses) >= 2:
        timed = [p for p in poses if p[0] is not None]
        def fit(A, B):                       # best rotation + shift taking printed poses A onto true poses B (the printed frame may differ)
            ca, cb = A.mean(0), B.mean(0); a, b = A - ca, B - cb
            th = math.atan2((a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0]).sum(), (a*b).sum())
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            return (A - ca) @ R.T + cb
        plen = lambda A: float(np.hypot(*np.diff(A, axis=0).T).sum())
        if len(timed) >= 10:
            t = np.array([p[0] for p in timed])
            A = np.array([[p[1], p[2]] for p in timed])
            T = np.c_[np.interp(t, P[:, 0], xy[:, 0]), np.interp(t, P[:, 0], xy[:, 1])]
            ratio = plen(A) / max(plen(T), 1e-6)                 # drift is allowed, so only the distance travelled must be about right...
            early = t <= t[0] + POSE_EARLY_S                     # ...and the start, before drift builds up, must follow the true path
            err = float(np.hypot(*(fit(A[early], T[early]) - T[early]).T).max()) if early.sum() >= 5 else 9.9
            ok_pl = POSE_RATIO[0] <= ratio <= POSE_RATIO[1] and err <= POSE_EARLY_ERR
            det = f"printed path length {ratio:.2f}x the true one (allowed {POSE_RATIO[0]}-{POSE_RATIO[1]}); first {POSE_EARLY_S:.0f} s max error {err:.2f} m (limit {POSE_EARLY_ERR})"
        else:
            ratio = plen(np.array([p[1:3] for p in poses])) / max(plen(xy), 1e-6)
            ok_pl, det = POSE_RATIO[0] <= ratio <= POSE_RATIO[1], f"no time stamps; printed path length {ratio:.2f}x the true one"
    add("pose_plausible", "printed pose follows the true pose (odometry drift allowed)", ok_pl, det)

    names = sorted(set(states))
    add("state_printed", "active state printed (at least 2 different states)", len(names) >= 2, ", ".join(names) or "no state lines")

    step = np.hypot(*np.diff(xy, axis=0).T)
    moving = np.append(step > 0.002, False)
    share = float((dist_to_walls(xy[moving], wall_segments(world)) <= NEAR_WALL).mean()) if moving.any() else 0.0
    add("wall_following", "follows walls (true path stays near a wall while moving)", share >= WALL_SHARE,
        f"{share:.0%} of the moving time within {NEAR_WALL} m of a wall (needs {WALL_SHARE:.0%})")

    goal_state = [n for n in names if re.search(r"goal|goto|go_to|target|waypoint", n, re.I)]
    pid_hint = bool(re.search(r"atan2", src)) and bool(re.search(r"\bkp\w*|pid|\bki\w*|\bkd\w*|integral", src, re.I))
    add("go_to_goal", "go-to-goal controller (a goal state is printed and the code has a PID on the bearing)",
        bool(goal_state) and pid_hint, f"goal states: {goal_state or 'none'}; atan2 + PID terms in code: {pid_hint}", "static")

    info = {
        "odometry_in_code": bool(re.search(r"wheel sensor|PositionSensor|encoder", src, re.I)),
        "velocity_references": bool(re.search(r"/\s*(R|r|WHEEL_RADIUS|wheel_radius)\b", src)),
    }
    score = sum(i["points"] for i in items)
    return {"status": res["status"], "goal_time": res.get("goal_time"), "score": score, "items": items, "info": info}


if __name__ == "__main__":
    v = judge(sys.argv[1])
    for i in v["items"]:
        print(("PASS" if i["ok"] else "FAIL"), f'{i["points"]:>2}/{POINTS[i["key"]]:<2}', i["label"], "|", i["detail"])
    print("info (not scored):", v["info"])
    print("score", v["score"], "/", sum(POINTS.values()))
