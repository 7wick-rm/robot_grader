"""Grading supervisor v2: ground-truth log, periodic saves, stuck detection."""
import json
import math
import os

from controller import Supervisor

# World-specific (Lab 7 maze). The tunnel is a half-pipe along x:
# x in [1.13, 1.63], |y| < 0.2. Success = robot centre reaches its middle.
TUNNEL_X_MIN, TUNNEL_X_MAX, TUNNEL_Y_HALF = 1.13, 1.63, 0.2
GOAL_X_MIN, GOAL_X_MAX = 1.33, 1.43   # middle band of the tunnel

MAX_TIME = float(os.environ.get("GRADER_MAX_TIME", "120"))     # simulated seconds
STUCK_WINDOW = float(os.environ.get("GRADER_STUCK_S", "30"))   # simulated seconds
OUT = os.environ.get("GRADER_RESULTS", "results.json")
NO_PROGRESS = float(os.environ.get("GRADER_NOPROGRESS_S", "240"))   # simulated seconds without a new cell
CELL = 0.1             # m: size of the cells used to measure progress
STUCK_DIST = 0.03      # m: less movement than this within STUCK_WINDOW = stuck
LOG_PERIOD = 0.1       # s
SAVE_PERIOD = 5.0      # s

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
robot = sup.getFromDef("E_PUCK")
trans = robot.getField("translation")

poses = []
status = "running"
goal_time = None
enter_time = None
t = 0.0


def save():
    length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(poses, poses[1:]))
    data = {"status": status, "goal_time": goal_time, "enter_time": enter_time,
            "end_time": round(t, 3), "path_length_m": round(length, 3), "poses": poses}
    with open(OUT + ".tmp", "w") as f:
        json.dump(data, f)
    os.replace(OUT + ".tmp", OUT)


last_log = last_save = -1e9
ref_xy, ref_t = None, 0.0
visited, last_new_t = set(), 0.0
while sup.step(dt) != -1:
    t = sup.getTime()
    x, y, _ = trans.getSFVec3f()
    R = robot.getOrientation()
    yaw = math.atan2(R[3], R[0])
    if t - last_log >= LOG_PERIOD:
        poses.append([round(t, 3), round(x, 4), round(y, 4), round(yaw, 4)])
        last_log = t
    if ref_xy is None or math.hypot(x - ref_xy[0], y - ref_xy[1]) > STUCK_DIST:
        ref_xy, ref_t = (x, y), t
    cell = (math.floor(x / CELL), math.floor(y / CELL))
    if cell not in visited:
        visited.add(cell)
        last_new_t = t
    inside = TUNNEL_X_MIN <= x <= TUNNEL_X_MAX and abs(y) <= TUNNEL_Y_HALF
    if inside and enter_time is None:
        enter_time = t
    if inside and GOAL_X_MIN <= x <= GOAL_X_MAX:
        status, goal_time = "success", t
        break
    if t - ref_t >= STUCK_WINDOW:
        status = "stuck"
        break
    if t - last_new_t >= NO_PROGRESS:
        status = "no_progress"
        break
    if t >= MAX_TIME:
        status = "timeout"
        break
    if t - last_save >= SAVE_PERIOD:
        save()
        last_save = t

save()
if os.environ.get("GRADER_PAUSE_AT_END") == "1":
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)   # keep the window open
else:
    sup.simulationQuit(0)
