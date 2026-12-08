"""Lab 9 supervisor: logs the robot's true pose; ends the run when it has stopped moving (or at the time limit)."""
import json
import math
import os

from controller import Supervisor

MAX_TIME = float(os.environ.get("GRADER_MAX_TIME", "120"))      # simulated seconds
OUT = os.environ.get("GRADER_RESULTS", "results.json")
REST_S = float(os.environ.get("GRADER_REST_S", "3"))            # standing still this long (after moving) = finished
LOG_PERIOD, SAVE_PERIOD, MOVED, STILL = 0.1, 5.0, 0.05, 0.003   # s, s, m, m

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
trans = sup.getFromDef("E_PUCK").getField("translation")
robot = sup.getFromDef("E_PUCK")

poses, status, t = [], "running", 0.0
start_xy = ref_xy = None
ref_t, moved, last_log, last_save = 0.0, False, -1e9, -1e9


def save():
    with open(OUT + ".tmp", "w") as f:
        json.dump({"status": status, "end_time": round(t, 3), "poses": poses}, f)
    os.replace(OUT + ".tmp", OUT)


while sup.step(dt) != -1:
    t = sup.getTime()
    x, y, _ = trans.getSFVec3f()
    R = robot.getOrientation()
    if start_xy is None:
        start_xy = ref_xy = (x, y)
    if t - last_log >= LOG_PERIOD:
        poses.append([round(t, 3), round(x, 4), round(y, 4), round(math.atan2(R[3], R[0]), 4)])
        last_log = t
    if math.hypot(x - ref_xy[0], y - ref_xy[1]) > STILL:
        ref_xy, ref_t = (x, y), t
    moved = moved or math.hypot(x - start_xy[0], y - start_xy[1]) > MOVED
    if moved and t - ref_t >= REST_S:
        status = "finished"
        break
    if t >= MAX_TIME:
        status = "timeout"
        break
    if t - last_save >= SAVE_PERIOD:
        save()
        last_save = t

save()
if os.environ.get("GRADER_PAUSE_AT_END") == "1":
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
else:
    sup.simulationQuit(0)
