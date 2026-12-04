"""Grading supervisor: logs ground truth and ends the simulation."""
import json
import math
import os

from controller import Supervisor

# World-specific constants (Lab 7 maze, red tunnel region)
GOAL_X_MIN, GOAL_X_MAX, GOAL_Y_HALF = 1.13, 1.63, 0.2

MAX_TIME = float(os.environ.get("GRADER_MAX_TIME", "120"))  # simulated seconds
OUT = os.environ.get("GRADER_RESULTS", "results.json")
LOG_PERIOD = 0.1  # seconds of simulated time

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
robot = sup.getFromDef("E_PUCK")
trans = robot.getField("translation")

poses = []
status = "timeout"
goal_time = None
last_log = -1.0

while sup.step(dt) != -1:
    t = sup.getTime()
    x, y, _ = trans.getSFVec3f()
    R = robot.getOrientation()
    yaw = math.atan2(R[3], R[0])
    if t - last_log >= LOG_PERIOD:
        poses.append([round(t, 3), round(x, 4), round(y, 4), round(yaw, 4)])
        last_log = t
    if GOAL_X_MIN <= x <= GOAL_X_MAX and abs(y) <= GOAL_Y_HALF:
        status, goal_time = "success", t
        break
    if t >= MAX_TIME:
        break

length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(poses, poses[1:]))
with open(OUT, "w") as f:
    json.dump({"status": status, "goal_time": goal_time,
               "path_length_m": round(length, 3), "poses": poses}, f)

sup.simulationQuit(0)
