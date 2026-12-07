"""Judge one Lab 9 run from results.json (true poses) and the controller's console output."""
import ast, math, re
import numpy as np
from lab9_map import grid, costs, dijkstra, path_cost, cell_xy

GOAL_TOL = 0.075       # m: the robot centre must end this close to the goal cell (a line end stops at the wall, ~4-5 cm short)
ON_LINE_MIN = 0.9      # share of the run that must stay on the planned line
LINE_TOL = 0.025       # m: counts as "on the planned line" within this distance


def parse_path(console):
    m = re.findall(r"Shortest Path:\s*(\[.*\])", console)
    try:
        return [tuple(c) for c in ast.literal_eval(m[-1])] if m else None
    except Exception:
        return None


def dist_to_polyline(p, pts):
    best = 1e9
    for a, b in zip(pts, pts[1:]):
        a, b = np.array(a), np.array(b)
        ab = b - a
        s = 0.0 if not ab.any() else max(0.0, min(1.0, np.dot(p - a, ab) / np.dot(ab, ab)))
        best = min(best, float(np.linalg.norm(p - (a + s * ab))))
    return best


def judge(results, console, start, goal):
    """start, goal: (row, col). Returns a dict of checks."""
    best = dijkstra(grid, costs, start, goal)
    mine = parse_path(console)
    ok_path = bool(mine) and mine[0] == start and mine[-1] == goal and all(
        grid[c] == 0 and abs(a[0] - c[0]) + abs(a[1] - c[1]) == 1 for a, c in zip(mine, mine[1:]))
    out = {"expected_cost": path_cost(best), "printed_path": mine, "path_valid": ok_path,
           "path_cost": path_cost(mine) if ok_path else None}
    out["path_optimal"] = ok_path and out["path_cost"] == out["expected_cost"]
    poses = np.array(results["poses"])
    xy = poses[:, 1:3]
    gx, gy = cell_xy(goal)
    out["final_error_m"] = round(float(np.hypot(*(xy[-1] - (gx, gy)))), 4)
    out["reached_goal"] = out["final_error_m"] <= GOAL_TOL
    plan = [cell_xy(c) for c in (mine if ok_path else best)]
    off = np.array([dist_to_polyline(p, plan) for p in xy])
    out["on_line_fraction"] = round(float((off <= LINE_TOL).mean()), 3)
    out["max_off_line_m"] = round(float(off.max()), 3)
    moving = np.hypot(*np.diff(xy, axis=0).T) > 0.0005
    out["drive_time_s"] = round(float(poses[len(moving) - np.argmax(moving[::-1]), 0] - poses[np.argmax(moving), 0]), 1) if moving.any() else 0.0
    out["status"] = results["status"]
    out["success"] = (out["reached_goal"] and out["path_optimal"] and out["on_line_fraction"] >= ON_LINE_MIN
                     and results["status"] == "finished")
    return out
