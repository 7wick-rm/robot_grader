"""Judge one Lab 9 run from results.json (true poses) and the controller's console output."""
import ast, math, re
import sys
import numpy as np
from lab9_map import grid, costs, dijkstra, path_cost, cell_xy

GOAL_TOL = 0.075       # m: the robot centre must end this close to the goal cell (a line end stops at the wall, ~4-5 cm short)
ON_LINE_MIN = 0.9      # share of the run that must stay on the planned line
LINE_TOL = 0.025       # m: counts as "on the planned line" within this distance
OBST_HALF = 0.015      # m: the test obstacle is a 3 cm cube
CLEAR_MIN = 0.05       # m: robot centre must stay at least this far from the obstacle centre (robot radius 3.7 cm + cube half 1.5 cm, 3 mm tolerance)
MP_IMPORTS = {"controller", "math", "time", "sys", "random", "struct", "array", "collections", "machine"}   # what MicroPython offers (no NumPy)


def _cells(text):
    """Grid cells in a printed list, however it is written: [(8, 16), ...], [[8, 16], ...], with NumPy ints (np.int64(8)) or without."""
    text = re.sub(r"(?:np|numpy)\.\w+\(\s*(-?\d+)\s*\)", r"\1", text)
    return [(int(r), int(c)) for r, c in re.findall(r"[\(\[]\s*(\d+)\s*,\s*(\d+)\s*[\)\]]", text)] or None


def _printed_path(console, replanned):
    """Last printed line that carries a path (a line with 'path' in any case and a list of cells). Lines about replanning are kept apart."""
    found = None
    for line in console.splitlines():
        line = re.sub(r"(?:np|numpy)\.\w+\(\s*(-?\d+)\s*\)", r"\1", line)        # NumPy ints print as np.int64(8)
        if re.search(r"path", line, re.I) and re.search(r"[\[\(]\s*\d+\s*,", line):
            if bool(re.search(r"re-?\s*plan|new\s+path|alternative|detour", line, re.I)) == replanned:
                found = _cells(line[re.search(r"path", line, re.I).end():]) or found
    return found


def parse_path(console):
    return _printed_path(console, False)


def dist_to_polyline(p, pts):
    best = 1e9
    for a, b in zip(pts, pts[1:]):
        a, b = np.array(a), np.array(b)
        ab = b - a
        s = 0.0 if not ab.any() else max(0.0, min(1.0, np.dot(p - a, ab) / np.dot(ab, ab)))
        best = min(best, float(np.linalg.norm(p - (a + s * ab))))
    return best


def micropython_check(source):
    """Challenge 2, static: the controller imports nothing MicroPython lacks (NumPy above all)."""
    try:
        tree = ast.parse(source)
    except SyntaxError:
        return {"micropython_ok": False, "imports": []}
    mods = sorted({(n.module or "").split(".")[0] if isinstance(n, ast.ImportFrom) else a.name.split(".")[0]
                   for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom)) for a in (getattr(n, "names", None) or [None])})
    return {"micropython_ok": set(mods) <= MP_IMPORTS, "imports": mods}


def parse_replan(console):
    return _printed_path(console, True)


def judge(results, console, start, goal, blocked=()):
    """start, goal: (row, col); blocked: cells holding an obstacle that the controller does not know about. Returns a dict of checks."""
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
    if blocked:                                     # Challenge 1: the robot meets an obstacle, goes back and takes another route
        free_grid = grid.copy()
        for b in blocked:
            free_grid[b] = 1
        new = parse_replan(console)
        out["replan_printed"] = new is not None
        out["replanned_path"] = new
        out["replan_valid"] = bool(new) and new[-1] == goal and all(
            free_grid[c] == 0 and abs(a[0] - c[0]) + abs(a[1] - c[1]) == 1 for a, c in zip(new, new[1:])) and bool(mine) and new[0] in mine
        out["replan_optimal"] = out["replan_valid"] and path_cost(new) == path_cost(dijkstra(free_grid, costs, new[0], goal))
        ox, oy = np.array([cell_xy(b) for b in blocked]).T
        out["min_clearance_m"] = round(float(min(np.hypot(xy[:, 0] - a, xy[:, 1] - b).min() for a, b in zip(ox, oy))), 3)
        out["no_collision"] = out["min_clearance_m"] >= CLEAR_MIN
    routes = [plan]
    if blocked and new:
        routes.append([cell_xy(c) for c in new])    # the robot may follow the first route or the replanned one
    off = np.array([min(dist_to_polyline(p, r) for r in routes) for p in xy])
    out["on_line_fraction"] = round(float((off <= LINE_TOL).mean()), 3)
    out["max_off_line_m"] = round(float(off.max()), 3)
    moving = np.hypot(*np.diff(xy, axis=0).T) > 0.0005
    out["drive_time_s"] = round(float(poses[len(moving) - np.argmax(moving[::-1]), 0] - poses[np.argmax(moving), 0]), 1) if moving.any() else 0.0
    out["status"] = results["status"]
    out["success"] = (out["reached_goal"] and out["path_optimal"] and out["on_line_fraction"] >= ON_LINE_MIN
                     and results["status"] == "finished")
    if blocked:
        out["success"] = bool(out["success"] and out["replan_valid"] and out["no_collision"])
    return out
