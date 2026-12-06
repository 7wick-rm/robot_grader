"""Seeded random changes to the Lab 7 maze walls, keeping the mission solvable.

Usage:  python grader/mutate_maze.py <world.wbt> <seed>     (prints what would change)
"""
import math
import random
import re
import sys

import numpy as np

WALL_RE = re.compile(r"^Wall \{\n(.*?)^\}\n?", re.M | re.S)
ARENA = (-2.0, 2.0, -1.0, 1.0)      # x0, x1, y0, y1 (floor size 4 x 2)
START, TUNNEL = (-1.5, 0.0), (1.38, 0.0)
INFLATE = 0.07      # m: robot radius + margin; passages narrower than 2*INFLATE count as blocked
RES = 0.02          # m: grid resolution for the solvability check
EDGE = 0.05         # walls must stay this far inside the arena edge


def parse_walls(text):
    walls = []
    for m in WALL_RE.finditer(text):
        b = m.group(1)
        tx, ty, _ = map(float, re.search(r"translation\s+(\S+)\s+(\S+)\s+(\S+)", b).groups())
        mr = re.search(r"rotation\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)", b)
        ang = float(mr.group(3)) * float(mr.group(4)) if mr else 0.0
        sx, sy, sz = map(float, re.search(r"size\s+(\S+)\s+(\S+)\s+(\S+)", b).groups())
        walls.append({"span": m.span(), "x": tx, "y": ty, "ang": ang, "sx": sx, "sy": sy, "sz": sz})
    return walls


def endpoints(w):
    """World coordinates of the two ends of a wall (its length runs along local y)."""
    dx, dy = -math.sin(w["ang"]) * w["sy"] / 2, math.cos(w["ang"]) * w["sy"] / 2
    return (w["x"] - dx, w["y"] - dy), (w["x"] + dx, w["y"] + dy)


def placement_ok(w):
    """Inside the arena and clear of the start area and the tunnel area."""
    (x0, y0), (x1, y1) = endpoints(w)
    n = max(2, int(w["sy"] / 0.02))
    for i in range(n + 1):
        px, py = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
        if not (ARENA[0] + EDGE <= px <= ARENA[1] - EDGE and ARENA[2] + EDGE <= py <= ARENA[3] - EDGE):
            return False
        if math.hypot(px - START[0], py - START[1]) < 0.35:
            return False
        if 0.95 <= px <= 1.8 and abs(py) < 0.4:
            return False
    return True


def solvable(walls):
    """Can a robot of radius INFLATE get from the start to the tunnel?"""
    xs = np.arange(ARENA[0] + RES / 2, ARENA[1], RES)
    ys = np.arange(ARENA[2] + RES / 2, ARENA[3], RES)
    X, Y = np.meshgrid(xs, ys)
    blocked = ((X < ARENA[0] + INFLATE) | (X > ARENA[1] - INFLATE)
               | (Y < ARENA[2] + INFLATE) | (Y > ARENA[3] - INFLATE))
    for w in walls:
        if w.get("removed"):
            continue
        co, si = math.cos(w["ang"]), math.sin(w["ang"])
        dx, dy = X - w["x"], Y - w["y"]
        u = co * dx + si * dy
        v = -si * dx + co * dy
        ex = np.maximum(np.abs(u) - w["sx"] / 2, 0.0)
        ey = np.maximum(np.abs(v) - w["sy"] / 2, 0.0)
        blocked |= np.hypot(ex, ey) < INFLATE

    def cell(p):
        return (int((p[1] - ARENA[2]) / RES), int((p[0] - ARENA[0]) / RES))

    start, goal = cell(START), cell(TUNNEL)
    if blocked[start] or blocked[goal]:
        return False
    seen = np.zeros_like(blocked)
    seen[start] = True
    stack = [start]
    while stack:
        r, c = stack.pop()
        if (r, c) == goal:
            return True
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < blocked.shape[0] and 0 <= cc < blocked.shape[1] \
                    and not blocked[rr, cc] and not seen[rr, cc]:
                seen[rr, cc] = True
                stack.append((rr, cc))
    return False


def wall_block(w):
    rot = f"  rotation 0 0 1 {w['ang']:.6f}\n" if abs(w["ang"]) > 1e-9 else ""
    return (f"Wall {{\n  translation {w['x']:.4f} {w['y']:.4f} 0\n{rot}"
            f"  name \"{w['name']}\"\n  size {w['sx']} {w['sy']} {w['sz']}\n}}\n")


def mutate_world(text, seed, max_tries=500):
    """Return (new world text, list of change descriptions)."""
    rng = random.Random(seed)
    base = parse_walls(text)
    if not solvable(base):
        raise RuntimeError("the original maze is not solvable under the clearance model")
    for _ in range(max_tries):
        walls = [dict(w) for w in base]
        notes = []
        for _op in range(rng.choice([1, 2, 3])):
            live = [w for w in walls if not w.get("removed")]
            op = rng.choice(["remove", "shift", "add", "add"])
            if op == "remove" and len(live) > 5:
                w = rng.choice(live)
                w["removed"] = True
                notes.append(f"removed wall at ({w['x']:.2f}, {w['y']:.2f})")
            elif op == "shift":
                w = rng.choice(live)
                d = rng.choice([-0.25, -0.2, -0.15, -0.1, 0.1, 0.15, 0.2, 0.25])
                axis = "x" if rng.random() < 0.5 else "y"
                w[axis] += d
                w["moved"] = True
                notes.append(f"moved wall by {d:+.2f} m in {axis}")
            else:
                length = rng.choice([0.3, 0.4, 0.5, 0.6, 0.8])
                vertical = rng.random() < 0.5
                x = round(rng.uniform(-1.85, 1.85) / 0.05) * 0.05
                y = round(rng.uniform(-0.85, 0.85) / 0.05) * 0.05
                walls.append({"new": True, "x": x, "y": y,
                              "ang": 0.0 if vertical else math.pi / 2,
                              "sx": 0.01, "sy": length, "sz": 0.1,
                              "name": f"wall({100 + len(walls)})"})
                notes.append(f"added {'vertical' if vertical else 'horizontal'} wall, "
                             f"length {length} m, centre ({x:.2f}, {y:.2f})")
        live = [w for w in walls if not w.get("removed")]
        if not all(placement_ok(w) for w in live if w.get("moved") or w.get("new")):
            continue
        if not solvable(walls):
            continue
        out = text
        for w in sorted((w for w in walls if "span" in w), key=lambda w: -w["span"][0]):
            a, b = w["span"]
            if w.get("removed"):
                out = out[:a] + out[b:]
            elif w.get("moved"):
                blk = re.sub(r"translation\s+\S+\s+\S+\s+(\S+)",
                             lambda m: f"translation {w['x']:.4f} {w['y']:.4f} {m.group(1)}",
                             out[a:b], count=1)
                out = out[:a] + blk + out[b:]
        for w in walls:
            if w.get("new"):
                out += wall_block(w)
        return out, notes
    raise RuntimeError(f"no solvable mutation found for seed {seed}")


if __name__ == "__main__":
    new_text, notes = mutate_world(open(sys.argv[1]).read(), int(sys.argv[2]))
    print("\n".join(notes))
