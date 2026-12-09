"""Flawed copies of the reference controller (each = one small source patch), to check that the grader catches them."""
import sys
from pathlib import Path

VARIANTS = {
    "no_costs":   ("Dijkstra ignores the cell costs",
                   [("dist + costs[nb[0]][nb[1]] < distances[nb]", "dist + 1 < distances[nb]"),
                    ("distances[nb] = dist + costs[nb[0]][nb[1]]", "distances[nb] = dist + 1")]),
    "no_turns":   ("never turns at junctions",
                   [("events.append((turn_between(h_in, h_out), bool(bar_l), bool(bar_r)))",
                     "events.append(('straight', bool(bar_l), bool(bar_r)))")]),
    "too_fast":   ("drives too fast to follow the line",
                   [("U_FOLLOW, W_STEER, W_TURN = 0.06, 1.0, 1.5", "U_FOLLOW, W_STEER, W_TURN = 0.20, 1.0, 1.5")]),
    "no_stop":    ("never stops at the goal junction",
                   [("if turn == 'stop':\n                state = 'done'", "if turn == 'stop':\n                state = 'follow'; events.append(('end', False, False))")]),
    "early_stop": ("counts one junction too few and stops early",
                   [("first_turn, events, cells = plan_events(path, START_HEADING)",
                     "first_turn, events, cells = plan_events(path, START_HEADING)\nif len(events) > 1:\n    events.pop(0); cells.pop(0)")]),
    "no_replan":  ("ignores obstacles and drives into them (Challenge 1)",
                   [("front > FRONT_STOP and not seen:", "False:")]),
    "replan_same": ("replans but does not mark the obstacle, so it plans the same blocked route again (Challenge 1)",
                   [("        plan_grid[cell[0]][cell[1]] = 1\n", "        pass\n")]),
    "uses_numpy": ("imports NumPy, which MicroPython does not have (Challenge 2)",
                   [("import math\nfrom controller import Robot", "import math\nimport numpy as np\nfrom controller import Robot")]),
}


def write_all(src, outdir):
    text, outdir = Path(src).read_text(), Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    for name, (_, patches) in VARIANTS.items():
        t = text
        for old, new in patches:
            assert old in t, f"{name}: patch target not found: {old[:40]}"
            t = t.replace(old, new)
        (outdir / f"{name}.py").write_text(t)


if __name__ == "__main__":
    write_all(sys.argv[1], sys.argv[2])
