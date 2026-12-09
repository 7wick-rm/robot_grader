"""Plot a run: maze walls, tunnel, true path (supervisor), controller states."""
import json, math, re, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

run = Path(sys.argv[1])
world = (run / "project/worlds/e-puck_maze.wbt").read_text()
res = json.loads((run / "results.json").read_text())
log = (run / "webots_output.txt").read_text()
poses = res["poses"]

fig, ax = plt.subplots(figsize=(11, 6))
ax.add_patch(Rectangle((-2, -1), 4, 2, fill=False, ec="k", lw=2))   # arena 4 x 2
for blk in re.finditer(r"^Wall \{\n(.*?)^\}", world, re.M | re.S):
    b = blk.group(1)
    tx, ty, _ = map(float, re.search(r"translation\s+(\S+)\s+(\S+)\s+(\S+)", b).groups())
    ang = 0.0
    m = re.search(r"rotation\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)", b)
    if m:
        ang = float(m.group(3)) * float(m.group(4))
    sx, sy, _ = map(float, re.search(r"size\s+(\S+)\s+(\S+)\s+(\S+)", b).groups())
    c, s = math.cos(ang), math.sin(ang)
    pts = [(tx + c * dx - s * dy, ty + s * dx + c * dy)
           for dx, dy in [(-sx/2, -sy/2), (sx/2, -sy/2), (sx/2, sy/2), (-sx/2, sy/2)]]
    ax.add_patch(Polygon(pts, closed=True, fc="0.6", ec="0.3"))
ax.add_patch(Rectangle((1.13, -0.2), 0.5, 0.4, fc="red", alpha=0.35, ec="red"))  # tunnel

ax.plot([p[1] for p in poses], [p[2] for p in poses], "k-", lw=0.8, label="true path")
ax.plot(poses[0][1], poses[0][2], "go", ms=9, label="start")
ax.plot(poses[-1][1], poses[-1][2], "kx", ms=10, mew=2, label="end")

# controller prints one state line every 10 steps (assumes 32 ms time step)
colors = {"go_to_goal": "tab:blue", "find_wall": "tab:blue", "follow_wall": "tab:green",
          "turn_-90": "tab:orange", "curve_+90": "tab:purple",
          "scan": "tab:cyan", "approach_tunnel": "tab:red", "back_off": "k", "dock_adv": "tab:pink", "dock_turn1": "tab:pink", "dock_side": "tab:pink", "dock_turn2": "tab:pink", "dock_in": "tab:olive", "docked": "k", "unjam": "tab:brown"}
shown = set()
for k, m in enumerate(re.finditer(r"state: (\S+) (?:t=([\d.]+) )?pose:", log), 1):
    t = float(m.group(2)) if m.group(2) else k * 10 * 0.032
    p = min(poses, key=lambda q: abs(q[0] - t))
    st = m.group(1)
    ax.plot(p[1], p[2], "o", ms=3.5, color=colors.get(st, "k"),
            label=st if st not in shown else None)
    shown.add(st)

ax.set_aspect("equal"); ax.set_xlim(-2.1, 2.1); ax.set_ylim(-1.1, 1.1)
ax.set_title(f"{run.name}: {res['status']}"); ax.legend(loc="upper left", fontsize=8)
fig.savefig(run / "path.png", dpi=150, bbox_inches="tight")
print("saved", run / "path.png")
