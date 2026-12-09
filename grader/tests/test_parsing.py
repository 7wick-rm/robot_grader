"""Student-style output formats the graders must read correctly (run: python3 grader/tests/test_parsing.py).
A correct controller must never lose points just because it prints in a different style."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lab9"))   # lab9/check.py imports lab9_map
import importlib.util                 # noqa: E402  (both labs have a check.py, so load them by path)
G = Path(__file__).resolve().parents[1]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


c9, c7 = load("c9", G / "lab9/check.py"), load("c7", G / "lab7/check.py")

P = [(8, 16), (7, 16), (6, 16)]
LAB9_PATH = {
    "Shortest Path: [(8, 16), (7, 16), (6, 16)]": P,
    "Shortest path: [[8, 16], [7, 16], [6, 16]]": P,
    "shortest path = [(8, 16), (7, 16), (6, 16)]": P,
    "Path: [(np.int64(8), np.int64(16)), (np.int64(7), np.int64(16)), (np.int64(6), np.int64(16))]": P,
    "The shortest path is: [(8,16),(7,16),(6,16)]": P,
    "Optimal path -> [(8, 16), (7, 16), (6, 16)]  cost 2": P,
    "planned path: [(8, 16), (7, 16), (6, 16)]\nShortest Path: [(8, 16), (7, 16), (6, 16)]": P,
    "no path printed here": None,
}
LAB9_REPLAN = {
    "Replanned Path: [(6, 16), (5, 16)]": [(6, 16), (5, 16)],
    "replanning... new path: [[6, 16], [5, 16]]": [(6, 16), (5, 16)],
    "Shortest Path: [(8, 16), (6, 16)]": None,            # the first plan is not a replan
}
LAB7_POSE = {
    "state: follow_wall t=1.0 pose: x=0.100 y=-0.200 phi=1.0": (1.0, 0.1, -0.2),
    "Pose: (0.100, -0.200, 1.0)": (None, 0.1, -0.2),
    "pose = [0.1, -0.2, 1.0]": (None, 0.1, -0.2),
    "x: 0.1  y: -0.2  theta: 1.0": (None, 0.1, -0.2),
    "Robot position: 0.1, -0.2": (None, 0.1, -0.2),
}
LAB7_STATE = {"State: FOLLOW_WALL": ["FOLLOW_WALL"], "Current state = turn_left": ["turn_left"], "mode: SEARCH": ["SEARCH"],
              "FOLLOW_WALL -> TURN": ["FOLLOW_WALL", "TURN"], "nothing here": []}

bad = 0
def check(name, got, want):
    global bad
    if got != want:
        bad += 1
        print("FAIL", name, "got", got, "want", want)

for text, want in LAB9_PATH.items():
    check("path " + text[:40], c9.parse_path(text), want)
for text, want in LAB9_REPLAN.items():
    check("replan " + text[:40], c9.parse_replan(text), want)
for text, want in LAB7_POSE.items():
    p, _ = c7.parse_console(text)
    check("pose " + text[:40], p[0] if p else None, want)
for text, want in LAB7_STATE.items():
    check("state " + text[:40], c7.parse_console(text)[1], want)
print("all parsing cases pass" if not bad else f"{bad} failed")
sys.exit(bool(bad))
