"""Flawed copies of the Lab 7 reference controller (each = a small source patch) to check that the grader catches them."""
import re
import sys
from pathlib import Path

G2G_BLOCK = re.compile(r"    if state == 'go_to_goal':.*?math\.cos\(e\)\)\n", re.S)

VARIANTS = {
    "no_scan":        "never scans for the tunnel (the camera is only on in a few states)",
    "no_pose_print":  "does not print its pose",
    "no_state_print": "does not print the active state",
    "wrong_pose":     "prints a pose that never changes",
    "no_goto":        "drives straight at the start instead of a go-to-goal PID",
}


def patch(name, text):
    def sub(a, b):
        assert a in text, f"{name}: patch target not found: {a[:50]}"
        return text.replace(a, b)
    if name == "no_scan":
        return sub("SCAN_PERIOD, SCAN_MAX, W_SCAN = int(30 / dt), 600, 1.5", "SCAN_PERIOD, SCAN_MAX, W_SCAN = 10 ** 9, 600, 1.5")
    if name == "no_pose_print":
        return sub("pose: x={x:.3f} y={y:.3f} phi={phi:.3f} ", "")
    if name == "no_state_print":
        text = sub("print(f'state change: {state} -> {new}')", "pass")
        return text.replace("f'state: {state} t=", "f't=")
    if name == "wrong_pose":
        return sub("x={x:.3f} y={y:.3f} phi={phi:.3f}", "x={0.0:.3f} y={0.0:.3f} phi={0.0:.3f}")
    if name == "no_goto":
        assert G2G_BLOCK.search(text), "no_goto: go_to_goal block not found"
        text = G2G_BLOCK.sub("    if state == 'find_wall':\n        u_t, w_t = U_FIND, 0.0\n", text)
        return text.replace("'go_to_goal'", "'find_wall'")
    raise KeyError(name)


def write_all(src, outdir):
    text, outdir = Path(src).read_text(), Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    for name in VARIANTS:
        (outdir / f"{name}.py").write_text(patch(name, text))


if __name__ == "__main__":
    write_all(sys.argv[1], sys.argv[2])
