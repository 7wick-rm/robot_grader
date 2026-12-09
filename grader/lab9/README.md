# Lab 9 grader (Dijkstra path planning + line following)

Layout
- `reference/lab9/lab9_reference.py` reference controller (plans with Dijkstra, then follows lines counting junctions).
- `grader/webots_runner.py` shared Webots launcher (xvfb / real display / GUI, wall-clock kill). Used by Lab 7 and Lab 9.
- `grader/lab9/lab9_map.py` ground truth: grid, costs, Dijkstra, grid cell -> floor position.
- `grader/lab9/supervisor/lab9_supervisor.py` logs the true pose, ends the run when the robot rests.
- `grader/lab9/check.py` judges a run: printed path valid / optimal, final position, share of time on the planned line.
- `grader/lab9/run_lab9.py` one run; `run_batch.py` several controllers x routes -> report.csv, grades.csv, report.md; `variants.py` flawed copies.

Run
    export GRADER_REAL_DISPLAY=1
    python3 grader/lab9/run_lab9.py --world work/lab9_world --controller reference/lab9/lab9_reference.py --out work/runs/l9 --start 8,16,N --goal 12,16
    python3 grader/lab9/run_batch.py --world work/lab9_world --out work/runs/l9_batch --variants [student.py ...]

Challenges (optional, `--challenge`): Challenge 1 puts a 3 x 3 x 6 cm block on the planned route (`run_lab9.py --obstacle ROW,COL`); the controller must
turn back, print `Replanned Path: [(r, c), ...]` (from the junction it replans from to the goal), avoid the cube and reach the goal. Challenge 2
(Dijkstra in MicroPython) is checked statically: no NumPy / unsupported imports. The reference keeps the map in plain lists for that reason.
Obstacles must sit >= 11 cm from the nearest junction: the e-puck only sees ~3 cm ahead, so it needs room to stop and turn.

A student controller must print `Shortest Path: [(r, c), ...]` (grid cells, start first). Start cell / heading come from the
world (the grader places the robot); the goal is whatever the controller plans to.

Open questions for the mentor (grading weights, print format, Brightspace CSV) are tracked in the project notes.
