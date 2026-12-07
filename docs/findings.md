# Findings so far (Lab 7 reference solution)

## Setup
- Ubuntu 22.04, Webots R2025a. Headless run:
  `xvfb-run -a webots --mode=fast --no-rendering --batch --stdout --stderr world.wbt`
- The lab worlds are R2023a and fetch PROTO files from the web (internet needed on first run).
- Lab 7 world: arena 4 x 2 m, robot starts at (-1.5, 0) heading +x. Tunnel (half-pipe along x):
  x in [1.13, 1.63], |y| < 0.2.

## e-puck sensors (measured)
- Proximity (ps0-ps7): about 67 (+-5) in open space; only responds within ~3 cm.
  Gap to wall -> reading: 2.9 cm ~100, 2.1 ~128, 1.4 ~181, 0.6 ~346, contact ~1100.
- Gyro: z axis is yaw, counter-clockwise positive, 0 at rest, ~8192 raw units per rad/s.
- Camera: 52 x 39 px, FOV 0.84 rad, image bytes are BGRA. Tunnel looks bright red from outside
  (~225,37,41) and dark red inside (~67,23,25). "Red" test: r > 50 and g, b < 0.45 r
  (floor/walls have ratio >= 0.73).
- Compass: not available.

## Odometry
- Encoder-only odometry drifts: ~7% of distance travelled; heading error depends on turn rate.
  Gyro heading roughly halves the drift but still tens of cm after a few minutes.
  => The tunnel cannot be located from odometry; the reference uses the camera.
- Graders must not demand accurate pose output from students (check presence/plausibility only).

## Simulation behaviour
- Rendering the camera every step makes runs ~10x slower. Enable it only when used.
- Runs are repeatable for identical code, but any code change (even enabling a device)
  can change the trajectory.
- Left-wall following needs ~180 degree wraps around free wall tips; limiting curves to 90 degrees
  made the robot loop forever.

## Grader design notes
- Statuses: success, timeout, stuck, crashed, wall_timeout (supervisor saves results every 5 s).
- Success rule currently: robot centre reaches the middle band of the tunnel (x 1.33-1.43).
- TODO: no-progress (loop) detection; modified-maze testing; Lab 9.

## Questions for the mentor
1. What counts as "passing under the tunnel": entering, reaching the middle, or exiting the far end?
2. Can the pose/state print format be specified for students?
3. Expected function name/signature for Dijkstra in Lab 9?
4. A sample Brightspace download.

## Webots rendering stall under xvfb (Mesa llvmpipe)
Camera frames rendered by Mesa's CPU renderer (llvmpipe, used by xvfb-run) can stall for minutes on some robot
poses (observed: one frame took 426 s, another 52 s; a later run hung for hours). The stall is one llvmpipe thread
at 100% CPU, deterministic for a given trajectory, and not caused by the controller. softpipe cannot run Webots and
LP_NATIVE_VECTOR_WIDTH=128 did not help. Rendering on a real GPU (Intel iGPU) has no stall and is ~7x faster
(unmodified maze: 11 s wall instead of 75 s). run_one.py therefore has --real-display / GRADER_REAL_DISPLAY=1.
A grading server without a GPU needs the wall timeout (already in run_one.py) and should mark such runs "wall_timeout".
Also: a ramped wall-end arc (turn rate rising gradually) broke the tunnel docking (seeds 6, 10), so wall ends use a
short straight advance followed by a constant-rate arc.

## Known limitation (Lab 7 reference)
When the approach to the tunnel is slightly off-centre (e.g. seed 10) the robot touches the lip of the near mouth,
hugs the shell round to the other end and docks there. It still passes under the tunnel (382 s), just not from the
nearest side. Aiming the approach at the dark opening instead of the red mass was tried (step4e) and made other
mazes worse, so it was dropped.
