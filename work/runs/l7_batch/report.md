# Lab 7 grading report: maze, tunnel and the lab's requirements

Every controller runs on the original maze (seed 0) and seeded mutations. Each run is scored out of 100: mission 50, pose printed 5, pose plausible 10, state printed 10, wall following 15, go to goal 10. The grade is the mean over runs.

## Grades

| Controller | Missions passed | Grade /100 |
|---|---|---|
| reference | 3/3 | 100.0 |
| no_goto | 3/3 | 90.0 |
| no_pose_print | 3/3 | 85.0 |
| no_scan | 0/3 | 50.0 |
| no_state_print | 3/3 | 80.0 |
| wrong_pose | 3/3 | 90.0 |

## reference

| Seed | Status | Goal time (s) | Score | Failed checks |
|---|---|---|---|---|
| 0 | success | 457.3 | 100 | - |
| 6 | success | 273.1 | 100 | - |
| 10 | success | 381.6 | 100 | - |

![reference seed 0](runs/reference_s0/path.png)
![reference seed 6](runs/reference_s6/path.png)
![reference seed 10](runs/reference_s10/path.png)

## no_goto: drives straight at the start instead of a go-to-goal PID

| Seed | Status | Goal time (s) | Score | Failed checks |
|---|---|---|---|---|
| 0 | success | 457.3 | 90 | go_to_goal |
| 6 | success | 273.1 | 90 | go_to_goal |
| 10 | success | 381.6 | 90 | go_to_goal |

![no_goto seed 0](runs/no_goto_s0/path.png)
![no_goto seed 6](runs/no_goto_s6/path.png)
![no_goto seed 10](runs/no_goto_s10/path.png)

## no_pose_print: does not print its pose

| Seed | Status | Goal time (s) | Score | Failed checks |
|---|---|---|---|---|
| 0 | success | 457.3 | 85 | pose_printed; pose_plausible |
| 6 | success | 273.1 | 85 | pose_printed; pose_plausible |
| 10 | success | 381.6 | 85 | pose_printed; pose_plausible |

![no_pose_print seed 0](runs/no_pose_print_s0/path.png)
![no_pose_print seed 6](runs/no_pose_print_s6/path.png)
![no_pose_print seed 10](runs/no_pose_print_s10/path.png)

## no_scan: never scans for the tunnel (the camera is only on in a few states)

| Seed | Status | Goal time (s) | Score | Failed checks |
|---|---|---|---|---|
| 0 | timeout | - | 50 | mission |
| 6 | no_progress | - | 50 | mission |
| 10 | timeout | - | 50 | mission |

![no_scan seed 0](runs/no_scan_s0/path.png)
![no_scan seed 6](runs/no_scan_s6/path.png)
![no_scan seed 10](runs/no_scan_s10/path.png)

## no_state_print: does not print the active state

| Seed | Status | Goal time (s) | Score | Failed checks |
|---|---|---|---|---|
| 0 | success | 457.3 | 80 | state_printed; go_to_goal |
| 6 | success | 273.1 | 80 | state_printed; go_to_goal |
| 10 | success | 381.6 | 80 | state_printed; go_to_goal |

![no_state_print seed 0](runs/no_state_print_s0/path.png)
![no_state_print seed 6](runs/no_state_print_s6/path.png)
![no_state_print seed 10](runs/no_state_print_s10/path.png)

## wrong_pose: prints a pose that never changes

| Seed | Status | Goal time (s) | Score | Failed checks |
|---|---|---|---|---|
| 0 | success | 457.3 | 90 | pose_plausible |
| 6 | success | 273.1 | 90 | pose_plausible |
| 10 | success | 381.6 | 90 | pose_plausible |

![wrong_pose seed 0](runs/wrong_pose_s0/path.png)
![wrong_pose seed 6](runs/wrong_pose_s6/path.png)
![wrong_pose seed 10](runs/wrong_pose_s10/path.png)