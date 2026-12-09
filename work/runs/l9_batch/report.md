# Lab 9 grading report: Dijkstra path planning + line following

Each controller is run on the same routes in Webots (e-puck, RaFLite track). Ground truth comes from the supervisor (true robot pose), the planned path from the controller's own `Shortest Path:` print.

## Grades

| Controller | Routes passed | Grade /100 | Challenge 1: replanning /100 | Challenge 2: NumPy-free |
|---|---|---|---|---|
| reference | 4/4 | 100.0 | 100.0 | yes |
| early_stop | 1/4 | 55.0 | 73.3 | yes |
| no_costs | 3/4 | 95.0 | 90.0 | yes |
| no_replan | 4/4 | 100.0 | 20.0 | yes |
| no_stop | 2/4 | 65.0 | 70.0 | yes |
| no_turns | 1/4 | 55.0 | 53.3 | yes |
| replan_same | 4/4 | 100.0 | 40.0 | yes |
| too_fast | 2/4 | 75.0 | 90.0 | yes |
| uses_numpy | 4/4 | 100.0 | 100.0 | NO |

Grade = 10 path valid + 20 path optimal + 40 reached goal + 30 on line (each criterion scaled by the share of routes that satisfy it). Success on a route = valid optimal path, robot ends within 7.5 cm of the goal cell, and stays on the planned line for >= 90% of the run. The grade covers the routes without obstacle only.

Challenge 1 (replanning): a 3 x 3 x 6 cm block sits on the planned route. Points: 20 prints a `Replanned Path:`, 30 that path is the cheapest from the cell it replans from, 30 reaches the goal, 20 never touches the cube (robot centre stays >= 5 cm from it). Challenge 2 (MicroPython): checked statically, the controller must import nothing MicroPython lacks (NumPy above all).

## reference

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | pass | 0.0082 | 100% | 15.1 | 15.1 |  |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |
| 8,16,N -> 6,8 (obstacle 6,12) | pass | 0.002 | 100% | 26.8 | 26.8 |  |
| 2,16,W -> 2,8 (obstacle 2,12) | pass | 0.0028 | 100% | 25.1 | 25.1 |  |
| 4,16,W -> 4,8 (obstacle 4,12) | pass | 0.0092 | 100% | 23.8 | 23.8 |  |

**What to work on:** nothing, every route passed.

![reference route 0](plots/reference_0.png)
![reference route 1](plots/reference_1.png)
![reference route 2](plots/reference_2.png)
![reference route 3](plots/reference_3.png)
![reference route 4](plots/reference_4.png)
![reference route 5](plots/reference_5.png)
![reference route 6](plots/reference_6.png)

## early_stop

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | FAIL | 0.1488 | 33% | 13.6 | 16.0 | did not stop at the goal; left the planned line |
| 4,0,S -> 4,8 | FAIL | 0.1042 | 100% | 11.9 | 15.1 | did not stop at the goal |
| 0,0,S -> 12,16 | FAIL | 1.2311 | 11% | 61.3 | 31.9 | did not stop at the goal; left the planned line |
| 8,16,N -> 6,8 (obstacle 6,12) | FAIL | 0.4948 | 100% | 1.9 | 26.8 | did not stop at the goal; no valid replanned route around the obstacle |
| 2,16,W -> 2,8 (obstacle 2,12) | pass | 0.0028 | 100% | 25.1 | 25.1 |  |
| 4,16,W -> 4,8 (obstacle 4,12) | pass | 0.0092 | 100% | 23.8 | 23.8 |  |

**What to work on:** 
- The robot did not finish on the goal cell. Check how junctions are counted, when the robot stops, the turn angles, and the speed (driving too fast overshoots junctions).
- The robot left the planned line. Check the line-following steering and that every turn ends with the robot centred on the new line.
- After meeting the obstacle the code did not print a valid `Replanned Path:`. Mark the blocked cell as not free, go back to the last junction and run Dijkstra again from there.

![early_stop route 0](plots/early_stop_0.png)
![early_stop route 1](plots/early_stop_1.png)
![early_stop route 2](plots/early_stop_2.png)
![early_stop route 3](plots/early_stop_3.png)
![early_stop route 4](plots/early_stop_4.png)
![early_stop route 5](plots/early_stop_5.png)
![early_stop route 6](plots/early_stop_6.png)

## no_costs

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | FAIL | 0.0076 | 100% | 16.5 | 15.1 | path is not the cheapest |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |
| 8,16,N -> 6,8 (obstacle 6,12) | pass | 0.002 | 100% | 26.8 | 26.8 |  |
| 2,16,W -> 2,8 (obstacle 2,12) | pass | 0.0028 | 100% | 25.1 | 25.1 |  |
| 4,16,W -> 4,8 (obstacle 4,12) | pass | 0.0072 | 100% | 25.1 | 23.8 |  |

**What to work on:** 
- The path is valid but not the cheapest. A move costs what the cell being entered costs (the cost-2 cells are the crossings), so Dijkstra must add costs[cell] and not 1 per step.

![no_costs route 0](plots/no_costs_0.png)
![no_costs route 1](plots/no_costs_1.png)
![no_costs route 2](plots/no_costs_2.png)
![no_costs route 3](plots/no_costs_3.png)
![no_costs route 4](plots/no_costs_4.png)
![no_costs route 5](plots/no_costs_5.png)
![no_costs route 6](plots/no_costs_6.png)

## no_replan

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | pass | 0.0082 | 100% | 15.1 | 15.1 |  |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |
| 8,16,N -> 6,8 (obstacle 6,12) | FAIL | 0.3442 | 100% | 6.0 | 26.8 | did not stop at the goal; no valid replanned route around the obstacle |
| 2,16,W -> 2,8 (obstacle 2,12) | FAIL | 0.3442 | 100% | 2.7 | 25.1 | did not stop at the goal; no valid replanned route around the obstacle |
| 4,16,W -> 4,8 (obstacle 4,12) | FAIL | 0.3442 | 100% | 2.7 | 23.8 | did not stop at the goal; no valid replanned route around the obstacle |

**What to work on:** 
- The robot did not finish on the goal cell. Check how junctions are counted, when the robot stops, the turn angles, and the speed (driving too fast overshoots junctions).
- After meeting the obstacle the code did not print a valid `Replanned Path:`. Mark the blocked cell as not free, go back to the last junction and run Dijkstra again from there.

![no_replan route 0](plots/no_replan_0.png)
![no_replan route 1](plots/no_replan_1.png)
![no_replan route 2](plots/no_replan_2.png)
![no_replan route 3](plots/no_replan_3.png)
![no_replan route 4](plots/no_replan_4.png)
![no_replan route 5](plots/no_replan_5.png)
![no_replan route 6](plots/no_replan_6.png)

## no_stop

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | FAIL | 0.2772 | 36% | 119.9 | 16.0 | did not stop at the goal; left the planned line; ran out of time |
| 4,0,S -> 4,8 | FAIL | 0.4561 | 17% | 119.9 | 15.1 | did not stop at the goal; left the planned line; ran out of time |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |
| 8,16,N -> 6,8 (obstacle 6,12) | FAIL | 0.4368 | 30% | 119.9 | 26.8 | did not stop at the goal; left the planned line; ran out of time |
| 2,16,W -> 2,8 (obstacle 2,12) | FAIL | 0.3442 | 47% | 76.2 | 25.1 | did not stop at the goal; left the planned line |
| 4,16,W -> 4,8 (obstacle 4,12) | FAIL | 0.4802 | 20% | 119.9 | 23.8 | did not stop at the goal; left the planned line; ran out of time |

**What to work on:** 
- The robot did not finish on the goal cell. Check how junctions are counted, when the robot stops, the turn angles, and the speed (driving too fast overshoots junctions).
- The robot left the planned line. Check the line-following steering and that every turn ends with the robot centred on the new line.
- The run ran out of time. Look for loops (for example replanning the same blocked route again) or a robot that never reaches a stop condition.

![no_stop route 0](plots/no_stop_0.png)
![no_stop route 1](plots/no_stop_1.png)
![no_stop route 2](plots/no_stop_2.png)
![no_stop route 3](plots/no_stop_3.png)
![no_stop route 4](plots/no_stop_4.png)
![no_stop route 5](plots/no_stop_5.png)
![no_stop route 6](plots/no_stop_6.png)

## no_turns

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | FAIL | 0.4105 | 100% | 8.4 | 16.0 | did not stop at the goal |
| 4,0,S -> 4,8 | FAIL | 0.3539 | 12% | 15.4 | 15.1 | did not stop at the goal; left the planned line |
| 0,0,S -> 12,16 | FAIL | 1.0002 | 50% | 119.9 | 31.9 | did not stop at the goal; left the planned line; ran out of time |
| 8,16,N -> 6,8 (obstacle 6,12) | FAIL | 0.5063 | 35% | 3.6 | 26.8 | did not stop at the goal; left the planned line; no valid replanned route around the obstacle |
| 2,16,W -> 2,8 (obstacle 2,12) | FAIL | 0.71 | 56% | 16.9 | 25.1 | did not stop at the goal; left the planned line |
| 4,16,W -> 4,8 (obstacle 4,12) | FAIL | 0.2452 | 33% | 23.4 | 23.8 | did not stop at the goal; left the planned line |

**What to work on:** 
- The robot did not finish on the goal cell. Check how junctions are counted, when the robot stops, the turn angles, and the speed (driving too fast overshoots junctions).
- The robot left the planned line. Check the line-following steering and that every turn ends with the robot centred on the new line.
- The run ran out of time. Look for loops (for example replanning the same blocked route again) or a robot that never reaches a stop condition.
- After meeting the obstacle the code did not print a valid `Replanned Path:`. Mark the blocked cell as not free, go back to the last junction and run Dijkstra again from there.

![no_turns route 0](plots/no_turns_0.png)
![no_turns route 1](plots/no_turns_1.png)
![no_turns route 2](plots/no_turns_2.png)
![no_turns route 3](plots/no_turns_3.png)
![no_turns route 4](plots/no_turns_4.png)
![no_turns route 5](plots/no_turns_5.png)
![no_turns route 6](plots/no_turns_6.png)

## replan_same

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | pass | 0.0082 | 100% | 15.1 | 15.1 |  |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |
| 8,16,N -> 6,8 (obstacle 6,12) | FAIL | 0.4801 | 100% | 119.9 | 26.8 | did not stop at the goal; no valid replanned route around the obstacle; ran out of time |
| 2,16,W -> 2,8 (obstacle 2,12) | FAIL | 0.3556 | 100% | 119.3 | 25.1 | did not stop at the goal; no valid replanned route around the obstacle; ran out of time |
| 4,16,W -> 4,8 (obstacle 4,12) | FAIL | 0.3641 | 100% | 119.9 | 23.8 | did not stop at the goal; no valid replanned route around the obstacle; ran out of time |

**What to work on:** 
- The robot did not finish on the goal cell. Check how junctions are counted, when the robot stops, the turn angles, and the speed (driving too fast overshoots junctions).
- After meeting the obstacle the code did not print a valid `Replanned Path:`. Mark the blocked cell as not free, go back to the last junction and run Dijkstra again from there.
- The run ran out of time. Look for loops (for example replanning the same blocked route again) or a robot that never reaches a stop condition.

![replan_same route 0](plots/replan_same_0.png)
![replan_same route 1](plots/replan_same_1.png)
![replan_same route 2](plots/replan_same_2.png)
![replan_same route 3](plots/replan_same_3.png)
![replan_same route 4](plots/replan_same_4.png)
![replan_same route 5](plots/replan_same_5.png)
![replan_same route 6](plots/replan_same_6.png)

## too_fast

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0702 | 100% | 1.9 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.0195 | 100% | 8.8 | 16.0 |  |
| 4,0,S -> 4,8 | FAIL | 0.3732 | 41% | 14.0 | 15.1 | did not stop at the goal; left the planned line |
| 0,0,S -> 12,16 | FAIL | 0.0704 | 45% | 27.8 | 31.9 | left the planned line |
| 8,16,N -> 6,8 (obstacle 6,12) | pass | 0.0165 | 100% | 18.4 | 26.8 |  |
| 2,16,W -> 2,8 (obstacle 2,12) | pass | 0.0209 | 100% | 16.0 | 25.1 |  |
| 4,16,W -> 4,8 (obstacle 4,12) | FAIL | 0.2966 | 57% | 19.2 | 23.8 | did not stop at the goal; left the planned line |

**What to work on:** 
- The robot did not finish on the goal cell. Check how junctions are counted, when the robot stops, the turn angles, and the speed (driving too fast overshoots junctions).
- The robot left the planned line. Check the line-following steering and that every turn ends with the robot centred on the new line.

![too_fast route 0](plots/too_fast_0.png)
![too_fast route 1](plots/too_fast_1.png)
![too_fast route 2](plots/too_fast_2.png)
![too_fast route 3](plots/too_fast_3.png)
![too_fast route 4](plots/too_fast_4.png)
![too_fast route 5](plots/too_fast_5.png)
![too_fast route 6](plots/too_fast_6.png)

## uses_numpy

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | pass | 0.0082 | 100% | 15.1 | 15.1 |  |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |
| 8,16,N -> 6,8 (obstacle 6,12) | pass | 0.002 | 100% | 26.8 | 26.8 |  |
| 2,16,W -> 2,8 (obstacle 2,12) | pass | 0.0028 | 100% | 25.1 | 25.1 |  |
| 4,16,W -> 4,8 (obstacle 4,12) | pass | 0.0092 | 100% | 23.8 | 23.8 |  |

**What to work on:** nothing, every route passed.

![uses_numpy route 0](plots/uses_numpy_0.png)
![uses_numpy route 1](plots/uses_numpy_1.png)
![uses_numpy route 2](plots/uses_numpy_2.png)
![uses_numpy route 3](plots/uses_numpy_3.png)
![uses_numpy route 4](plots/uses_numpy_4.png)
![uses_numpy route 5](plots/uses_numpy_5.png)
![uses_numpy route 6](plots/uses_numpy_6.png)
