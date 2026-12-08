# Lab 9 grading report: Dijkstra path planning + line following

Each controller is run on the same routes in Webots (e-puck, RaFLite track). Ground truth comes from the supervisor (true robot pose), the planned path from the controller's own `Shortest Path:` print.

## Grades

| Controller | Routes passed | Grade /100 |
|---|---|---|
| reference | 4/4 | 100.0 |
| early_stop | 1/4 | 55.0 |
| no_costs | 3/4 | 95.0 |
| no_stop | 2/4 | 65.0 |
| no_turns | 1/4 | 55.0 |
| too_fast | 2/4 | 65.0 |

Grade = 10 path valid + 20 path optimal + 40 reached goal + 30 on line (each criterion scaled by the share of routes that satisfy it). Success on a route = valid optimal path, robot ends within 7.5 cm of the goal cell, and stays on the planned line for >= 90% of the run.

## reference

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | pass | 0.0082 | 100% | 15.1 | 15.1 |  |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |

![reference route 0](plots/reference_0.png)
![reference route 1](plots/reference_1.png)
![reference route 2](plots/reference_2.png)
![reference route 3](plots/reference_3.png)

## early_stop

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | FAIL | 0.1488 | 33% | 13.6 | 16.0 | did not stop at the goal; left the planned line |
| 4,0,S -> 4,8 | FAIL | 0.1042 | 100% | 11.9 | 15.1 | did not stop at the goal |
| 0,0,S -> 12,16 | FAIL | 0.3095 | 8% | 26.4 | 31.9 | did not stop at the goal; left the planned line |

![early_stop route 0](plots/early_stop_0.png)
![early_stop route 1](plots/early_stop_1.png)
![early_stop route 2](plots/early_stop_2.png)
![early_stop route 3](plots/early_stop_3.png)

## no_costs

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.005 | 100% | 16.0 | 16.0 |  |
| 4,0,S -> 4,8 | FAIL | 0.0076 | 100% | 16.5 | 15.1 | path is not the cheapest |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |

![no_costs route 0](plots/no_costs_0.png)
![no_costs route 1](plots/no_costs_1.png)
![no_costs route 2](plots/no_costs_2.png)
![no_costs route 3](plots/no_costs_3.png)

## no_stop

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | FAIL | 0.2772 | 36% | 119.9 | 16.0 | did not stop at the goal; left the planned line; ran out of time |
| 4,0,S -> 4,8 | FAIL | 0.4561 | 17% | 119.9 | 15.1 | did not stop at the goal; left the planned line; ran out of time |
| 0,0,S -> 12,16 | pass | 0.0689 | 100% | 31.9 | 31.9 |  |

![no_stop route 0](plots/no_stop_0.png)
![no_stop route 1](plots/no_stop_1.png)
![no_stop route 2](plots/no_stop_2.png)
![no_stop route 3](plots/no_stop_3.png)

## no_turns

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0666 | 100% | 4.0 | 4.0 |  |
| 8,16,N -> 2,8 | FAIL | 0.4105 | 100% | 8.4 | 16.0 | did not stop at the goal |
| 4,0,S -> 4,8 | FAIL | 0.3539 | 12% | 15.4 | 15.1 | did not stop at the goal; left the planned line |
| 0,0,S -> 12,16 | FAIL | 1.0002 | 50% | 119.9 | 31.9 | did not stop at the goal; left the planned line; ran out of time |

![no_turns route 0](plots/no_turns_0.png)
![no_turns route 1](plots/no_turns_1.png)
![no_turns route 2](plots/no_turns_2.png)
![no_turns route 3](plots/no_turns_3.png)

## too_fast

| Route | Result | Final error (m) | On line | Drive time (s) | Reference (s) | Problem |
|---|---|---|---|---|---|---|
| 8,16,N -> 12,16 | pass | 0.0702 | 100% | 1.9 | 4.0 |  |
| 8,16,N -> 2,8 | pass | 0.0195 | 100% | 8.8 | 16.0 |  |
| 4,0,S -> 4,8 | FAIL | 0.3732 | 41% | 14.0 | 15.1 | did not stop at the goal; left the planned line |
| 0,0,S -> 12,16 | FAIL | 1.1588 | 48% | 5.6 | 31.9 | did not stop at the goal; left the planned line |

![too_fast route 0](plots/too_fast_0.png)
![too_fast route 1](plots/too_fast_1.png)
![too_fast route 2](plots/too_fast_2.png)
![too_fast route 3](plots/too_fast_3.png)
