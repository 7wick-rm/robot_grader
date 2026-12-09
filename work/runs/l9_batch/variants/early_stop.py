"""Lab 9 reference controller: plan a path with Dijkstra on the grid map, then drive it with a line follower
that counts junctions and turns 90 degrees at the ones where the plan says so."""
import math
from controller import Robot      # no NumPy / heapq: plain lists only, so the same code runs in MicroPython

# ---------------- the map (from the lab) ----------------
grid = [
    [0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0]]
ROWS, COLS = len(grid), len(grid[0])
costs = [[1] * COLS for _ in range(ROWS)]
for r, c in [(3, 0), (3, 8), (3, 16), (9, 0), (9, 8), (9, 16)]:
    costs[r][c] = 2

START, START_HEADING, GOAL = (8, 16), 'N', (12, 16)    # where the robot is, which way it faces in the map, where to go

# ---------------- Dijkstra (as in the lab notebook) ----------------
def dijkstra(grid, costs, start, goal):
    visited, distances, parents = set(), {start: 0}, {start: None}
    queue = [(0, start)]
    while queue:
        dist, node = min(queue)                                  # the cheapest open cell (the grid is small, so a scan is enough)
        queue.remove((dist, node))
        if node in visited:
            continue
        visited.add(node)
        if node == goal:
            break
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nb = (node[0] + dr, node[1] + dc)
            if 0 <= nb[0] < ROWS and 0 <= nb[1] < COLS and grid[nb[0]][nb[1]] == 0:
                if nb not in distances or dist + costs[nb[0]][nb[1]] < distances[nb]:
                    distances[nb] = dist + costs[nb[0]][nb[1]]
                    parents[nb] = node
                    queue.append((distances[nb], nb))
    path, node = [], goal
    while node is not None:
        if node not in parents:
            return []
        path.append(node)
        node = parents[node]
    return path[::-1]

# ---------------- path -> what to do at each junction ----------------
HEADINGS = 'NESW'
STEP = {'N': (-1, 0), 'E': (0, 1), 'S': (1, 0), 'W': (0, -1)}

def free(cell):
    return 0 <= cell[0] < ROWS and 0 <= cell[1] < COLS and grid[cell[0]][cell[1]] == 0

def turn_between(h_from, h_to):
    return ['straight', 'right', 'around', 'left'][(HEADINGS.index(h_to) - HEADINGS.index(h_from)) % 4]

def plan_events(path, heading):
    """Returns (first_turn, events). first_turn: turn to make on the spot before driving. events: one entry
    (turn, bar_left, bar_right) per junction on the way (a junction = a side line or a turn), the last one is 'stop'
    (or 'end' when the goal is the end of a line). cells[k] = index in `path` of the cell where events[k] happens."""
    heads = [next(h for h, s in STEP.items() if s == (b[0] - a[0], b[1] - a[1])) for a, b in zip(path, path[1:])]
    first_turn = turn_between(heading, heads[0]) if heads else 'straight'
    events, cells = [], []
    for i in range(1, len(path)):
        h_in, cell = heads[i - 1], path[i]
        h_out = heads[i] if i < len(heads) else None
        left = HEADINGS[(HEADINGS.index(h_in) - 1) % 4]
        right = HEADINGS[(HEADINGS.index(h_in) + 1) % 4]
        bar_l = free((cell[0] + STEP[left][0], cell[1] + STEP[left][1]))
        bar_r = free((cell[0] + STEP[right][0], cell[1] + STEP[right][1]))
        if h_out is None:
            ahead = free((cell[0] + STEP[h_in][0], cell[1] + STEP[h_in][1]))
            events.append(('stop' if (bar_l or bar_r or ahead) else 'end', bool(bar_l), bool(bar_r)))
            cells.append(i)
        elif h_out != h_in or bar_l or bar_r:
            events.append((turn_between(h_in, h_out), bool(bar_l), bool(bar_r)))
            cells.append(i)
    return first_turn, events, cells

# ---------------- robot ----------------
MAX_SPEED, R, D = 6.28, 0.0205, 0.052
U_FOLLOW, W_STEER, W_TURN = 0.06, 1.0, 1.5      # m/s, rad/s
DARK_BELOW = 600            # ground sensor reading below this = black line (floor reads ~900)
BAR_MIN = 0.010          # m of travel a side sensor must stay on a bar (the bar is ~16 mm wide; line drift is shorter)
MIN_GAP = 0.04              # m: no new junction this soon after the last one
ADVANCE = 0.022             # m: from the end of the bar (seen by the sensors, 3 cm ahead of the wheels) to the junction centre
FRONT_STOP = 110            # front proximity reading = wall at the end of a line, or an obstacle on it

robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0
ps = [robot.getDevice(f'ps{i}') for i in (0, 7)]
gs = [robot.getDevice(f'gs{i}') for i in range(3)]          # gs0 = left, gs1 = centre, gs2 = right
encoder = [robot.getDevice('left wheel sensor'), robot.getDevice('right wheel sensor')]
for d in ps + gs + encoder:
    d.enable(timestep)
motors = [robot.getDevice('left wheel motor'), robot.getDevice('right wheel motor')]
for m in motors:
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

path = dijkstra(grid, costs, START, GOAL)
print('Shortest Path:', path)
first_turn, events, cells = plan_events(path, START_HEADING)
if len(events) > 1:
    events.pop(0); cells.pop(0)
print('first turn:', first_turn, '| junctions:', events)
plan_grid, last, seen = [row[:] for row in grid], 0, False           # plan_grid: the map as the robot learns it (obstacles marked); last: path index of the last junction passed

state = 'turn' if first_turn != 'straight' else 'follow'
turn, turn_angle, turned = first_turn, 0.0, 0.0
since, advanced, bar_dist, side = 0.0, 0.0, [0.0, 0.0], 1
old_enc = None
step = 0

while robot.step(timestep) != -1:
    # ---- see ----
    enc = [e.getValue() for e in encoder]
    old_enc = old_enc or enc
    dl, dr = enc[0] - old_enc[0], enc[1] - old_enc[1]
    old_enc = enc
    ds, dth = R * (dl + dr) / 2, R * (dr - dl) / D            # distance and heading change this step
    dark = [g.getValue() < DARK_BELOW for g in gs]
    front = max(p.getValue() for p in ps)
    since += abs(ds)

    # ---- think ----
    u = w = 0.0
    if state == 'follow' and events and events[0][0] != 'end' and front > FRONT_STOP and not seen:
        # obstacle on the line before the next junction: block that cell, turn back to the last junction, replan from there
        cell = path[last + 1] if last + 1 < cells[0] else path[cells[0]]
        plan_grid[cell[0]][cell[1]] = 1
        new = dijkstra(plan_grid, costs, path[last], GOAL)
        print(f'obstacle at {cell}, t={robot.getTime():.2f}')
        if not new:
            print('no route to the goal')
            state = 'done'
        else:
            print('Replanned Path:', new)
            path = [cell] + new                                          # the robot is virtually on `cell`, facing back towards the last junction
            back = next(h for h, s in STEP.items() if s == (new[0][0] - cell[0], new[0][1] - cell[1]))
            _, events, cells = plan_events(path, back)
            last, state, turn, turned, seen = 0, 'turn', 'around', 0.0, True     # seen: ignore the obstacle behind us until it is out of sight
            since, bar_dist = 0.0, [0.0, 0.0]
    elif state == 'follow':
        seen = seen and front > FRONT_STOP
        if not events:
            state = 'done'
        else:
            kind, bar_l, bar_r = events[0]
            if kind == 'end':                                            # goal = end of a line: drive until the wall
                passed = front > FRONT_STOP
            else:                                                        # a bar = a side sensor and the centre on black for BAR_MIN of travel
                on_l, on_r = dark[0] and dark[1], dark[2] and dark[1]
                if since >= MIN_GAP:
                    bar_dist[0] += abs(ds) * on_l
                    bar_dist[1] += abs(ds) * on_r
                passed = not (on_l or on_r) and max(bar_dist) > 0        # the bar has just ended
                if passed and not ((bar_dist[0] >= BAR_MIN or not bar_l) and (bar_dist[1] >= BAR_MIN or not bar_r)):
                    passed = False                                       # a wiggle: the bars we expect were not both seen
                if not (on_l or on_r):
                    bar_dist = [0.0, 0.0]
            if passed:
                events.pop(0)
                last = cells.pop(0)
                print(f'junction: {kind} at t={robot.getTime():.2f}')
                since, advanced = 0.0, 0.0
                if kind == 'end':
                    state = 'done'
                elif kind != 'straight':
                    state, turn = 'advance', kind
            u = U_FOLLOW
            if dark[0] != dark[2]:                                       # one side sensor on the line: steer towards it
                side = 1 if dark[0] else -1
                w = W_STEER * side
            elif not any(dark):                                          # lost the line: turn back to where it was
                w, u = 0.8 * side, 0.02
    elif state == 'advance':                                             # roll forward until the wheels are over the junction
        u, advanced = U_FOLLOW, advanced + abs(ds)
        if advanced >= ADVANCE:
            if turn == 'stop':
                state = 'done'
            else:
                state, turned = 'turn', 0.0
    elif state == 'turn':
        want = {'left': math.pi / 2, 'right': -math.pi / 2, 'around': math.pi}[turn]
        turned += dth
        w = math.copysign(W_TURN, want)
        done_angle = abs(turned) >= 0.8 * abs(want)                      # then stop once the centre sensor is on the line and the sensor it reached first has passed it
        if (done_angle and dark[1] and not dark[0 if want > 0 else 2]) or abs(turned) >= 1.3 * abs(want):
            state, since, bar_dist = 'follow', 0.0, [0.0, 0.0]
            u = w = 0.0
    if state == 'done':
        u = w = 0.0
        if step % 50 == 0:
            print('goal reached at t=%.2f' % robot.getTime())

    # ---- act ----
    motors[0].setVelocity(max(-MAX_SPEED, min(MAX_SPEED, (u - w * D / 2) / R)))
    motors[1].setVelocity(max(-MAX_SPEED, min(MAX_SPEED, (u + w * D / 2) / R)))
    step += 1
