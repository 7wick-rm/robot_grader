"""Lab 9 ground truth (grader side): the grid map, Dijkstra, and where each grid cell is on the floor."""
import heapq
import numpy as np

# ---------------- the map (from the lab) ----------------
grid = np.array([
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
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0]])
costs = np.ones(grid.shape, dtype=int)
for r, c in [(3, 0), (3, 8), (3, 16), (9, 0), (9, 8), (9, 16)]:
    costs[r, c] = 2


# ---------------- Dijkstra (as in the lab notebook) ----------------
def dijkstra(grid, costs, start, goal):
    rows, cols = grid.shape
    visited, distances, parents = set(), {start: 0}, {start: None}
    queue = [(0, start)]
    while queue:
        dist, node = heapq.heappop(queue)
        if node in visited:
            continue
        visited.add(node)
        if node == goal:
            break
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nb = (node[0] + dr, node[1] + dc)
            if 0 <= nb[0] < rows and 0 <= nb[1] < cols and grid[nb] == 0:
                if nb not in distances or dist + costs[nb] < distances[nb]:
                    distances[nb] = dist + costs[nb]
                    parents[nb] = node
                    heapq.heappush(queue, (distances[nb], nb))
    path, node = [], goal
    while node is not None:
        if node not in parents:
            return []
        path.append(node)
        node = parents[node]
    return path[::-1]


# Grid cell -> position on the floor. The track image (1024 x 674 px) covers the 1.2 x 0.8 m floor, image top = +y.
# Only the even rows / columns are drawn lines; the odd ones lie in between. Pixel positions measured on RaFLite_track.png.
COL_PX = {0: 87, 2: 174.5, 4: 261.5, 6: 348.5, 8: 511.5, 10: 674, 12: 761, 14: 848, 16: 935.5}
ROW_PX = {0: 0, 2: 128, 4: 252, 6: 339.5, 8: 426, 10: 550, 12: 673}
HEADING_YAW = {'N': np.pi / 2, 'E': 0.0, 'S': -np.pi / 2, 'W': np.pi}      # N = up in the image = +y


def _interp(table, k):
    if k in table:
        return table[k]
    lo = max(a for a in table if a < k)
    hi = min(a for a in table if a > k)
    return table[lo] + (table[hi] - table[lo]) * (k - lo) / (hi - lo)


def cell_xy(cell):
    """World (x, y) in metres of the centre of a grid cell (row, col)."""
    return (_interp(COL_PX, cell[1]) / 1024 * 1.2 - 0.6, 0.4 - _interp(ROW_PX, cell[0]) / 674 * 0.8)


def path_cost(path):
    return sum(int(costs[c]) for c in path[1:])
