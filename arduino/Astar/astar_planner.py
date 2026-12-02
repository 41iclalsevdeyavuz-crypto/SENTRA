# EEE309 SENTRA - A* path planning on an occupancy grid (simulation)
# Run: py -m pip install numpy matplotlib   then   py astar_planner.py
import heapq, math, time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

CELL = 0.05            # 5 cm grid cells
ROBOT_RADIUS = 0.10    # 10 cm robot radius -> obstacles are inflated by this

def make_test_course(w=4.0, h=3.0, seed=3):
    """Simulated 4 m x 3 m disaster test course: walls, debris blocks, a collapsed corridor."""
    nx, ny = int(w / CELL), int(h / CELL)
    g = np.zeros((ny, nx), dtype=np.uint8)            # 0 free, 1 blocked
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 1       # outer walls
    g[:int(1.9 / CELL), int(1.3 / CELL):int(1.4 / CELL)] = 1   # wall 1 (gap at top)
    g[int(1.1 / CELL):, int(2.6 / CELL):int(2.7 / CELL)] = 1   # wall 2 (gap at bottom)
    rng = np.random.default_rng(seed)
    for _ in range(14):                                # random debris blocks
        cx, cy = rng.uniform(0.3, w - 0.3), rng.uniform(0.3, h - 0.3)
        sx, sy = rng.uniform(0.08, 0.25, 2)
        g[int((cy - sy) / CELL):int((cy + sy) / CELL), int((cx - sx) / CELL):int((cx + sx) / CELL)] = 1
    return g

def inflate(grid, radius):
    """Grow obstacles by the robot radius so the robot can be treated as a point."""
    r = int(np.ceil(radius / CELL))
    out = grid.copy()
    for y, x in zip(*np.nonzero(grid)):
        out[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1] = 1
    return out

MOVES = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
         (1, 1, 2 ** .5), (1, -1, 2 ** .5), (-1, 1, 2 ** .5), (-1, -1, 2 ** .5)]

def plan(grid, start, goal, use_heuristic=True):
    """A* (or Dijkstra if use_heuristic=False) on an 8-connected grid. Returns path, expanded count."""
    h = (lambda p: math.hypot(p[0] - goal[0], p[1] - goal[1])) if use_heuristic else (lambda p: 0)
    openq = [(h(start), 0.0, start)]
    came, cost, closed = {}, {start: 0.0}, set()
    while openq:
        _, g, cur = heapq.heappop(openq)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]; path.append(cur)
            return path[::-1], len(closed)
        for dy, dx, c in MOVES:
            nxt = (cur[0] + dy, cur[1] + dx)
            if not (0 <= nxt[0] < grid.shape[0] and 0 <= nxt[1] < grid.shape[1]) or grid[nxt]:
                continue
            if dy and dx and (grid[cur[0] + dy, cur[1]] or grid[cur[0], cur[1] + dx]):
                continue                                # no corner cutting
            ng = g + c
            if ng < cost.get(nxt, 1e18):
                cost[nxt], came[nxt] = ng, cur
                heapq.heappush(openq, (ng + h(nxt), ng, nxt))
    return None, len(closed)

if __name__ == "__main__":
    grid = make_test_course()
    safe = inflate(grid, ROBOT_RADIUS)
    start, goal = (int(0.3 / CELL), int(0.3 / CELL)), (int(2.7 / CELL), int(3.7 / CELL))
    safe[start] = safe[goal] = 0

    rows = []
    for name, heur in [("A*", True), ("Dijkstra", False)]:
        t0 = time.perf_counter()
        path, expanded = plan(safe, start, goal, heur)
        ms = (time.perf_counter() - t0) * 1000
        length = sum(np.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(path, path[1:])) * CELL
        rows.append((name, length, expanded, ms, path))
        print(f"{name:8s}: path {length:.2f} m, {len(path)} cells, expanded {expanded} cells, {ms:.1f} ms")

    # Figure: map + inflated area + A* path
    show = grid.astype(int)
    show[(safe == 1) & (grid == 0)] = 2
    cmap = ListedColormap(["#f4f6f8", "#2b3440", "#b9c6d3"])
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.imshow(show, cmap=cmap, origin="lower", extent=[0, grid.shape[1] * CELL, 0, grid.shape[0] * CELL])
    p = np.array(rows[0][4]) * CELL + CELL / 2
    ax.plot(p[:, 1], p[:, 0], color="#d9480f", lw=2.5, label=f"A* path ({rows[0][1]:.2f} m)")
    ax.plot(start[1] * CELL, start[0] * CELL, "o", color="#2f9e44", ms=10, label="Start")
    ax.plot(goal[1] * CELL, goal[0] * CELL, "*", color="#1971c2", ms=16, label="Goal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title("A* route on simulated 4 m × 3 m test course (5 cm cells)")
    ax.legend(loc="upper left", fontsize=9)
    fig.tight_layout(); fig.savefig("fig_astar_path.png", dpi=200)
