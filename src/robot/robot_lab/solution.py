"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap, path_length)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1 = q[0]
    q2 = q[1]
    x = l1 * np.cos(q1) + l2 * np.cos(q1 + q2)
    y = l1 * np.sin(q1) + l2 * np.sin(q1 + q2)
    return np.array([x, y])
    raise NotImplementedError("TODO 1 chưa làm")
    # END TODO 1


#Hàm phụ tính sẵn động học ngược, trả về 1 list gồm 0 hoặc 1 hoặc 2 tuple, mỗi tuple có dạng: (q1, q2) là nghiệm của động học ngược
def arm_ik(l1: float, l2: float, x: float, y: float) -> list[tuple[float, float]]:
    '''
    Đầu vào: 
       l1, l2: độ dài hai khâu (m)
       x, y: tọa độ điểm đích (m)
    Đầu ra: danh sách các nghiệm (q1, q2) (rad), có 0, 1 hoặc 2 nghiệm
    '''
    if l1 <= 0 or l2 <= 0:
        raise ValueError("Link lengths must be positive.")

    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    tolerance = 1e-12
    if cos_q2 < -1 - tolerance or cos_q2 > 1 + tolerance:
        return []

    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2_magnitude = math.acos(cos_q2)

    if q2_magnitude == 0 or q2_magnitude == np.pi:
        if x == 0 and y == 0 and l1 == l2:
            return [(0.0, np.pi)]
        q1 = math.atan2(y, x) - math.atan2(
            l2 * math.sin(q2_magnitude),
            l1 + l2 * math.cos(q2_magnitude),
        )
        return [(q1, q2_magnitude)]

    solutions = []
    for q2 in (q2_magnitude, -q2_magnitude):
        q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
        solutions.append((wrap(q1), wrap(q2)))
    return solutions



def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    solutions = arm_ik(l1, l2, x, y)
    if len(solutions) == 0:
        return None
    elif len(solutions) == 1:
        return np.array(solutions[0])
    else:
        if elbow_up:
            return np.array(solutions[1])
        else: 
            return np.array(solutions[0])
            
    
    raise NotImplementedError("TODO 1 chưa làm")
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, dtype=bool)                      # make sure we work on a bool array
    if radius <= 0:                                        # no inflation requested
        return occ.copy()                                  # return a copy, never the input itself
    r_cells = radius / res                                 # inflation radius measured in cells
    k = int(math.floor(r_cells + 1e-9))                    # largest whole-cell offset that can fit in the disc
    nx, ny = occ.shape                                     # grid size along i (x) and j (y)
    out = occ.copy()                                       # start from the occupied cells themselves
    for di in range(-k, k + 1):                            # every row offset in the bounding square
        for dj in range(-k, k + 1):                        # every column offset in the bounding square
            if di * di + dj * dj > r_cells * r_cells + 1e-9:   # offset lies outside the disc
                continue                                   # skip it
            src_i = slice(max(0, -di), nx - max(0, di))    # source rows that stay inside after shifting by di
            dst_i = slice(max(0, di), nx - max(0, -di))    # where those rows land
            src_j = slice(max(0, -dj), ny - max(0, dj))    # source columns that stay inside after shifting by dj
            dst_j = slice(max(0, dj), ny - max(0, -dj))    # where those columns land
            out[dst_i, dst_j] |= occ[src_i, src_j]         # mark cell (i+di, j+dj) if (i, j) is occupied
    return out                                             # inflated grid
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    x = pose[0]                                            # robot x in the world frame
    y = pose[1]                                            # robot y in the world frame
    yaw = pose[2]                                          # robot heading (rad)
    if occ is None:                                        # no earlier scans
        hits = np.zeros(spec.shape, dtype=bool)            # start from an empty grid
    else:                                                  # earlier hits were given
        hits = np.array(occ, dtype=bool)                   # np.array copies, so the caller's grid is untouched
    for rng, ang in zip(ranges, angles):                   # walk through every beam
        if rng >= max_range:                               # beam hit nothing (no return)
            continue                                       # nothing to mark
        ex = x + rng * math.cos(yaw + ang)                 # beam end point x in the world frame
        ey = y + rng * math.sin(yaw + ang)                 # beam end point y in the world frame
        i = math.floor((ex - spec.x0) / spec.res)          # cell index along x (`/` then floor; `//` gives 1.0 // 0.1 == 9)
        j = math.floor((ey - spec.y0) / spec.res)          # cell index along y
        cell = (i, j)                                      # grid cell (i, j) of the end point
        if spec.inside(cell):                              # ignore end points outside the grid
            hits[cell] = True                              # mark the obstacle cell
    return hits, inflate_grid(hits, spec.res, inflate)     # raw hits for next scan, inflated grid for planning
    # END TODO 2


# ============================================================================ TODO 3 · A*

#Hàm heuristic
def heuristic(a, b):
    dx = abs(a[0] - b[0])   # a.i vs b.i
    dy = abs(a[1] - b[1])   # a.j vs b.j
    h = max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)
    return h

def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3

    # Lọc đầu vào
    nx, ny = occ.shape                                     # grid size along i (x) and j (y)
    si, sj = start                                         # start cell indices
    gi, gj = goal                                          # goal cell indices

    #Đầu vào ngoài bản đồ
    if not ((0 <= si < nx) and (0 <= sj < ny)): 
        return (None, 0)
    if not ((0 <= gi < nx) and (0 <= gj < ny)):
        return (None, 0)

    if occ[start] or occ[goal]:                            # start or goal sits on an obstacle
        return (None, 0)                                   # no path can begin or end there

    #Bookkeeping
    open_heap = [(heuristic(start, goal), 0, start)]
    g = {start: 0.0}
    parent = {start: None}
    closed = set()
    n_expanded = 0

    # 8 neighbour moves as (di, dj, cost): straight costs 1, diagonal costs sqrt(2)
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]

    while open_heap:                                       # Step 5: loop until the heap is empty
        f, cg, cell = heapq.heappop(open_heap)             # take the entry with the smallest f
        if cell in closed:                                 # stale duplicate of a cell already finished
            continue                                       # skip it
        closed.add(cell)                                   # mark this cell as finished
        n_expanded += 1                                    # count it as expanded

        if cell == goal:                                   # reached the goal
            path = []                                      # Step 7: rebuild the path
            node = cell                                    # start from the goal
            while node is not None:                        # follow parents back to the start
                path.append(node)                          # collect each cell
                node = parent[node]                        # move to the cell we came from
            path.reverse()                                 # reverse so it runs start -> goal
            return path, n_expanded                        # path and number of expanded cells

        i, j = cell                                        # current cell indices
        for di, dj, cost in moves:                         # Step 6: try each of the 8 neighbours
            ni, nj = i + di, j + dj                        # neighbour indices
            if not (0 <= ni < nx and 0 <= nj < ny):        # neighbour is outside the grid
                continue                                   # skip it
            if occ[ni, nj] or (ni, nj) in closed:          # neighbour is blocked or already finished
                continue                                   # skip it
            if di != 0 and dj != 0 and (occ[i + di, j] or occ[i, j + dj]):   # diagonal squeezes between obstacles
                continue                                   # no corner cutting
            new_g = cg + cost                              # cost to reach the neighbour through this cell
            nb = (ni, nj)                                  # neighbour as a tuple
            if new_g < g.get(nb, math.inf):                # found a cheaper route to nb
                g[nb] = new_g                              # record the new best cost
                parent[nb] = cell                          # remember where we came from
                heapq.heappush(open_heap, (new_g + heuristic(nb, goal), new_g, nb))   # push with f = g + h

    return (None, n_expanded)                              # heap empty: goal unreachable

    

    raise NotImplementedError("TODO 3 chưa làm")
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    # --- Step 1: set up the tree with the start node ---
    goal = np.asarray(goal, float)                         # goal as an array
    xmin, ymin, xmax, ymax = bounds                        # sampling box
    nodes = [np.asarray(start, float)]                     # node positions, index = node id
    parent = [-1]                                          # parent id of each node (-1 = root)
    cost = [0.0]                                           # cost-to-come from the start, per node
    first_iter = None                                      # first iteration that reached the goal

    def reaches_goal(p):                                   # can point p finish the path?
        return np.linalg.norm(p - goal) <= goal_tol and is_free(p, goal)

    if reaches_goal(nodes[0]):                             # start is already at the goal
        first_iter = 0

    for it in range(n_iter):                               # Steps 2-7 run once per iteration
        # --- Step 2: sample a point (the goal with probability goal_bias) ---
        if rng.random() < goal_bias:                       # bias some samples toward the goal
            q = goal.copy()
        else:                                              # otherwise sample uniformly in the box
            q = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        P = np.array(nodes)                                # all node positions as one array

        # --- Step 3: find the nearest node to the sample ---
        near_i = int(np.argmin(np.linalg.norm(P - q, axis=1)))

        # --- Step 4: steer at most `step` metres from that node toward the sample ---
        v = q - P[near_i]                                  # direction to the sample
        dist = np.linalg.norm(v)                           # distance to the sample
        if dist < 1e-12:                                   # sample sits on the node: nothing to grow
            continue
        new = P[near_i] + v / dist * min(step, dist)       # new point, at most `step` away

        # --- Step 5: keep the new point only if the segment is collision-free ---
        if not is_free(P[near_i], new):
            continue

        # --- Step 6: choose the parent that gives the lowest cost-to-come ---
        near = np.flatnonzero(np.linalg.norm(P - new, axis=1) <= radius)   # nodes within `radius`
        best_p = near_i                                    # default parent: the nearest node
        best_c = cost[near_i] + np.linalg.norm(new - P[near_i])
        for k in near:                                     # try each neighbour as the parent
            c = cost[k] + np.linalg.norm(new - P[k])       # cost if we come through neighbour k
            if c < best_c and is_free(P[k], new):          # cheaper and collision-free
                best_p, best_c = int(k), c
        new_id = len(nodes)                                # id of the new node
        nodes.append(new)                                  # add the node to the tree
        parent.append(best_p)
        cost.append(best_c)

        # --- Step 7: rewire neighbours through the new node if that lowers their cost ---
        for k in near:
            if k == best_p:                                # skip the parent we already use
                continue
            c = best_c + np.linalg.norm(P[k] - new)        # cost of k if it hangs off the new node
            if c < cost[k] and is_free(new, P[k]):         # cheaper and collision-free
                delta = c - cost[k]                        # negative: the subtree gets cheaper
                parent[k] = new_id
                cost[k] = c
                stack = [k]                                # push the change down to k's descendants
                while stack:
                    u = stack.pop()
                    for kid in np.flatnonzero(np.array(parent) == u):
                        cost[kid] += delta
                        stack.append(int(kid))

        if first_iter is None and reaches_goal(new):       # first time the goal becomes reachable
            first_iter = it

    # --- Step 8: pick the cheapest node that can reach the goal (rewiring may have lowered costs) ---
    best_total, best_node = math.inf, None
    for k, p in enumerate(nodes):
        if reaches_goal(p):
            total = cost[k] + np.linalg.norm(goal - p)
            if total < best_total:
                best_total, best_node = total, k
    if best_node is None:                                  # no node reached the goal
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": None}

    # --- Step 9: walk the parents back to the start, then append the exact goal ---
    chain = []
    k = best_node
    while k != -1:
        chain.append(nodes[k])                             # collect each node
        k = parent[k]                                      # move to its parent
    chain.reverse()                                        # start -> ... -> best node
    path = np.array(chain + [goal])                        # end exactly at the goal
    return path, {"n_nodes": len(nodes), "cost": path_length(path), "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    # --- Step 1: start from the input points as an array ---
    pts = np.asarray(path, float)

    for _ in range(n_iter):                                # Steps 2-4 run once per attempt
        # --- Step 2: stop when only the two ends are left ---
        if len(pts) <= 2:
            break

        # --- Step 3: pick two different random points, i < j ---
        i, j = sorted(rng.choice(len(pts), size=2, replace=False))
        if j - i < 2:                                      # adjacent points: nothing to skip
            continue

        # --- Step 4: if the straight segment i -> j is free, drop the points between them ---
        if is_free(pts[i], pts[j]):
            pts = np.vstack([pts[:i + 1], pts[j:]])        # keep pts[i] and pts[j], remove the rest between

    return pts                                             # shortened path, same start and end
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    # --- Step 1: resample to evenly spaced points ---
    p = resample(path, spacing)
    if len(p) < 3:                                         # three points are needed for one curvature
        return np.zeros(0)

    # --- Step 2: split into consecutive triples a, b, c around each interior point b ---
    a, b, c = p[:-2], p[1:-1], p[2:]

    # --- Step 3: twice the signed area of each triangle (positive = left turn) ---
    cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])

    # --- Step 4: the three side lengths |ab|, |bc|, |ca| ---
    ab = np.linalg.norm(b - a, axis=1)
    bc = np.linalg.norm(c - b, axis=1)
    ca = np.linalg.norm(a - c, axis=1)

    # --- Step 5: Menger curvature = 4 * area / (|ab| |bc| |ca|) = 2 * cross / (product) ---
    denom = ab * bc * ca
    k = np.zeros(len(b))                                   # straight or repeated points give 0
    ok = denom > 1e-12                                     # avoid dividing by zero
    k[ok] = 2.0 * cross[ok] / denom[ok]
    return k
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    p = np.asarray(path, float)                            # path points as an array
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])   # robot pose

    # --- Step 1: closest path point, searched forward from idx and only within 2 * lookahead of path ---
    best, best_d = idx, math.inf                           # best index so far and its distance
    s = 0.0                                                # path length walked from idx
    for k in range(idx, len(p)):
        if k > idx:
            s += np.linalg.norm(p[k] - p[k - 1])           # add the length of this segment
            if s > 2 * lookahead:                          # window exhausted
                break
        d = math.hypot(p[k, 0] - x, p[k, 1] - y)           # distance from the robot to point k
        if d < best_d:
            best, best_d = k, d
    idx = best                                             # move forward only, never backward

    # --- Step 2: target = first point at least `lookahead` away, searched forward from idx ---
    target_k = len(p) - 1                                  # default: the last point
    for k in range(idx, len(p)):
        if math.hypot(p[k, 0] - x, p[k, 1] - y) >= lookahead:
            target_k = k
            break
    tx, ty = float(p[target_k, 0]), float(p[target_k, 1])
    target = np.array([tx, ty])

    # --- Step 3: bearing of the target in the robot frame, wrapped to [-pi, pi) ---
    dx, dy = tx - x, ty - y
    L = math.hypot(dx, dy)                                 # distance to the target
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2:                           # target is behind: turn in place
        return 0.0, w_max * math.copysign(1.0, alpha), idx, target
    if L < 1e-9:                                           # already on the target
        return 0.0, 0.0, idx, target

    # --- Step 4: pure pursuit law, turn rate for a circle through the robot and the target ---
    w = 2.0 * v_ref * math.sin(alpha) / L
    v = v_ref

    # --- Step 5: clip the turn rate; lower v by the same factor so the turning radius v / w stays the same ---
    if abs(w) > w_max:
        v = v * w_max / abs(w)
        w = math.copysign(w_max, w)
    return v, w, idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    # --- Step 1: resample the path every 0.05 m; the last point is the goal ---
    p = resample(path, 0.05)
    goal_pt = p[-1]

    # --- Step 2: start state [x, y, yaw, v, w] at rest ---
    if start_pose is None:
        start_pose = world.start
    state = np.array([start_pose[0], start_pose[1], start_pose[2], 0.0, 0.0], float)
    traj = [state]                                         # every state, starting with the start
    idx, t, status = 0, 0.0, None                          # path index, elapsed time, outcome

    while True:
        # --- Step 3: stop at the goal or at the time limit ---
        pos = state[:2]
        d_goal = float(np.linalg.norm(goal_pt - pos))      # distance to the goal
        if d_goal <= goal_tol:
            status = "goal"
            break
        if t >= max_time - 1e-9:
            status = "timeout"
            break

        # --- Step 4: slow down near the goal so the robot does not overshoot ---
        v_eff = v_ref
        if d_goal < lookahead:
            v_eff = max(0.1, v_ref * d_goal / lookahead)

        # --- Step 5: ask the controller for a speed and turn-rate command ---
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_eff)

        # --- Step 6: move the simulated robot one time step ---
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        t += DT
        traj.append(state)

        # --- Step 7: stop on contact with an obstacle ---
        if world.collides(state[:2]):
            status = "collision"
            break

    # --- Step 8: return the outcome, the time and the whole trajectory ---
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    # --- Step 1: empty map over the world bounds; `hits` is carried between scans ---
    rng = np.random.default_rng(seed)
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    hits = np.zeros(spec.shape, bool)                      # raw hits from all scans so far
    goal = np.asarray(world.goal, float)[:2]

    def cell_of(xy):                                       # world point -> cell (floor of x / res)
        return (int(math.floor((xy[0] - spec.x0) / spec.res)), int(math.floor((xy[1] - spec.y0) / spec.res)))

    def clear_disc(occ, xy, r):                            # free every cell within r metres of xy
        ci, cj = cell_of(xy)
        k = int(math.ceil(r / spec.res))
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                c = (ci + di, cj + dj)
                if di * di + dj * dj <= (r / spec.res) ** 2 and spec.inside(c):
                    occ[c] = False

    # --- Step 2: start state at rest, and the replan schedule ---
    state = np.array([world.start[0], world.start[1], world.start[2], 0.0, 0.0], float)
    traj = [state]
    replan_steps = max(1, int(round(replan_every / DT)))   # control steps between replans
    path, idx, n_replans, step, status = None, 0, 0, 0, None

    while True:
        # --- Step 3: stop at the goal or at the time limit ---
        pos = state[:2]
        if np.linalg.norm(goal - pos) <= goal_tol:
            status = "goal"
            break
        if (len(traj) - 1) * DT >= max_time - 1e-9:
            status = "timeout"
            break

        # --- Step 4: scan, update the map, and replan (first time, then every replan_every s) ---
        if path is None or step % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, inflated = scan_to_grid(ranges, angles, state[:3], spec, max_range=6.0, inflate=inflate, occ=hits)
            plan = inflated.copy()                         # plan on a copy so the map is not changed
            clear_disc(plan, pos, inflate)                 # the robot's own surroundings must be free
            clear_disc(plan, goal, inflate)                # and so must the goal
            cells, _ = astar(plan, cell_of(pos), cell_of(goal))
            n_replans += 1
            if cells is None:                              # no route on the current map
                status = "no_path"
                break
            # --- Step 5: turn the cells into a metric path that starts and ends at the right points ---
            xy = spec.to_xy(np.array(cells, int))
            xy[0] = pos
            xy[-1] = goal
            path = resample(xy, 0.05)
            idx = 0

        # --- Step 6: same speed scaling near the goal as navigate ---
        d_goal = float(np.linalg.norm(goal - pos))
        v_eff = v_ref if d_goal >= lookahead else max(0.1, v_ref * d_goal / lookahead)

        # --- Step 7: follow the current path and move the robot one step ---
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_eff)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state)
        step += 1

        # --- Step 8: stop on contact with the real obstacles ---
        if world.collides(state[:2]):
            status = "collision"
            break

    # --- Step 9: return the outcome and the bookkeeping ---
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
