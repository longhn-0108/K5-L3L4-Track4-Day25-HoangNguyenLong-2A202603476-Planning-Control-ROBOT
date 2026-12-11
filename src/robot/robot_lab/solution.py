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
                    unicycle_step, wrap)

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
    q1, q2 = float(q[0]), float(q[1])
    x = l1 * math.cos(q1) + l2 * math.cos(q1 + q2)
    y = l1 * math.sin(q1) + l2 * math.sin(q1 + q2)
    return np.array([x, y], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r = math.hypot(x, y)
    if r < abs(l1 - l2) - 1e-9 or r > l1 + l2 + 1e-9:
        return None
    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    cos_q2 = float(np.clip(cos_q2, -1.0, 1.0))
    q2_abs = math.acos(cos_q2)
    q2 = -q2_abs if elbow_up else q2_abs
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ_arr = np.asarray(occ, dtype=bool)
    if radius <= 0.0 or not np.any(occ_arr):
        return occ_arr.copy()
    nx, ny = occ_arr.shape
    out = np.zeros_like(occ_arr, dtype=bool)
    r_cells = int(math.ceil(radius / res))
    r2 = (radius + 1e-12) ** 2
    for di in range(-r_cells, r_cells + 1):
        for dj in range(-r_cells, r_cells + 1):
            if (di * res) ** 2 + (dj * res) ** 2 <= r2:
                sx0, sx1 = max(0, -di), min(nx, nx - di)
                dx0, dx1 = max(0, di), min(nx, nx + di)
                sy0, sy1 = max(0, -dj), min(ny, ny - dj)
                dy0, dy1 = max(0, dj), min(ny, ny + dj)
                if sx0 < sx1 and sy0 < sy1:
                    out[dx0:dx1, dy0:dy1] |= occ_arr[sx0:sx1, sy0:sy1]
    return out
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
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    mask = r < max_range
    if np.any(mask):
        x0, y0, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        theta = yaw + a[mask]
        xs = x0 + r[mask] * np.cos(theta)
        ys = y0 + r[mask] * np.sin(theta)
        ii = np.floor((xs - spec.x0) / spec.res).astype(int)
        jj = np.floor((ys - spec.y0) / spec.res).astype(int)
        valid = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
        hits[ii[valid], jj[valid]] = True
    occ_inflated = inflate_grid(hits, spec.res, inflate)
    return hits, occ_inflated
    # END TODO 2


# ============================================================================ TODO 3 · A*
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
    occ_arr = np.asarray(occ, dtype=bool)
    nx, ny = occ_arr.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if occ_arr[si, sj] or occ_arr[gi, gj]:
        return None, 0
    sqrt2 = math.sqrt(2.0)
    d2_minus_1 = sqrt2 - 1.0

    def h(i: int, j: int) -> float:
        dx = abs(i - gi)
        dy = abs(j - gj)
        return (dx if dx > dy else dy) + d2_minus_1 * (dy if dx > dy else dx)

    g_score = np.full((nx, ny), math.inf, dtype=float)
    closed = np.zeros((nx, ny), dtype=bool)
    parent = {}
    g_score[si, sj] = 0.0
    heap = [(h(si, sj), 0.0, si, sj)]
    n_expanded = 0
    dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (-1, -1, sqrt2))

    while heap:
        _, g_cur, ci, cj = heapq.heappop(heap)
        if closed[ci, cj]:
            continue
        closed[ci, cj] = True
        n_expanded += 1
        if ci == gi and cj == gj:
            path = [(ci, cj)]
            while (ci, cj) != (si, sj):
                ci, cj = parent[(ci, cj)]
                path.append((ci, cj))
            path.reverse()
            return path, n_expanded
        for di, dj, step_cost in dirs:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or closed[ni, nj] or occ_arr[ni, nj]:
                continue
            if di != 0 and dj != 0 and (occ_arr[ci + di, cj] or occ_arr[ci, cj + dj]):
                continue
            ng = g_cur + step_cost
            if ng < g_score[ni, nj]:
                g_score[ni, nj] = ng
                parent[(ni, nj)] = (ci, cj)
                heapq.heappush(heap, (ng + h(ni, nj), ng, ni, nj))
    return None, n_expanded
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
    xmin, ymin, xmax, ymax = (float(b) for b in bounds)
    start_pt = np.asarray(start, dtype=float)[:2]
    goal_pt = np.asarray(goal, dtype=float)[:2]

    nodes = np.empty((n_iter + 1, 2), dtype=float)
    nodes[0] = start_pt
    parent = np.full(n_iter + 1, -1, dtype=int)
    cost = np.full(n_iter + 1, math.inf, dtype=float)
    cost[0] = 0.0
    children: list[set[int]] = [set()]
    n_nodes = 1
    first_iter = None
    goal_candidates: list[int] = []

    if math.hypot(goal_pt[0] - start_pt[0], goal_pt[1] - start_pt[1]) <= goal_tol and is_free(start_pt, goal_pt):
        goal_candidates.append(0)
        first_iter = 0

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diffs = nodes[:n_nodes] - sample
        dists = np.hypot(diffs[:, 0], diffs[:, 1])
        i_near = int(np.argmin(dists))
        d_near = float(dists[i_near])
        if d_near < 1e-12:
            continue
        if d_near <= step:
            new_pt = sample.copy()
            d_step = d_near
        else:
            new_pt = nodes[i_near] + (step / d_near) * (sample - nodes[i_near])
            d_step = step

        if not is_free(nodes[i_near], new_pt):
            continue

        diffs_new = nodes[:n_nodes] - new_pt
        dists_new = np.hypot(diffs_new[:, 0], diffs_new[:, 1])
        near_idx = np.flatnonzero(dists_new <= radius)

        best_p = i_near
        best_c = cost[i_near] + d_step
        for j in near_idx:
            j_int = int(j)
            c = cost[j_int] + float(dists_new[j_int])
            if c < best_c and is_free(nodes[j_int], new_pt):
                best_c = c
                best_p = j_int

        new_idx = n_nodes
        nodes[new_idx] = new_pt
        parent[new_idx] = best_p
        cost[new_idx] = best_c
        children[best_p].add(new_idx)
        children.append(set())
        n_nodes += 1

        for j in near_idx:
            j_int = int(j)
            if j_int == best_p:
                continue
            new_c = best_c + float(dists_new[j_int])
            if new_c < cost[j_int] - 1e-12 and is_free(new_pt, nodes[j_int]):
                delta = new_c - cost[j_int]
                old_p = int(parent[j_int])
                if old_p >= 0:
                    children[old_p].discard(j_int)
                parent[j_int] = new_idx
                children[new_idx].add(j_int)
                cost[j_int] = new_c
                stack = list(children[j_int])
                while stack:
                    ch = stack.pop()
                    cost[ch] += delta
                    stack.extend(children[ch])

        if math.hypot(goal_pt[0] - new_pt[0], goal_pt[1] - new_pt[1]) <= goal_tol and is_free(new_pt, goal_pt):
            goal_candidates.append(new_idx)
            if first_iter is None:
                first_iter = it

    if not goal_candidates:
        return None, {"n_nodes": n_nodes, "cost": math.inf, "first_iter": None}

    best_node = min(
        goal_candidates,
        key=lambda j: cost[j] + math.hypot(goal_pt[0] - nodes[j, 0], goal_pt[1] - nodes[j, 1]),
    )
    path_pts = []
    cur = best_node
    while cur >= 0:
        path_pts.append(nodes[cur])
        cur = int(parent[cur])
    path_pts.reverse()
    if math.hypot(goal_pt[0] - path_pts[-1][0], goal_pt[1] - path_pts[-1][1]) > 1e-12:
        path_pts.append(goal_pt)
    else:
        path_pts[-1] = goal_pt
    path_arr = np.asarray(path_pts, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path_arr, axis=0), axis=1))) if len(path_arr) > 1 else 0.0
    return path_arr, {"n_nodes": n_nodes, "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = np.asarray(path, dtype=float).copy()
    for _ in range(n_iter):
        n = len(pts)
        if n <= 2:
            break
        i = int(rng.integers(0, n - 2))
        j = int(rng.integers(i + 2, n))
        if is_free(pts[i], pts[j]):
            pts = np.vstack([pts[:i + 1], pts[j:]])
    return pts
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = b - a
    bc = c - b
    ac = c - a
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / denom, 0.0)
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
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    p = np.asarray(path, dtype=float)
    n = len(p)
    idx = max(0, min(int(idx), n - 1))

    best_idx = idx
    best_d2 = (p[idx, 0] - x) ** 2 + (p[idx, 1] - y) ** 2
    arc = 0.0
    max_arc = 2.0 * lookahead + 1e-9
    k = idx + 1
    while k < n:
        arc += math.hypot(p[k, 0] - p[k - 1, 0], p[k, 1] - p[k - 1, 1])
        if arc > max_arc:
            break
        d2 = (p[k, 0] - x) ** 2 + (p[k, 1] - y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_idx = k
        k += 1
    idx = best_idx

    target = p[-1]
    for k in range(idx, n):
        if math.hypot(p[k, 0] - x, p[k, 1] - y) >= lookahead:
            target = p[k]
            break

    dx = float(target[0]) - x
    dy = float(target[1]) - y
    L = math.hypot(dx, dy)
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2:
        v = 0.0
        w = w_max if alpha >= 0.0 else -w_max
    elif L < 1e-9:
        v = 0.0
        w = 0.0
    else:
        w = 2.0 * v_ref * math.sin(alpha) / L
        if abs(w) > w_max:
            w_clip = math.copysign(w_max, w)
            v = v_ref * (w_clip / w)
            w = w_clip
        else:
            v = float(v_ref)
    return float(v), float(w), int(idx), target.copy()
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
    p = resample(path, 0.05)
    goal = p[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    n_steps = int(round(max_time / DT))
    status = "timeout"

    for _ in range(n_steps):
        dist_goal = math.hypot(goal[0] - state[0], goal[1] - state[1])
        if dist_goal <= goal_tol:
            status = "goal"
            break
        v_eff = max(0.1, v_ref * dist_goal / lookahead) if dist_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_ref=v_eff)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if math.hypot(goal[0] - state[0], goal[1] - state[1]) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {"status": status, "time": float((len(traj_arr) - 1) * DT), "traj": traj_arr}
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
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    hits = np.zeros(spec.shape, dtype=bool)
    rng = np.random.default_rng(seed)

    def _clear_disc(grid, xy, radius):
        ci, cj = spec.to_cell(xy)
        r_cells = int(math.ceil(radius / res))
        r2 = (radius + 1e-12) ** 2
        for di in range(-r_cells, r_cells + 1):
            ni = ci + di
            if not (0 <= ni < spec.nx):
                continue
            for dj in range(-r_cells, r_cells + 1):
                nj = cj + dj
                if 0 <= nj < spec.ny and (di * res) ** 2 + (dj * res) ** 2 <= r2:
                    grid[ni, nj] = False

    goal = np.asarray(world.goal, dtype=float)
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    replan_steps = max(1, int(round(replan_every / DT)))
    n_steps = int(round(max_time / DT))
    n_replans = 0
    path = None
    idx = 0
    status = "timeout"

    for step in range(n_steps):
        dist_goal = math.hypot(goal[0] - state[0], goal[1] - state[1])
        if dist_goal <= goal_tol:
            status = "goal"
            break
        if step % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
            hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            s_cell = spec.to_cell(state[:2])
            g_cell = spec.to_cell(goal)
            if spec.inside(s_cell) and occ_inf[s_cell]:
                _clear_disc(occ_inf, state[:2], inflate)
            if spec.inside(g_cell) and occ_inf[g_cell]:
                _clear_disc(occ_inf, goal, inflate)
            cells, _ = astar(occ_inf, s_cell, g_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            raw_path = spec.to_xy(np.array(cells))
            raw_path[0], raw_path[-1] = state[:2], goal
            path = resample(raw_path, 0.05)
            idx = 0

        v_eff = max(0.1, v_ref * dist_goal / lookahead) if dist_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_ref=v_eff)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if math.hypot(goal[0] - state[0], goal[1] - state[1]) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {
        "status": status,
        "time": float((len(traj_arr) - 1) * DT),
        "traj": traj_arr,
        "n_replans": int(n_replans),
        "map_hits": int(hits.sum()),
    }
    # END BONUS
