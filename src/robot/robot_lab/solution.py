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
    # khâu 1 quay góc q1 quanh gốc; khâu 2 quay thêm q2 so với khâu 1 (góc tuyệt đối q1 + q2)
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = x * x + y * y
    # luật cos: r^2 = l1^2 + l2^2 + 2 l1 l2 cos(q2)
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c2 > 1.0 + 1e-9 or c2 < -1.0 - 1e-9:
        return None                                  # ngoài vành khuyên |l1 - l2| <= r <= l1 + l2
    c2 = min(1.0, max(-1.0, c2))
    q2 = math.acos(c2)                               # trong [0, pi]
    if elbow_up:
        q2 = -q2                                     # nghiệm q2 <= 0
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    out = occ.copy()
    if radius <= 0:
        return out
    rc = radius / res                                # bán kính tính bằng số ô
    n = int(math.floor(rc + 1e-9))
    nx, ny = occ.shape
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if (di == 0 and dj == 0) or di * di + dj * dj > rc * rc + 1e-9:
                continue
            # out[i + di, j + dj] |= occ[i, j], cắt phần tràn ra ngoài lưới (không cuộn vòng)
            si, ti = (slice(0, nx - di), slice(di, nx)) if di >= 0 else (slice(-di, nx), slice(0, nx + di))
            sj, tj = (slice(0, ny - dj), slice(dj, ny)) if dj >= 0 else (slice(-dj, ny), slice(0, ny + dj))
            out[ti, tj] |= occ[si, sj]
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
    hits = np.zeros(spec.shape, bool) if occ is None else np.array(occ, bool, copy=True)
    r = np.asarray(ranges, float)
    a = np.asarray(angles, float)
    m = r < max_range                                # chỉ những tia có phản hồi
    if np.any(m):
        th = a[m] + pose[2]                          # góc tia trong hệ thế giới
        ex = pose[0] + r[m] * np.cos(th)
        ey = pose[1] + r[m] * np.sin(th)
        i = np.floor((ex - spec.x0) / spec.res).astype(int)
        j = np.floor((ey - spec.y0) / spec.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < spec.nx) & (j < spec.ny)
        hits[i[ok], j[ok]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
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
    occ = np.asarray(occ, bool)
    nx, ny = occ.shape
    s = (int(start[0]), int(start[1]))
    g = (int(goal[0]), int(goal[1]))

    def inside(c):
        return 0 <= c[0] < nx and 0 <= c[1] < ny

    if not inside(s) or not inside(g) or occ[s] or occ[g]:
        return None, 0
    blocked = occ.ravel().tolist()                   # list Python: truy cập nhanh hơn chỉ số numpy
    SQ2 = math.sqrt(2.0)
    gx, gy = g

    def h(i, j):                                     # octile: chấp nhận được và nhất quán với chi phí 1 / sqrt(2)
        dx, dy = abs(i - gx), abs(j - gy)
        return max(dx, dy) + (SQ2 - 1.0) * min(dx, dy)

    INF = math.inf
    cost = [INF] * (nx * ny)
    parent = [-1] * (nx * ny)
    closed = [False] * (nx * ny)
    sk, gk = s[0] * ny + s[1], g[0] * ny + g[1]
    cost[sk] = 0.0
    heap = [(h(*s), 0.0, sk)]
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]
    n_expanded = 0
    while heap:
        _, gc, k = heapq.heappop(heap)
        if closed[k]:
            continue                                 # bản ghi cũ trong hàng đợi
        closed[k] = True
        n_expanded += 1
        if k == gk:
            path = []
            while k != -1:
                path.append((k // ny, k % ny))
                k = parent[k]
            return path[::-1], n_expanded
        i, j = divmod(k, ny)
        for di, dj, c in moves:
            ni, nj = i + di, j + dj
            if ni < 0 or nj < 0 or ni >= nx or nj >= ny:
                continue
            nk = ni * ny + nj
            if blocked[nk] or closed[nk]:
                continue
            if di and dj and (blocked[(i + di) * ny + j] or blocked[i * ny + j + dj]):
                continue                             # không cắt góc: cả hai ô bên cạnh phải trống
            ng = gc + c
            if ng < cost[nk]:
                cost[nk] = ng
                parent[nk] = k
                heapq.heappush(heap, (ng + h(ni, nj), ng, nk))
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
    start = np.asarray(start, float)[:2]
    goal = np.asarray(goal, float)[:2]
    xmin, ymin, xmax, ymax = (float(b) for b in bounds)
    nodes = np.zeros((n_iter + 1, 2))
    nodes[0] = start
    cost = np.zeros(n_iter + 1)
    parent = [-1]
    children = [[]]
    n = 1
    first_iter = None

    def propagate(k, delta):                         # giảm chi phí của cả cây con sau khi nối lại
        stack = list(children[k])
        while stack:
            c = stack.pop()
            cost[c] -= delta
            stack.extend(children[c])

    for it in range(n_iter):
        if rng.random() < goal_bias:
            q = goal.copy()
        else:
            q = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        d_all = np.linalg.norm(nodes[:n] - q, axis=1)
        near_i = int(np.argmin(d_all))
        d = float(d_all[near_i])
        if d < 1e-9:
            continue
        new = nodes[near_i] + (q - nodes[near_i]) * min(1.0, step / d)      # steer tối đa `step`
        if not is_free(nodes[near_i], new):
            continue
        # chọn cha: trong bán kính `radius`, nút cho chi phí tới `new` nhỏ nhất qua đoạn trống
        dn = np.linalg.norm(nodes[:n] - new, axis=1)
        nbrs = np.flatnonzero(dn <= radius)
        best, best_c = near_i, cost[near_i] + float(np.linalg.norm(new - nodes[near_i]))
        for k in sorted(nbrs.tolist(), key=lambda k: cost[k] + dn[k]):
            c = cost[k] + float(dn[k])
            if c >= best_c - 1e-12:
                break                                # đã sắp xếp: các nút sau không tốt hơn
            if is_free(nodes[k], new):
                best, best_c = k, c
                break
        m = n
        nodes[m] = new
        cost[m] = best_c
        parent.append(best)
        children.append([])
        children[best].append(m)
        n += 1
        # nối lại: hàng xóm đi qua `new` rẻ hơn thì đổi cha sang `new`
        for k in nbrs.tolist():
            if k == best:
                continue
            c = best_c + float(dn[k])
            if c < cost[k] - 1e-12 and is_free(new, nodes[k]):
                delta = cost[k] - c
                children[parent[k]].remove(k)
                parent[k] = m
                children[m].append(k)
                cost[k] = c
                propagate(k, delta)
        if first_iter is None and np.linalg.norm(new - goal) <= goal_tol and is_free(new, goal):
            first_iter = it                          # chạm đích lần đầu, nhưng vẫn chạy tiếp để cải thiện
    # nút cuối tốt nhất: trong goal_tol, có đoạn trống tới đích, tổng chi phí nhỏ nhất
    dg = np.linalg.norm(nodes[:n] - goal, axis=1)
    best_k, best_total = None, math.inf
    for k in sorted(np.flatnonzero(dg <= goal_tol).tolist(), key=lambda k: cost[k] + dg[k]):
        if is_free(nodes[k], goal):
            best_k, best_total = k, float(cost[k] + dg[k])
            break
    if best_k is None:
        return None, {"n_nodes": int(n), "cost": math.inf, "first_iter": None}
    pts = []
    k = best_k
    while k != -1:
        pts.append(nodes[k])
        k = parent[k]
    pts = pts[::-1]
    if np.linalg.norm(pts[-1] - goal) > 1e-12:
        pts.append(goal)
    path = np.array(pts, float)
    path[-1] = goal
    total = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": int(n), "cost": total, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = [np.asarray(q, float) for q in np.asarray(path, float)]
    for _ in range(n_iter):
        if len(p) <= 2:
            break
        i, j = sorted(int(v) for v in rng.integers(0, len(p), 2))
        if j - i <= 1:
            continue                                 # hai điểm kề nhau: không có gì để cắt
        if is_free(p[i], p[j]):
            p = p[:i + 1] + p[j:]                    # bỏ các điểm giữa i và j, giữ hai đầu
    return np.array(p, float)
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
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b - a, c - b, a - c
    cross = ab[:, 0] * (c - a)[:, 1] - ab[:, 1] * (c - a)[:, 0]     # = 2 * diện tích có dấu, > 0 khi rẽ trái
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    k = np.zeros(len(b))
    ok = den > 1e-15
    k[ok] = 2.0 * cross[ok] / den[ok]                # 4 * area / (|ab| |bc| |ca|)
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
    P = np.asarray(path, float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    xy = np.array([x, y])
    n = len(P)
    idx = int(min(max(idx, 0), n - 1))
    # 1. điểm gần nhất, chỉ tìm tiến trong cửa sổ 2 * lookahead mét đường kể từ idx
    seg = np.linalg.norm(np.diff(P[idx:], axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(seg)]
    end = idx + int(np.searchsorted(s, 2.0 * lookahead, side="right"))
    win = P[idx:max(end, idx + 1)]
    idx = idx + int(np.argmin(np.linalg.norm(win - xy, axis=1)))       # idx chỉ tăng, không lùi
    # 2. điểm đích: điểm đầu tiên từ idx cách robot ít nhất lookahead, nếu không có thì điểm cuối
    d = np.linalg.norm(P[idx:] - xy, axis=1)
    far = np.flatnonzero(d >= lookahead)
    t = idx + int(far[0]) if len(far) else n - 1
    target = P[t].copy()
    # 3. góc tới điểm đích trong hệ robot
    dx, dy = target[0] - x, target[1] - y
    L = math.hypot(dx, dy)
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2:
        return 0.0, float(w_max * np.sign(alpha)), idx, target          # điểm đích phía sau: quay tại chỗ
    if L < 1e-9:
        return float(v_ref), 0.0, idx, target
    v = float(v_ref)
    w = 2.0 * v * math.sin(alpha) / L                # độ cong pure pursuit kappa = 2 sin(alpha) / L
    if abs(w) > w_max:
        v = v * w_max / abs(w)                       # giữ bán kính quay R = v / w không đổi
        w = float(w_max * np.sign(w))
    return v, float(w), idx, target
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
    P = resample(path, 0.05)
    goal = P[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0])
    traj = [state.copy()]
    idx = 0
    n_steps = int(round(max_time / DT))
    status = "timeout"
    for _ in range(n_steps):
        dist = float(np.linalg.norm(state[:2] - goal))
        if dist <= goal_tol:
            status = "goal"
            break
        v_cmd = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)   # giảm tốc gần đích
        v, w, idx, _ = pure_pursuit(state[:3], P, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
    else:
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj}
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
    rng = np.random.default_rng(seed)
    hits = np.zeros(spec.shape, bool)                # bản đồ ban đầu trống (chưa biết = trống)
    goal = np.asarray(world.goal, float)
    gcell = spec.to_cell(goal)
    state = np.array([*map(float, world.start[:3]), 0.0, 0.0])
    traj = [state.copy()]
    n_steps = int(round(max_time / DT))
    every = max(1, int(round(replan_every / DT)))
    rc = int(math.ceil(inflate / res))
    path, idx, n_replans, status = None, 0, 0, "timeout"

    def clear_disc(occ, cell):
        i0, j0 = cell
        for di in range(-rc, rc + 1):
            for dj in range(-rc, rc + 1):
                i, j = i0 + di, j0 + dj
                if (di * di + dj * dj) * res * res <= inflate * inflate and spec.inside((i, j)):
                    occ[i, j] = False

    for k in range(n_steps):
        dist = float(np.linalg.norm(state[:2] - goal))
        if dist <= goal_tol:
            status = "goal"
            break
        if k % every == 0:                           # quét LiDAR, cập nhật lưới, lập lại kế hoạch
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            rcell = spec.to_cell(state[:2])
            for c in (rcell, gcell):
                if spec.inside(c) and occ[c]:
                    clear_disc(occ, c)
            cells, _ = astar(occ, rcell, gcell)
            n_replans += 1
            if cells is not None:
                path = spec.to_xy(np.array(cells))
                path[0], path[-1] = state[:2], goal
                if len(path) < 2:
                    path = np.array([state[:2], goal])
                path = resample(path, 0.05)
                idx = 0
            elif path is None:
                status = "no_path"
                break
        v_cmd = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
    else:
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj, "n_replans": int(n_replans),
            "map_hits": int(hits.sum())}
    # END BONUS
