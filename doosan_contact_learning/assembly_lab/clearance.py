"""Outer-section common actions for a union of planar pose uncertainty sets."""
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull
from experiments.v60_common_action import geometry
from .meshes import inspect_mesh
from .protocols import numbers


def outline(config, part):
    profile = config["profile"]
    if profile.startswith("旧 D"):
        a = np.radians(np.linspace(60, 300, 25))
        return 25*np.column_stack((np.cos(a), np.sin(a)))
    if profile == "V2 · 六边形":
        from experiments.v60_bore_action import PART
        xy = PART["outline_xy_mm"]
    elif profile == "自定顶点":
        xy = [numbers(line, 2) for line in config["polygon"].splitlines() if line.strip()]
    elif profile.startswith("矩形"):
        xy = [(-20, -10), (20, -10), (20, 10), (-20, 10)]
    elif part is None:
        raise ValueError("请先选中一个工件")
    elif part.shape == "mesh":
        tri = inspect_mesh(part.mesh)[1]
        xy = tri.reshape(-1, 3)[:, :2]*part.size[0]
    elif part.shape == "profile":
        xy = part.outline
    elif part.shape in ("cylinder", "sphere", "ring"):
        a = np.arange(96)*np.pi/48
        xy = part.size[0]/2*np.column_stack((np.cos(a), np.sin(a)))
    else:
        xy = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])*np.array(part.size[:2])/2
    xy = np.asarray(xy)
    hull = ConvexHull(xy).vertices
    if len(hull) > 1024:
        raise ValueError("外轮廓超过 1024 点，请简化截面后使用自定顶点")
    return xy[hull]


def solve(points, config):
    p, n, base = geometry(points)
    states = [numbers(s, 3) for s in config["states"].splitlines() if s.strip()]
    angles = sorted(set(numbers(config["angles"])))
    span, radius, gap, limit = (config[k] for k in ("yaw_span", "radius", "gap_mm", "limit"))
    if not states or min(radius, gap, span) < 0 or span > 180 or limit <= 0:
        raise ValueError("需要误差状态、非负间隙与误差、正限幅，偏航半宽不超过 180°")
    if len(states)*len(angles)*len(p)**2 > 50_000_000 or len(angles) > 361:
        raise ValueError("请减少误差状态、轮廓顶点或补偿角数量")
    # n·R(theta)p = |p| cos(theta - preferred). Clamp the nearest
    # equivalent preferred angle to the closed yaw interval for each vertex.
    preferred = np.degrees(np.arctan2(n[:, 1], n[:, 0])[:, None]
                           - np.arctan2(p[:, 1], p[:, 0]))
    lengths = np.linalg.norm(p, axis=1)
    mat = np.tile(np.column_stack((n, np.ones(len(n)))), (len(states), 1))
    bore = config["bore"] == "启用"
    if bore:
        if min(config["inner_radius"], config["post_radius"]) <= 0 or min(base) < config["inner_radius"]-1e-8:
            raise ValueError("同心孔柱半径必须为正，孔需位于外轮廓内")
        clearance = config["inner_radius"]-config["post_radius"]-radius
        phi = np.arange(128)*np.pi/64
        circle = np.column_stack((np.cos(phi), np.sin(phi)))
        centers = np.array(states)[:, :2]
        bore_mat = np.tile(np.column_stack((circle, np.ones(len(phi)))), (len(states), 1))
        bore_rhs = (clearance - centers @ circle.T).ravel()
    results = []
    for angle in angles:
        rhs, witnesses = [], []
        for x, y, yaw in states:
            diff = (preferred-yaw-angle+180) % 360 - 180
            delta = np.clip(diff, -span, span)
            values = lengths*np.cos(np.radians(diff-delta))
            vertex = values.argmax(axis=1)
            support = values[np.arange(len(n)), vertex]
            rhs.extend(base + gap - n @ [x, y] - support - radius)
            witnesses.extend(yaw+delta[np.arange(len(n)), vertex])
        matrix, bounds = mat, rhs
        if bore:
            # Circumscribed polygon relaxation gives an upper bound. Add
            # supporting planes at the worst current radial direction until
            # the exact circular lower bound closes the gap.
            matrix, bounds = np.vstack((mat, bore_mat)), np.r_[rhs, bore_rhs]
        for _ in range(40):
            result = linprog([0, 0, -1], A_ub=matrix, b_ub=bounds,
                             bounds=[(-limit, limit), (-limit, limit), (None, None)], method="highs")
            if not result.success:
                raise ValueError(result.message)
            x, y, upper = result.x
            wall = np.array(rhs)-mat[:, :2] @ result.x[:2]
            margin = min(wall)
            if not bore:
                break
            distances = np.linalg.norm(centers+[x, y], axis=1)
            radial = clearance-distances
            margin = min(margin, min(radial))
            if upper-margin < 1e-7:
                break
            i = int(distances.argmax())
            if distances[i] < 1e-10:
                break
            direction = (centers[i]+[x, y])/distances[i]
            matrix = np.vstack((matrix, [*direction, 1.]))
            bounds = np.r_[bounds, clearance-centers[i]@direction]
        active = [dict(state=int(i//len(n)), edge=int(i%len(n)), yaw_deg=witnesses[i],
                       normal=n[i%len(n)].tolist()) for i in np.flatnonzero(wall <= margin+1e-7)]
        if bore:
            for i in np.flatnonzero(radial <= margin+1e-7):
                direction = (centers[i]+[x, y])/distances[i] if distances[i] else np.array([1., 0.])
                active.append(dict(state=int(i), edge=-1, yaw_deg=states[i][2], normal=direction.tolist()))
        results.append(dict(angle_deg=angle, dx_mm=x, dy_mm=y, margin_mm=margin, upper_mm=upper,
                            wall_mm=min(wall), bore_mm=min(radial) if bore else None, active=active))
    results.sort(key=lambda r: -r["margin_mm"])
    spacing = max(np.diff(angles), default=0.)
    bound = 2*max(lengths)*np.sin(np.radians(min(360., spacing))/4)
    return dict(points=p.tolist(), states=states, angles=results, gap_mm=gap, radius_mm=radius,
                grid_lower_mm=results[0]["margin_mm"], grid_upper_mm=max(r["upper_mm"] for r in results)+bound,
                bore=[config["inner_radius"], config["post_radius"]] if bore else None)

