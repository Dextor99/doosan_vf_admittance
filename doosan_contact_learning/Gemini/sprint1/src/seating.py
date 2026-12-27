"""Read-only scoring. All margins, contact identities and floor reactions stay here."""
import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab.geometry import offset, profile
from assembly_lab.v7_contact import evaluate, WINDOW
from experiments.v70_sixd_geometry import margins


def score(raw, release, height, clearance, sections, post_bevel):
    """raw follows experiments.v70_boundary.trace (mm, wxyz, N, Nm)."""
    force = np.linalg.norm(raw[:, 8:11], axis=1)
    moment = np.linalg.norm(raw[:, 11:14], axis=1)
    over = np.flatnonzero((force > 12) | (moment > .5))
    if len(over) and over[0] != len(raw) - 1:
        raise ValueError("continued after load interlock")
    if not np.isfinite(raw).all() or not 0 <= release < len(raw):
        raise ValueError("invalid trajectory")

    # Unreleased rows have no release force or slip. Show their terminal
    # 150 ms only for diagnosing the stop, never for accepting a seat.
    end = release or len(raw) - 1
    begin = max(0, end - WINDOW + 1)
    q = raw[:, 1:8].copy()
    q[:, :3] *= .001
    window = q[begin:]
    center = 1000 * window[:, None, :3]
    rot = Rotation.from_quat(window[:, [4, 5, 6, 3]]).as_matrix()
    vertices = np.array([[x, y, z] for x, y in offset(0) for z in (-20., 20.)])
    world = vertices @ rot.transpose(0, 2, 1) + center
    normals, support = profile()
    excess = (world[:, :, :2] @ normals.T - support).max()
    outer = clearance - excess
    axis = (np.array([[0., 0., 0.], [0., 0., height]]) - center) @ rot
    post = 3. - np.linalg.norm(axis[:, :, :2], axis=2).max()
    depth = abs(world[:, ::2, 2]).max()
    floor = raw[begin:end+1, -1].min()
    slip = None
    if release and release + 1 < len(q):
        slip = 1000 * np.linalg.norm(q[release+1:, :3] - q[release, :3], axis=1).max()

    # Audit the STL separately. Native evaluate() uses a nominal round bore.
    mesh_outer, mesh_post = margins(window, sections)
    if post_bevel == 0:
        # A sharp post is a MuJoCo cylinder, not the 64-gon used for chamfers.
        bore = sections[2]
        normals_world = rot[:, :, :2] @ bore[:, :2].T
        radial = 22 * np.linalg.norm(normals_world[:, :2], axis=1)
        mesh_post = -(axis[:, :, :2] @ bore[:, :2].T + bore[:, 2] + radial[:, None, :]).max()

    if len(over):
        reason = "load"
    elif not release:
        reason = "timeout"
    else:
        reason = evaluate(q, raw[:, -1], release, height)
    # Keep literal evaluate() for strict_ok even in the nonstandard D12 fixtures.
    # Their actual clearances are reported independently in the nominal margins.
    seated = bool(not len(over) and release >= WINDOW and len(q)-release-1 == WINDOW
                  and floor > .1 and slip <= 1 and depth <= 1)
    strict = reason == "ok"
    if strict != (seated and min(3. - excess, post) >= .1):
        raise ValueError("independent score disagrees with evaluate()")

    yaw = np.degrees(np.arctan2(rot[:, 1, 0], rot[:, 0, 0]))
    return dict(strict_ok=strict, physically_seated=seated, reason=reason,
                min_outer_margin_mm=outer, min_post_margin_mm=post,
                mesh_outer_mm=mesh_outer, mesh_post_mm=mesh_post,
                release_lat_force_N=np.linalg.norm(raw[release, 8:10]) if release else None,
                peak_force_N=force.max(), peak_moment_Nm=moment.max(), final_z_mm=raw[-1, 3],
                release_step=release, steps=len(raw)-1, min_floor_N=floor,
                slip_mm=slip, depth_error_mm=depth, end_lat_force_N=np.linalg.norm(raw[end, 8:10]),
                pre_yaw_deg=yaw[end-begin], final_yaw_deg=yaw[-1],
                final_x_mm=raw[-1, 1], final_y_mm=raw[-1, 2])


def side_loads(history, release, fork):
    """Separate net squeeze from potentially cancelling individual side normals."""
    end = release or len(history)-1
    rows = list(history)
    sides = np.array([[row[-1].get(i, (0.,)*4)[3] for i in (1, 2)]
                      for row in rows[fork+1:end+1]])
    rim, post = sides[-WINDOW:].max(axis=0)
    active = np.flatnonzero(sides.max(axis=1) > 0)
    first = "none"
    if len(active):
        a, b = sides[active[0]] > 0
        first = "both" if a and b else "rim" if a else "post"
    return dict(first_side=first, pre_rim_peak_N=rim, pre_post_peak_N=post)
