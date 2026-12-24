"""V6.0 offline D reference, one sample per elapsed ms, slot coordinates in mm."""
import numpy as np


def nominal_d(trace, end_ms, deadline_ms, *, stop="", available_ms=None, fresh=True):
    """Columns x,y,z,yaw(rad),released. end_ms samples precede the hold window.

    Supply the trace through the last required sample or earlier termination.
    stop is the latched priority event through acceptance, including the same tick.
    """
    if stop:
        return stop
    a = np.asarray(trace, dtype=float)
    if a.ndim != 2 or a.shape[1] != 5 or not np.isfinite(a).all() or not fresh:
        return "unknown"
    if not isinstance(end_ms, (int, np.integer)) or end_ms <= 0:
        return "unseated"
    finish = end_ms + 300
    arrival = len(a) if available_ms is None else available_ms
    if not np.isfinite([arrival, deadline_ms]).all() or arrival < len(a) or len(a) > finish:
        return "unknown"
    if max(finish, arrival) > deadline_ms:
        return "timeout"
    if len(a) < end_ms + 150:
        return "unseated"
    if len(a) < finish or not np.all(a[end_ms + 150:, 4] == 1):
        return "unreleased"
    if np.any(a[end_ms:end_ms + 150, 4] != 0):
        return "early_release"
    angles = np.deg2rad(np.arange(60, 301, 10))
    p = 25 * np.stack((np.cos(angles), np.sin(angles)), axis=1)
    edges = np.roll(p, -1, axis=0) - p
    normals = edges[:, [1, 0]] * [1, -1]
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    bounds = (p @ normals.T).max(axis=0) + 2
    for x, y, _, angle, _ in a[a[:, 2] < -1]:
        c, s = np.cos(angle), np.sin(angle)
        vertices = p @ [[c, s], [-s, c]] + [x, y]
        if np.any(vertices @ normals.T > bounds + 1e-9):
            return "geometry"
    window = a[end_ms:]
    good = (window[:, 2] <= -9) & (np.linalg.norm(window[:, :2], axis=1) <= 2)
    if not good[:150].all():
        return "unseated"
    return "ok" if good[150:].all() else "unstable"
