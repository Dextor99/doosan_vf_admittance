"""B2 stage laws in mm, s, degrees, N, Nm. No device access."""
import numpy as np
from scipy.spatial.transform import Rotation


class Trip(RuntimeError):
    pass


def require(ok, reason):
    if not ok:
        raise Trip(reason)


def interval(dt):
    require(0 < dt <= .040, "cycle gap")


def smooth(u):
    u = min(1., max(0., u))
    return u**3*(10+u*(-15+6*u))


def air(t):
    require(np.isfinite(t) and 0 <= t <= 30, "air duration")
    # Ten 1.5 s segments per axis. Analytic peak 8*1.875/1.5 = 10 mm/s.
    axis = 0 if t < 15 else 2
    u = (t % 15)/1.5
    k = int(u)
    nodes = (0, 8, 0, -8)
    a, b = nodes[k % 4], nodes[(k+1) % 4]
    offset = np.zeros(3)
    offset[axis] = a+(b-a)*smooth(u-k)
    return offset


def check_frame(f, park, controlled=True, feedback_limit=.040, *, air_off=False):
    allowed = (3,) if air_off else (1, 2)
    require(f.shape == (28,) and np.isfinite(f).all() and 0 <= f[27] <= feedback_limit
            and f[26] == 0 and f[23] in allowed, "feedback")
    if air_off:
        require(not controlled and f[24] == 4 and f[25] == 0, "air off veto")
    if controlled:
        require(f[25] == 1 and f[24] in (12, 14), "control lost")
    r = Rotation.from_euler("ZYZ", [f[3:6], park[3:6]], degrees=True)
    require(np.rad2deg((r[0].inv()*r[1]).magnitude()) <= 2+1e-10, "tilt")


def limits(w, bias, contact):
    both = np.array([w, w-bias])
    force = np.linalg.norm(both[:, :3], axis=1).max()
    moment = np.linalg.norm(both[:, 3:], axis=1).max()
    require(force < (10 if contact else 5) and moment < .5, "load limit")
    return force, moment


def tare(rows):
    a = np.asarray(rows, float)
    require(a.ndim == 2 and a.shape[1] == 7 and len(a) >= 14 and np.isfinite(a).all(),
            "tare samples")
    require(.5 <= a[-1, 0]-a[0, 0] <= .54, "tare duration")
    for dt in np.diff(a[:, 0]):
        interval(dt)
    for w in a[:, 1:]:
        require(limits(w, 0, False)[0] < 1, "not unloaded")
    return a[:, 1:].mean(0)


def lift(t, distance=20.):
    require(0 < distance <= 20 and np.isfinite(t), "lift")
    return distance*smooth(t/6.)


class Touch:
    """Relative Z command. Positive force means compression, +Z is retreat."""
    def __init__(self, gap):
        require(20 <= gap <= 30, "measured clearance")
        self.gap = gap
        self.phase = "seek"
        self.z = self.v = 0.
        self.onset = self.hold = self.end = None
        self.count = 0

    def step(self, t, dt, fz):
        interval(dt)
        require(np.isfinite(fz) and -1 < fz < 10 and 0 <= t <= 40, "contact range")
        if self.phase == "seek":
            if fz >= 2:
                require(abs(self.gap+self.z) <= 4.0, "unexpected contact height")
                self.phase, self.onset, self.hit = "load", t, self.z
            else:
                # Slow before the measured surface and on incipient force.
                speed = min(6., .4+max(0., self.gap+self.z-5)*2)
                self.v = max(-speed, self.v-15*dt) if fz < .3 else -.2
                self.z += self.v*dt
                require(self.z >= -self.gap-1, "missing surface")
        if self.phase in ("load", "hold"):
            age = t-self.onset
            require(fz >= 1 and age <= 6, "bounce or load timeout")
            ref = 2+1.5*smooth(age/.8)
            self.v = float(np.clip(.18*(fz-ref), -.35, .6))
            self.z += self.v*dt
            require(self.hit-1 <= self.z <= 0 and self.z >= -self.gap-2, "penetration")
            if self.phase == "load" and age >= .8 and abs(fz-3.5) <= .25:
                self.phase, self.hold = "hold", t
            if self.phase == "hold":
                self.count += 1
                if t-self.hold >= 1 and self.count >= 51:
                    self.phase, self.end, self.bottom = "lift", t, self.z
        if self.phase == "lift":
            elapsed = t-self.end
            first = 20.
            self.z = self.bottom+lift(elapsed, first)
            if elapsed >= 6:
                self.z *= 1-smooth((elapsed-6)/4)
            if elapsed >= 10:
                self.phase = "done"
        return self.z
