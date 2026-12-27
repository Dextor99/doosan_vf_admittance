"""B1.2 offline model and empirical bounds. q=(x,y,z,w), sensor to flange."""
import numpy as np
from scipy.spatial.transform import Rotation

from b1_static import G
from b1_xjc import FS

PARAMS = "signed_mass hx hy hz bfx bfy bfz bmx bmy bmz".split()


def rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape[-1] != 4 or not np.isfinite(q).all() or np.any(abs(np.linalg.norm(q, axis=-1)-1) > .02):
        raise ValueError("invalid mounting or flange quaternion")
    return Rotation.from_quat(q)


def design(q_bf, q_fs):
    """g_s = R_BS.T g_b. Force = m*g_s + b_f, moment = h cross g_s + b_m."""
    r = rotation(q_bf)*rotation(q_fs)
    g = r.inv().apply([0., 0., -G])
    a = np.zeros((len(g), 6, 10))
    a[:, :, 4:] = np.eye(6)
    a[:, :3, 0] = g
    a[:, 3:, 1:4] = np.cross(np.eye(3)[None, :, :], g[:, None, :]).transpose(0, 2, 1)
    return a


def prepare(block, seconds):
    x = np.asarray(block)
    if (x.ndim != 2 or x.shape[1] != 11 or len(x) < 3 or not np.isfinite(x).all()
            or np.any(np.abs(x[:, 1:7]) >= FS) or x[0, 0] > .25 or x[-1, 0] < seconds
            or np.any(np.diff(x[:, 0]) <= 0) or np.diff(x[:, 0]).max() > .25):
        raise ValueError("invalid or incomplete static acquisition")
    r = rotation(x[:, 7:])
    if np.max(np.degrees((r[0].inv()*r).magnitude())) > .2:
        raise ValueError("nonstationary orientation")
    return r


def calibration(blocks, q_fs):
    if len(blocks) not in (10, 20):
        raise ValueError("expected 10 (7/3) or historical 20 (15/5) orientations")
    qs = np.stack([prepare(b, 2.).mean().as_quat() for b in blocks])
    g = (rotation(qs)*rotation(q_fs)).inv().apply([0, 0, -1])
    if min(np.linalg.norm(g[i]-g[j]) for i in range(len(blocks)) for j in range(i)) < 1e-3:
        raise ValueError("repeated gravity direction")
    y = np.stack([b[:, 1:7].mean(axis=0) for b in blocks])
    a = np.stack([design(b[:, 7:], q_fs).mean(axis=0) for b in blocks])
    train = np.arange(10) < 7 if len(blocks) == 10 else np.arange(1, 21)%4 != 0
    model, residual = fit(a, y, train)
    model["q_flange_sensor"] = list(q_fs)
    return model, qs, y, residual


def fit(a, y, train):
    """Fit ten physical parameters on training means, withholding all validation rows."""
    a, y, train = np.asarray(a), np.asarray(y), np.asarray(train)
    if (a.shape != (len(y), 6, 10) or y.shape != (len(y), 6)
            or train.shape != (len(y),) or train.dtype != bool
            or train.sum() < 7 or train.all() or not np.isfinite(y).all()
            or not np.isfinite(a).all()):
        raise ValueError("invalid design or split")
    params, _, rank, singular = np.linalg.lstsq(a[train].reshape(-1, 10), y[train].ravel(), rcond=None)
    if rank != 10 or singular[-1] < singular[0]*1e-7 or abs(params[0]) < 1e-6:
        raise ValueError("unidentifiable gravity fit")
    residual = y-a@params
    model = dict(parameters=dict(zip(PARAMS, params.tolist())),
                 gravity_m_s2=G, rank=int(rank), condition=singular[0]/singular[-1],
                 input="raw FC04, no additional tare", quaternion="xyzw",
                 center_mm=(1000*params[1:4]/params[0]).tolist())
    for label, e in (("train", residual[train]), ("held_out", residual[~train])):
        model[label] = dict(n=len(e), rmse=np.sqrt(np.mean(e**2, axis=0)).tolist(),
                            max_abs=np.max(abs(e), axis=0).tolist())
    return model, residual


def compensated(block, model):
    a = design(block[:, 7:], model["q_flange_sensor"])
    return block[:, 1:7]-a@np.array([model["parameters"][k] for k in PARAMS])


def quantiles(v):
    return dict(zip(("p50", "p95", "p995", "max"), np.percentile(v, [50, 95, 99.5, 100]).tolist()))


def means(y, n):
    if not 1 <= n <= len(y):
        raise ValueError("invalid window")
    cs = np.vstack([np.zeros((1, y.shape[1])), np.cumsum(y, axis=0)])
    return (cs[n:]-cs[:-n])/n


def rho(force, eps_f, eps_t, z, radius, dz, mu):
    if not np.isfinite([force, eps_f, eps_t, z, radius, dz, mu]).all() or min(eps_f, eps_t, radius, dz, mu) < 0:
        raise ValueError("invalid theorem parameters")
    if force <= eps_f:
        return None
    return (1000*eps_t+(abs(z)+radius)*eps_f+dz*mu*(force+eps_f))/force


def noise(block, model, *, z_mm, radius_mm, dz_mm, mu):
    prepare(block, 60.)
    t, y = block[:, 0], compensated(block, model)
    dt = np.diff(t)
    lag = [float(np.corrcoef(c[1:], c[:-1])[0, 1]) if
           min(np.ptp(c[1:]), np.ptp(c[:-1])) > 1e-12 else None for c in y.T]
    drift = y[t > t[-1]-5].mean(0)-y[t < 5].mean(0)
    result = dict(n=len(t), seconds=t[-1], Hz=1/dt.mean(), interval_ms=quantiles(dt*1000),
                  jitter_sd_ms=dt.std(ddof=1)*1000, acf1=lag,
                  acf1_white_noise_95_reference=1.96/np.sqrt(len(y)),
                  drift_last5_minus_first5=drift.tolist(),
                  mean_residual=y.mean(0).tolist(), windows={},
                  geometry=dict(z_mm=z_mm, radius_mm=radius_mm, dz_mm=dz_mm, mu=mu))
    for k in (1, 10, 25, 50):
        avg = means(y, k)
        f = quantiles(np.linalg.norm(avg[:, :3], axis=1))
        m = quantiles(np.linalg.norm(avg[:, 3:], axis=1))
        bounds = {str(v):rho(v, f["p995"], m["p995"], z_mm, radius_mm, dz_mm, mu)
                  for v in (.5, 2., 3.5, 5.)}
        result["windows"][str(k)] = dict(n=len(avg), force_N=f, moment_Nm=m, rho_mm=bounds,
                                          mean_span_ms=float(1000*(t[k-1:]-t[:len(avg)]).mean()))
    return result
