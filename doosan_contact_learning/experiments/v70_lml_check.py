"""Reproduce D03 synthetic evidence; prints JSON, never connects to a robot."""
import json
import numpy as np

from policy.v70_lml import OnlineLML


def main():
    rng = np.random.default_rng(703)
    f = rng.normal(size=(19, 96))
    f[-1] = 1.0
    y = rng.normal(size=(6, 19)) @ f + rng.normal(scale=.03, size=(6, 96))
    g0 = rng.normal(size=(6, 19))
    a = rng.normal(size=(19, 19))
    p0 = a @ a.T / 19 + .3 * np.eye(19)
    model = OnlineLML(g0, p0, np.zeros((19, 19)))
    first = None
    for k in range(f.shape[1]):
        record = model.record_prediction(f[:, k], decision_time=float(k), available_at=float(k))
        if first is None:
            first = {"sequence": record.sequence, "decision_time": record.decision_time,
                     "available_at": record.available_at, "measured_at": k + .2,
                     "arrived_at": k + .3, "prediction_before_update": record.value,
                     "measurement_after_prediction": y[:, k].tolist()}
        model.update(y[:, k], executed_feature=f[:, k], measured_at=k + .2, arrived_at=k + .3)
    precision = np.linalg.solve(p0, np.eye(19))
    batch_cov = np.linalg.solve(precision + f @ f.T, np.eye(19))
    batch_mean = np.linalg.solve(precision + f @ f.T, (y @ f.T + g0 @ precision).T).T
    out = {"scope": "synthetic normalized inputs and whitened outputs; no robot",
           "seed": 703, "samples": 96, "q": 0,
           "first_record": first,
           "max_mean_error": float(np.max(np.abs(model.mean - batch_mean))),
           "max_covariance_error": float(np.max(np.abs(model.covariance - batch_cov))),
           "min_covariance_eigenvalue": float(np.linalg.eigvalsh(model.covariance).min())}
    print(json.dumps(out, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
