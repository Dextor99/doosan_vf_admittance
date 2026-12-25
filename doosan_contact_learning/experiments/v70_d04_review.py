"""Pre-registered offline replay of old simulated traces; not a robot interface."""
from collections import defaultdict
import csv
import hashlib
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from policy.v70_lml import OnlineLML

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'outputs/cross_yaw/20261223T085703_482640Z_6fb02409454d'
OUT = ROOT / 'docs/V70/work/d04'
SCALE = np.array([5., 5., 5., .1, .1, .1])
CHANNELS = ('fx_n', 'fy_n', 'fz_n', 'mx_nm', 'my_nm', 'mz_nm')


def files():
    for block in range(8):
        for yaw in (-6, 0, 6):
            for friction in ('0.18', '0.3'):
                yield block, SOURCE / f'I_{block}_{yaw}_{friction}_0.npz'


def samples(trace):
    if trace.ndim != 2 or trace.shape[1] != 19 or len(trace) < 2 or not np.isfinite(trace).all():
        raise ValueError('invalid trace')
    for k in range(1, len(trace), 10):
        if trace[k, 15] != 0 or trace[k-1, 15] != 0:
            continue
        q, cmd = trace[k, :4], trace[k, 4:8]
        # Command xyz is mm and yaw is radians; q xyz is m and yaw radians.
        pose = np.array([*(q[:3] * 1000), 0., 0., q[3] / .1])
        control = np.array([*(cmd[:3] - q[:3] * 1000), 0., 0., (cmd[3] - q[3]) / .1])
        previous = trace[k-1, 8:14] / SCALE
        feature = np.r_[pose, previous, control, 1.]
        target = trace[k, 8:14] / SCALE
        previous_contact, contact = trace[k-1, 14] > 0, trace[k, 14] > 0
        phase = ('transition' if previous_contact != contact else
                 'continuous_contact' if contact else 'no_contact')
        yield k, feature, target, phase


def metrics(rows):
    out = []
    for (method, phase), values in sorted(rows.items()):
        error = np.asarray(values)
        for j, channel in enumerate(CHANNELS):
            e = error[:, j]
            out.append(dict(method=method, phase=phase, channel=channel, count=len(e),
                            rmse=float(np.sqrt(np.mean(e*e))), bias=float(np.mean(e)),
                            abs_p99=float(np.quantile(np.abs(e), .99))))
    return out


def main():
    entries = list(files())
    if len(entries) != 48 or not all(path.is_file() for _, path in entries):
        raise ValueError('expected exactly 48 specified parent files')
    paths = []
    train_f, train_y = [], []
    for block, path in entries:
        paths.append(dict(file=str(path.relative_to(ROOT)), block=block,
                          sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        if block < 4:
            with np.load(path, allow_pickle=False) as archive:
                for _, f, y, _ in samples(archive['trace']):
                    train_f.append(f)
                    train_y.append(y)
    f, y = np.asarray(train_f).T, np.asarray(train_y).T
    g0 = np.zeros((6, 19))
    g0[:, 6:12] = np.eye(6)
    frozen = np.linalg.solve(np.eye(19) + f @ f.T, (y @ f.T + g0).T).T
    rows, timing = defaultdict(list), defaultdict(list)
    first = None
    for block, path in entries:
        if block < 4:
            continue
        with np.load(path, allow_pickle=False) as archive:
            trace = archive['trace']
        online = OnlineLML(frozen, np.eye(19) * .001, np.eye(19) * .00001)
        for k, feature, target, phase in samples(trace):
            start = perf_counter_ns()
            persistent = feature[6:12].copy()
            timing['persistent_predict_ns'].append(perf_counter_ns() - start)
            start = perf_counter_ns()
            fixed = frozen @ feature
            timing['frozen_predict_ns'].append(perf_counter_ns() - start)
            start = perf_counter_ns()
            record = online.record_prediction(feature, decision_time=k*.001,
                                               available_at=k*.001)
            timing['online_record_predict_ns'].append(perf_counter_ns() - start)
            pred = np.array(record.value)
            start = perf_counter_ns()
            online.update(target, executed_feature=feature,
                          measured_at=(k+1)*.001, arrived_at=(k+1)*.001)
            timing['online_update_ns'].append(perf_counter_ns() - start)
            if first is None:
                first = dict(file=str(path.relative_to(ROOT)), index=k,
                             decision_s=k*.001, measurement_s=(k+1)*.001,
                             prediction_scaled_not_calibrated=list(record.value),
                             measurement_scaled_not_calibrated=target.tolist())
            for method, prediction in (('persistence', persistent), ('frozen', fixed), ('online', pred)):
                error = (prediction - target) * SCALE
                rows[(method, 'all')].append(error)
                rows[(method, phase)].append(error)
    OUT.mkdir(parents=True, exist_ok=True)
    result = metrics(rows)
    with (OUT / 'metrics.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=['method','phase','channel','count','rmse','bias','abs_p99'])
        writer.writeheader()
        writer.writerows(result)
    cost = {}
    for name, values in timing.items():
        x = np.asarray(values, dtype=float) / 1000
        cost[name] = dict(unit='microseconds', count=len(x), p50=float(np.quantile(x,.5)),
                          p95=float(np.quantile(x,.95)), p99=float(np.quantile(x,.99)), max=float(x.max()))
    sources = ['experiments/v70_d04_review.py', 'policy/v70_lml.py',
               'docs/V70/D04_轨迹评估协议.md']
    source_hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in sources}
    summary = dict(scope='historical development simulation, offline diagnostic only',
                   train_parents=24, evaluation_parents=24, train_samples=f.shape[1],
                   evaluation_samples=len(rows[('online','all')]),
                   input_files=paths, source_sha256=source_hashes,
                   numpy_version=np.__version__, first_prediction=first, timing=cost,
                   limitation='numerical scaling is not calibrated sensor whitening; command is target proxy')
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    print(json.dumps({k:v for k,v in summary.items() if k != 'input_files'}, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
