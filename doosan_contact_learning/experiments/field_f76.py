"""Offline preflight for synchronized calibration exports. Never issues commands."""
import argparse
import csv
from pathlib import Path
import numpy as np
from .peg_factorial import CFG, ROOT, record_run, save

HEADER = ('split mount_id run_id frame_id phase source_ref calibration_ref clock_ref '
          'sample_s arrival_s decision_s command_s feedback_s visible '
          'camera_x_mm camera_y_mm ref_x_mm ref_y_mm grasp_x_mm grasp_y_mm '
          'fx_n fy_n fz_n mx_nm my_nm mz_nm rx_mm ry_mm rz_mm missing_reason').split()


def analyze(rows):
    mounts,seen,prior = {},set(),{}
    result = []
    for r in rows:
        mount,run = r['mount_id'],r['run_id']
        key = mount,run,r['frame_id']
        if not all(key) or key in seen or r['split'] not in ('fit','check'):
            raise ValueError('invalid split or duplicate/missing frame')
        if mounts.setdefault(mount,r['split'])!=r['split']:
            raise ValueError('mount reused across splits')
        seen.add(key)
        out = {k:r[k] for k in HEADER[:8]+['missing_reason']}
        if r['missing_reason']:
            result.append(out)
            continue
        if not all(r[k].strip() for k in HEADER[:8]) or r['visible'] not in ('0','1'):
            raise ValueError('missing provenance or invalid visibility')
        def values(keys):
            x = np.array([float(r[k]) for k in keys.split()])
            if not np.isfinite(x).all():
                raise ValueError('nonfinite sample')
            return x
        sample,arrival,use,command,feedback = values('sample_s arrival_s decision_s command_s feedback_s')
        if not sample<=arrival<=use or command>feedback or sample<=prior.get((mount,run),-np.inf):
            raise ValueError('unsynchronized or unordered frame')
        prior[mount,run] = sample
        f = values('fx_n fy_n fz_n')
        m = values('mx_nm my_nm mz_nm')
        arm = values('rx_mm ry_mm rz_mm')*.001
        ref = values('ref_x_mm ref_y_mm')
        grasp = values('grasp_x_mm grasp_y_mm')
        out.update(visible=r['visible'],sensor_lag_ms=1000*(arrival-sample),
                   feedback_lag_ms=1000*(feedback-command),grasp_offset_mm=np.linalg.norm(grasp))
        if r['visible']=='1':
            out['camera_error_mm'] = np.linalg.norm(values('camera_x_mm camera_y_mm')-ref)
        out.update(zip(('tip_mx_nm','tip_my_nm','tip_mz_nm'),m-np.cross(arm,f)))
        result.append(out)
    return result


def run(source=None):
    with record_run('field_f76',CFG) as rec:
        with (rec.path/'template.csv').open('w') as f:
            csv.writer(f).writerow(HEADER)
        with (ROOT/'docs/fixture_measurements.csv').open() as f:
            channels = list(csv.DictReader(f))
        checked = []
        if source:
            with source.open(encoding='utf-8-sig') as f:
                reader = csv.DictReader(f)
                if reader.fieldnames!=HEADER:
                    raise ValueError('use the synchronized export header')
                checked = analyze(reader)
            if not checked:
                raise ValueError('empty input')
            save(rec.path/'residuals.csv',checked)
        rec.summary.update(rows=len(checked),missing=sum(bool(r['missing_reason']) for r in checked),
                           channels=len(channels),verified=sum(bool(c['verified_resolution'].strip()) for c in channels),
                           action_release=False,training=False)
    print(rec.path)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--source',type=Path)
    run(parser.parse_args().source)
