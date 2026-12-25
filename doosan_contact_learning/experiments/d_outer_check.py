"""Static registration check only. The 2 mm offset and ±6° are historical test inputs."""
import json
from math import radians, sin, cos
import numpy as np
from .model_geometry import ROOT, inspect


def verify():
    cfg = json.loads((ROOT/'configs/d_outer_62x86_v1.json').read_text())
    data = inspect()
    p = np.asarray(cfg['outline_xy_mm'],float)
    origin = cfg['reference_in_mesh_mm']
    np.testing.assert_allclose(p+origin[:2],data['outer_xy'])
    np.testing.assert_allclose(origin[:2],data['bore_axis_xy'])
    np.testing.assert_allclose([*np.ptp(p,axis=0),cfg['height_mm']],data['size_xyz'])
    if cfg['units']!='mm' or cfg['axis']!='Z' or cfg['action_release']:
        raise ValueError('expected offline Z-axis profile')
    edges = np.roll(p,-1,axis=0)-p
    n = edges[:,[1,0]]*[1,-1]
    n /= np.linalg.norm(n,axis=1)[:,None]
    support = (p@n.T).max(0)
    np.testing.assert_allclose((p*n).sum(1),support)
    # Right and left support requirements give a lower bound on any uniform gap.
    angle = radians(6)
    right = 31*(cos(angle)-1)+26*sin(angle)
    left = 31*(cos(angle)-1)+43*sin(angle)
    gap = (left+right)/2
    move = np.array([(left-right)/2,0.])
    a = np.deg2rad(np.linspace(-6,6,1201))
    rot = np.stack([np.cos(a),np.sin(a),-np.sin(a),np.cos(a)],axis=1).reshape(-1,2,2)
    delta = (p@rot@n.T).max(axis=(0,1))-support
    # Evaluate the continuous interval including interior direction extrema.
    theta = np.arctan2(n[:,1],n[:,0])[:,None]-np.arctan2(p[:,1],p[:,0])
    sep = np.maximum(0,abs((theta+np.pi)%(2*np.pi)-np.pi)-angle)
    exact = (np.linalg.norm(p,axis=1)*np.cos(sep)).max(axis=1)-support
    np.testing.assert_allclose(delta,exact,atol=1e-9,rtol=0)
    np.testing.assert_allclose(max(exact+n@move),gap,atol=1e-9,rtol=0)
    return dict(scenario='hypothetical uniform offset, no active yaw correction',
                yaw_half_width_deg=6,edge_extra_mm=exact.tolist(),common_shift_mm=move.tolist(),
                minimum_uniform_offset_mm=gap,margin_at_legacy_2mm=2-gap)


if __name__=='__main__':
    print(json.dumps(verify(),indent=2))
