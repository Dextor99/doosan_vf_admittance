"""Parametric D-part fixture design study. Native CAD units in mm, Z=0 seat."""
from pathlib import Path
import json
import math
import sys
import os
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VERSION = {'1':1,'2':2}[os.getenv('D_FIXTURE_VERSION','1')]
CFG = json.loads((ROOT/f'configs/d_fixture_concept_v{VERSION}.json').read_text())
PART = json.loads((ROOT/'configs'/CFG['part']).read_text())
P = np.array(PART['outline_xy_mm'],dtype=float)
E = np.roll(P,-1,axis=0)-P
N = E[:,[1,0]]*[1,-1]
N /= np.linalg.norm(N,axis=1,keepdims=True)
D = (P*N).sum(1)
G = CFG['wall_normal_offset']
Z = CFG['depth']
R = CFG['post_diameter']/2
H = CFG['post_height']
C = CFG['post_chamfer_45']
LIP = CFG['rim_chamfer_45']
BORE = PART['bore_vertex_radius_mm']


def offset(g):
    return np.array([np.linalg.solve(N[[i-1,i]],D[[i-1,i]]+g) for i in range(len(P))])


def margins(x,y,deg,entry=False):
    a = math.radians(deg)
    rot = np.array([[math.cos(a),math.sin(a)],[-math.sin(a),math.cos(a)]])
    outer = np.min(D+G+(LIP if entry else 0)-((P@rot+[x,y])@N.T).max(axis=0))
    inner = BORE-R+(C if entry else 0)-math.hypot(x,y)
    return float(outer),inner


def yaw_limit(entry):
    lo,hi = 0.,15.
    if not margins(0,0,lo,entry)[0]>0>margins(0,0,hi,entry)[0]:
        raise ValueError('angle interval does not bracket contact')
    for _ in range(50):
        mid = (lo+hi)/2
        if margins(0,0,mid,entry)[0]>=0:
            lo = mid
        else:
            hi = mid
    return lo


def analysis():
    return dict(wall_xy_mm=offset(G).tolist(),mouth_xy_mm=offset(G+LIP).tolist(),
                yaw_straight_deg=yaw_limit(False),yaw_mouth_deg=yaw_limit(True),
                inner_clearance_mm=BORE-R,entry_inner_clearance_mm=BORE-R+C,
                mesh_min_clearance_mm=BORE*math.cos(math.pi/48)-R,
                examples=[dict(xy_yaw=s,straight_outer_inner=margins(*s),
                               entry_outer_inner=margins(*s,entry=True))
                          for s in ([(3,0,0),(6,0,0),(0,0,6),(0,0,7.5),(3,0,-6)] if VERSION == 1
                                    else [(2,0,0),(3,0,0),(4,0,0),(0,0,5),(2,0,-3)])])


def generate(out):
    import cadquery as cq
    def plane(z=0):
        return cq.Workplane('XY',origin=(0,0,z))

    def round_cut(obj,xy,z,r,h):
        return obj.cut(plane(z).pushPoints(xy).circle(r).extrude(h))

    def profile(z,p):
        return plane(z).polyline([tuple(v) for v in p]).close()

    def post(h,c):
        solid = plane().circle(R).extrude(h).edges('>Z').chamfer(c)
        solid = solid.union(plane(-6).circle(10).extrude(6))
        return round_cut(solid,[(0,0)],-7,2.5,17)

    bx,by,t = CFG['plate_xyz']
    rx,ry = CFG['rim_xy']
    bolts,pins = CFG['bolt_xy'],CFG['datum_pin_xy']
    base = plane(-t).rect(bx,by).extrude(t)
    for z,r,h in [(-t-1,3.3,t+2),(-t-1,6,8),(-6.5,10,7)]:
        base = round_cut(base,[(0,0)],z,r,h)
    base = round_cut(base,bolts,-t-1,2.1,t+2)
    base = round_cut(base,pins,-10,3,11)
    ring = plane().rect(rx,ry).extrude(Z)
    inner = profile(-1,offset(G)).extrude(Z+2)
    # Ruled loft of corresponding supporting-line intersections at the two heights.
    flare = profile(Z-LIP,offset(G)).workplane(offset=LIP).polyline(
        [tuple(v) for v in offset(G+LIP)]).close().loft(ruled=True)
    ring = ring.cut(inner).cut(flare)
    ring = round_cut(ring,bolts,-1,2.75,Z+2)
    ring = round_cut(ring,bolts,Z-6,5.25,7)
    ring = round_cut(ring,pins[:1],-1,3,Z+2)
    ring = ring.cut(plane(-1).center(*pins[1]).slot2D(8,6,90).extrude(Z+2))
    part = profile(0,P).extrude(PART['height_mm']).cut(plane(-1).circle(BORE).extrude(42))
    for y in (-33,33):
        for z in (8,32):
            part = part.cut(cq.Workplane('YZ',origin=(-32,y,z)).circle(4).extrude(9))
    pieces = {'base':base,'rim':ring,'post_H30_C2':post(H,C),'part_reference':part}
    for h,c in CFG['optional_posts_height_chamfer']:
        pieces[f'post_H{h}_C{str(c).replace(".","p")}'] = post(h,c)
    out.mkdir(parents=True,exist_ok=False)
    volumes = {}
    for name,body in pieces.items():
        if not body.val().isValid() or len(body.solids().vals())!=1:
            raise ValueError(name)
        path = out/(name+'.step')
        cq.exporters.export(body,str(path))
        loaded = cq.importers.importStep(str(path)).val()
        if not loaded.isValid() or abs(loaded.Volume()-body.val().Volume())>1e-4:
            raise ValueError('STEP verification '+name)
        volumes[name] = body.val().Volume()
    for name,body in pieces.items():
        if name.startswith('post'):
            for target in (base,ring,part):
                if body.val().intersect(target.val()).Volume()>1e-5:
                    raise ValueError(name+' overlap')
    for a,b in [(base,ring),(part,base),(part,ring)]:
        if a.val().intersect(b.val()).Volume()>1e-5:
            raise ValueError('solid interference')
    for filename,names in [('fixture',['base','rim','post_H30_C2']),
                           ('seated',['base','rim','post_H30_C2','part_reference'])]:
        assembly = cq.Assembly()
        for name,color in zip(names,['slategray','teal','orange','lightblue']):
            assembly.add(pieces[name],name=name,color=cq.Color(color))
        dest = str(out/(filename+'.step'))
        assembly.export(dest)
        if len(cq.importers.importStep(dest).solids().vals())!=len(names):
            raise ValueError('STEP assembly count')
    (out/'checks.json').write_text(json.dumps(dict(analysis(),volumes_mm3=volumes,
                cadquery=cq.__version__),indent=2)+'\n')


if __name__=='__main__':
    if len(sys.argv)==1:
        print(json.dumps(analysis(),indent=2))
    else:
        generate(Path(sys.argv[1]))
