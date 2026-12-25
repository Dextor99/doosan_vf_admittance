"""Offline inspection of the two supplied D-part assets, in native coordinates."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT/'model'
TOL = 5e-5


def read_assets():
    stl = (ASSETS/'model1.stl').read_bytes()
    ply = (ASSETS/'model2.ply').read_bytes()
    n = int.from_bytes(stl[80:84],'little')
    if len(stl)!=84+50*n:
        raise ValueError('expected binary STL')
    triangles = np.frombuffer(stl,offset=84,dtype='3<f4,(3,3)<f4,<u2')['f1'].astype(float)
    header,body = ply.split(b'end_header\n',1)
    lines = header.decode('ascii').splitlines()
    if (lines[:2]!=['ply','format binary_little_endian 1.0'] or
            lines[-6:]!=['property float '+k for k in ('x','y','z','nx','ny','nz')]):
        raise ValueError('unexpected PLY schema')
    cloud = np.frombuffer(body,dtype='<f4').reshape(-1,6)
    if f'element vertex {len(cloud)}' not in lines or not np.isfinite(cloud).all():
        raise ValueError('invalid PLY vertices')
    return triangles,cloud[:,:3].astype(float),dict(stl=sha256(stl).hexdigest(),ply=sha256(ply).hexdigest())


def distances(points,triangles):
    # Minimum distance to face interior or any boundary segment, in source frame.
    a,b,c = triangles.transpose(1,0,2)
    normal = np.cross(b-a,c-a)
    normal /= np.linalg.norm(normal,axis=1)[:,None]
    def dot(x,y):
        return np.einsum('...i,...i->...',x,y)
    result = []
    for block in np.array_split(points, max(1,len(points)//256)):
        p = block[:,None,:]
        inside = np.ones((len(block),len(a)),bool)
        d2 = np.full(inside.shape,np.inf)
        for u,v in ((a,b),(b,c),(c,a)):
            edge = v-u
            diff = p-u
            inside &= dot(diff,np.cross(normal,edge))>=0
            frac = np.clip(dot(diff,edge)/dot(edge,edge),0,1)
            gap = diff-frac[:,:,None]*edge
            d2 = np.minimum(d2,dot(gap,gap))
        result.extend(np.sqrt(np.where(inside,dot(p-a,normal)**2,d2).min(axis=1)))
    return np.array(result)


def inspect():
    tri,cloud,hashes = read_assets()
    vertices,ids = np.unique(tri.reshape(-1,3),axis=0,return_inverse=True)
    edges = Counter((int(i),int(j)) for face in ids.reshape(-1,3)
                    for i,j in zip(face,np.roll(face,-1)))
    if any(n!=1 or edges[j,i]!=1 for (i,j),n in edges.items()):
        raise ValueError('open, inconsistent or nonmanifold edge')
    v = np.unique(np.round(vertices,4),axis=0)+0.
    size = np.ptp(v,axis=0)
    np.testing.assert_allclose(size,[62,86,40],atol=TOL,rtol=0)
    center = size[:2]/2
    faces = []
    for z in (0,size[2]):
        pts = v[v[:,2]==z,:2]
        ring = abs(np.linalg.norm(pts-center,axis=1)-25)<.0001
        if ring.sum()!=48:
            raise ValueError('unexpected bore')
        hull = pts[~ring]
        faces.append(hull[np.argsort(np.arctan2(*(hull-center).T[::-1]))])
    np.testing.assert_array_equal(*faces)
    outline = faces[0]
    np.testing.assert_array_equal(outline,[[0,0],[45,0],[62,17],[62,69],[45,86],[0,86]])
    holes = []
    for y in (10,76):
        for z in (8,32):
            radial = np.linalg.norm(v[:,1:]-[y,z],axis=1)
            for x in (0,8):
                if np.sum((v[:,0]==x)&(abs(radial-4)<.0001))!=36:
                    raise ValueError('unexpected lateral bore')
            if not np.any((v[:,0]==8)&(radial==0)):
                raise ValueError('missing end center')
            holes.append([y,z])
    d = distances(cloud,tri)
    return dict(source_sha256=hashes,units='native',size_xyz=size.tolist(),
                stl_faces=len(tri),stl_vertices=len(vertices),ply_points=len(cloud),
                outer_xy=outline.tolist(),bore_axis_xy=center.tolist(),bore_radius=25,
                bore_segments=48,side_blind_yz=holes,side_radius=4,side_depth_x=8,
                volume=float(np.linalg.det(tri).sum()/6),
                cloud_to_stl_p95_max=np.percentile(d,[95,100]).tolist())


def plot(data,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
    fig,(ax,side)=plt.subplots(1,2,figsize=(10.5,5.6),gridspec_kw={'width_ratios':[1,1.35]})
    for x in (ax,side):
        x.set_aspect('equal')
        x.spines[['right','top']].set_visible(False)
        x.tick_params(colors='#36566a')
    style=dict(facecolor='#cfe8e5',edgecolor='#126660',lw=2)
    ax.add_patch(Polygon(data['outer_xy'],**style))
    ax.add_patch(Circle(data['bore_axis_xy'],25,fc='white',ec='#126660',lw=1.6))
    ax.plot(31,43,'+',color='#126660')
    ax.text(31,48,'Ø50',ha='center',fontsize=13)
    ax.text(31,36,'(31, 43)',ha='center')
    ax.set(xlim=(-3,67),ylim=(-3,90),xticks=[0,31,45,62],yticks=[0,17,43,69,86],
           xlabel='X',ylabel='Y',title='XY   |   Z = 40')
    side.add_patch(Polygon([[0,0],[86,0],[86,40],[0,40]],**style))
    for yz in data['side_blind_yz']:
        side.add_patch(Circle(yz,4,fc='white',ec='#126660'))
    side.text(43,20,'4 × Ø8    深 8',ha='center',va='center',fontsize=13)
    side.set(xlim=(-3,89),ylim=(-3,44),xticks=[0,10,43,76,86],yticks=[0,8,20,32,40],
             xlabel='Y',ylabel='Z',title='YZ   |   X = 0')
    fig.suptitle('model1.stl    /    外轮廓与孔位',y=.97,fontsize=16)
    fig.text(.62,.12,'原始模型坐标   ·   圆孔按拟合直径标注',color='#36566a',ha='center')
    fig.subplots_adjust(top=.84,bottom=.13,wspace=.28)
    fig.savefig(path,dpi=150)
    plt.close(fig)


if __name__=='__main__':
    out = Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=False)
    data = inspect()
    print(json.dumps(data,indent=2))
    (out/'geometry.json').write_text(json.dumps(data,indent=2)+'\n')
    plot(data,out/'profile.png')
