"""Independent conservative vertex containment using native collision polygons."""
from assembly_lab.geometry import offset
import csv

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from assembly_lab.design import Design
from assembly_lab.meshes import cap_pieces
from assembly_lab.protocols import STORE
from assembly_lab.studies import table, file_hash
from .v70_sixd_audit import BASE


def sections(design):
    # Extract vertices from the actual cap decomposition instead of nominal circles.
    points = np.unique(np.vstack(cap_pieces(design.parts[3].mesh))[:,:2],axis=0)
    inner = points[np.linalg.norm(points,axis=1)<28]
    if len(points)!=54 or len(inner)!=48:
        raise ValueError("unexpected STL profile")
    hull = ConvexHull(points)
    outer = points[hull.vertices]
    vertices = np.array([[x,y,z] for x,y in outer for z in (-20.,20.)])
    diameter, height, bevel = design.parts[2].size
    pillar = np.array([[r*np.cos(t),r*np.sin(t),z]
                       for t in np.arange(64)*np.pi/32
                       for r,z in [(diameter/2,0),(diameter/2,height-bevel),(diameter/2-bevel,height)]])
    return vertices,ConvexHull(offset(design.parts[1].size[2])).equations,ConvexHull(inner).equations,pillar


def margins(q, parts):
    vertices,rim,bore,pillar = parts
    rotation = Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()
    center = q[:,None,:3]*1000
    world = vertices @ rotation.transpose(0,2,1)+center
    outer = -(world[:,:,:2] @ rim[:,:2].T+rim[:,2]).max()
    # Support of the polygonal post at the two straight endpoints and chamfer.
    # Chunking bounds intermediate memory for the 48 by 192 vertex comparisons.
    inner = np.inf
    for i in range(0,len(q),32):
        local = (pillar-center[i:i+32]) @ rotation[i:i+32]
        inner = min(inner,-(local[:,:,:2] @ bore[:,:2].T+bore[:,2]).max())
    return float(outer),float(inner)


def inspect(path):
    output = []
    with path.open(encoding="utf-8-sig") as stream:
        for i,row in enumerate(csv.DictReader(stream)):
            folder = STORE/row["folder"]
            if i%4==0:
                if file_hash(folder/"report.json")!=row["report_sha256"]:
                    raise ValueError("modified report")
                design = Design.load(folder/"scene.json")
                parts = sections(design)
            r = int(row["release_index"])
            if not r:
                continue
            with np.load(folder/f"trial_{i%4+1:03d}.npz") as f:
                q = f["qpos"][r-299:r+301]
                if len(q)!=600:
                    raise ValueError("incomplete seating window")
                outer,inner = margins(q,parts)
                output.append(dict(folder=folder.name,method=row["method"],reason=row["reason"],
                                   outer_mm=outer,inner_mm=inner,reserve=min(outer,inner)>=.1))
    table(BASE/(path.stem+"_geometry.csv"),output)
    print(len(output),"released,",sum(r["reserve"]!=(r["reason"]=="ok") for r in output),
          "disagreements with overall acceptance")
    for reason in sorted({r["reason"] for r in output}):
        subset = [r for r in output if r["reason"]==reason]
        print(reason,len(subset),min(r["outer_mm"] for r in subset),min(r["inner_mm"] for r in subset))


if __name__=="__main__":
    inspect(BASE/"gate_all.csv")
