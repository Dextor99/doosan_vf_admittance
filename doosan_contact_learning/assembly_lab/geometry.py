"""Build one MuJoCo body per part. Positions supplied by the editor are world poses."""
from functools import lru_cache
import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .design import COLORS, ROOT
from .meshes import cap_pieces, inspect_mesh, sketch_pieces


def vector(values):
    return " ".join("%.12g" % x for x in np.ravel(values))


def length(mm):
    return vector(np.asarray(mm)*.001)


def rotation(deg):
    return Rotation.from_euler("xyz", deg, degrees=True)


def quaternion(r):
    return np.roll(r.as_quat(), 1)


def prism(points, z):
    return [(x, y, z) for x, y in points]


@lru_cache(maxsize=1)
def profile():
    config = json.loads((ROOT/"configs/d_outer_62x86_v1.json").read_text())
    p = np.array(config["outline_xy_mm"])
    edges = np.roll(p, -1, axis=0)-p
    n = edges[:, [1, 0]] * [1, -1]
    n = n / np.linalg.norm(n, axis=1)[:, None]
    return n, (p*n).sum(axis=1)


def offset(gap):
    n, distance = profile()
    return np.array([np.linalg.solve(n[[i-1, i]], distance[[i-1, i]]+gap) for i in range(len(n))])


def rim_pieces(size):
    x, y, gap, depth, bevel = size
    a, b = x/2, y/2
    wall, mouth = offset(gap), offset(gap+bevel)
    if bevel >= depth or np.any(mouth.max(0) >= [a, b]):
        raise ValueError("槽框外形须大于入口，倒角须小于槽深")
    # Extend each bisector to the rectangular outside. Include its two right corners.
    u = offset(b-profile()[1][0])[1, 0]
    v = -offset(a-profile()[1][2])[2, 1]
    if not 0 < u < a or not 0 < v < b:
        raise ValueError("槽框长宽比超出建模范围")
    outer = [(-a, -b), (u, -b), (a, -v), (a, v), (u, b), (-a, b)]
    for i in range(6):
        j = (i+1) % 6
        out = [outer[i], outer[j]]
        if i in (1, 3):
            out.append((a, -b if i == 1 else b))
        h = depth/2
        yield (prism(out, -h)+prism(out, h)+prism(wall[[i, j]], -h)
               + prism(wall[[i, j]], h-bevel)+prism(mouth[[i, j]], h))


def build_shape(p, body, asset, files, index):
    rgb = [int(COLORS[p.color][i:i+2], 16)/255 for i in (1, 3, 5)]
    common = dict(rgba=vector([*rgb, 1]), density=str(p.density),
                  condim="4" if p.torsion else "3" if p.friction else "1",
                  friction=vector([p.friction, .001*p.torsion, 0]))

    def geom(kind, **attrs):
        return ET.SubElement(body, "geom", type=kind, **{**common, **attrs})

    def convex(vertices, **attrs):
        name = f"piece{len(asset)}"
        ET.SubElement(asset, "mesh", name=name, vertex=length(vertices), inertia="convex")
        geom("mesh", mesh=name, **attrs)

    if p.shape == "profile":
        for vertices in sketch_pieces(p.outline, p.size[0]):
            convex(vertices)
    elif p.shape == "box":
        geom("box", size=length(np.array(p.size)/2))
    elif p.shape == "sphere":
        geom("sphere", size=length(p.size[0]/2))
    elif p.shape == "cylinder":
        d, h, c = p.size
        if c == 0:
            geom("cylinder", size=length([d/2, h/2]))
        elif c >= min(d/2, h):
            raise ValueError("倒角须小于圆柱半径及高度")
        else:
            convex([(r*np.cos(t), r*np.sin(t), z) for r, z in
                    [(d/2, -h/2), (d/2, h/2-c), (d/2-c, h/2)] for t in np.arange(64)*np.pi/32])
    elif p.shape == "frame":
        x, y, w, d, h = p.size
        if w >= x or d >= y:
            raise ValueError("矩形孔须小于外框")
        for sign in (-1, 1):
            geom("box", size=length([(x-w)/4, y/2, h/2]), pos=length([sign*(x+w)/4, 0, 0]))
            geom("box", size=length([w/2, (y-d)/4, h/2]), pos=length([0, sign*(y+d)/4, 0]))
    elif p.shape == "ring":
        outer, inner, h, c = p.size
        if inner+2*c >= outer or c >= h:
            raise ValueError("内孔及倒角须小于套筒外径，倒角须小于高度")
        # The polygon apothem is the nominal radius. Reuse the sector mesh at each angle.
        section = [(outer/2, -h/2), (outer/2, h/2), (inner/2+c, h/2), (inner/2, -h/2)]
        if c:
            section.append((inner/2, h/2-c))
        vertices = [(r, s*r*np.tan(np.pi/48), z) for r, z in section for s in (-1, 1)]
        name = f"sector{index}"
        ET.SubElement(asset, "mesh", name=name, vertex=length(vertices), inertia="convex")
        for i in range(48):
            geom("mesh", mesh=name, euler=f"0 0 {i*360/48}")
    elif p.shape == "rim":
        for vertices in rim_pieces(p.size):
            convex(vertices)
    elif p.shape == "mesh":
        raw, tri, _, closed = inspect_mesh(p.mesh)
        name = f"asset{index}"
        files[name+".stl"] = raw
        ET.SubElement(asset, "mesh", name=name, file=name+".stl",
                      scale=length(p.size*3), inertia="exact" if closed else "convex")
        # Visual and inertia come from the original mesh even with split collision.
        geom("mesh", mesh=name, contype="0", conaffinity="0", group="1")
        if p.collision == "cap":
            for piece in cap_pieces(p.mesh):
                convex(np.asarray(piece)*p.size[0], group="3", density="0")
        else:
            vertices = np.unique(tri.reshape(-1, 3), axis=0)
            hull = ConvexHull(vertices)
            convex(vertices[hull.vertices]*p.size[0], group="3", density="0")


def compile_design(design):
    design.validate()
    root = ET.Element("mujoco", model="assembly")
    ET.SubElement(root, "compiler", angle="degree", alignfree="false", autolimits="true")
    ET.SubElement(root, "option", timestep=str(design.step_ms/1000), gravity=vector(design.gravity),
                  impratio=str(design.impratio), noslip_iterations="5" if design.noslip else "0",
                  cone="elliptic", solver="Newton", iterations="60", tolerance="1e-10", integrator="Euler")
    ET.SubElement(ET.SubElement(root, "default"), "geom", solref=vector([design.contact_ms/1000, design.ratio]),
                  solimp=".9 .97 .0003")
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", type="skybox", builtin="gradient", rgb1=".035 .067 .115",
                  rgb2=".125 .19 .265", width="128", height="768")
    world = ET.SubElement(root, "worldbody")
    for direction, diffuse in [(".45 .35 -1", ".5 .5 .52"), ("-.6 -.5 -.35", ".3 .33 .38")]:
        ET.SubElement(world, "light", directional="true", dir=direction, diffuse=diffuse,
                      specular=".24 .25 .28", castshadow="false")
    bodies, files = {}, {}
    order = sorted(enumerate(design.parts), key=lambda item: item[1].mode == "child")
    for i, p in order:
        parent, xyz, rot = world, np.array(p.pos), rotation(p.angles)
        driven = p.mode == "drive"
        if p.mode == "child":
            parent = bodies[p.parent]
            base = design.parts[p.parent]
            inv = rotation(base.angles).inv()
            xyz, rot = inv.apply(xyz-base.pos), inv*rot
            driven = base.mode == "drive"
        body = ET.SubElement(parent, "body", name=f"p{i}", pos=length(xyz),
                             quat=vector(quaternion(rot)), gravcomp=str(int(driven)))
        bodies[i] = body
        if p.mode in ("free", "drive"):
            ET.SubElement(body, "freejoint")
        if p.mode in ("hinge", "slide"):
            limits = vector(p.limits) if p.mode == "hinge" else length(p.limits)
            ET.SubElement(body, "joint", type=p.mode, axis=vector(p.axis), pos=length(p.pivot),
                          range=limits, damping=str(p.drag),
                          solreflimit=vector([design.contact_ms/1000, design.ratio]))
        build_shape(p, body, asset, files, i)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=files)
    for i, p in enumerate(design.parts):
        body = model.body(f"p{i}")
        if p.mass:
            model.body_inertia[body.id] *= p.mass / model.body_mass[body.id]
            model.body_mass[body.id] = p.mass
    mj.mj_setConst(model, mj.MjData(model))
    model.vis.global_.offwidth = 1600
    model.vis.global_.offheight = 1200
    model.vis.global_.ipd = 0
    model.vis.quality.offsamples = 4
    model.vis.quality.numslices = 80
    model.vis.headlight.ambient[:] = .35
    model.vis.headlight.diffuse[:] = .36
    model.vis.headlight.specular[:] = .28
    model.vis.map.znear = .002
    model.vis.map.zfar = 100
    return model
