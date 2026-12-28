"""Import only triangle data. Project files never refer to external asset paths."""
from base64 import b64decode, b64encode
from functools import lru_cache
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from scipy.spatial import ConvexHull

from .design import Part, ROOT

STL = np.dtype("3<f4,(3,3)<f4,<u2")
LIMIT = 200_000


def triangles(raw):
    n = int.from_bytes(raw[80:84], "little")
    if len(raw) == 84 + n*50:
        return np.frombuffer(raw, offset=84, dtype=STL)["f1"].astype(float)
    vertices = [line.split()[1:4] for line in raw.decode("ascii").splitlines()
                if line.strip().lower().startswith("vertex ")]
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3)


def read_obj(path):
    vertices, faces = [], []
    for line in path.read_text(encoding="utf8", errors="replace").splitlines():
        fields = line.partition("#")[0].split()
        if fields[:1] == ["v"]:
            vertices.append(tuple(map(float, fields[1:4])))
        if fields[:1] == ["f"]:
            ids = [int(s.split("/")[0]) for s in fields[1:]]
            if len(ids) < 3 or any(i == 0 or abs(i) > len(vertices) for i in ids):
                raise ValueError("OBJ 面索引无效")
            poly = [vertices[i-1 if i > 0 else i] for i in ids]
            for i in range(2, len(poly)):
                faces.append((poly[0], poly[i-1], poly[i]))
    return np.asarray(faces)


def read_step(path):
    python = ROOT / (".tmp/cad-win/Scripts/python.exe" if sys.platform == "win32"
                     else "outputs/fixture_env/bin/python")
    if not python.exists():
        raise ValueError(f"STEP 需要 CadQuery 解释器 {python}，安装命令见手册")
    with tempfile.TemporaryDirectory() as folder:
        stl = Path(folder)/"part.stl"
        code = """import sys
import cadquery as cq
shape = cq.importers.importStep(sys.argv[1])
cq.exporters.export(shape, sys.argv[2], tolerance=0.02, angularTolerance=0.10)
"""
        try:
            subprocess.run([str(python), "-I", "-c", code, str(path.resolve()), str(stl)],
                           capture_output=True, timeout=90, check=True)
        except (subprocess.SubprocessError, OSError) as exc:
            raise ValueError("STEP 转换失败，请检查实体或 CadQuery 环境") from exc
        return triangles(stl.read_bytes())


def imported(path):
    path = Path(path)
    suffix = path.suffix.lower()
    if suffix == ".stl":
        tri = triangles(path.read_bytes())
    elif suffix == ".obj":
        tri = read_obj(path)
    elif suffix in (".step", ".stp"):
        tri = read_step(path)
    else:
        raise ValueError("支持 STL、OBJ 和 STEP / STP")
    if not 4 <= len(tri) <= LIMIT or tri.shape[1:] != (3, 3) or not np.isfinite(tri).all():
        raise ValueError(f"需要 4–{LIMIT} 个有效三角面")
    lo, hi = tri.min((0, 1)), tri.max((0, 1))
    tri = tri - (lo + hi)/2
    records = np.zeros(len(tri), dtype=STL)
    records["f1"] = tri
    raw = bytes(80) + len(tri).to_bytes(4, "little") + records.tobytes()
    return Part(path.stem[:80], "mesh", (1,), color="琥珀",
                mesh=b64encode(raw).decode("ascii")).set_material("铝合金")


@lru_cache(maxsize=6)
def inspect_mesh(encoded):
    raw = b64decode(encoded, validate=True)
    if not 4 <= int.from_bytes(raw[80:84], "little") <= LIMIT:
        raise ValueError("无效网格")
    tri = triangles(raw)
    if not np.isfinite(tri).all() or np.linalg.matrix_rank(tri.reshape(-1, 3)-tri[0, 0]) < 3:
        raise ValueError("需要有厚度的三维模型")
    _, ids = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    ids = ids.reshape(-1, 3)
    edges = np.stack([ids, np.roll(ids, 1, axis=1)], axis=-1).reshape(-1, 2)
    ordered = np.sort(edges, axis=1)
    _, inv, count = np.unique(ordered, axis=0, return_inverse=True, return_counts=True)
    closed = bool(np.all(count == 2) and np.all(np.bincount(inv.ravel(), np.sign(edges[:, 0]-edges[:, 1])) == 0))
    return raw, tri, np.ptp(tri, axis=(0, 1)), closed


@lru_cache(maxsize=6)
def cap_pieces(encoded):
    """Extrude a flat upper face. Merge only adjacent triangles whose union is convex."""
    _, tri, span, _ = inspect_mesh(encoded)
    top = tri[np.all(np.isclose(tri[:, :, 2], tri[:, :, 2].max(), atol=1e-6), axis=1), :, :2]
    if not 1 <= len(top) <= 1000:
        raise ValueError("沿 Z 拉伸需要水平顶面（1–1000 个三角形），请改用凸包或简化模型")
    return convex_prisms(top, span[2])


def convex_prisms(top, thickness):
    vertices, ids = np.unique(top.reshape(-1, 2), axis=0, return_inverse=True)
    def area(p):
        return .5 * abs(np.sum(p[:, 0] * np.roll(p[:, 1], 1) - p[:, 1] * np.roll(p[:, 0], 1)))
    cells = [set(row) for row in ids.reshape(-1, 3) if area(vertices[row]) > 1e-10]
    if not cells:
        raise ValueError("顶面退化，不能拉伸")
    output = []
    while cells:
        cell = cells.pop()
        for i in range(len(cells)-1, -1, -1):
            other = cells[i]
            if len(cell & other) != 2:
                continue
            joined = cell | other
            hull = ConvexHull(vertices[list(joined)])
            def volume(c):
                p = vertices[list(c)]
                return area(p) if len(c) == 3 else ConvexHull(p).volume
            if np.isclose(hull.volume, volume(cell)+volume(other), rtol=1e-9, atol=1e-9):
                cell = joined
                cells.pop(i)
        p = vertices[sorted(cell)]
        output.append([(x, y, z) for z in (-thickness/2, thickness/2) for x, y in p])
    return output

def sketch_pieces(outline, thickness):
    """Ear-clip a simple XY polygon, rejecting crossing, touching and degenerate edges."""
    if not 3 <= len(outline) <= 128:
        raise ValueError("草图需要 3–128 个顶点")
    v = np.asarray(outline, dtype=float)
    if v.shape != (len(outline), 2) or not np.isfinite(v).all():
        raise ValueError("请输入有效的 XY 坐标")
    n = len(v)
    if len(np.unique(v, axis=0)) != n:
        raise ValueError("请删除重复顶点，首尾自动闭合")

    def orient(i, j, k):
        a, b = v[j]-v[i], v[k]-v[i]
        return a[0]*b[1]-a[1]*b[0]

    def crosses(i, j, a, b):
        lo = np.maximum(np.minimum(v[i], v[j]), np.minimum(v[a], v[b]))
        hi = np.minimum(np.maximum(v[i], v[j]), np.maximum(v[a], v[b]))
        return (np.all(lo <= hi) and orient(i, j, a)*orient(i, j, b) <= 0
                and orient(a, b, i)*orient(a, b, j) <= 0)

    for i in range(n):
        if abs(orient(i-1, i, (i+1) % n)) < 1e-9:
            raise ValueError("请删除相邻直线段之间的多余点")
        for j in range(i+2, n):
            if (j+1) % n != i and crosses(i, i+1, j, (j+1) % n):
                raise ValueError("轮廓不能自交")
    ids = list(range(n))
    if sum(orient(0, i-1, i) for i in range(2, n)) < 0:
        ids.reverse()
    triangles = []
    while len(ids) >= 3:
        for t, j in enumerate(ids):
            i, k = ids[t-1], ids[(t+1) % len(ids)]
            if orient(i, j, k) <= 1e-9:
                continue
            if any(min(orient(i, j, b), orient(j, k, b), orient(k, i, b)) >= -1e-9
                   for b in ids if b not in (i, j, k)):
                continue
            triangles.append(v[[i, j, k]])
            ids.pop(t)
            break
        else:
            raise ValueError("轮廓退化，请检查顶点顺序")
    return convex_prisms(np.array(triangles), thickness)
