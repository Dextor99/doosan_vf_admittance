"""Serializable assembly in mm, degrees, seconds and SI loads. Meshes are embedded."""
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MATERIALS = {  # illustrative bulk density, sliding and torsional friction
    "铝合金": (2700, .32, .12), "钢": (7850, .4, .15), "黄铜": (8500, .3, .12),
    "尼龙": (1150, .22, .08), "橡胶": (1200, .85, .35), "木材": (650, .45, .15)
}
COLORS = {"琥珀": "#efaa43", "青绿": "#27a79d", "钛灰": "#869bb3",
          "冰蓝": "#68b2e0", "珊瑚": "#ea725a", "雾白": "#d9e4ec", "靛蓝": "#627bca"}
# Type -> title, dimension names, defaults in mm.
SHAPES = {
    "profile": ("草图拉伸", ("厚度 Z",), (16,)),
    "box": ("长方体", ("长 X", "宽 Y", "高 Z"), (40, 32, 18)),
    "cylinder": ("圆柱", ("直径", "高度", "顶倒角"), (24, 36, 0)),
    "sphere": ("球体", ("直径",), (24,)),
    "ring": ("套筒", ("外径", "内径", "高度", "内倒角"), (48, 26, 30, 1)),
    "frame": ("矩形孔板", ("外长", "外宽", "孔长", "孔宽", "板厚"), (80, 70, 44, 36, 20)),
    "rim": ("D 型槽框", ("外长", "外宽", "单边隙", "槽深", "倒角"), (110, 130, 3, 20, 1)),
    "mesh": ("导入模型", ("缩放倍数",), (1,)),
}
MODES = {"fixed": "固定", "free": "自由", "drive": "伺服", "hinge": "铰链", "slide": "滑轨", "child": "刚接"}
COLLISIONS = {"hull": "凸包", "cap": "沿 Z 拉伸顶面"}
DEMOS = {"grip": "双爪夹取与抬升", "lever": "杠杆冲击", "d": "D 型件 · V2 夹具", "press": "偏载压合", "drop": "自由落体", "peg": "倒角轴套", "empty": "空白装配"}
ZERO = (0., 0., 0.)


@dataclass
class Part:
    name: str
    shape: str
    size: tuple
    pos: tuple = ZERO
    angles: tuple = ZERO
    mode: str = "fixed"
    parent: int = -1
    color: str = "钛灰"
    material: str = "钢"
    density: float = 7850.
    friction: float = .4
    torsion: float = .15  # mm
    mass: float = 0.  # kg, zero = automatic
    travel: tuple = ZERO
    turn: tuple = ZERO
    duration: float = 1.
    travel2: tuple = ZERO
    turn2: tuple = ZERO
    duration2: float = 1.
    axis: tuple = (0., 1., 0.)
    pivot: tuple = ZERO
    limits: tuple = (-60., 60.)
    effort: float = 0.
    drag: float = .01
    stiffness: float = 4.  # N/mm
    angular_k: float = 3.  # Nm/rad
    damping: float = 1.
    velocity: tuple = ZERO
    spin: tuple = ZERO
    force: tuple = ZERO
    torque: tuple = ZERO
    mesh: str = ""
    collision: str = "hull"
    outline: tuple = ((-30, -25), (30, -25), (30, -10), (-12, -10), (-12, 25), (-30, 25))

    trajectory: tuple = ()  # duration_s, dx, dy, dz, rx, ry, rz in mm and degrees
    release_s: float = 0.

    def segments(self):
        return self.trajectory or ((self.duration, *self.travel, *self.turn),
                                   (self.duration2, *self.travel2, *self.turn2))

    def set_material(self, name):
        self.material = name
        self.density, self.friction, self.torsion = MATERIALS[name]
        return self

    def validate(self, parts):
        if not isinstance(self.name, str) or not self.name.strip() or len(self.name) > 80:
            raise ValueError("名称应为 1–80 个字符")
        if (self.shape not in SHAPES or self.color not in COLORS or self.mode not in MODES
                or self.material not in MATERIALS or self.collision not in COLLISIONS):
            raise ValueError("未知零件类型、材质、颜色或运动方式")
        if self.mode == "child" and (type(self.parent) is not int or not 0 <= self.parent < len(parts)
                                     or parts[self.parent].mode == "child"):
            raise ValueError("刚接需要选择一个独立的父件")
        if not isinstance(self.mesh, str) or bool(self.mesh) != (self.shape == "mesh"):
            raise ValueError("模型数据缺失或类型不符")
        for vector in (self.pos, self.angles, self.travel, self.turn, self.travel2, self.turn2,
                       self.axis, self.pivot, self.velocity,
                       self.spin, self.force, self.torque):
            numbers(vector, 3)
        numbers([self.release_s], 1)
        if self.release_s < 0:
            raise ValueError("释放时刻不能为负")
        validate_path(self.trajectory)
        numbers(self.limits, 2)
        numbers((self.effort, self.drag, self.duration2), 3)
        if not any(self.axis) or self.drag < 0 or self.duration2 <= 0 or not self.limits[0] < 0 < self.limits[1]:
            raise ValueError("轴向须非零，限位须跨过零点，时长为正且阻尼非负")
        if self.shape == "profile":
            for point in self.outline:
                numbers(point, 2)
        numbers(self.size, len(SHAPES[self.shape][1]))
        for key, x in zip(SHAPES[self.shape][1], self.size):
            if x < 0 or (x == 0 and "倒角" not in key and key != "单边隙"):
                raise ValueError(f"{key} 超出范围")
        numbers((self.mass, self.friction, self.torsion, self.density, self.duration,
                 self.stiffness, self.angular_k, self.damping), 8)
        if (min(self.mass, self.friction, self.torsion, self.damping) < 0
                or min(self.density, self.duration, self.stiffness, self.angular_k) <= 0):
            raise ValueError("质量、摩擦和阻尼不能为负，密度、时长和刚度须为正")


def numbers(v, n):
    if not isinstance(v, (list, tuple)) or len(v) != n or any(
            type(x) not in (float, int) or not math.isfinite(x) or abs(x) > 1e7 for x in v):
        raise ValueError(f"需要 {n} 个有效数值")


def validate_path(rows):
    if not isinstance(rows, (tuple, list)) or len(rows) > 1000:
        raise ValueError("轨迹表最多支持 1000 段")
    for step in rows:
        numbers(step, 7)
        if step[0] <= 0:
            raise ValueError("每一段时长都应大于 0 秒")


@dataclass
class Design:
    parts: list = field(default_factory=list)
    gravity: tuple = (0., 0., -9.81)
    step_ms: float = .5
    contact_ms: float = 3.
    ratio: float = 1.
    impratio: float = 20.
    noslip: bool = True

    def validate(self):
        numbers(self.gravity, 3)
        numbers((self.step_ms, self.contact_ms, self.ratio, self.impratio), 4)
        if type(self.noslip) is not bool or not .1 <= self.impratio <= 1000:
            raise ValueError("摩擦阻抗比应为 0.1–1000")
        if not (.05 <= self.step_ms <= 2 and 2*self.step_ms <= self.contact_ms <= 100
                and .1 <= self.ratio <= 5):
            raise ValueError("步长 0.05–2 ms，接触时间常数至少为步长的两倍且 ≤100 ms，阻尼比 0.1–5")
        for p in self.parts:
            p.validate(self.parts)

    def remove(self, i):
        self.parts.pop(i)
        for p in self.parts:
            if p.mode == "child":
                if p.parent == i:
                    p.mode, p.parent = "fixed", -1
                elif p.parent > i:
                    p.parent -= 1

    def save(self, path):
        self.validate()
        path = Path(path)
        tmp = tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False, encoding="utf8")
        try:
            with tmp:
                json.dump(dict(version=1, **asdict(self)), tmp, ensure_ascii=False, indent=2, allow_nan=False)
            Path(tmp.name).replace(path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)

    @classmethod
    def load(cls, path):
        s = json.loads(Path(path).read_text(encoding="utf8"))
        if not isinstance(s, dict) or s.pop("version", None) != 1:
            raise ValueError("装配文件版本不支持")
        s["parts"] = [Part(**p) for p in s["parts"]]
        result = cls(**s)
        result.validate()
        return result


def demo(key="grip"):
    if key == "grip":
        parts = [Part("工作台", "box", (174, 112, 14), (0, 0, -7))]
        for i, sign in enumerate((-1, 1)):
            side = "左" if sign < 0 else "右"
            parts.append(Part(side+"夹爪", "box", (16, 42, 68), (sign*55, 0, 44),
                              mode="drive", travel=(-sign*16.5, 0, 0), duration=.85,
                              travel2=(0, 0, 38), duration2=1.15, angular_k=18,
                              color="青绿").set_material("铝合金"))
            parts.append(Part(side+"防滑垫", "box", (6, 36, 26), (sign*44, 0, 23),
                              mode="child", parent=1+2*i, color="靛蓝").set_material("橡胶"))
        parts.append(Part("被夹工件", "box", (52, 50, 40), (0, 0, 20),
                          mode="free", color="琥珀").set_material("铝合金"))
        return Design(parts)
    if key == "lever":
        return Design([Part("支座", "box", (30, 44, 28), (0, 0, 14)),
                       Part("平衡臂", "box", (160, 34, 10), (0, 0, 38), mode="hinge",
                            limits=(-20, 20), drag=.024, color="青绿"),
                       Part("冲击球", "sphere", (26,), (58, 0, 88), mode="free", color="琥珀")])
    if key == "empty":
        return Design()
    if key == "d":
        from .meshes import imported
        cfg = json.loads((ROOT/"configs/d_fixture_concept_v2.json").read_text())
        plate = cfg["plate_xyz"]
        rim = (*cfg["rim_xy"], cfg["wall_normal_offset"], cfg["depth"], cfg["rim_chamfer_45"])
        post = (cfg["post_diameter"], cfg["post_height"], cfg["post_chamfer_45"])
        part = imported(ROOT/"model/model1.stl")
        part.name, part.mode, part.pos = "D 型工件", "drive", (4, 0, 65)
        part.travel, part.duration, part.collision = (0, 0, -47), 1.5, "cap"
        part.angular_k = 12.
        return Design([Part("承载底板", "box", plate, (0, 0, -plate[2]/2)),
                       Part("定位槽框", "rim", rim, (0, 0, rim[3]/2), color="青绿"),
                       Part("导向柱", "cylinder", post, (0, 0, post[1]/2), color="雾白"), part])
    base = Part("基座", "box", (120, 100, 16), (0, 0, -8))
    if key == "drop":
        return Design([base, Part("落体", "sphere", (30,), (0, 0, 60), mode="free",
                                  mass=.5, color="琥珀")])
    if key == "press":
        return Design([base, Part("垫块", "box", (42, 52, 16), (-16, 0, 8), color="青绿"),
                       Part("压头", "box", (50, 38, 30), (3, 0, 52), (0, -4, 10),
                            mode="drive", travel=(0, 0, -24), color="琥珀", angular_k=8)])
    if key == "peg":
        return Design([base, Part("倒角套筒", "ring", (60, 26, 32, 2), (0, 0, 16), color="青绿"),
                       Part("插轴", "cylinder", (24, 50, 0), (2, 0, 70), mode="drive",
                            color="琥珀", travel=(0, 0, -42), duration=1.6)])
    raise ValueError(key)
