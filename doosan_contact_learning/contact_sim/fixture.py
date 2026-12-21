"""Configurable hollow straight bore and sliding cylindrical peg, in SI units."""
from dataclasses import dataclass
from math import cos, isfinite, pi, sin, tan

PEG_RADIUS = 0.005
PEG_HALF_LENGTH_M = 0.012
BORE_RADIUS = 0.0055
PLATE_HALF_THICKNESS_M = 0.005
CLEARANCE = BORE_RADIUS - PEG_RADIUS


def positive_number(value, name):
    if type(value) not in (int, float) or not isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be positive and finite")


@dataclass(frozen=True)
class StraightBore:
    peg_radius_m: float = PEG_RADIUS
    peg_length_m: float = 2 * PEG_HALF_LENGTH_M
    bore_radius_m: float = BORE_RADIUS
    plate_thickness_m: float = 2 * PLATE_HALF_THICKNESS_M
    wall_m: float = 0.002
    segments: int = 32
    rotation_rad: float = 0.0

    def __post_init__(self):
        for key in ("peg_radius_m", "peg_length_m", "bore_radius_m", "plate_thickness_m", "wall_m"):
            positive_number(getattr(self, key), key)
        if self.clearance_m <= 0:
            raise ValueError("Bore radius must exceed peg radius")
        if type(self.segments) is not int or self.segments < 3:
            raise ValueError("A ring needs at least three segments")
        if type(self.rotation_rad) not in (int, float) or not isfinite(self.rotation_rad):
            raise ValueError("Invalid ring rotation")

    @property
    def clearance_m(self):
        return self.bore_radius_m - self.peg_radius_m

    def center_z(self, depth_m):
        return (self.plate_thickness_m + self.peg_length_m) / 2 - depth_m

    def xml(self, *, timestep_s=None):
        """Each box's inner face is tangent to the nominal bore circle."""
        if timestep_s is not None:
            positive_number(timestep_s, "timestep_s")
        timestep = "" if timestep_s is None else f' timestep="{timestep_s}"'
        n = self.segments
        wall = self.wall_m
        radius = self.bore_radius_m + wall / 2
        half_width = (self.bore_radius_m + wall) * tan(pi / n)
        segments = []
        for i in range(n):
            a = 2 * pi * i / n + self.rotation_rad
            segments.append(
                f'    <geom name="wall_{i}" type="box" '
                f'pos="{radius*cos(a)} {radius*sin(a)} 0" euler="0 0 {a}" '
                f'size="{wall/2} {half_width} {self.plate_thickness_m/2}"/>'
            )
        ring = "\n".join(segments)
        return f"""<mujoco model="peg_geometry">
  <compiler angle="radian"/>
  <option gravity="0 0 0"{timestep}/>
  <worldbody>
{ring}
    <body name="peg">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom name="peg" type="cylinder" size="{self.peg_radius_m} {self.peg_length_m/2}"/>
    </body>
  </worldbody>
</mujoco>
"""


@dataclass(frozen=True)
class ChamferBore(StraightBore):
    """One convex sector per azimuth, with a continuous two-face inner profile."""
    axial_m: float = .001
    radial_m: float = .001

    def __post_init__(self):
        super().__post_init__()
        positive_number(self.axial_m, "axial_m")
        positive_number(self.radial_m, "radial_m")
        if self.axial_m >= self.plate_thickness_m or self.radial_m >= self.wall_m:
            raise ValueError("Chamfer must leave a straight section and a top land")

    def vertices(self):
        # Radial side planes y = +/-x tan(pi/n) meet the next sector exactly.
        r = self.bore_radius_m
        outer = r + self.wall_m
        z = self.plate_thickness_m / 2
        profile = [(r, -z), (r, z-self.axial_m), (r+self.radial_m, z),
                   (outer, z), (outer, -z)]
        return [(x, sign*x*tan(pi/self.segments), h)
                for x, h in profile for sign in (-1, 1)]

    def xml(self, *, timestep_s=None):
        from xml.etree import ElementTree as ET

        root = ET.fromstring(super().xml(timestep_s=timestep_s))
        root.set("model", "chamfer_bore")
        asset = ET.Element("asset")
        root.insert(2, asset)
        vertices = " ".join(str(v) for xyz in self.vertices() for v in xyz)
        ET.SubElement(asset, "mesh", name="sector", vertex=vertices)
        for wall in root.findall("worldbody/geom"):
            del wall.attrib["pos"], wall.attrib["size"]
            wall.attrib.update(type="mesh", mesh="sector")
        return ET.tostring(root, encoding="unicode") + "\n"

    def first_depth(self, distance_m, angle_rad):
        """First tangency with the nearest polygon face, or None if clear."""
        phase = (angle_rad-self.rotation_rad+pi/self.segments) % (2*pi/self.segments)
        excess = distance_m*cos(phase-pi/self.segments) - self.clearance_m
        if excess <= 0:
            return None
        return self.axial_m * max(0., 1 - excess/self.radial_m)
