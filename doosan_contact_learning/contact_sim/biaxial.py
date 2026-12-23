"""Same compliant plant for both D1 reference masks."""
from math import sqrt
from xml.etree import ElementTree as ET
import mujoco as mj
from .pitch import inertia,model_for as base


def model_for(cfg,variant="base"):
    _,fixture,xml = base(cfg,variant,False)
    root = ET.fromstring(xml)
    k = cfg["kp_nm_rad"]
    for name,axis in (("rx","1 0 0"),("ry","0 1 0")):
        ET.SubElement(root.find("worldbody/body"),"joint",name=name,type="hinge",axis=axis)
        ET.SubElement(root.find("actuator"),"position",joint=name,kp=str(k),
                      kv=str(2*sqrt(k*inertia(cfg["mass_kg"]))))
    xml = ET.tostring(root,encoding="unicode")
    return mj.MjModel.from_xml_string(xml),fixture,xml
