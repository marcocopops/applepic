"""The URDF made from applepic.urdf.xacro: which body each link moves with, what is drawn, which joints turn."""
from dataclasses import dataclass, field
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

from . import ROOT

MESHES = ROOT / 'src' / 'applepic_description'


def expand(out):
    """Run xacro (needs ROS) and write a URDF whose meshes have absolute paths."""
    xacro = MESHES / 'urdf' / 'applepic.urdf.xacro'
    command = f'source /opt/ros/jazzy/setup.bash && source {ROOT}/install/setup.bash && xacro {xacro}'
    clean = {k: v for k, v in os.environ.items() if k not in ('VIRTUAL_ENV', 'PYTHONPATH')}
    text = subprocess.run(['bash', '-c', command], capture_output=True, text=True, check=True, env=clean).stdout
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(text.replace('package://applepic_description', str(MESHES)))
    return str(out)


def rpy_matrix(rpy):
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def pose(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rpy_matrix(np.asarray(rpy, float)), xyz
    return out


def _origin(element):
    origin = element.find('origin')
    if origin is None:
        return np.eye(4)
    return pose(*([float(v) for v in origin.get(key, '0 0 0').split()] for key in ('xyz', 'rpy')))


@dataclass
class Visual:
    body: str               # moving body that carries it
    offset: np.ndarray      # (4, 4) in this body
    kind: str               # box, cylinder, sphere, mesh
    size: tuple             # box: lengths; cylinder: radius, length; sphere: radius; mesh: file
    color: tuple


@dataclass
class Robot:
    path: str
    place: dict = field(default_factory=dict)       # link -> (moving body, (4, 4) pose of the link in it)
    visuals: list = field(default_factory=list)
    stowed: dict = field(default_factory=dict)      # joint -> rad

    @classmethod
    def read(cls, path):
        root = ET.parse(path).getroot()
        robot = cls(str(path))
        joints = {j.find('child').get('link'): j for j in root.findall('joint')}
        links = {link.get('name'): link for link in root.findall('link')}

        def place(name):
            if name not in robot.place:
                joint = joints.get(name)
                if joint is None or joint.get('type') != 'fixed':
                    robot.place[name] = (name, np.eye(4))
                else:
                    body, offset = place(joint.find('parent').get('link'))
                    robot.place[name] = (body, offset @ _origin(joint))
            return robot.place[name]

        colors = {m.get('name'): m.find('color').get('rgba') for m in root.iter('material') if m.find('color') is not None}
        for name, link in links.items():
            body, offset = place(name)
            for visual in link.findall('visual'):
                shape = visual.find('geometry')[0]
                size = {'box': lambda s: tuple(map(float, s.get('size').split())),
                        'cylinder': lambda s: (float(s.get('radius')), float(s.get('length'))),
                        'sphere': lambda s: (float(s.get('radius')),),
                        'mesh': lambda s: (s.get('filename'),)}[shape.tag](shape)
                rgba = colors[visual.find('material').get('name')]
                robot.visuals.append(Visual(body, offset @ _origin(visual), shape.tag, size,
                                            tuple(float(v) for v in rgba.split()[:3])))
        for joint in root.find('ros2_control').findall('joint'):
            robot.stowed[joint.get('name')] = float(joint.find('state_interface/param').text)
        return robot
