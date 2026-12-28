"""Files of the Gazebo SO-101 that come from other models (M20): light meshes and reference poses.

    env -u PYTHONPATH .venv/bin/python scripts/m20_so101_model.py <folder with so101_new_calib.urdf and assets/>

The folder is `Simulation/SO101` of https://github.com/TheRobotStudio/SO-ARM100 (Apache-2.0), commit 141aea7. Writes in
`src/applepic_description`: `meshes/so101/<link>_{printed,servo}.stl` (official shapes, simplified),
`meshes/so101/<link>_collision.stl` (fingers, colliders of the Isaac Lab asset used in training) and
`test/so101_reference.json` (poses of the Isaac Lab arm, that the Gazebo arm must reproduce).
"""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

DESCRIPTION = Path(__file__).parents[2] / 'src' / 'applepic_description'
FACES = 1500                 # per mesh, at most
GRID = 0.001                 # m
CONFIGURATIONS = 20
MATERIALS = {'3d_printed': 'printed', 'sts3215': 'servo'}


def simplify(mesh):
    """Mesh with at most `FACES` faces. Small details block the usual method, so close vertices are merged first."""
    import trimesh

    cells, index = np.unique(np.round(mesh.vertices / GRID).astype(int), axis=0, return_inverse=True)
    index = index.ravel()
    count = np.bincount(index)
    vertices = np.stack([np.bincount(index, mesh.vertices[:, axis]) / count for axis in range(3)], axis=1)
    faces = index[mesh.faces]
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])]
    mesh = trimesh.Trimesh(vertices, faces)
    return mesh.simplify_quadric_decimation(face_count=FACES) if len(mesh.faces) > FACES else mesh


def reference(arm):
    """Link poses of the Isaac Lab arm in the robot frame, at the mount of M16, for random joint angles."""
    from applepic_learning.pick_apple.constants import ARM_ORIGIN, STOWED
    from applepic_learning.reach import FORWARD
    from applepic_learning.so101 import JOINTS, LINKS

    rng = np.random.default_rng(20)
    q = np.concatenate([[STOWED], rng.uniform(arm.lower, arm.upper, (CONFIGURATIONS, 6))]).round(6)
    position, rotation = arm.forward(q)
    return {
        'source': 'learning/scripts/m20_so101_model.py', 'joints': JOINTS, 'links': LINKS[1:], 'stowed': q[0].tolist(),
        'lower': arm.lower.round(6).tolist(), 'upper': arm.upper.round(6).tolist(), 'configurations': q.tolist(),
        'positions': (position[:, 1:] @ FORWARD.T + np.array(ARM_ORIGIN)).round(6).tolist(),
        'rotations': (FORWARD @ rotation[:, 1:]).round(6).tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source', type=Path)
    args = parser.parse_args()

    import trimesh
    import warp as wp
    wp.set_device('cpu')
    from applepic_learning import so101

    arm = so101.load_arm()
    meshes = DESCRIPTION / 'meshes' / 'so101'
    meshes.mkdir(parents=True, exist_ok=True)
    root = ET.parse(args.source / 'so101_new_calib.urdf').getroot()
    for link in root.findall('link'):
        parts = {}
        for visual in link.findall('visual'):
            origin = visual.find('origin')
            transform = trimesh.transformations.euler_matrix(*map(float, origin.get('rpy').split()))
            transform[:3, 3] = [float(v) for v in origin.get('xyz').split()]
            mesh = trimesh.load(args.source / visual.find('geometry/mesh').get('filename'))
            mesh.apply_transform(transform)
            parts.setdefault(MATERIALS[visual.find('material').get('name')], []).append(mesh)
        name = link.get('name').removesuffix('_link').replace('base', 'arm_base')
        for material, group in parts.items():
            mesh = trimesh.util.concatenate(group)
            simplify(mesh).export(meshes / f'{name}_{material}.stl')
    for link in ('gripper', 'moving_jaw_so101_v1'):
        hulls = [trimesh.Trimesh(vertices, faces).convex_hull for label, vertices, faces in arm.hulls[link]
                 if label not in so101.CAMERA_MOUNT_LABELS]
        trimesh.util.concatenate(hulls).export(meshes / f'{link}_collision.stl')
    text = json.dumps(reference(arm))
    (DESCRIPTION / 'test' / 'so101_reference.json').write_text(text + '\n')
    for path in sorted(meshes.glob('*.stl')):
        print(path.name, path.stat().st_size)


if __name__ == '__main__':
    main()
