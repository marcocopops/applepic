"""Files of the Gazebo SO-101 that come from other models (M20): light meshes and reference poses.

    env -u PYTHONPATH .venv/bin/python scripts/m20_so101_model.py <folder with so101_new_calib.urdf and assets/>

The folder is `Simulation/SO101` of https://github.com/TheRobotStudio/SO-ARM100 (Apache-2.0), commit 141aea7. Writes in
`src/applepic_description`: `meshes/so101/<link>_{printed,servo}.stl` (official shapes, simplified),
`meshes/so101/<link>_collision_<i>.stl` and `config/so101_finger_boxes.yaml` (fingers, from the convex colliders of the
Isaac Lab asset used in training) and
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
FINGER_PARTS = {'gripper': (1, 3, 5, 6), 'moving_jaw_so101_v1': (0, 1, 3, 7)}   # hulls that hold the apple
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


def contact_box(hull, normal_sign):
    """Box behind the face of a finger part that touches the apple: size, centre and roll-pitch-yaw.

    The faces are trapezes a few millimetres wider at one end: the box has their mean width.
    """
    from trimesh import transformations

    facet = np.argmax(hull.facets_normal[:, 0] * normal_sign)
    normal = hull.facets_normal[facet]
    face = hull.vertices[np.unique(hull.faces[hull.facets[facet]])]
    centre = face.mean(axis=0)
    # Main direction of the finger, in the plane of the face: its two ends are the shorter sides of the hull.
    along = np.array([0.0, 0.0, 1.0]) if normal_sign > 0 else np.array([0.0, 1.0, 0.0])
    along = along - normal * (along @ normal)
    along /= np.linalg.norm(along)
    across = np.cross(along, normal)
    size = [np.ptp(hull.vertices @ normal), 2 * np.abs((face - centre) @ across).mean(), np.ptp(face @ along)]
    rotation = np.eye(4)
    rotation[:3, :3] = np.stack([normal, across, along], axis=1)
    return {'size': size, 'xyz': centre - normal * size[0] / 2, 'rpy': transformations.euler_from_matrix(rotation)}


def write_colliders(arm, meshes):
    """One collider per convex part of the fingers.

    In a single mesh, the faces hidden where parts overlap push the apple the wrong way. The parts that hold the apple are
    boxes: the contact of a sphere with a small mesh is wrong in Gazebo when the apple is not centred on the finger (D32).
    """
    import trimesh

    from applepic_learning import so101

    boxes = {}
    for link, sign in (('gripper', 1), ('moving_jaw_so101_v1', -1)):
        hulls = [(vertices, faces) for label, vertices, faces in arm.hulls[link]
                 if label not in so101.CAMERA_MOUNT_LABELS]
        boxes[link] = {}
        for i, (vertices, faces) in enumerate(hulls):
            hull = trimesh.Trimesh(vertices, faces).convex_hull
            if i in FINGER_PARTS[link]:
                box = contact_box(hull, sign)
                boxes[link][i] = {key: ' '.join(f'{v:.5f}' for v in value) for key, value in box.items()}
            else:
                hull.export(meshes / f'{link}_collision_{i}.stl')
    lines = ['# Written by learning/scripts/m20_so101_model.py: size, centre, orientation of the parts that hold the apple']
    for link, parts in boxes.items():
        lines.append(f'{link}:')
        lines += [f'  {i}: ' + '{' + ', '.join(f"{k}: '{v}'" for k, v in box.items()) + '}' for i, box in parts.items()]
    (DESCRIPTION / 'config' / 'so101_finger_boxes.yaml').write_text('\n'.join(lines) + '\n')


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
    write_colliders(arm, meshes)
    text = json.dumps(reference(arm))
    (DESCRIPTION / 'test' / 'so101_reference.json').write_text(text + '\n')
    for path in sorted(meshes.glob('*.stl')):
        print(path.name, path.stat().st_size)


if __name__ == '__main__':
    main()
