"""What a world is made of: the orchard of a config, or a bench for the picks (grass, no tree, apples waiting behind the robot)."""
import random

import numpy as np

from applepic_gazebo.apple_shape import draw_shape
from applepic_gazebo.orchard import Apple, build_manifest, generate_apples, load_config

from .scene import apple_parts, depot_part, far_part, grass_part, Ground, ground_part, robot_parts, soil_material, tree_parts
from .urdf import pose

LAWN_HALF = 2.0         # m, half side of the square of grass around each tree
BENCH = (0.3, 0.0)      # middle of the grass of the bench: the pick zone of a robot at the origin


class Orchard:
    """`trees`: number of trees kept (0: all of them). `bench`: number of apples of a pick bench, instead of trees. `depot`: the bench is the depot, on bare soil."""

    def __init__(self, path, trees=0, bench=0, seed=None, depot=False):
        self.config = config = load_config(path)
        if seed is not None:
            config['seed'] = seed
        self.ground = Ground(config['seed'] if bench else 1)       # the picks of each seed on their own bumps
        self.depot = depot or not (bench or trees)         # drawn on the ground
        if bench:
            config['trees'] = []
            rng = random.Random(config['seed'])
            self.apples = [Apple(f'apple_{k}', 0, -2.3 if depot else -1.5, 0.15 * (k - (bench - 1) / 2), shape=draw_shape(rng, config['apples'])) for k in range(bench)]
            self.lawns, self.field = [] if depot else [(BENCH, 1.0, 0.0)], ((0.0, 0.0), (2.5, 2.5))
        else:
            config['trees'] = config['trees'][:trees or None]
            self.apples = generate_apples(config)
            self.lawns = [(tuple(tree), LAWN_HALF, 0.16) for tree in config['trees']]
            # Everything the robot may drive on: the trees, and the depot when the whole orchard is there
            places = np.array(config['trees'] + ([] if trees else [config['depot']['position']]), float)
            low, high = places.min(0) - 3.0, places.max(0) + 3.0
            self.field = tuple((low + high) / 2), tuple((high - low) / 2)

    def manifest(self):
        return build_manifest(self.config, self.apples)

    def parts(self, robot, out):
        """Everything that is seen, as meshes."""
        config, ground = self.config, self.ground
        parts = [ground_part(ground, *self.field, soil_material()), far_part(*self.field, out)]
        if self.depot:
            parts.append(depot_part(ground, config['depot']['position']))
        for k, (center, half, hole) in enumerate(self.lawns):
            lying = [] if hole == 0 else [a for a in self.apples if a.tree_index == k]      # on the bench the apples come later, as in Gazebo
            parts.append(grass_part(ground, center, half, config, lying, out, seed=k, hole=hole))
        for k, tree in enumerate(config['trees']):
            parts += tree_parts(ground, tree, config['tree'], out, seed=k)
        return [*parts, *apple_parts(config, self.apples, out), *robot_parts(robot)]


def look_at(eye, target):
    """Optical frame (z ahead, y down) at `eye`."""
    z = np.subtract(target, eye) / np.linalg.norm(np.subtract(target, eye))
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    out = pose(eye)
    out[:3, :3] = np.stack([x, np.cross(z, x), z], 1)
    return out


def robot_cameras(robot):
    """Both cameras of the robot, sizes and lenses of the xacro."""
    head, wrist = robot.place['camera_optical_frame'], robot.place['wrist_camera_optical_frame']
    return {'head': dict(body=head[0], offset=head[1], width=1280, height=720, hfov=1.780, near=0.05),
            'wrist': dict(body=wrist[0], offset=wrist[1], width=640, height=480, hfov=1.313, near=0.02)}
