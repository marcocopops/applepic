#!/usr/bin/env python3
"""The scene of the go / no-go (T3a): one tree of orchard_real.yaml, ten apples, the robot stopped in front of some of them."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from applepic_newton import ROOT  # noqa: E402
from applepic_gazebo.orchard import generate_apples, load_config  # noqa: E402

OUT = ROOT / 'sim_newton' / 'out'
START = (2.55, 4.05, 0.0)       # x, y, yaw: the head camera sees the trunk and the grass of its near side


def scene():
    config = load_config(ROOT / 'src/applepic_gazebo/config/orchard_real.yaml')
    config['trees'] = [[4.0, 4.0]]
    config['apples']['per_tree'] = [10, 10]
    config['seed'] = 7
    return config, generate_apples(config)


if __name__ == '__main__':
    import yaml
    OUT.mkdir(exist_ok=True)
    (OUT / 'one_tree.yaml').write_text(yaml.safe_dump(scene()[0], sort_keys=False))
    for apple in scene()[1]:
        print(apple.name, apple.x, apple.y, apple.shape.skin, apple.shape.diameter)
