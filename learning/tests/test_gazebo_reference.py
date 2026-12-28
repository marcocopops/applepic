"""The poses the Gazebo arm is tested against are those of the Isaac Lab asset (M20)."""

import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))


def test_reference_file_is_up_to_date():
    import warp as wp
    wp.config.quiet = True
    wp.set_device('cpu')
    from applepic_learning import so101
    from m20_so101_model import DESCRIPTION, reference

    written = json.loads((DESCRIPTION / 'test' / 'so101_reference.json').read_text())
    now = json.loads(json.dumps(reference(so101.load_arm())))
    assert written.keys() == now.keys()
    for key in ('stowed', 'lower', 'upper', 'configurations', 'positions', 'rotations'):
        np.testing.assert_allclose(written[key], now[key], atol=1e-5)
