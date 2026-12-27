"""Our numpy kinematics and gravity torques against Newton's, on random joint positions."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))

from applepic_learning import so101  # noqa: E402


@pytest.fixture(scope='module')
def builder():
    import warp as wp
    wp.config.quiet = True
    wp.set_device('cpu')
    return so101.make_builder()


def test_forward_and_gravity_match_newton(builder):
    import newton
    import warp as wp
    model = builder.finalize()
    arm = so101.Arm.from_builder(builder)
    rng = np.random.default_rng(0)
    for q in rng.uniform(arm.lower, arm.upper, (10, 6)):
        state = model.state()
        joint_q = wp.array(q, dtype=wp.float32)
        newton.eval_fk(model, joint_q, model.joint_qd, state)
        body_q = state.body_q.numpy()
        positions, rotations = arm.forward(q)
        assert np.abs(positions - body_q[:, :3]).max() < 1e-5
        assert np.abs(rotations - so101.quat_matrix(body_q[:, 3:])).max() < 1e-5

        # Holding torque = gradient of the potential energy, from Newton's own poses.
        def energy(angles):
            newton.eval_fk(model, wp.array(angles, dtype=wp.float32), model.joint_qd, state)
            pose = state.body_q.numpy().astype(float)
            centres = pose[:, :3] + np.einsum('ijk,ik->ij', so101.quat_matrix(pose[:, 3:]), arm.com)
            load = pose[5, :3] + so101.quat_matrix(pose[5, 3:]) @ np.array([0.03, 0.0, -0.09])
            return so101.GRAVITY * (arm.mass @ centres[:, 2] + 0.25 * load[2])

        step = 0.02
        numeric = [(energy(q + step * e) - energy(q - step * e)) / (2 * np.sin(step)) for e in np.eye(6)[:5]]
        assert np.abs(arm.gravity_torque(q, 0.25, (0.03, 0.0, -0.09)) - numeric).max() < 2e-3
