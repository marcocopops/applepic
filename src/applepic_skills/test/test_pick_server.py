"""A pick always ends, whatever stops the arm."""
from types import SimpleNamespace

import numpy as np
import pytest

from applepic_skills.pick_server import PickServer


class JammedSkill:
    """The apple is in the crate, but the arm never gets folded."""

    grasped, failure, finished, phase = True, '', False, 'fold'

    def give_up(self, reason):
        """Nothing to give up: the apple is in the crate."""

    def decide(self, position, velocity, holding):
        return None


@pytest.mark.parametrize('canceled, longest', [(False, 41.0), (True, 11.0)])
def test_jammed_arm_ends_the_pick(canceled, longest):
    ends = []
    server = SimpleNamespace(
        skill=JammedSkill(), start_time=0.0, look_first=True, holding=False, canceled=canceled, miss_time=5.0,
        timeout=30.0, fold_timeout=10.0, record='', phase='fold', gave_up=None, looks_done=1, tries=3, _end=ends.append)
    for now in np.arange(0.0, 60.0, 1 / 30):
        if PickServer._decide(server, None, None, now):
            break
    assert ends and ends[0] < longest
