"""Counters of the mission, published on /mission/stats."""
from dataclasses import dataclass, field


@dataclass
class MissionStats:
    picked: int = 0
    missed: int = 0                 # picks by the arm that brought nothing
    failed: int = 0                 # apples given up
    unloaded: int = 0
    dropped: int = 0                # apples lost by the arm at the depot
    loops_done: int = 0
    trees_searched: int = 0
    bumps: int = 0
    obstacles: int = 0
    trees_skipped: int = 0
    transitions: list = field(default_factory=list)

    def on_pick(self, picked):
        self.picked += picked
        self.missed += not picked
