"""When does the gripper hold an apple? Decided from finger contacts and the jaw command (no ROS, no Gazebo here)."""


class Grip:
    """Friction holds an apple while both fingers touch it and the jaw squeezes: so does this class.

    `fixed` and `moving` are the two fingers. The jaw squeezes when its target is more closed than its angle.
    """

    def __init__(self, memory=0.03, opening=0.05, lost=0.1):
        self.memory = memory        # s, contacts are not reported at every step
        self.opening = opening      # s without squeezing before the apple falls
        self.lost = lost            # s without a contact of the moving finger before the apple falls
        self.touched = {'fixed': {}, 'moving': {}}    # finger -> {apple: last time}
        self.squeezed = -1e9        # last time
        self.apple = None

    def touch(self, finger, apple, time):
        self.touched[finger][apple] = time

    def _touching(self, finger, apple, time, memory):
        return time - self.touched[finger].get(apple, -1e9) <= memory

    def update(self, time, squeezing):
        """Return ('attach' or 'detach', apple), or None when nothing changes."""
        if squeezing:
            self.squeezed = time
        if self.apple is not None:
            if time - self.squeezed <= self.opening and self._touching('moving', self.apple, time, self.lost):
                return None
            apple, self.apple = self.apple, None
            return 'detach', apple
        if squeezing:
            for apple in self.touched['fixed']:
                if all(self._touching(finger, apple, time, self.memory) for finger in self.touched):
                    self.apple = apple
                    return 'attach', apple
        return None
