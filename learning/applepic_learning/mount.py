"""Arm mount and basket chosen in M16 (D28), in the robot frame. Used by the apple task and by the Gazebo robot."""

from .reach import Mount

# Front left corner, on a shelf 15 cm above the ground; the pan axis is at x = 0.470, y = 0.231.
ARM_MOUNT = Mount('front left corner', x=0.447, y=0.21, z=0.15)

# Basket on the chassis just behind the camera mast: outer box (lower corner, upper corner).
BASKET = ((0.02, -0.19, 0.25), (0.30, 0.19, 0.33))

# Ground square the apple task draws apples from: x and y ranges of the apple centre.
PICK_ZONE = ((0.54, 0.78), (0.08, 0.32))
