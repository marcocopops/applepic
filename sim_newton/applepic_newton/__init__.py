"""Realistic world of ApplePic: Newton physics, OVRTX images (D39)."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
# The apples, the grass and the robot are those of the ROS packages: same generators, same xacro.
sys.path.insert(0, str(ROOT / 'src' / 'applepic_gazebo'))
