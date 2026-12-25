"""Named interfaces shared by the ROS and Isaac processes."""
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODEL = 'mobile_fr3_duo_with_vision_and_manipulation_kit'
ASSET = HERE / 'assets' / MODEL
SIDES = ('left', 'right')
BASE = ['base_x', 'base_y', 'base_yaw']
SPINE = 'franka_spine_vertical_joint'
ARMS = [f'{side}_fr3v2_1_joint{i}' for side in SIDES for i in range(1, 8)]
FINGERS = [f'{s}_gripper_joint' for s in SIDES]
PLAN = BASE + [SPINE] + ARMS
NAMES = PLAN + FINGERS
HOME = [0., 0., 0., .2] + [0., -.78, 0., -2.35, 0., 1.57, .78] * 2 + [0., 0.]
HZ = 60
