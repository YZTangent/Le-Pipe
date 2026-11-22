"""Render helper: the J6 joint, pads and D405 mount pulled apart by 12 mm steps."""
import os

os.environ["EXPLODE"] = "12"
from views.gripper_view import assembly  # noqa: E402,F401
