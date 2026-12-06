"""Render helper: rack-and-pinion gripper closed (0 mm)."""
import os

os.environ["OPENING"] = "0"
from views.gripper_rack_view import assembly  # noqa: E402,F401
