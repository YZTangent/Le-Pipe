"""Render helper: rack-and-pinion gripper exploded along Z (mid-open 52.5 mm)."""
import os

os.environ["OPENING"] = "52.5"
os.environ["EXPLODE"] = "14"
from views.gripper_rack_view import assembly  # noqa: E402,F401
