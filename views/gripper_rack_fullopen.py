"""Render helper: rack-and-pinion gripper full open (105 mm)."""
import os

os.environ["OPENING"] = "105"
from views.gripper_rack_view import assembly  # noqa: E402,F401
