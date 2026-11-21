"""Render helper: gripper mechanism, jaws closed."""
import lib.mgn7c_linear_guide  # noqa: F401  (so the sandbox bundler ships it)
from views.gripper_mech_view import build

assembly = build(0.0)
