"""Render helper: gripper mechanism, jaws half open."""
import lib.mgn7c_linear_guide  # noqa: F401  (so the sandbox bundler ships it)
from gripper_mech_view import build

assembly = build(52.5)
