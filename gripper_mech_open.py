"""Render helper: gripper mechanism, jaws fully open."""
import gripper_mech as M
import lib.mgn7c_linear_guide  # noqa: F401  (so the sandbox bundler ships it)
from gripper_mech_view import build

assembly = build(M.JAW_OPEN)
