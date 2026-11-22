"""Render helper: the carrier and the crank alone, jaws fully open: the crank on its two open stops."""
from build123d import Color, Compound, Rot

from parts import gripper_mech as M
import lib.mgn7c_linear_guide  # noqa: F401  (so the sandbox bundler ships it)
import lib.robstride_el05  # noqa: F401  (so the sandbox bundler ships it)

carrier = M.carrier()
carrier.label, carrier.color = "grip_carrier", Color("SteelBlue")
crank = Rot(0, 0, -M.PHI_OPEN) * M.crank()
crank.label, crank.color = "grip_crank", Color("Tomato")
assembly = Compound(children=[carrier, crank])
assembly.label = "gripper_open_stop"
