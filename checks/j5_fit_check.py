"""Fit check for the J5 spacer's lugs and the J5 pivot sleeve. Writes j5_fit_check.txt.
- spacer against the J5 motor: overlap as designed and turned 60 deg (lugs on the wrong, solid positions);
- gap between the lugs and the rotor's pockets;
- sleeve: size, hole and recess radii, overlap with the bracket's boss and the carrier.
"""
from build123d import Box, GeomType, Pos, Rot

import params as P
from parts import wrist
from lib.robstride_rs00 import robstride_rs00

out = []


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


# J5 output frame: J5 axis along Y through the origin. The motor is drawn here without its quarter turn
# (params.J5_CLOCK): the model does not turn its rotor, and what this checks is the rotor against the
# spacer, with the rotor turned to where the lugs meet its pockets.
motor = Pos(0, P.J5_STATOR_Y, 0) * Rot(90, 0, 0) * robstride_rs00()
spacer = wrist.j5_spacer()
y_rotor = wrist.Y_NEG - P.RS00_ROTOR_H
out.append(f"spacer: valid={spacer.is_valid} solids={len(spacer.solids())} Y {spacer.bounding_box().min.Y:.2f} .. {spacer.bounding_box().max.Y:.2f} (rotor face at {y_rotor:.2f})")
out.append(f"spacer vs motor, as designed: overlap {ov(spacer, motor):.3f} mm3")
out.append(f"spacer vs motor, turned 60 deg: overlap {ov(Rot(0, 60, 0) * spacer, motor):.3f} mm3 (must be > 0: lugs only fit the pockets)")
lugs = spacer & (Pos(0, y_rotor + 5.01, 0) * Box(60, 10, 60))  # everything past the rotor face
out.append(f"lugs: {len(lugs.solids())} solids, volume {lugs.volume:.2f} mm3, smallest gap to the motor {lugs.distance_to(motor):.3f} mm")

sleeve = wrist.j5_pivot_sleeve()
bb = sleeve.bounding_box()
radii = sorted({round(f.radius, 3) for f in sleeve.faces() if f.geom_type == GeomType.CYLINDER})
out.append(f"sleeve: valid={sleeve.is_valid} solids={len(sleeve.solids())} OD {bb.size.X:.2f} length {bb.size.Y:.2f} Y {bb.min.Y:.2f} .. {bb.max.Y:.2f}")
out.append(f"sleeve cylinder radii (mm): {radii}")
bracket = Pos(0, 0, -P.J4_TO_J5) * wrist.j5_bracket()
carrier = wrist.j6_carrier()
out.append(f"sleeve vs bracket: overlap {ov(sleeve, bracket):.3f} mm3, gap {sleeve.distance_to(bracket):.3f} mm")
out.append(f"sleeve vs carrier: overlap {ov(sleeve, carrier):.3f} mm3, gap {sleeve.distance_to(carrier):.3f} mm")
out.append(f"spacer vs bracket: overlap {ov(spacer, bracket):.3f} mm3; spacer vs carrier: overlap {ov(spacer, carrier):.3f} mm3")
open("checks/j5_fit_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
