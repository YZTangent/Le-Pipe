"""Render helper: the J2 end stop with the plates' one-arc flank (2026-12-18). Left: the arm at q2 = 90 (level),
the fork's +Y wall cut away at the pivot plate's outer face, so the plate's arc is seen lying on the pad's top.
Right: the fork alone, whole."""
from build123d import Box, Color, Compound, Pos

import arm
import params as P
from parts import shoulder
import lib.mgn7c_linear_guide  # noqa: F401  (the sandbox runner only bundles the lib/ modules named here)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

P.POSES["_tmp"] = dict(q1=0, q2=90, q3=90, q4=0, q5=0, q6=0)
built = {p.label: p for p in arm.build_links("_tmp")}
fork = built["turret_fork"]
bb = fork.bounding_box()
y_cut = fork.center().Y + shoulder.STOP_Y_IN + 8.0  # the pivot plate's outer face (plates are 8 thick)
keep = Pos(0, y_cut - 100, 0) * Box(400, 200, 400)
parts = []
for label, color in (("turret_fork", "LightSteelBlue"), ("upper_arm_plate_j2_pivot", "Goldenrod"), ("upper_arm_plate_j2_motor", "DarkOrange"), ("upper_arm_body", "SteelBlue")):
    piece = built[label] & keep if label == "turret_fork" else built[label]
    piece.label, piece.color = label + "_q2_90", Color(color)
    parts.append(piece)
alone = Pos(bb.size.X + 150, 0, 0) * shoulder.turret_fork()
alone = Pos(0, 0, bb.min.Z - alone.bounding_box().min.Z) * alone
alone.label, alone.color = "turret_fork_alone", Color("LightSteelBlue")
parts.append(alone)
assembly = Compound(children=parts)
assembly.label = "j2_stop_arc"
