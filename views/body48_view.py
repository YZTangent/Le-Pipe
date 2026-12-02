"""Render helper (branch body-48): the upper arm with its two RS10P motors and a 10 mm bent-plug box on each motor's body-facing socket."""
from build123d import Box, Color, Compound, Pos

import lib.robstride_rs10p as RS10P
import params as P
from parts import links

frames = P.frames()
mounts, to_link = P.motor_mounts(frames), frames["L2"].inverse()
parts = []
for label, solid, color in links.upper_arm_parts():
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
kos = RS10P.keepout_solids()
reach = P.RS10P_R + P.J5_PLUG_H
for joint, ko, axis_z, sgn in (("j2", "xt30_pos_y_plug", 0.0, 1), ("j3", "xt30_neg_y_plug", P.UPPER_ARM_L, -1)):
    motor = to_link * (mounts[f"rs10p_{joint}"] * RS10P.robstride_rs10p())
    motor.label, motor.color = f"rs10p_{joint}", Color("DimGray")
    bb = (to_link * (mounts[f"rs10p_{joint}"] * kos[ko])).bounding_box()
    z_near, z_far = (bb.min.Z if sgn > 0 else bb.max.Z), axis_z + sgn * reach
    plug = Pos((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (z_near + z_far) / 2) * Box(bb.size.X, bb.size.Y, abs(z_far - z_near))
    plug.label, plug.color = f"plug_{joint}", Color("Gold")
    parts += [motor, plug]
assembly = Compound(children=parts)
assembly.label = "upper_arm_with_plugs"
