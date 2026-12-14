"""Render helper: J6 motor, disc, ring with its accessory pads, gripper motor, D405 mount and the
camera stand-in, turned so the tool axis is horizontal and the mount is on top (as in the home
pose). Set EXPLODE > 0 for a blowup along the tool axis; the mount and camera then also lift off the pad."""
import os

from build123d import Color, Compound, Pos, Rot

from parts import d405_mount
from parts import gripper
import params as P
from lib.robstride_el05 import robstride_el05

EXPLODE = float(os.environ.get("EXPLODE", "0"))
UP = Rot(0, 90, 0)  # tool axis +Z -> X, the -X pad -> up
m6 = UP * Rot(0, 0, gripper.DISC_CLOCK) * robstride_el05()  # J6: rotor face at z = 0; turned by the disc's clock so its pins and holes sit under the disc's (the model does not turn its rotor)
m6.label, m6.color = "el05_j6", Color("SlateGray")
parts = [m6]
lift = {"grip_j6_disc": 1.0, "grip_ring": 2.0, "d405_mount": 2.0, "d405_camera_stand_in": 2.0}
off_pad = {"d405_mount": 1.0, "d405_camera_stand_in": 1.0}  # away from the pad, along -X
fwd = {"d405_camera_stand_in": 3.0}  # the camera also comes out of the cup's front
for label, solid, color in gripper.j6_parts() + d405_mount.parts():
    s = UP * Pos(-EXPLODE * off_pad.get(label, 0.0), 0, EXPLODE * (lift[label] + fwd.get(label, 0.0))) * solid
    s.label, s.color = label, Color(color)
    parts.append(s)
mg = UP * Pos(0, 0, P.GRIP_FACE_Z + 3.0 * EXPLODE) * Rot(0, 0, P.GRIP_MOTOR_CLOCK) * robstride_el05()
mg.label, mg.color = "el05_grip", Color("DimGray")
parts.append(mg)
assembly = Compound(children=parts)
assembly.label = "j6_to_gripper"
