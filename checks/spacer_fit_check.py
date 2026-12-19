"""Fit check for the five rotor spacers' locating features and the J5 pivot sleeve. Writes spacer_fit_check.txt.

Each spacer (J1, J4, J5: three lugs in the RS00 rotor's relief pockets; J2, J3: a centre boss in the RS10P rotor's
pilot bore and three nubs in its dowel holes) against its own motor as the library draws it (nothing cut away):
- one valid solid; overlap with the motor as designed: must be 0;
- turned 60 deg about the joint's axis: must overlap (the features fit only where meant);
- the features (all of the spacer past the rotor's face): how many, smallest gap to the motor;
- the rest of the spacer touches the rotor's face;
- a 1 mm pin down each of the rotor's six tapped holes passes through the spacer without touching it or the motor.
J1 and J4, and J2 and J3, must each be one and the same solid (one print, two off).
J1 to J4: the motor stands where params.motor_mounts puts it with every joint at 0. J5: without its quarter turn
(params.J5_CLOCK); the model does not turn its rotor, and the rotor is turned to where the lugs meet its pockets.
Sleeve: size, hole and recess radii, overlap with the J5 plates and the carrier.
"""
import sys

from build123d import Box, Cylinder, GeomType, Pos, Rot

import arm
import params as P
from parts import links, shoulder, wrist
import lib.robstride_rs00 as RS00
import lib.robstride_rs10p as RS10P

out, fails = [], 0
TOL = 0.01  # mm3
FACE = 0.01  # mm: what counts as past the rotor's face


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


def part(group, label):
    return next(s for name, s, _ in group if name == label)


f0 = P.frames(q1=0, q2=0, q3=0, q4=0, q5=0, q6=0)
mounts = P.motor_mounts(f0)
link_at = {key: frame(f0) for key, frame, _, _ in arm._LINKS}
motors = {"rs00": (RS00, RS00.robstride_rs00()), "rs10p": (RS10P, RS10P.robstride_rs10p())}
# joint: spacer in its link's frame, where the motor's own frame is in that frame, motor kind, features expected, clearance drawn
CASES = (
    ("J1", shoulder.j1_spacer(), link_at["turret"].inverse() * mounts["rs00_j1"], "rs00", 3, links.LUG_CLEAR),
    ("J2", shoulder.j2_spacer(), link_at["turret"].inverse() * mounts["rs10p_j2"], "rs10p", 4, links.LUG_CLEAR),
    ("J3", part(links.forearm_parts(), "forearm_j3_spacer"), link_at["fa"].inverse() * mounts["rs10p_j3"], "rs10p", 4, links.LUG_CLEAR),
    ("J4", part(links.forearm_roll_parts(), "forearm_roll_spacer"), link_at["fr"].inverse() * mounts["rs00_j4"], "rs00", 3, links.LUG_CLEAR),
    ("J5", wrist.j5_spacer(), Pos(0, P.J5_STATOR_Y, 0) * Rot(90, 0, 0), "rs00", 3, links.LUG_CLEAR),
)
in_motor = {}
for joint, spacer, motor_at, kind, n_features, clear in CASES:
    lib, motor = motors[kind]
    s = in_motor[joint] = motor_at.inverse() * spacer  # in the motor's own frame: rotor face at z = lib.ROTOR_FACE_Z, +Z out of the motor
    z = lib.ROTOR_FACE_Z
    bb = s.bounding_box()
    expect(s.is_valid and len(s.solids()) == 1, f"{joint} spacer: valid={s.is_valid} solids={len(s.solids())} volume {s.volume:.2f} mm3, z {bb.min.Z:.2f} .. {bb.max.Z:.2f} in the motor's frame (rotor face at {z:.2f})")
    expect(ov(s, motor) < TOL, f"{joint} spacer vs motor, as designed: overlap {ov(s, motor):.3f} mm3")
    turned = ov(Rot(0, 0, 60) * s, motor)
    expect(turned > 1.0, f"{joint} spacer vs motor, turned 60 deg: overlap {turned:.3f} mm3 (must be > 0: the features only fit where meant)")
    below = s & (Pos(0, 0, z - FACE - 10) * Box(80, 80, 20))  # everything past the rotor's face
    n = 0 if below is None else len(below.solids())
    gap = float("nan") if n == 0 else below.distance_to(motor)
    expect(n == n_features and abs(gap - clear) < 0.005, f"{joint} features: {n} solids (want {n_features}), volume {0.0 if n == 0 else below.volume:.2f} mm3, reach {z - bb.min.Z:.2f} mm past the face, smallest gap to the motor {gap:.3f} mm (drawn {clear})")
    disc = s & (Pos(0, 0, z + FACE + 10) * Box(80, 80, 20))
    seat = disc.distance_to(motor) - FACE  # the disc is cut FACE above the rotor's face to leave the features out
    expect(abs(seat) < 0.005, f"{joint} disc to the rotor's face: {abs(seat):.3f} mm (seated: the features do not bottom)")
    pins = [Pos(x, y, z + 3.0) * Cylinder(1.0, 12.0) for x, y in lib.ROTOR_MOUNT_HOLES_XY]  # 3 mm into the tapped holes, out through the spacer
    worst_s, worst_m = max(ov(p, s) for p in pins), max(ov(p, motor) for p in pins)
    expect(worst_s < TOL and worst_m < TOL, f"{joint} screws: 6 pins down the rotor's tapped holes, worst overlap with the spacer {worst_s:.3f}, with the motor {worst_m:.3f} mm3")

# One print for J1 and J4 (links.rs00_thrust_spacer) and one for J2 and J3 (links.rs10p_spacer): in their motors'
# own frames the two of each pair must be the same solid.
for a, b in (("J1", "J4"), ("J2", "J3")):
    sa, sb = in_motor[a], in_motor[b]
    unshared = sum(0.0 if d is None else d.volume for d in (sa - sb, sb - sa))
    bb = sa.bounding_box()
    expect(unshared < TOL and abs(sa.volume - sb.volume) < TOL, f"{a} and {b} spacers are one part: volume not shared {unshared:.3f} mm3; {bb.size.X:.1f} dia, {bb.size.Z:.2f} tall with its features")

sleeve = wrist.j5_pivot_sleeve()
bb = sleeve.bounding_box()
radii = sorted({round(f.radius, 3) for f in sleeve.faces() if f.geom_type == GeomType.CYLINDER})
out.append(f"sleeve: valid={sleeve.is_valid} solids={len(sleeve.solids())} OD {bb.size.X:.2f} length {bb.size.Y:.2f} Y {bb.min.Y:.2f} .. {bb.max.Y:.2f}")
out.append(f"sleeve cylinder radii (mm): {radii}")
bracket = wrist.j5_plates_at(0.0)  # the two J5 plates as one shape (one bracket until 2026-12-19)
carrier = wrist.j6_carrier()
out.append(f"sleeve vs J5 plates: overlap {ov(sleeve, bracket):.3f} mm3, gap {sleeve.distance_to(bracket):.3f} mm")
out.append(f"sleeve vs carrier: overlap {ov(sleeve, carrier):.3f} mm3, gap {sleeve.distance_to(carrier):.3f} mm")
spacer = wrist.j5_spacer()
out.append(f"J5 spacer vs J5 plates: overlap {ov(spacer, bracket):.3f} mm3; spacer vs carrier: overlap {ov(spacer, carrier):.3f} mm3")
open("checks/spacer_fit_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
