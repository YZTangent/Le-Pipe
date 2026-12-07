"""Render helper: the turret fork with each arch option of shoulder._stop_wall, in a row along X.
Left to right: tangent (as built), tombstone, ellipse, bell. Each with the J2 motor plate's outline disc (R 32.5)
on the J2 axis inside the drive wall, to show the plates' round end behind the wall."""
from build123d import Color, Compound, Pos

from parts import links as K
from parts import shoulder
from lib.robstride_rs00 import robstride_rs00  # noqa: F401  (makes the sandbox ship lib/)
from lib.robstride_rs10p import robstride_rs10p  # noqa: F401

ARCHES = ("tangent", "tombstone", "ellipse", "bell")
PITCH = 110.0
parts = []
for i, arch in enumerate(ARCHES):
    fork = Pos(i * PITCH, 0, 0) * shoulder.turret_fork(arch=arch)
    fork.label, fork.color = f"fork_{i + 1}_{arch}", Color("DarkOrange")
    parts.append(fork)
    for s, name in ((-1, "motor"), (1, "pivot")):
        disc = Pos(i * PITCH, 0, 0) * K._cyl_y(K.R_LOBE, s * K.UA_SEAT, s * (K.UA_SEAT + K.UA_PLATE_T))
        disc.label, disc.color = f"ref_plate_{name}_{i + 1}", Color("SlateGray")
        parts.append(disc)
assembly = Compound(children=parts)
assembly.label = "fork_arch_options"
