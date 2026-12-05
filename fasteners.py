"""Fastener table for the whole arm: one size per hole, the cutters that make them, and the record of each screw.
Owner, 2026-12-04: M3 clearance 3.1, M4 clearance 4.1, M3 cap-head counterbore 5.8, M4 7.2; M3 heat-set inserts are
4.0 mm outside, bore 3.8; inserts 3 / 5 / 8 mm long; screws 6 / 8 / 10 / 12 / 18 mm long.
No part file may define a screw, head, insert or nut dimension of its own (checks/fastener_check.py greps for it).
"""
from dataclasses import dataclass
import math

from build123d import Cone, Cylinder, Location, Plane, Pos, RegularPolygon, extrude

SCREW_LENGTHS = (6, 8, 10, 12, 18)  # owner
INSERT_LENGTHS = (3, 5, 8)  # owner
LENGTH_UNKNOWN = 0  # 'free:' joints only: the code gives no length and nothing here can work one out


@dataclass(frozen=True)
class Size:
    name: str
    d: float  # thread, nominal
    clear_d: float  # through hole
    head_d: float  # cap head, as bought
    head_h: float
    cbore_d: float  # counterbore for that head
    sink: float  # counterbore depth: head_h + 0.2, head just below the face
    nut_af: float  # pocket for a hex nut, across flats (0: no nut of this size in the arm)
    nut_h: float  # pocket depth
    min_engage: float  # thread a screw must be in (not the owner's; nothing calculated)


M3 = Size("M3", 3.0, 3.1, 5.5, 3.0, 5.8, 3.2, 5.7, 3.0, 3.0)
M4 = Size("M4", 4.0, 4.1, 7.0, 4.0, 7.2, 4.2, 0.0, 0.0, 4.0)
# M2 (rail and carriage screws): figures moved from parts/gripper_mech.py unchanged; the owner named M3 and M4 only.
M2 = Size("M2", 2.0, 2.4, 3.8, 2.0, 4.4, 2.2, 0.0, 0.0, 2.0)
# M5 (the base's four screws to the board): not the owner's, for the BOM and the head check only. The hole itself is
# parts/shoulder.py FLANGE_HOLE_R (5.5 mm), as it was.
M5 = Size("M5", 5.0, 5.5, 8.5, 5.0, 0.0, 0.0, 0.0, 0.0, 5.0)

NUT_M3_AF, NUT_M3_H = 5.5, 2.4  # the M3 hex nut itself, as bought: across flats, thickness

INSERT_M3_OD = 4.0  # owner
INSERT_M3_BORE_D = 3.8  # owner
INSERT_EXTRA = 0.5  # bore is this much deeper than the insert
INSERT_LEAD = 0.5  # 45 deg lead-in at the mouth


def seat(point, out) -> Location:
    """A screw's seat: origin at `point` on the face the head's underside bears on, +Z along `out` (out through the
    head). Also used for an insert's mouth: origin on the face it is pressed in from, +Z out of the bore."""
    return Location(Plane(origin=point, z_dir=out))


def clearance(size: Size, depth: float):
    """Through hole from the seat (z = 0) down to z = -depth, and 1 mm above the seat."""
    return Pos(0, 0, (1 - depth) / 2) * Cylinder(size.clear_d / 2, depth + 1)


def counterbore(size: Size, above: float = 1.0, sink: float = None):
    """Room for the cap head: from the seat (z = 0) up `sink` (the face the head is sunk from) and `above` beyond it."""
    h = (size.sink if sink is None else sink) + above
    return Pos(0, 0, h / 2) * Cylinder(size.cbore_d / 2, h)


def insert_bore(length: int, through: float = 0.0, open_to: float = 0.0):
    """Bore for an M3 heat-set insert `length` long, pressed in along -Z from a face at z = 0. `through` > 0 adds a
    screw clearance hole on to z = -through, so a long screw passes instead of bottoming. `open_to` > 0 makes it a
    through bore: full width down to z = -open_to (give a depth past the far face, so no skin is left there)."""
    assert length in INSERT_LENGTHS, length
    r, depth, lead = INSERT_M3_BORE_D / 2, max(length + INSERT_EXTRA, open_to), INSERT_LEAD
    tool = Pos(0, 0, -depth / 2) * Cylinder(r, depth)
    tool = tool + Pos(0, 0, -lead / 2) * Cone(r, r + lead, lead) + Pos(0, 0, 0.5) * Cylinder(r + lead, 1.0)
    if through > depth:
        tool = tool + Pos(0, 0, -(depth + through) / 2) * Cylinder(M3.clear_d / 2, through - depth + 0.2)
    return tool


def nut_pocket(size: Size, depth: float = None, above: float = 0.0):
    """Hex pocket, flats along X, from z = 0 down `depth` (default size.nut_h) and `above` over the face."""
    depth = size.nut_h if depth is None else depth
    return Pos(0, 0, -depth) * extrude(RegularPolygon(size.nut_af / math.sqrt(3), 6), depth + above)


@dataclass(frozen=True)
class Joint:
    """One group of identical screws. seats: Locations in the frame of the part list that owns the head; origin on
    the face the head's underside bears on, +Z out through the head (the screw runs along -Z).
    into: 'insert:<length>' | 'nut' | 'thread:<motor> <hole group>' | 'free:<reason>' (not checked for engagement, reason shown in the BOM).
    grip: 'insert' and 'nut' joints: from the seat along the screw to the insert's mouth, or to the face of the nut
    nearer the head. 'thread' joints leave it 0: checks/fastener_check.py measures it to the motor's hole."""
    name: str
    size: Size
    length: int  # one of SCREW_LENGTHS; LENGTH_UNKNOWN only with 'free:'
    seats: tuple
    into: str
    head_part: str  # label of the part the head sits in; 'bought:<what>' if it bears on a part that is not drawn
    grip: float = 0.0

    def at(self, frame: Location) -> "Joint":
        return Joint(self.name, self.size, self.length, tuple(frame * s for s in self.seats), self.into, self.head_part, self.grip)

    def head(self):
        return Pos(0, 0, self.size.head_h / 2) * Cylinder(self.size.head_d / 2, self.size.head_h)

    def shank(self):
        return Pos(0, 0, -self.length / 2) * Cylinder(self.size.d / 2, self.length)
