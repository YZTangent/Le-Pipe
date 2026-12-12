"""Fastener table for the whole arm: one size per hole, the cutters that make them, and the record of each screw.
Owner, 2026-12-04: M3 clearance 3.1, M4 clearance 4.1, M3 cap-head counterbore 5.8, M4 7.2; M3 heat-set inserts are
4.0 mm outside, bore 3.8; inserts 3 / 5 / 8 mm long. Owner, 2026-12-12: the rack gripper's pinion screws are DIN 7991 countersunk M4 (M4_CSK; seat on the face the head is flush with). Owner, 2026-12-06: screws 6 / 8 / 12 / 16 mm long (were 6 / 8 / 10 / 12 / 18).
Owner, 2026-12-08: M2 heat-set inserts (the gripper rail's) are 3.0 mm outside, bore 2.9, 5 mm long.
No part file may define a screw, head, insert or nut dimension of its own. checks/fastener_check.py has a grep for
it (rule 8): a lint for the common forms, not a proof. It catches a constant whose name contains SCREW, HEAD, INSERT,
NUT or CLEAR and ends in _R, _D, _AF, _W, _H, _T, _BORE or _DIA (or is M<n>_R / _D), and a size of this table passed
as a bare number, '<number> / 2' or radius=<number> to Cylinder, Circle, RegularPolygon, _cyl, _cyl_x/y/z, _hole or
_radial. It does not catch a size under another name, a size computed from other numbers, or a size passed to any
other call; rule 9 of the check (every screw-sized hole in the printed parts lies on a declared screw's axis) is the
net under it.
"""
import dataclasses
from dataclasses import dataclass
import math

from build123d import Cone, Cylinder, Location, Plane, Pos, RegularPolygon, extrude

SCREW_LENGTHS = (6, 8, 12, 16)  # owner, 2026-12-06, for M3 and M4 ("we should only need x6 x8 x12 and x16"; not a hard rule: a site that cannot meet it is reported). Before: 6 / 8 / 10 / 12 / 18
M2_LENGTHS = (8,)  # the rack gripper's finger and rail screws (parts/gripper_rack.py states M2x8); the owner's lengths are for M3 and M4
INSERT_LENGTHS = (3, 5, 8)  # owner: M3 inserts
M2_INSERT_LENGTHS = (5,)  # owner, 2026-12-08: the rail's inserts on the rack gripper ("5mm long if it fits the current rail carrier, else 3mm long": it fits)
JOINT_KINDS = ("insert", "nut", "thread", "free")  # what a screw goes into: the part of Joint.into before the colon


@dataclass(frozen=True)
class Size:
    name: str
    d: float  # thread, nominal: the shank
    clear_d: float  # through hole
    head_d: float  # head, as bought
    head_h: float  # head's height, as bought
    head: str  # head style, for the BOM and for Joint.head(): 'cap' (socket head cap screw) or 'countersunk' (flat head in a countersink, flush: no counterbore). No button head in the arm since 2026-12-12 (the pinion's M4 button size left the table)
    cbore_d: float | None  # counterbore for that head; None: no counterbored head of this size in the arm
    sink: float | None  # counterbore depth: head_h + 0.2, head just below the face
    nut_pocket_af: float | None  # POCKET for a hex nut, across flats (the nut itself: NUT_M3_AF); None: no pocket of this size
    nut_pocket_h: float | None  # that pocket's depth (the nut itself: NUT_M3_H)
    min_engage: float  # thread a screw must be in (not the owner's; nothing calculated)


M3 = Size(
    name="M3",
    head="cap",
    d=3.0,
    clear_d=3.1,  # owner
    head_d=5.5,
    head_h=3.0,
    cbore_d=5.8,  # owner
    sink=3.2,
    nut_pocket_af=5.7,  # as parts/links.py had it before the table
    nut_pocket_h=3.0,
    min_engage=3.0,
)
M4 = Size(
    name="M4",
    head="cap",
    d=4.0,
    clear_d=4.1,  # owner
    head_d=7.0,
    head_h=4.0,
    cbore_d=7.2,  # owner
    sink=4.2,
    nut_pocket_af=None,  # no M4 nut in the arm
    nut_pocket_h=None,
    min_engage=4.0,
)
# M2 (rail and carriage screws): figures moved from parts/gripper_mech.py unchanged; the owner named M3 and M4 only.
M2 = Size(
    name="M2",
    head="cap",
    d=2.0,
    clear_d=2.4,
    head_d=3.8,
    head_h=2.0,
    cbore_d=4.4,
    sink=2.2,
    nut_pocket_af=None,
    nut_pocket_h=None,
    min_engage=2.0,
)
# M4 countersunk (the rack gripper's three pinion screws since 2026-12-12, parts/gripper_rack.py; owner: DIN 7991; M4x6 button heads before). Head 8.0 across (7.64 min), 2.3 tall, 90 deg: supplier tables, 2026-12-12, not the standard itself.
# The head is flush with the face it is sunk in: a Joint's seat is on that face and its length is counted from there (a countersunk screw's length includes its head).
M4_CSK = dataclasses.replace(M4, name="M4 countersunk", head="countersunk", head_d=8.0, head_h=2.3, cbore_d=None, sink=None)
CSK_M4_HEAD_MIN_D = 7.64  # the smallest M4 head those tables allow: in a countersink of the nominal head's width it sits (8.0 - 7.64) / 2 = 0.18 mm deeper, and its tip goes that much further
CSK_ANGLE = 90.0  # deg, included: the head's cone and the countersink's

SIZES = (M2, M3, M4, M4_CSK)


def allowed_lengths(size: Size) -> tuple:
    """The screw lengths a joint of this size may declare: the owner's for M3 and M4, M2's own."""
    return M2_LENGTHS if size is M2 else SCREW_LENGTHS

NUT_M3_AF, NUT_M3_H = 5.5, 2.4  # the M3 hex nut itself, as bought: across flats, thickness
WASHER_M3_T = 0.5  # plain M3 washer's thickness: from memory, not the owner's figure and not measured. No joint uses one since 2026-12-07 (the upper-arm pivot screws lost theirs)
NUT_M3_AC = 6.4  # the same nut across corners: 5.5 / cos 30 deg = 6.35, taken as 6.4 (gripper_mech's open stop keeps clear of it)
M2_PILOT_D = 2.0  # hole an M2 screw cuts its own thread in: the thread's nominal diameter. Only parts/gripper_mech.py (not in the arm) uses it since 2026-12-08: the rack gripper's rail screws go into inserts

INSERT_M3_OD, INSERT_M3_BORE_D = 4.0, 3.8  # owner: the insert outside, and its bore
INSERT_M2_OD, INSERT_M2_BORE_D = 3.0, 2.9  # owner, 2026-12-08 (the rail's inserts, parts/gripper_rack.py)
INSERT_EXTRA = 0.5  # a blind bore is this much deeper than the insert (not the owner's; the M2 inserts reuse it)
INSERT_LEAD = 0.5  # 45 deg lead-in at the mouth (not the owner's; the M2 inserts reuse it)


def _insert_row(size: Size) -> tuple:
    """(outside diameter, bore, allowed lengths) of the heat-set insert for this screw size."""
    if size is M3:
        return INSERT_M3_OD, INSERT_M3_BORE_D, INSERT_LENGTHS
    if size is M2:
        return INSERT_M2_OD, INSERT_M2_BORE_D, M2_INSERT_LENGTHS
    raise ValueError(f"no {size.name} heat-set insert in the table ({' and '.join(s.name for s in INSERT_SIZES)} only)")


INSERT_SIZES = (M3, M2)  # the screw sizes _insert_row has an insert for: the one list of them (Joint and checks/fastener_check.py read it)


def insert_od(size: Size) -> float:
    """The insert's outside diameter, as bought."""
    return _insert_row(size)[0]


def insert_bore_d(size: Size) -> float:
    """The bore the insert is pressed into."""
    return _insert_row(size)[1]


def insert_lengths(size: Size) -> tuple:
    """The insert lengths a joint of this size may declare."""
    return _insert_row(size)[2]


def seat(point, out) -> Location:
    """A screw's seat: origin at `point` on the face the head's underside bears on, +Z along `out` (out through the
    head). Also used for an insert's mouth: origin on the face it is pressed in from, +Z out of the bore."""
    return Location(Plane(origin=point, z_dir=out))


def clearance(size: Size, depth: float):
    """Through hole from the seat (z = 0) down to z = -depth, and 1 mm above the seat."""
    return Pos(0, 0, (1 - depth) / 2) * Cylinder(size.clear_d / 2, depth + 1)


def counterbore(size: Size, above: float = 1.0, sink: float | None = None):
    """Room for the cap head: from the seat (z = 0) up `sink` (the face the head is sunk from) and `above` beyond it."""
    if size.cbore_d is None:
        raise ValueError(f"{size.name} has no counterbore in the table")
    h = (size.sink if sink is None else sink) + above
    return Pos(0, 0, h / 2) * Cylinder(size.cbore_d / 2, h)


def _cone_h(d_wide: float, d_narrow: float) -> float:
    """Height over which a cone of CSK_ANGLE narrows from one diameter to the other."""
    return (d_wide - d_narrow) / 2 / math.tan(math.radians(CSK_ANGLE / 2))


def _require_countersunk(size: Size) -> None:
    """ValueError unless the size has a countersunk head."""
    if size.head != "countersunk":
        raise ValueError(f"{size.name} has no countersunk head in the table")


def countersink_d(size: Size) -> float:
    """The countersink's width at the face: the nominal head's, so that head is flush. (8.4 until review, 2026-12-12: an 8.0 head sat 0.2 mm deep in it and its tip went 2.7 mm into the EL05 rotor, the limit.)"""
    _require_countersunk(size)
    return size.head_d


def countersunk_head_min_d(size: Size) -> float:
    """The smallest head the tables allow for this size."""
    if size is not M4_CSK:
        raise ValueError(f"no smallest head for {size.name} in the table")
    return CSK_M4_HEAD_MIN_D


def countersunk_sink_max(size: Size) -> float:
    """How far below flush the smallest head sits in the countersink (both cones CSK_ANGLE; this figure holds for 90 deg)."""
    return (size.head_d - countersunk_head_min_d(size)) / 2 / math.tan(math.radians(CSK_ANGLE / 2))


def countersink_depth(size: Size) -> float:
    """How far below the face the countersink's cone meets the screw's through hole."""
    return _cone_h(countersink_d(size), size.clear_d)


def countersunk_head_depth(size: Size) -> float:
    """How far below the face the head's cone reaches, where it has narrowed to the thread: the cone alone (2.0 for M4). head_h (2.3, the tables' figure) is taller: what the 0.3 is (a rim above the cone) was not looked up, and no geometry here uses head_h for a countersunk size; it is only printed."""
    _require_countersunk(size)
    return _cone_h(size.head_d, size.d)


def countersink(size: Size, above: float = 1.0):
    """Room for a countersunk head, flush: a cone from the countersink's width at the seat (z = 0, the face the head is flush with) down to the through hole, and `above` of that width over the face."""
    wide, depth = countersink_d(size) / 2, countersink_depth(size)
    return Pos(0, 0, -depth / 2) * Cone(size.clear_d / 2, wide, depth) + Pos(0, 0, above / 2) * Cylinder(wide, above)


def insert_bore(length: int, open_to: float = 0.0, size: Size = M3):
    """Bore for a heat-set insert of `size` (M3 unless given), `length` long, pressed in along -Z from a face at
    z = 0: blind, INSERT_EXTRA deeper than the insert. `open_to` > 0 makes it a through bore: full width down to
    z = -open_to (give a depth past the far face, so no skin is left there). A narrower relief hole below a blind
    bore is the caller's: clearance(size, depth) at the same mouth."""
    if length not in insert_lengths(size):
        raise ValueError(f"{size.name} insert length {length} is not one of {insert_lengths(size)}")
    r, depth, lead = insert_bore_d(size) / 2, max(length + INSERT_EXTRA, open_to), INSERT_LEAD
    tool = Pos(0, 0, -depth / 2) * Cylinder(r, depth)
    return tool + Pos(0, 0, -lead / 2) * Cone(r, r + lead, lead) + Pos(0, 0, 0.5) * Cylinder(r + lead, 1.0)


def nut_pocket(size: Size, depth: float | None = None, above: float = 0.0):
    """Hex pocket, two corners on the X axis, from z = 0 down `depth` (default size.nut_pocket_h) and `above` over the face."""
    if size.nut_pocket_af is None:
        raise ValueError(f"{size.name} has no nut pocket in the table")
    depth = size.nut_pocket_h if depth is None else depth
    return Pos(0, 0, -depth) * extrude(RegularPolygon(size.nut_pocket_af / math.sqrt(3), 6), depth + above)


@dataclass(frozen=True)
class Joint:
    """One group of identical screws. seats: Locations in the frame of the part list that owns the head; origin on
    the face the head (or its washer) bears on, +Z out through the head (the screw runs along -Z). A countersunk
    head's seat is on the face it is flush with: the head lies below it, and the length counts from it.
    into: 'insert:<length>' | 'nut' | 'thread:<motor or carriage> <hole group>' | 'free:<reason>' (not checked for engagement, reason shown in the BOM).
    counted: False for an accessory's screws the owner leaves out of the BOM's totals and of the allowed lengths; they are still tested.
    washer: thickness of what sits between head and seat; the shank below the seat is length - washer.
    grip: 'insert' and 'nut' joints: from the seat along the screw to the insert's mouth, or to the face of the nut
    nearer the head. 'thread' joints leave it 0: checks/fastener_check.py measures it to the motor's hole.
    The stack between seat and thread, as drawn, may hold air; all of it must be declared here, as one of:
    pull_in: air that the screw closes when tightened (a spacer or sleeve drawn short);
    gap: air that stays (a running fit between two parts the screw crosses);
    undrawn: thickness of bought parts in the stack that are not drawn.
    nut_part: 'nut' joints: label of the part the nut bears on; 'bought:<what>' if that part is not drawn."""
    name: str
    size: Size
    length: int | None  # one of SCREW_LENGTHS; None (not declared) only with 'free:'
    seats: tuple
    into: str
    head_part: str  # label of the part the head sits in; 'bought:<what>' if it bears on a part that is not drawn
    grip: float = 0.0
    washer: float = 0.0
    pull_in: float = 0.0
    gap: float = 0.0
    undrawn: float = 0.0
    nut_part: str = ""
    counted: bool = True

    def __post_init__(self):
        if self.kind not in JOINT_KINDS:
            raise ValueError(f"{self.name}: into = {self.into!r}: its kind must be one of {JOINT_KINDS}")
        if self.kind == "insert":
            if self.size not in INSERT_SIZES:
                raise ValueError(f"{self.name}: into = {self.into!r}: no {self.size.name} insert in the table ({' and '.join(s.name for s in INSERT_SIZES)} only)")
            if not self.target.isdigit() or int(self.target) not in insert_lengths(self.size):
                raise ValueError(f"{self.name}: into = {self.into!r}: {self.size.name} insert length must be one of {insert_lengths(self.size)}")
        if self.kind in ("thread", "free") and not self.target:
            raise ValueError(f"{self.name}: into = {self.into!r}: say which thread, or why it is free, after the colon")
        if self.kind == "nut" and (self.target or not self.nut_part):
            raise ValueError(f"{self.name}: a 'nut' joint is into = 'nut' and names nut_part")
        if self.kind != "nut" and self.nut_part:
            raise ValueError(f"{self.name}: nut_part is for 'nut' joints only")
        if self.kind in ("insert", "nut") and not self.grip > 0:
            raise ValueError(f"{self.name}: an '{self.kind}' joint declares its grip (seat to the insert's mouth or the nut), more than 0")
        if self.kind in ("thread", "free") and self.grip:
            raise ValueError(f"{self.name}: grip is for 'insert' and 'nut' joints; a thread's is measured to the motor's hole")
        if self.kind == "free" and (self.pull_in or self.gap or self.undrawn):
            raise ValueError(f"{self.name}: pull_in, gap and undrawn describe a tested stack; a 'free:' joint has none")
        if self.size.head == "countersunk" and self.washer:
            raise ValueError(f"{self.name}: no washer under a countersunk head")
        if min(self.washer, self.pull_in, self.gap, self.undrawn) < 0:
            raise ValueError(f"{self.name}: washer, pull_in, gap and undrawn cannot be negative")
        if self.length is None and self.kind != "free":
            raise ValueError(f"{self.name}: only a 'free:' joint may leave its length undeclared")
        if not self.seats:
            raise ValueError(f"{self.name}: no seats")

    @property
    def kind(self) -> str:
        return self.into.split(":", 1)[0]

    @property
    def target(self) -> str:
        """What follows the colon of `into`: the insert's length, the motor and hole group, or the reason."""
        return self.into.split(":", 1)[1] if ":" in self.into else ""

    @property
    def insert_length(self) -> int:
        if self.kind != "insert":
            raise ValueError(f"{self.name} is not into an insert")
        return int(self.target)

    @property
    def head_bought(self) -> str | None:
        """What the head bears on, if that is a bought part that is not drawn; else None."""
        return self.head_part.split(":", 1)[1] if self.head_part.startswith("bought:") else None

    @property
    def nut_bought(self) -> str | None:
        """What the nut bears on, if that is a bought part that is not drawn; else None."""
        return self.nut_part.split(":", 1)[1] if self.nut_part.startswith("bought:") else None

    def at(self, frame: Location) -> "Joint":
        return dataclasses.replace(self, seats=tuple(frame * s for s in self.seats))

    def head(self):
        """The head and whatever is under it (the washer, drawn as wide as the head), standing on the seat. A countersunk
        head: its cone, head_d wide at the seat and narrowing below it to the thread (nothing stands above the seat)."""
        if self.size.head == "countersunk":
            depth = countersunk_head_depth(self.size)
            return Pos(0, 0, -depth / 2) * Cone(self.size.d / 2, self.size.head_d / 2, depth)
        h = self.washer + self.size.head_h
        return Pos(0, 0, h / 2) * Cylinder(self.size.head_d / 2, h)

    def shank(self):
        """The shank: from under the head (washer above the seat) down its whole length. Countersunk: from the seat, through the head's cone."""
        if self.length is None:
            raise ValueError(f"{self.name}: length not declared, no shank")
        return Pos(0, 0, self.washer - self.length / 2) * Cylinder(self.size.d / 2, self.length)
