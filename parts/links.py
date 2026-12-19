"""Step 2: link bodies with bolt-on side plates (shape draft).

Each link = one plain box with rounded long edges (the body) + printed side plates that carry
the actuators and bearings. Plates lie on the two side faces of the body, sit in a shallow
flat part of those faces, edge to edge with the rounded corners; each has one dovetail pin
that slides along the link into a socket cut in the body, so the screws only lock them.

Link frame: long direction +Z, joint (pitch) axis along Y, thickness along X.
Each body is a hollow box, ribbed inside. Its +X face (the one tucked between the two
links when the arm is folded) has a flat lid set inside the rounded edges, end to end, screwed into inserts.
Cable openings, the same at every end: one in the end wall, one in the lid, one in the floor, all one size.
The two bodies are one print (owner, 2026-12-11: both 41 .. 179 along their link; one builder at two lengths from 2026-11-30).
Screws: M3 through the body's wall into hex nuts in pockets inside it, for the plate screws; M4 cap screws into each RS10P's stator
(motor plates), M3 cap screws into its rear cap (pivot plates), M4 into the J3 rotor (elbow). Every head sits in a round
counterbore; no countersunk screws (owner, 2026-11-24).
"""

import math

from build123d import Axis, Box, Circle, Cone, Cylinder, Edge, Kind, Location, Plane, Polygon, Polyline, Pos, Rectangle, RectangleRounded, RegularPolygon, Rot, Solid, Spline, ThreePointArc, Wire, chamfer, extrude, fillet, make_face, offset

import fasteners as F
import params as P
import lib.robstride_rs00 as RS00
import lib.robstride_rs10p as RS10P

# --- Section
BODY_T = 46.0  # (historic) 46 mm section: still sets HW, the 34 mm feet of the elbow plates on the J4 cup
# Owner, 2026-11-26: the upper-arm body is a straight 55 x 55 mm box (no waist). Each RS10P's 59.1 mm barrel is
# centred on Y = 0 and cups 2.05 mm into each side plate (a 58 mm x 2.05 mm pocket round the 57 mm barrel).
# Owner, 2026-12-02: 48 mm thick (X), the same as the plates' tongues, which now cover the side faces edge to edge
# (asked for 43, the tongue's width then; 48 so the plate-screw nuts at x = +/-16 still fit inside: 0.7 mm to the floor).
UA_BODY_T = 48.0  # thickness (X): floor to lid
UA_BODY_W = 55.0  # width (Y): plate seat to plate seat
# Owner, 2026-11-29 (prototype): the forearm's turning body is the same 55 x 55 section as the upper arm (was 46 x 46).
FA_BODY_T = UA_BODY_T  # forearm turning body thickness (X): the same body (48 since 2026-12-02)
FA_BODY_W = 55.0  # forearm turning body width (Y)
# Its end pieces' legs keep their thickness (owner: not to be compromised; 5.5 before, inside the 57 mm circle) and now
# stand outside the body: the J4 end plate is 55 (X) x 66.1 (Y).
ROLL_LEG_T = 5.55  # owner, 2026-11-29: level with the J5 bracket's walls (both 33.05 from the axis); 2.35 mm under the M3 heads (2.3 on the old 5.5 mm legs)
# Leg of the body's four long-edge chamfers (45 deg, owner 2026-12-19: changed back from R6 fillets, 2026-11-21).
# Owner, 2026-12-02: only between the seats; over each seat the corners are square, and the leg fades to zero along
# the tongue's rounded end corner (the edge of the chamfer on the side face follows that corner's arc).
BEVEL = 6.0
HALF_T = BODY_T / 2.0
HW = HALF_T - BEVEL  # 17, half width of a 46 mm body's flat side face
UA_HW = UA_BODY_T / 2.0  # 24, half width of the tongues and legs on the two bodies: the whole side face (was 21.5, between the rounded edges)

# --- Plates
PLATE_T = 6.0
# Upper-arm side plates (owner, 2026-11-24: cap screws, no countersinks): 8 mm so the counterbored heads keep
# 3.8 mm (M4, motor plate) and 3.3 mm (M3, pivot plate, behind the rear-cap pocket) of plate under them (was 6, countersunk).
UA_PLATE_T = 8.0
R_LOBE = P.RS10P_R + P.WALL  # 32.5, round end of every plate (sets the fold clearance)
# Owner, 2026-12-02: a bent XT30 (2+2) plug, 10 mm off the barrel, sits between each RS10P and the body's end (the
# socket that faces the body points straight at its end wall). 1 mm more than plug + air is not the owner's figure.
PLUG_ROOM = P.J5_PLUG_H + P.RUN_CLEAR + 1.0  # 12.5
MOTOR_GAP = P.RS10P_R + PLUG_ROOM  # 41 (was 30: barrel + 1.5), body end stays this far from a housed motor axis
SEAT_L = 40.0  # owner, 2026-11-30: every seat on a body is 40 mm long (upper arm was 45, forearm 36)
UA_OVERLAP = SEAT_L
# Sliding dovetail (owner, 2026-11-21), along the link. The plate carries one dovetail pin; the
# body has the matching undercut socket cut into its side face, so the body's two overhanging
# edges are the tails and nothing stands proud of the body.
DT_H, DT_ROOT = 4.0, 10.0  # pin height and width where it leaves the plate; 45 deg flanks, so 18 mm at its tip (owner: bigger; was 3 / 8 / 14)
DT_FIT = 0.1  # air between the pin and the socket, on every face (owner, 2026-12-17, try: 0.15 before; the 0.15 test print "fits nicely")
# Owner, 2026-11-30 (try): on the two 55 mm bodies the dovetail is slightly larger and the plate screws sit further out
# to the sides. The J4 cup and the elbow plates keep DT_H, DT_ROOT and SCREW_X: their 34 mm feet have no room (the
# heads there already keep only 1.5 mm of wall at the foot's edge). The three figures below are not the owner's.
BODY_DT_H, BODY_DT_ROOT = 4.3, 12.0  # 20.6 mm at its tip (was 4 / 10 / 18). 4.5 deep, as first shown to the owner, left 1.85 mm between socket floor and nut pocket floor; dovetail_check wants 2.0, 4.3 leaves 2.05
BODY_SCREW_X = 16.0  # was 12.6; head 2.6 mm from the edge of the 43 mm flat face
# Plate screws (owner, 2026-11-21): M3 through the body's side wall into a hex nut pushed into a
# pocket from inside the body. No heat-set inserts.
# Every screw hole, head counterbore, nut pocket and insert bore takes its size from fasteners.py (owner, 2026-12-04:
# M3 holes 3.1, heads 5.8; M4 holes 4.1, heads 7.2; insert bores 3.8). Nut pocket: F.M3.nut_pocket_af across flats, F.M3.nut_pocket_h deep.
# x = 12.6: beside the dovetail's socket, 1.69 mm of body between them with 3.1 mm holes (1.54 with 3.4; dovetail_check wants 1.5) (was 13.5, and 11 before that; owner,
# 2026-11-24: moved in so the flush cap heads keep 1.5 mm of wall at the 34 mm foot's edge). 7.5 from the seat's
# ends (was 6): the nut then clears the body's end wall.
SCREW_X, SCREW_END = 12.6, 7.5
# Plate screws' M3 cap heads (5.5 x 3) sit flush in counterbores in every dovetailed plate, foot and leg (owner, 2026-11-24):
# F.M3.cbore_d (5.8 mm) wide, F.M3.sink (3.2) deep; 1.5 mm of wall left at the 34 mm foot's edge.
MOTOR_CUP_R = P.RS10P_R + 0.5  # 29: 58 mm cup in each upper-arm plate round the 57 mm motor barrel

# --- Hollow body
WALL_T = 4.0  # floor, lid top, end walls, side walls away from the plates
PLATE_WALL = 9.5  # least side wall behind a plate seat (4.45 mm dovetail socket outside on the two bodies, 3 mm nut pockets inside)
BODY_NUT_Y = UA_BODY_W / 2.0 - PLATE_WALL + F.M3.nut_pocket_h  # 21.0: floor of the plate screws' nut pockets, from the body's centre plane (the nut's face nearer the screw's head)
LID_MARGIN = 1.0  # lid edge to the start of the waist's rounded edge
LID_LIP = 2.0  # ledge the lid panel rests on, all round
LID_SCREW_END = 20.0  # end lid screws, from the body's end: their bosses sit between the two rows of plate-screw nuts
# Owner, 2026-12-02: lid screws' heads sunk flush, holes moved toward the centre, gentler slope under the bosses.
LID_SCREW_IN = 6.0  # screw centre, in from the lid's edge: y = +/-14.5 (was 4: 16.5; a counterbore there breaks out of the side of the lid's plug)
LID_PAD = 1.0  # pad under the lid at each screw: 5 mm of lid there, 1.8 mm under the head's counterbore; the bosses start this much lower
LID_BOSS_SLOPE = 30.0  # deg between a boss's underside and the side wall (was 45). Not the owner's figure: "less steep"
LID_INSERT_L = 5  # M3 heat-set inserts in the lid bosses, 5 mm long (owner, 2026-12-07: all inserts 5 mm; 8 before): bore 5.5 deep (F.insert_bore)
LID_TAB_FIT = 0.15  # air each side of the lid's end tabs in the end walls' slots
RIB_NOTCH = 8.0  # the two side ribs are cut away this long beside each lower plate-screw nut
# Cable openings (owner, 2026-11-30): end wall, floor and lid at each end, all the same shape and size.
OPEN_W, OPEN_L, OPEN_R = 20.0, 24.0, 3.0  # width (Y), length (Z in floor and lid, X in the end wall), corner radius. 20 x 24 is not an owner figure.
OPEN_FROM_END = 16.0  # centre of the floor and lid openings: they start at the end wall (4..28 mm from the end)
# Ribs (owner, 2026-11-30): three lengthwise on the floor, 7 mm tall ("lets try 7mm for all 3 first"; 15 mm stood in
# front of the lower plate-screw nuts), and low cross ribs.
RIB_T, RIB_H = 2.0, 7.0  # lengthwise ribs
RIB_Y = 12.0  # the two side ribs; the third is on the centreline
CROSS_H = 4.0  # cross ribs, on the floor and up the side walls
CROSS_PITCH = SEAT_L / 3  # 13.3: stations between the nut rows and the lid-screw bosses

# --- Upper arm, Y stations
UA_SEAT = UA_BODY_W / 2.0  # 27.5, plate seat on the 55 mm upper-arm body
MOTOR_CUP_DEPTH = -P.RS10P_STATOR_Y - UA_SEAT  # 2.05: each plate cups the 59.1 mm motor barrel by this much
PIVOT_IN = UA_SEAT + UA_PLATE_T + P.RUN_CLEAR  # 37.0, inner face of whatever straddles the upper arm (fork walls, elbow plates)

# --- Off-side pivot at J2 and J3 (owner, 2026-11-21: same as the J5 coupling). A 608 bearing
# (8 x 22 x 7) sits in the straddling part, pressed in from inside against a lip. A sleeve with a collar
# goes into its inner ring from inside, before the arm drops in; one M3x8 from outside, its head sunk in the sleeve's end,
# holds it on the upper arm's off-side plate. Owner, 2026-12-07: no washer under the head; nothing clamps the inner ring
# from outside: the 608 is held by its outer ring's press fit against the lip, and by the sleeve's collar inside.
B608_BORE_R = 11.1  # pocket for the 22 mm outer ring
B608_LIP_R = 9.0  # opening left by the 0.9 mm lip
B608_W = 7.1
PIVOT_COLLAR_R = 6.0  # 12 mm collar on the sleeve, against the inner ring
# Owner, 2026-11-26: the pivot plate's outside face stays flat so it prints face down (2026-12-08: flat inside the
# 2 mm chamfer round its outline, as the motor plate's); the 1.5 mm stand-off to
# the 608's inner ring is not on the plate. Owner, 2026-12-08: it is a collar on the sleeve (a loose 12 mm ring
# before, 2026-11-26 to 12-08; no recess for it in the plate since 2026-12-06). The collar cannot pass the 608's
# 8 mm bore, so the sleeve goes into the bearing from inside and the arm drops in past it: the collar fills the
# whole P.RUN_CLEAR between the plate and the part that straddles it. Owner, 2026-12-09: the same sleeve at J5, whose
# bracket loses its boss; the sleeve takes J5's printed and tested measurements.
MOTOR_PLATE_CHAMFER = 2.0  # owner, 2026-11-26: 2 mm x 45 deg round the motor plates' outside face; 2026-12-08: the pivot plates' too
PIVOT_SLEEVE_R = 4.1  # 8.2 mm OD (owner; printed and tested at J5): press fit in the 608's 8.0 bore (7.9, a slip fit, until 2026-12-09)
# RS10P rotor screws at J2 (turret fork's wall) and J3 (elbow housing's cheek): 6 x M4x16 through an 8 mm wall and the spacer.
# 2026-12-06: heads sunk 2.2 (was F.M4.sink, 4.2, with M4x12 that reached 2.25 mm of thread): 5.8 mm of wall under the head,
# stack 11.75, 4.25 mm in thread (limit 4.8). The 4 mm heads stand 1.8 mm proud of the wall's outside face. Not the owner's figure.
RS10P_ROTOR_HEAD_SINK = 2.2
PIVOT_SLEEVE_OUT = 6.7  # the pin's free end, from the collar: 0.3 short of the bearing's outer face
PIVOT_LEAD_IN = 0.4  # 45 deg, on the pin's free end: the end that enters the bearing
# M3 heat-set insert for the clamp screw, pressed in from the plate's outside face, in a bore right through the plate
# (as before 2026-12-04, now 3.8 mm). 5.95 mm of plate from there to the motor cup's floor (5.35 under the ring's recess,
# gone 2026-12-06): 5 mm is the longest insert that is no longer.
PIVOT_INSERT_L = 5

# --- Forearm, Y stations
FA_SEAT = -P.J5_STATOR_Y  # 25.55, plate seat on the body = J5 stator face
FA_BASE_OV = 36.0  # overlap of the J4 cup's tongues on the forearm body

# --- J4 bearing (6812: 60 x 78 x 10) around the J4 motor body. z = 0 is the J4 rotor face.
BRG_R_IN, BRG_R_OUT = 30.0, 39.0
BRG_Z0, BRG_Z1 = -14.0, -4.0  # bearing sits just behind the motor's front face
CUP_R = BRG_R_OUT + 3.0  # 42, outside of the housing
CUP_REAR = BRG_Z0 - 1.0
SLEEVE_R_IN = P.RS00_R + 0.1  # fixed sleeve between motor body and bearing bore (1.4 mm wall)


def _prism(sketch, ya, yb):
    """Extrude an (x, z) sketch along Y between ya and yb."""
    lo, hi = sorted((ya, yb))
    return Pos(0, hi, 0) * Rot(90, 0, 0) * extrude(sketch, hi - lo)


def _cyl_y(radius, ya, yb, x=0.0, z=0.0):
    lo, hi = sorted((ya, yb))
    return Pos(x, (lo + hi) / 2, z) * Rot(90, 0, 0) * Cylinder(radius, hi - lo)


def _oct_wire(z, half_t, half_w, c):
    t = half_t
    pts = [
        (-t + c, -half_w), (t - c, -half_w), (t, -half_w + c), (t, half_w - c),
        (t - c, half_w), (-t + c, half_w), (-t, half_w - c), (-t, -half_w + c),
    ]
    return (Pos(0, 0, z) * Polygon(*pts, align=None)).faces()[0].outer_wire()


def _oct_solid(z0, z1, half_t, half_w, c):
    if c <= 0.01:
        return Pos(0, 0, (z0 + z1) / 2) * Box(2 * half_t, 2 * half_w, z1 - z0)
    return Solid.make_loft([_oct_wire(z0, half_t, half_w, c), _oct_wire(z1, half_t, half_w, c)])


# Owner, 2026-12-18: the body prints lid side up; nothing inside it is to need supports. Measured on the body before:
# the cavity's two lid-side corners 45 deg from level with a 1.34 mm level strip above them (the lid ledge's
# underside), the nut pockets' roofs 30 deg from level. Neither angle below is the owner's figure.
CAVITY_ROOF = 60.0  # deg from level: the cavity's lid-side corners, from the side wall up to the edge of the lid plug's opening (as the lid bosses' undersides: LID_BOSS_SLOPE off the wall)
NUT_ROOF = 45.0  # deg from level: gable over each plate-screw nut pocket (the hex's own two upper faces are 30)


def _cavity_solid(z0, z1, half_t, half_w, c, top_half):
    """Cavity prism z0..z1: the two floor corners cut c at 45 deg (they face up); on the lid side the walls lean in at
    CAVITY_ROOF from half_w to top_half, the lid plug's opening, so no level strip is left under the ledge. Where the
    cavity is no wider than the opening (behind a seat) the lid-side corners are square."""
    t, top = half_t, min(half_w, top_half)
    rise = (half_w - top) * math.tan(math.radians(CAVITY_ROOF))
    pts = [(-t + c, -half_w), (t - rise, -half_w), (t, -top), (t, top), (t - rise, half_w), (-t + c, half_w), (-t, half_w - c), (-t, -half_w + c)]
    pts = [q for i, q in enumerate(pts) if math.dist(q, pts[i - 1]) > 1e-9]
    return Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), z1 - z0)


def _nut_roof(size, room, depth, above):
    """Gable over a F.nut_pocket (same frame: hex corners on X, +X up as printed): from the hex's two upper side
    corners at NUT_ROOF up to a ridge, cut level `room` above the nut's axis where the ridge would stand higher."""
    af, r = size.nut_pocket_af, size.nut_pocket_af / math.sqrt(3)
    k = math.tan(math.radians(NUT_ROOF))
    ridge = r / 2 + af / 2 * k
    if ridge <= room:
        pts = [(r / 2, af / 2), (r / 2, -af / 2), (ridge, 0.0)]  # counter-clockwise: the sketch faces +Z, as the hex does
    else:
        w = af / 2 - (room - r / 2) / k
        pts = [(r / 2, af / 2), (r / 2, -af / 2), (room, -w), (room, w)]
    roof = Pos(0, 0, -depth) * extrude(Polygon(*pts, align=None), depth + above)
    bb = roof.bounding_box()
    assert abs(bb.min.Z + depth) < 1e-6 and abs(bb.max.Z - above) < 1e-6, "nut roof extruded the wrong way"
    return roof


def _round_wire(z, half_t, half_w, r):
    return (Pos(0, 0, z) * RectangleRounded(2 * half_t, 2 * half_w, r)).faces()[0].outer_wire()


def _round_solid(z0, z1, half_t, half_w, r):
    return Pos(0, 0, z0) * extrude(RectangleRounded(2 * half_t, 2 * half_w, r), z1 - z0)


# Prototype (branch explore/s-curve-proto, owner 2026-12-17): the dovetail's two flanks as an S instead of a straight
# 45 deg line. Same depth, root and tip widths and fit; the S leaves the seat face square and meets the pin's tip face
# square. View scripts set this before they build. Looks only so far: no check has been run on an S flank.
DT_FLANK = 2.2  # owner, 2026-12-17: n = 2.2 (65.6 deg overhang at mid-depth, against 45: print and try). None: straight. "cos": half a cosine wave (as the body's waist blend). A number n > 1: t^n / (t^n + (1-t)^n), n times as steep at mid-depth as the straight flank
DT_FLANK_N = 24  # points the S is drawn through


def _dt_s(t):
    """The S: 0 at the seat face (t = 0), 1 at the pin's tip (t = 1), level at both ends."""
    if DT_FLANK == "cos":
        return (1 - math.cos(math.pi * t)) / 2
    n = float(DT_FLANK)
    return t**n / (t**n + (1 - t) ** n)


def _dt_s_section(seat, grow, h, root_w):
    """Section of the S-flanked pin (or, with grow, of its socket: the flank moved out by grow along its own normal)."""
    n = DT_FLANK_N
    raw = [(root_w / 2 + h * _dt_s(k / n), seat - h * k / n) for k in range(n + 1)]
    flank = []
    for k, (x, y) in enumerate(raw):
        (xa, ya), (xb, yb) = raw[max(k - 1, 0)], raw[min(k + 1, n)]
        tx, ty = (0.0, -1.0) if k in (0, n) else (xb - xa, yb - ya)  # square at both ends
        d = math.hypot(tx, ty)
        flank.append((x - ty / d * grow, y + tx / d * grow))  # outward: away from the pin's centre plane, toward the seat
    (x0, _), (x1, _) = flank[0], flank[-1]
    y_tip, y_top = seat - h - grow, seat + 0.5  # 0.5 past the face: into the plate, or clear of the body
    right = Spline(*flank, tangents=[(0, -1), (0, -1)])
    left = Spline(*[(-x, y) for x, y in reversed(flank)], tangents=[(0, 1), (0, 1)])
    tip = [(x1, seat - h)] + ([(x1, y_tip), (-x1, y_tip)] if grow else []) + [(-x1, seat - h)]
    top = Polyline((-x0, seat), (-x0, y_top), (x0, y_top), (x0, seat))
    return make_face([right, Polyline(*tip), left, top])


def _dt_pin(s, seat, za, zb, grow=0.0, h=DT_H, root_w=DT_ROOT):
    """Dovetail pin on the plate on side s (+1/-1) of a body face at |y| = seat, along Z from za
    to zb: it leaves the plate root_w wide and widens into the body, h deep. grow > 0 gives the socket
    to cut from the body: every face moved out by grow."""
    if DT_FLANK is None:
        q = grow * math.sqrt(2)
        root, tip, y_tip = root_w / 2 + q, root_w / 2 + h + grow + q, seat - h - grow
        # 0.5 past the face: into the plate, or clear of the body
        pts = [(-tip, y_tip), (tip, y_tip), (root, seat), (root, seat + 0.5), (-root, seat + 0.5), (-root, seat)]
        section = Polygon(*pts, align=None)
    else:
        section = _dt_s_section(seat, grow, h, root_w)
    pin = Pos(0, 0, za) * extrude(section, zb - za)
    return pin if s > 0 else Rot(0, 0, 180) * pin  # the section is symmetric about x = 0


def _seat_y(x, y, z, s):
    """Seat of a screw along Y at (x, y, z), its head toward s (+1/-1). (An insert's mouth likewise: pressed in from s.)"""
    return F.seat((x, y, z), (0, s, 0))


def _cbore_y(size, seat):
    """Cutter for a cap screw at `seat`, sunk size.sink into a face: through hole to 14 mm below that face and a round counterbore to 1 mm above it."""
    return seat * (F.clearance(size, 14 - size.sink) + F.counterbore(size))


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def _cyl_z(radius, za, zb):
    return Pos(0, 0, (za + zb) / 2) * Cylinder(radius, zb - za)


# --- Locating features on the loose rotor spacers (owner, 2026-12-08: J1 to J4 as J5). They centre and clock the disc
# on the rotor before the screws go in; the disc's face seats on the rotor, the features do not bottom. Sizes other
# than J5's lugs are the agent's, approved by the owner as a set. Nothing sized for load: the screws carry the torque.
LUG_CLEAR = 0.2  # all round: lugs against the RS00 pocket's outline, nubs against the RS10P's dowel holes
LUG_H = 2.0  # RS00 pocket is 3.3 deep
BOSS_D = 15.8  # owner, 2026-12-18 (was RS10P.ROTOR_PILOT_BORE_D - 2 * LUG_CLEAR = 17.6; lib pilot bore unchanged at 18.0)
BOSS_H = 3.0  # RS10P pilot bore is 18.0 x 5.0, 0.3 chamfer at its mouth
BOSS_CHAMFER = 0.4
NUB_H = 2.5  # RS10P dowel holes are 3.0 x 3.5
NUB_CHAMFER = 0.3


def _stud(radius, height, cham):
    """Round stud hanging from z = 0 down to -height, its lower end chamfered."""
    cyl = Pos(0, 0, -height / 2) * Cylinder(radius, height)
    return chamfer(cyl.edges().sort_by(Axis.Z)[0], cham)


def rs00_rotor_lugs(part, face_at):
    """`part` plus three lugs for the RS00 rotor's three relief pockets (wedge-shaped, r 6.5 to 16, at 60/180/300 deg):
    the pocket's outline LUG_CLEAR smaller all round, LUG_H tall. `face_at` places the motor's own axes with the origin
    at the centre of the rotor's face (+Z out of the motor) in the part's frame. Fits in 3 of the 6 screw positions."""
    lug = offset(RS00.robstride_rs00_rotor_pocket_outline(), amount=-LUG_CLEAR)
    for ang in RS00.ROTOR_POCKET_ANGLES_DEG:
        part = part + face_at * Pos(0, 0, -LUG_H) * extrude(Rot(0, 0, ang) * lug, LUG_H)
    return part


def rs10p_rotor_boss(part, face_at):
    """`part` plus a centre boss (BOSS_D dia) for the RS10P rotor's pilot bore and three nubs for its three dowel holes
    (27.3 mm circle, 0/120/240 deg, 30 deg from the screws, LUG_CLEAR smaller in radius). `face_at` as in
    rs00_rotor_lugs. Fits in 3 of the 6 screw positions."""
    part = part + face_at * _stud(BOSS_D / 2, BOSS_H, BOSS_CHAMFER)
    for x, y in RS10P.ROTOR_DOWEL_HOLES_XY:
        part = part + face_at * Pos(x, y, 0) * _stud(RS10P.ROTOR_DOWEL_HOLE_D / 2 - LUG_CLEAR, NUB_H, NUB_CHAMFER)
    return part


# --- Spacer on an RS00 rotor under a thrust bearing: one part, printed twice, for J1 and J4 (owner, 2026-12-09).
THRUST_SPACER_R = 17.0  # 34 mm through the seat and the lower washer, which stands still
THRUST_SPACER_GUIDE_R = 17.45  # 34.9 mm: centres the cage and the upper washer (35 mm bores)
# Owner, 2026-12-09: the spacer is 0.1 mm shorter than the stack (7.9 in 8.0), so the part bolted on lands on the
# bearing first and the six screws close the 0.1: the drawing errs to preload, not play. Too tall and the bearing runs
# loose. The pull is also an axial load on the motor's own bearing; nothing here is sized for it.
THRUST_SPACER_SHORT = 0.1

# --- Hard stops at J1 and J4: a dog on this spacer (owner, 2026-12-15 / 16; docs/changes/2026-12-17-joint-stops-j1-j3-j4-requirement-plan.md).
# Nothing sized for load; every figure is the agent's unless marked. z below is from the rotor's face (the spacer's frame). The
# plate the motor hangs from is z -1.0 .. 4.0 (stator face to bearing seat) at both joints, its bore r 18.5.
# J4 (+/-90): the dog runs in a pocket through the elbow housing's plate and lands on the pocket's two ends.
# J1 (+/-210): the base sleeve's bore is opened to a ring all round, with one fixed block in the plate's lower half; the dog runs in
# the upper half, over the block, and pushes a loose shuttle (shoulder.j1_shuttle) onto the block: 720 - dog - block - 2 x shuttle = 420.
# Hand sums (not checked): the stops hold about 6 N.m at J4 and 3 N.m at J1 before PETG (50 MPa) crushes; the RS00's peak is 14 N.m.
# The lower washer loses its seat from r 18.5 to DOG_POCKET_R (its needle track starts at 19.5): over 210 deg at J4, all round at J1.
DOG_R = 20.0  # the spacer is r 17.0
DOG_HALF = 15.0  # deg each side of its middle where it leaves the spacer: 8.8 mm across there
DOG_TIP_HALF_W = 3.6  # owner: the dog tapers inwards, long side on the spacer. 7.2 mm across at its tip
DOG_Z = (1.6, 3.6)  # upper half of the plate; 0.4 under the lower washer
# Middle of the dog on the spacer, deg from its +X (the rotor's screws are at 30 + 60 k). Owner: J1's fixed block is on +Y of the base
# sleeve (6.35 mm wall and the rib; +X has 1.35 mm over a plug window). One print, so J4's pocket is about +Y of the housing too.
DOG_AT = 90.0
DOG_POCKET_R = 20.5  # 1.6 mm of plate left to the stator screws' counterbores (r 22.1)
DOG_PLATE_Z = (-1.0, 4.0)
J4_HALF_RANGE = 90.0


def _wedge(a0, a1, za, zb, r=70.0):
    """Prism over the angles a0 .. a1 (deg, a0 < a1 < a0 + 360) about Z, from za to zb."""
    n = max(2, int(math.ceil((a1 - a0) / 10.0)) + 1)
    pts = [(0.0, 0.0)] + [(r * math.cos(math.radians(a0 + (a1 - a0) * k / (n - 1))), r * math.sin(math.radians(a0 + (a1 - a0) * k / (n - 1)))) for k in range(n)]
    return Pos(0, 0, za) * extrude(Polygon(*pts, align=None), zb - za)


def _sector(r0, r1, a0, a1, za, zb):
    """Piece of a ring: radii r0 .. r1, angles a0 .. a1, z za .. zb."""
    return (_cyl_z(r1, za, zb) - _cyl_z(r0, za - 1, zb + 1)) & _wedge(a0, a1, za, zb)


def dog_strip(r0, r1, za, zb):
    """The dog's plan about +X, cut to the radii r0 .. r1 and z za .. zb: the strip between its two flanks, which run straight from
    the spacer (DOG_HALF at r 17.0) to the tip (DOG_TIP_HALF_W at DOG_R) and on. Every face that meets a flank (J4's pocket ends,
    J1's shuttle and block ends) is cut with this same strip, so the two lie flat on each other."""
    x0, y0 = THRUST_SPACER_R * math.cos(math.radians(DOG_HALF)), THRUST_SPACER_R * math.sin(math.radians(DOG_HALF))
    x1, y1 = math.sqrt(DOG_R**2 - DOG_TIP_HALF_W**2), DOG_TIP_HALF_W
    y = lambda x: y0 + (y1 - y0) / (x1 - x0) * (x - x0)  # noqa: E731
    xa, xb = 12.0, 24.0
    strip = Pos(0, 0, za) * extrude(Polygon((xa, -y(xa)), (xb, -y(xb)), (xb, y(xb)), (xa, y(xa)), align=None), zb - za)
    return (_cyl_z(r1, za, zb) - _cyl_z(r0, za - 1, zb + 1)) & strip


def _j4_dog_pocket():
    """What the dog sweeps from q4 = -90 to +90, out to DOG_POCKET_R, in the forearm's frame: a piece of ring and, at each end, the dog's own strip."""
    r0, za, zb = CAP_BORE_R - 0.5, DOG_PLATE_Z[0] - 0.5, DOG_PLATE_Z[1] + 0.5
    cut = _sector(r0, DOG_POCKET_R, -J4_HALF_RANGE, J4_HALF_RANGE, za, zb)
    for q in (-J4_HALF_RANGE, J4_HALF_RANGE):
        cut = cut + Rot(0, 0, q) * dog_strip(r0, DOG_POCKET_R, za, zb)
    return Pos(0, 0, P.J4_ROTOR_Z) * Rot(0, 0, DOG_AT) * cut


def rs00_thrust_spacer():
    """Drawn on the rotor's face (z = 0, +Z out of the motor, to the part bolted on): stepped, 34 mm up to the top of
    the lower washer, 34.9 mm in the cage and the upper washer; three lugs under it in the rotor's pockets
    (rs00_rotor_lugs); six M3 holes. Its top is THRUST_SPACER_SHORT below the top of the upper washer. One dog on its side, at DOG_AT:
    the hard stop of J1 and J4 (see DOG_R)."""
    top = P.J1_SPACER_T - THRUST_SPACER_SHORT  # 7.9
    z_step = P.J1_SPACER_T - (P.THRUST_STACK - P.AS3552_T)  # 5.0, top of the lower washer
    part = _cyl_z(THRUST_SPACER_R, 0.0, z_step) + _cyl_z(THRUST_SPACER_GUIDE_R, z_step, top)
    part = rs00_rotor_lugs(part, Pos(0, 0, 0))
    for x, y in _ring(6, 13.5, 30):  # the rotor's six M3 holes
        part = part - Pos(x, y, top / 2) * Cylinder(F.M3.clear_d / 2, top + 2)
    return part + Rot(0, 0, DOG_AT) * dog_strip(THRUST_SPACER_R - 0.2, DOG_R, *DOG_Z)  # the stop dog (J1 and J4)


def _cyl_x(radius, xa, xb, y, z):
    lo, hi = sorted((xa, xb))
    return Pos((lo + hi) / 2, y, z) * Rot(0, 90, 0) * Cylinder(radius, hi - lo)


PLATE_CORNER_R = 6.0  # every square corner of a plate's outline is rounded to this
PLATE_NECK_R = 15.0  # owner, 2026-11-26: fillet where a plate's tongue meets the taper to the motor lobe


def _round_corners(part, corners, r=PLATE_CORNER_R):
    """Round outline corners seen from the side. corners: (x, z, sx, sz), with (sx, sz) the
    signs pointing out of the part at that corner."""
    for x, z, sx, sz in corners:
        block = Pos(x - sx * r / 2, 0, z - sz * r / 2) * Box(r, 200, r)
        part = part - (block - _cyl_y(r, -101, 101, x - sx * r, z - sz * r))
    return part


# Prototype (branch explore/s-curve-proto, owner 2026-12-17): the outline between a plate's round lobe and its tongue as
# one curve, tangent to the lobe and to the tongue's straight side, instead of the straight taper and the R15 neck fillet.
PLATE_NECK = "arc"  # owner, 2026-12-17: "arc", the J5 bracket walls' outline (wrist, branch rest-stops). "taper": straight taper + PLATE_NECK_R fillet (as on main). "arc": one arc that ends at the body's end (z = a). A number r: an arc of that radius; the tongue's straight side then runs on toward the lobe. "spline": a spline from where the taper leaves the lobe today to the body's end


def plate_neck_arc_r(a, hw=HW):
    """Radius of the one arc tangent to the lobe and to the tongue's side that ends at z = a."""
    return (hw * hw + a * a - R_LOBE * R_LOBE) / (2 * (R_LOBE - hw))


def _plate_neck(a, hw):
    """Right-hand neck curve, from the lobe up to the tongue's side: (edge, its end on the lobe, z where it meets the side)."""
    if PLATE_NECK == "spline":
        ang = math.atan2(a, hw) - math.acos(R_LOBE / math.hypot(hw, a))  # where the straight taper leaves the lobe
        t = (R_LOBE * math.cos(ang), R_LOBE * math.sin(ang))
        return Spline(t, (hw, a), tangents=[(-math.sin(ang), math.cos(ang)), (0, 1)]), t, a
    r = plate_neck_arc_r(a, hw) if PLATE_NECK == "arc" else float(PLATE_NECK)
    cx, cz = hw + r, math.sqrt((R_LOBE + r) ** 2 - (hw + r) ** 2)  # arc's centre: r outside the side, R_LOBE + r from the axis
    phi = math.atan2(cz, cx)
    t = (R_LOBE * math.cos(phi), R_LOBE * math.sin(phi))
    mid = (cx - r * math.cos(phi / 2), cz - r * math.sin(phi / 2))
    return ThreePointArc(t, mid, (hw, cz)), t, cz


def _plate_sketch(a, ov, hw=HW):
    """Round lobe at the joint axis (origin), neck (PLATE_NECK), tongue from z = a to a + ov."""
    tongue = Pos(0, a + ov / 2) * Rectangle(2 * hw, ov)
    if PLATE_NECK == "taper":
        d = math.hypot(hw, a)
        ang = math.atan2(a, hw) - math.acos(R_LOBE / d)
        tx, tz = R_LOBE * math.cos(ang), R_LOBE * math.sin(ang)
        taper = Polygon((tx, tz), (hw, a), (-hw, a), (-tx, tz), align=None)
        return Circle(R_LOBE) + taper + tongue
    edge, (tx, tz), z_side = _plate_neck(a, hw)
    mirrored = edge.mirror(Plane.YZ)
    neck = make_face([edge, Polyline((hw, z_side), (hw, a + 1), (-hw, a + 1), (-hw, z_side)), mirrored, Polyline((-tx, tz), (tx, tz))])
    return Circle(R_LOBE) + neck + tongue


def _plate_seats(s, a, ov, seat, inner, t=PLATE_T, hw=HW):
    """Seats of a side plate's four screws (arguments as _side_plate): M3 cap heads sunk F.M3.sink into its outside face."""
    return [_seat_y(x, s * (inner + t - F.M3.sink), z, s) for x in (-BODY_SCREW_X, BODY_SCREW_X) for z in (a + SCREW_END, a + ov - SCREW_END)]


def _side_plate(s, a, ov, seat, inner, t=PLATE_T, hw=HW):
    """Plate on side s (+1/-1), t thick. Sits on the body at |y| = seat; flat part starts at |y| = inner."""
    y_in, y_out = s * inner, s * (inner + t)
    plate = _prism(_plate_sketch(a, ov, hw), y_in, y_out)
    tongue = Pos(0, a + ov / 2) * Rectangle(2 * hw, ov)
    if inner > seat + 1e-6:  # stepped plate: pad between the body and the flat part
        plate = plate + _prism(tongue, s * seat, y_in)
    plate = plate + _dt_pin(s, seat, a, a + ov - DT_FIT, h=BODY_DT_H, root_w=BODY_DT_ROOT)  # stops just short of the socket's blind end
    for st in _plate_seats(s, a, ov, seat, inner, t):  # through hole down to the body's face, head counterbore
        plate = plate - st * F.clearance(F.M3, inner + t - F.M3.sink - seat) - st * F.counterbore(F.M3)
    plate = _round_corners(plate, [(-hw, a + ov, -1, 1), (hw, a + ov, 1, 1)])
    neck = [e for e in plate.edges().filter_by(Axis.Y) if abs(abs(e.center().X) - hw) < 0.05 and abs(e.center().Z - a) < 0.05]
    return fillet(neck, PLATE_NECK_R) if neck and PLATE_NECK == "taper" else plate


def _slot_x(xa, xb, z, width, length, r, square=0):
    """Cutter for an opening through a wall facing +/-X, from x = xa to xb: width along Y, length along Z, rounded corners.
    square = +1 / -1: the two corners at its +Z / -Z end are left square."""
    cut = Pos(xa, 0, z) * Rot(0, 90, 0) * extrude(RectangleRounded(length, width, r), xb - xa)
    if square:
        cut = cut + Pos((xa + xb) / 2, 0, z + square * length / 4) * Box(abs(xb - xa), width, length / 2)
    return cut


def _edge_cut_wire(sx, sy, hx, hy, rho, z):
    """Section at z of what a 45 deg chamfered long edge takes off the corner (sx * hx, sy * hy) of the body: the corner
    outside a 45 deg line with leg rho from each face, drawn 1 mm past the faces. Same six edges in the same order at any rho."""
    cx, cy = sx * hx, sy * hy
    ox, oy = cx - sx * rho, cy - sy * rho
    pts = [(ox, cy), (ox, cy + sy), (cx + sx, cy + sy), (cx + sx, oy), (cx, oy)]
    edges = [Edge.make_line((x0, y0, z), (x1, y1, z)) for (x0, y0), (x1, y1) in zip(pts, pts[1:])]
    edges.append(Edge.make_line((cx, oy, z), (ox, cy, z)))
    return Wire(edges)


def _edge_cutters(hx, hy, a, b):
    """Cutters that chamfer the body's four long edges between the seats (a .. b) by BEVEL x 45 deg, and fade that leg to
    zero over the last BEVEL of each seat: at a distance t into the seat the leg is BEVEL - sqrt(BEVEL^2 - t^2), so
    on the side face the chamfer's edge is the arc of the tongue's rounded end corner (owner, 2026-12-02 / 12-19)."""
    r = BEVEL
    angles = [4.0] + [10.0 * k for k in range(1, 10)]  # 4 deg: 0.015 mm radius, 0.42 mm short of the full fade
    fade = [(r * (1 - math.sin(math.radians(t))), r * (1 - math.cos(math.radians(t)))) for t in angles]  # (distance into the seat, radius), ending at the seat's end with the full radius
    cutters = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            wire = lambda rho, z: _edge_cut_wire(sx, sy, hx, hy, rho, z)
            cutters.append(Solid.make_loft([wire(r, a), wire(r, b)]))
            cutters.append(Solid.make_loft([wire(rho, a - t) for t, rho in fade]))
            cutters.append(Solid.make_loft([wire(rho, b + t) for t, rho in reversed(fade)]))
    return cutters


def _lid_screw_yz(z0, z1):
    """(y, z) of the lid screws on the +Y side of a body z0..z1 (each has a twin at -y): a pair at each end, between
    the two rows of plate-screw nuts, and a pair at mid length."""
    y = UA_BODY_W / 2.0 - BEVEL - LID_MARGIN - LID_SCREW_IN
    return [(y, z) for z in (z0 + LID_SCREW_END, (z0 + z1) / 2, z1 - LID_SCREW_END)]


def _lid_seats(s, y, z):
    """One lid screw at (s * y, z): the seat of its head, sunk F.M3.sink into the lid's face, and the mouth of its
    insert on top of the boss, LID_PAD below the lid's plug."""
    hx = UA_BODY_T / 2.0
    return F.seat((hx - F.M3.sink, s * y, z), (1, 0, 0)), F.seat((hx - WALL_T - LID_PAD, s * y, z), (1, 0, 0))


def _body(z0, z1, plate_seats):
    """Hollow 48 (X) x 55 (Y) box z0..z1 with a lid inset in its +X face. Returns (body, lid).
    plate_seats: the seats, in the body's frame, of every screw of the plates and legs it carries (16): each gets its
    hole through the side wall and its nut pocket on that screw's axis.
    Both link bodies are this, at the same length (owner, 2026-12-11; two lengths before); the two ends are alike.

    Outside: square corners over each SEAT_L long seat, where the plate's tongue covers the side face edge to edge;
    BEVEL on the four long edges between the seats, fading out along the tongue's end corner (_edge_cutters).
    Each end: a plate seat on both Y faces (the body's own side faces, no recess) with the dovetail's socket, open at
    the body's end, and four screw holes with nut pockets; an opening in the end wall, one in the floor and one in
    the lid, all OPEN_W x OPEN_L. The end wall's opening is a U, open to the lid face; a tab on the lid closes it
    (owner, 2026-12-02). Lid: one panel from end face to end face, resting on a ledge and on the end walls; screws
    with their heads sunk flush. Ribs: three lengthwise on the floor, cross ribs on the floor and side walls.
    """
    hx, hy = UA_BODY_T / 2.0, UA_BODY_W / 2.0
    in_t = hx - WALL_T
    hw_mid, hw_seat = hy - WALL_T, hy - PLATE_WALL  # cavity half width: between the seats, behind a seat
    corner = BEVEL - 2 * WALL_T + WALL_T * math.sqrt(2)  # the two floor corners inside: 45 deg, 4 mm from the chamfered edge
    start, end = z0 + WALL_T, z1 - WALL_T
    a, b, mid, length = z0 + SEAT_L, z1 - SEAT_L, (z0 + z1) / 2, z1 - z0

    body = Pos(0, 0, mid) * Box(2 * hx, 2 * hy, length)
    for cutter in _edge_cutters(hx, hy, a, b):
        body = body - cutter
    for s in (-1, 1):  # dovetail sockets: open at the body's end, blind at the other
        for za, zb in ((z0 - 1, a), (b, z1 + 1)):
            body = body - _dt_pin(s, hy, za, zb, DT_FIT, BODY_DT_H, BODY_DT_ROOT)
    # Cavity: a plain prism, narrower behind the seats (solid wall for the dovetail and the nuts).
    plug_half = hy - BEVEL - LID_MARGIN - LID_LIP  # 18.5: half width of the lid plug's opening above the cavity
    cavity = _cavity_solid(start, a, in_t, hw_seat, corner, plug_half) + _cavity_solid(a, b, in_t, hw_mid, corner, plug_half) + _cavity_solid(b, end, in_t, hw_seat, corner, plug_half)
    body = body - cavity
    for z in (z0, z1):  # opening through each end wall, and the wall above it: a U open to the lid face
        body = body - Pos(0, 0, z - WALL_T - 1) * extrude(RectangleRounded(OPEN_L, OPEN_W, OPEN_R), 2 * WALL_T + 2)
        body = body - Pos((hx + 1) / 2, 0, z) * Box(hx + 1, OPEN_W, 2 * WALL_T + 2)

    # Lid: a 2 mm panel in the +X face, end to end, as wide as fits inside the rounded edges; under it a 2 mm plug,
    # LID_LIP narrower each side, between the end walls. The panel rests on the ledge beside the plug and on the end walls.
    lid_half, t = hy - BEVEL - LID_MARGIN, WALL_T / 2
    plug_half = lid_half - LID_LIP
    panel = Pos(hx - t / 2, 0, mid) * Box(t, 2 * lid_half, length)
    plug = Pos(in_t + t / 2, 0, mid) * Box(t, 2 * plug_half, end - start)
    lid = panel + plug
    for zw in (z0 + WALL_T / 2, z1 - WALL_T / 2):  # a tab down each end wall's U, to the opening's upper edge
        lid = lid + Pos((OPEN_L / 2 + hx - t) / 2, 0, zw) * Box(hx - t - OPEN_L / 2, OPEN_W - 2 * LID_TAB_FIT, WALL_T)
    body = body - Pos(hx - t / 2 + 1, 0, mid) * Box(t + 2, 2 * lid_half, length + 2)
    body = body - Pos(in_t + t / 2 + 0.5, 0, mid) * Box(t + 1, 2 * plug_half, end - start)

    # Cross ribs on the floor and side walls (open toward the lid): CROSS_PITCH apart over each seat, measured from
    # the body's end; evenly spaced between the seats at the nearest pitch to that.
    n = max(1, round((b - a) / CROSS_PITCH))
    stations = [z0 + k * CROSS_PITCH for k in (1, 2, 3)] + [a + j * (b - a) / n for j in range(1, n)] + [z1 - k * CROSS_PITCH for k in (3, 2, 1)]
    for z in stations:
        slab = (Pos(0, 0, z) * Box(100, 100, RIB_T)) & cavity
        hw = hw_mid if a + RIB_T < z < b - RIB_T else hw_seat
        x_lo = -in_t + CROSS_H
        body = body + (slab - Pos((x_lo + 60) / 2, 0, z) * Box(60 - x_lo, 2 * (hw - CROSS_H), RIB_T + 1))
    # Lengthwise ribs on the floor. The two side ribs run end wall to end wall; the centre one stops at the floor
    # openings, which lie on the centreline.
    slot_in = OPEN_FROM_END + OPEN_L / 2  # inner end of a floor opening, from the body's end
    for y, za, zb in ((-RIB_Y, start, end), (0.0, z0 + slot_in, z1 - slot_in), (RIB_Y, start, end)):
        body = body + Pos(-in_t + RIB_H / 2, y, (za + zb) / 2) * Box(RIB_H, RIB_T, zb - za)

    def lid_screw(y, z, wall_y):
        """Boss under the lid for one screw each side, its top LID_PAD below the lid's plug: 9 mm deep at its inner
        edge, its underside sloping LID_BOSS_SLOPE off the side wall down to it. The lid has a pad that fills the
        step, so the M3 cap head sits in a counterbore with its top just below the lid's face."""
        nonlocal body, lid
        y0, y1, deep = y - 4, wall_y + 0.5, 9.0
        top = _lid_seats(1, y, z)[1].position.X  # top of the boss = mouth of the insert
        drop = (y1 - y0) / math.tan(math.radians(LID_BOSS_SLOPE))
        pts = [(in_t, y0), (in_t, y1), (top - deep - drop, y1), (top - deep, y0)]
        for s in (-1, 1):
            head, mouth = _lid_seats(s, y, z)
            side = pts if s > 0 else [(x, -yy) for x, yy in reversed(pts)]
            boss = Pos(0, 0, z - 4) * extrude(Polygon(*side, align=None), 8)
            pad = Pos((top + in_t) / 2, s * (y0 + plug_half) / 2, z) * Box(LID_PAD, plug_half - y0, 8)
            body = body + (boss & cavity) - pad
            body = body - mouth * F.insert_bore(LID_INSERT_L)
            lid = lid + pad
            lid = lid - head * F.clearance(F.M3, head.position.X - top + 1) - head * F.counterbore(F.M3)

    for y, z in _lid_screw_yz(z0, z1):
        lid_screw(y, z, hw_mid)

    # Plate screws: through hole in the side wall and a hex pocket for the nut in the wall's inside face, on the axis
    # of each screw. Cut last, after the ribs and bosses, so none of them is put back in a nut's way.
    for st in sorted(plate_seats, key=lambda st: (st.position.Y > 0, round(st.position.X, 6), round(st.position.Z, 6))):
        s, x, z = (1 if st.position.Y > 0 else -1), st.position.X, st.position.Z
        body = body - _cyl_y(F.M3.clear_d / 2, s * (hw_seat - 1), s * (hy + 1), x, z)
        # Pocket from the wall's inside face out to BODY_NUT_Y, two corners along X; cut from 3 mm in front of the wall, so nothing inside stands in the nut's way.
        pocket_at = Location(Plane(origin=(x, s * hw_seat, z), x_dir=(1, 0, 0), z_dir=(0, -s, 0)))
        body = body - pocket_at * F.nut_pocket(F.M3, above=3.0)
        body = body - pocket_at * _nut_roof(F.M3, in_t - x, F.M3.nut_pocket_h, 3.0)  # no roof under NUT_ROOF; the upper row's ridge stops at the lid plug's floor
    # The lower nuts lie below the side ribs' tops (5 mm in front of the wall): a gap in each side rib beside every one.
    for y in (-RIB_Y, RIB_Y):
        for z in (z0 + SCREW_END, a - SCREW_END, b + SCREW_END, z1 - SCREW_END):
            za, zb = max(z - RIB_NOTCH / 2, start), min(z + RIB_NOTCH / 2, end)  # not into the end wall (it left a 0.5 mm pocket there, level roof)
            body = body - Pos(-in_t + RIB_H / 2 + 0.5, y, (za + zb) / 2) * Box(RIB_H + 1, RIB_T + 1, zb - za)
    # Openings near each end, in the lid and in the floor opposite it (through the cross ribs that cross them).
    # Owner, 2026-12-02: their two corners nearer the body's end (the motor) are square, as the end-wall U's two
    # corners on the lid side now are; the other two keep OPEN_R.
    for z, toward_end in ((z0 + OPEN_FROM_END, -1), (z1 - OPEN_FROM_END, 1)):
        lid = lid - _slot_x(in_t - 1, hx + 1, z, OPEN_W, OPEN_L, OPEN_R, toward_end)
        body = body - _slot_x(-hx - 1, -in_t + RIB_H + 1, z, OPEN_W, OPEN_L, OPEN_R, toward_end)
    return body, lid


def _far_end(length):
    """Places an end-local part (tongue toward +Z) at the far joint, tongue toward -Z."""
    return Pos(0, 0, length) * Rot(0, 180, 0)


def _pivot_insert_mouth():
    """Mouth of the clamp screw's insert in a pivot plate: its outside face, under the sleeve's collar."""
    return _seat_y(0.0, UA_SEAT + UA_PLATE_T, 0.0, 1)


def pivot_sleeve_seat(y0, x=0.0, z=0.0):
    """Seat of the clamp screw's head in a pivot sleeve that sits on a flat face at y = y0.

    Sunk F.M3.sink below the pin's free end: 5.0 mm of sleeve under the head, so an M3x8 has 3.0 mm in the insert
    whose mouth is in that face (owner, 2026-12-09). No washer (owner, 2026-12-07).
    """
    return _seat_y(x, y0 + P.RUN_CLEAR + PIVOT_SLEEVE_OUT - F.M3.sink, z, 1)


def pivot_sleeve(y0, x=0.0, z=0.0):
    """The pivot sleeve of J2, J3 and J5, one part: a 12 mm collar and an 8.2 mm pin, drawn toward +Y from the flat face at y = y0 it sits on.

    The collar fills P.RUN_CLEAR between that face and a 608's inner ring; the pin is a press fit in the ring.
    It goes into the bearing from inside before the two halves of the joint come together (the collar cannot pass
    the bore); an M3x8 from outside, head sunk in the pin's end, holds it on the face.
    """
    y1 = y0 + P.RUN_CLEAR  # collar's far face = the inner ring's near face
    y2 = y1 + PIVOT_SLEEVE_OUT  # the pin's free end
    c = PIVOT_LEAD_IN
    part = _cyl_y(PIVOT_COLLAR_R, y0, y1, x, z) + _cyl_y(PIVOT_SLEEVE_R, y1, y2 - c, x, z)
    part = part + Pos(x, y2 - c / 2, z) * Rot(90, 0, 0) * Cone(PIVOT_SLEEVE_R - c, PIVOT_SLEEVE_R, c)  # lead-in, narrow at the free end
    st = pivot_sleeve_seat(y0, x, z)  # through the sleeve to 1 mm past the collar's face, head recess to 1 mm past the free end
    return part - st * F.clearance(F.M3, st.position.Y - y0 + 1) - st * F.counterbore(F.M3)


def b608_seat(part, x=0.0, z=0.0, y_out=None):
    """Cut a 608 pocket (open toward the upper arm, lip on the outside) into a part whose inner face is at PIVOT_IN."""
    y_out = PIVOT_IN + 9.0 if y_out is None else y_out
    part = part - _cyl_y(B608_BORE_R, PIVOT_IN - 1, PIVOT_IN + B608_W, x, z)
    return part - _cyl_y(B608_LIP_R, PIVOT_IN + B608_W - 0.6, y_out + 1, x, z)


_UA_PLATE = dict(a=MOTOR_GAP, ov=UA_OVERLAP, seat=UA_SEAT, inner=UA_SEAT, t=UA_PLATE_T, hw=UA_HW)  # the four upper-arm plates: _side_plate and _plate_seats


def _ua_plate_chamfer(plate, s):
    """MOTOR_PLATE_CHAMFER x 45 deg round the outline of an upper-arm plate's outside face (side s, away from the motor); holes not chamfered."""
    y_face = s * (UA_SEAT + UA_PLATE_T)
    face = max((f for f in plate.faces() if abs(f.center().Y - y_face) < 1e-6 and abs(abs(f.normal_at().Y) - 1) < 1e-6), key=lambda f: f.area)
    return chamfer(face.outer_wire().edges(), MOTOR_PLATE_CHAMFER)


def _ua_body_z():
    """Upper-arm body: its two ends along the link."""
    return MOTOR_GAP, P.UPPER_ARM_L - MOTOR_GAP


def _ua_stator_seats():
    """RS10P stator: 6 x M4 cap screws on a 51 mm circle, heads sunk into the motor plate's outside face (1.5 mm to the part that straddles)."""
    return [_seat_y(x, -UA_SEAT - UA_PLATE_T + F.M4.sink, z, -1) for x, z in _ring(6, 25.5, 30)]


def _ua_rear_seats():
    """RS10P rear cap: 4 x M3 cap screws on a 38 mm circle, heads sunk into the pivot plate's outside face."""
    return [_seat_y(x, UA_SEAT + UA_PLATE_T - F.M3.sink, z, 1) for x, z in _ring(4, 19.0, 45)]


def upper_arm_parts(explode: float = 0.0) -> list:
    """J2 axis at z = 0, J3 axis at z = UPPER_ARM_L. Returns [(label, solid, colour)].

    Symmetric end to end (owner, 2026-11-21): each end holds an RS10P between two flat plates,
    rotor through the -Y plate, pivot sleeve on the +Y plate. The same two plates serve both ends.
    """
    L = P.UPPER_ARM_L
    body, lid = _body(*_ua_body_z(), [st for _, _, seats in _ua_plate_groups() for st in seats])

    motor = _ua_plate_chamfer(_side_plate(-1, **_UA_PLATE), -1)
    motor = motor - _cyl_y(MOTOR_CUP_R, -UA_SEAT + 1, P.RS10P_STATOR_Y)  # 2.05 mm cup round the motor's front end
    motor = motor - _cyl_y(20.0, -UA_SEAT + 1, -UA_SEAT - UA_PLATE_T - 1)  # rotor (and the loose disc on it) passes through
    for st in _ua_stator_seats():
        motor = motor - _cbore_y(F.M4, st)
    pivot = _ua_plate_chamfer(_side_plate(1, **_UA_PLATE), 1)  # owner, 2026-12-08: chamfered just like the motor plate
    pivot = pivot - _cyl_y(MOTOR_CUP_R, UA_SEAT - 1, UA_SEAT + MOTOR_CUP_DEPTH)  # 2.05 mm cup: the motor's rear cap seats on its floor
    mouth = _pivot_insert_mouth()  # insert for the clamp screw: through bore, to 1 mm past the motor cup's floor
    pivot = pivot - mouth * F.insert_bore(PIVOT_INSERT_L, open_to=mouth.position.Y - (UA_SEAT + MOTOR_CUP_DEPTH) + 1)
    for st in _ua_rear_seats():
        pivot = pivot - _cbore_y(F.M3, st)
    sleeve = pivot_sleeve(_pivot_insert_mouth().position.Y)  # on the plate's outside face, over the insert's mouth

    # Exploded: the plates slide off their dovetails along the link; the sleeves also move out along Y.
    off2, off3 = Pos(0, 0, -explode), Pos(0, 0, explode)
    side = Pos(0, explode, 0)
    far = _far_end(L)
    return [
        ("upper_arm_body", body, "LightSteelBlue"),
        ("upper_arm_lid", Pos(explode, 0, 0) * lid, "SteelBlue"),
        ("upper_arm_plate_j2_motor", off2 * motor, "DarkOrange"),
        ("upper_arm_plate_j2_pivot", off2 * pivot, "Goldenrod"),
        ("upper_arm_plate_j3_motor", off3 * far * motor, "DarkOrange"),
        ("upper_arm_plate_j3_pivot", off3 * far * pivot, "Goldenrod"),
        ("upper_arm_sleeve_j2", off2 * side * sleeve, "Peru"),
        ("upper_arm_sleeve_j3", off3 * side * far * sleeve, "Peru"),
    ]


def upper_arm_joints() -> list:
    """Every screw of upper_arm_parts(), in its frame, as [F.Joint]. Lengths by the plan's rule; checks/fastener_check.py tests them."""
    out = []
    for end, side, seats in _ua_plate_groups():
        grip = abs(seats[0].position.Y) - BODY_NUT_Y  # 11.3: plate under the head, body wall, to the nut in its pocket
        # M3x16 (owner, 2026-12-06; was M3x18): the tip stands 2.3 mm past the nut, 1.7 mm into the cavity
        out.append(F.Joint(name=f"ua_plate_{end}_{side}", size=F.M3, length=16, seats=tuple(seats), into="nut", head_part=f"upper_arm_plate_{end}_{side}", grip=grip, nut_part="upper_arm_body"))
    for end, at in _ua_ends():
        out.append(F.Joint(name=f"ua_stator_{end}", size=F.M4, length=6, seats=tuple(at * st for st in _ua_stator_seats()), into="thread:rs10p stator_front", head_part=f"upper_arm_plate_{end}_motor"))
        out.append(F.Joint(name=f"ua_rear_{end}", size=F.M3, length=6, seats=tuple(at * st for st in _ua_rear_seats()), into="thread:rs10p stator_rear", head_part=f"upper_arm_plate_{end}_pivot"))
        mouth = _pivot_insert_mouth()
        head = pivot_sleeve_seat(mouth.position.Y)
        # Clamp screw: head sunk in the sleeve, through its collar into the plate's insert. M3x8: 3.0 mm in the insert (owner, 2026-12-09; M3x12 with its head on the sleeve's end before).
        out.append(F.Joint(name=f"ua_pivot_{end}", size=F.M3, length=8, seats=(at * head,), into=f"insert:{PIVOT_INSERT_L}", head_part=f"upper_arm_sleeve_{end}", grip=head.position.Y - mouth.position.Y))
    out.append(_lid_joint("ua_lid", "upper_arm_lid", *_ua_body_z()))
    return out


def _ua_ends():
    """The upper arm's two ends: (name, placement of an end drawn at J2)."""
    return (("j2", Pos(0, 0, 0)), ("j3", _far_end(P.UPPER_ARM_L)))


def _ua_plate_groups():
    """Seats of the four upper-arm plates' screws, in the upper arm's frame: [(end, side, [seat])]."""
    return [(end, side, [at * st for st in _plate_seats(s, **_UA_PLATE)]) for end, at in _ua_ends() for side, s in (("motor", -1), ("pivot", 1))]


def _lid_joint(name, lid_label, z0, z1):
    """The six lid screws of a body z0..z1: M3 through the lid into the inserts in the bosses."""
    pairs = [_lid_seats(s, y, z) for y, z in _lid_screw_yz(z0, z1) for s in (-1, 1)]
    head, mouth = pairs[0]
    return F.Joint(name=name, size=F.M3, length=6, seats=tuple(h for h, _ in pairs), into=f"insert:{LID_INSERT_L}", head_part=lid_label, grip=head.position.X - mouth.position.X)


# --- Forearm (fixed to the J3 output). Frame: forearm axis = Z, J3 axis at x = +ELBOW_OFFSET.
ELBOW_IN = PIVOT_IN  # 37.0, inner face of the elbow plates
ELBOW_OV = 36.0  # as long as the J4 joint's legs (owner: 45 looked far too big next to them)
J4_JOINT_T = 12.0  # plate of the turning body's J4 end piece (owner, 2026-12-17: 12, the 5 mm the housing's top came down by (P.ELBOW_LOBE_R), so the body still starts 41 mm from J3 as the upper arm's does from J2. 7 from 2026-12-11, 8 from 2026-12-02, 6 before)
ROLL_END_UNDER_HEAD = 4.5  # plate left under the six rotor screws' heads (owner, 2026-12-17; 3.8 before): M3x16 then has 3.6 mm in the rotor's thread tightened (4.3 before; 3.0 wanted, 5.0 allowed), and the heads sit in wells 7.5 deep
J4_JOINT_OV = SEAT_L  # 40: how far their two legs run along the body
J4_JOINT_X = UA_HW  # 24.0, half width of the two legs: the body's whole side face (21.5 before 2026-12-02)
ELBOW_LOBE_DRIVE = 23.0  # elbow drive plate: round end, 46 mm (the six M4 heads on the J3 rotor need 35; owner: a little bigger than 42)
ELBOW_LOBE_BEARING = 19.0  # elbow bearing plate: round end, 38 mm, round the 608 bearing (22 mm); was 34
ELBOW_BEARING_T = 8.0  # thickness round the 608 (7 mm bearing + lip); the rest of the plate stays PLATE_T


def _hull(points):
    pts = sorted(set(points))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for q in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0:
            lower.pop()
        lower.append(q)
    for q in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0:
            upper.pop()
        upper.append(q)
    return lower[:-1] + upper[:-1]


def _elbow_plate(s, lobe_r, seat=None):
    """Dog-leg plate on side s: round lobe on the J3 axis tapering straight down to a foot on
    the forearm body's side face (teardrop outline). The foot is 34 mm wide like every plate's
    tongue and ELBOW_OV long, corners rounded, and stands on a pad 34 mm x ELBOW_OV."""
    e, ov, r = P.ELBOW_OFFSET, ELBOW_OV, PLATE_CORNER_R
    seat = UA_SEAT if seat is None else seat  # face the foot sits on
    arc = lambda cx, cz, rad: [
        (cx + rad * math.cos(math.radians(a)), cz + rad * math.sin(math.radians(a))) for a in range(0, 360, 5)
    ]
    foot = arc(-HW + r, r, r) + arc(HW - r, r, r) + arc(HW - r, ov - r, r) + arc(-HW + r, ov - r, r)
    # The long edge from the lobe past the foot's near corner (HW - r, ov - r) runs straight on to the
    # foot's far side (owner, 2026-11-21) instead of ending at that corner: one more rounded corner,
    # on the far side, tangent to that same line. The plate so reaches a few mm past the foot's end.
    cx, cz = HW - r, ov - r
    ang = math.atan2(-cz, e - cx) + math.asin((lobe_r - r) / math.hypot(e - cx, cz))  # direction of that edge
    far_z = cz + (cx - (-HW + r)) * math.tan(-ang)  # same line, at the far side's corner centre
    outline = arc(e, 0, lobe_r) + foot + arc(-HW + r, far_z, r)
    sketch = Polygon(*_hull(outline), align=None) + Pos(e, 0) * Circle(lobe_r)
    plate = _prism(sketch, s * ELBOW_IN, s * (ELBOW_IN + PLATE_T))
    if seat < ELBOW_IN - 1e-6:
        plate = plate + _prism(Polygon(*_hull(foot), align=None), s * seat, s * ELBOW_IN)  # pad down to the seat
    plate = plate + _dt_pin(s, seat, 0, ov - DT_FIT)  # stops just short of the socket's blind end
    for x in (-SCREW_X, SCREW_X):
        for z in (SCREW_END, ov - SCREW_END):
            plate = plate - _cyl_y(F.M3.clear_d / 2, s * seat, s * (ELBOW_IN + PLATE_T + 1), x, z)
            plate = plate - _cyl_y(F.M3.cbore_d / 2, s * (ELBOW_IN + PLATE_T - F.M3.sink), s * (ELBOW_IN + PLATE_T + 1), x, z)
    return plate


CAP_BORE_R = 18.5  # hole in the bearing cap round the J4 rotor (35 mm)
CAP_RIM_R, CAP_RIM_H = P.THRUST_POCKET_D / 2, P.J4_RIM_H  # rim round the bearing's lower washer and half the needles; bore as J1's pocket (owner: 52.1)


CUP_SEAT = ELBOW_IN  # 37.0: the elbow plates lie flat on the cup's two seats, no pad under them
CUP_BASE_CHAMFER = 2.0  # 45 deg, all round the cup's underside
CUP_SEAT_FILLET = 3.0  # radius where each seat's side face runs into the round wall
CUP_WINDOW_W = 20.0  # width of the slot in the cup wall for each of J4's two plugs (+/-X), from the floor to the rim


def _j4_mount():
    """Cup round the J4 motor (owner, 2026-11-22: the dovetailed part wraps the actuator). A round
    wall J4_CUP_H up the barrel from a floor under the rear cap (4 x M3 up through the floor, heads
    sunk underneath). On each Y side a flat seat, 34 mm wide like every plate's foot, with the
    dovetail socket (open underneath) and four M3 holes; their nuts sit in pockets in the bore
    wall and are trapped once the motor is in. A slot in the wall on +/-X for each plug, open to the rim."""
    h, floor = P.J4_CUP_H, P.J4_CUP_FLOOR
    r_in = P.RS00_R + P.J4_CUP_FIT
    r_out = r_in + P.J4_CUP_WALL
    section = Circle(r_out) + Rectangle(2 * HW, 2 * CUP_SEAT)  # round wall + the two seats
    y_meet = math.sqrt(r_out**2 - HW**2)  # where each seat's side face meets the round wall
    inside = [v for v in section.vertices() if abs(abs(v.X) - HW) < 0.01 and abs(abs(v.Y) - y_meet) < 0.01]
    section = fillet(inside, CUP_SEAT_FILLET)  # owner, 2026-11-22: soften those four inside corners
    part = Pos(0, 0, -floor) * extrude(section, h + floor)
    # Owner, 2026-11-22: chamfer round the face that looks at the floor (the cup's underside).
    part = chamfer(part.edges().filter_by_position(Axis.Z, -floor - 0.01, -floor + 0.01), CUP_BASE_CHAMFER)
    part = part - _cyl_z(r_in, 0.0, h + 1)
    nut = RegularPolygon(F.M3.nut_pocket_af / math.sqrt(3), 6)
    for s in (-1, 1):
        part = part - _dt_pin(s, CUP_SEAT, -floor - 1, h, DT_FIT)
        for x in (-SCREW_X, SCREW_X):
            y_bore = math.sqrt(r_in**2 - x**2)  # bore wall at this screw
            for z in (SCREW_END, h - SCREW_END):
                part = part - _cyl_y(F.M3.clear_d / 2, s * (y_bore - 2), s * (CUP_SEAT + 1), x, z)
                part = part - _prism(Pos(x, z) * nut, s * (y_bore - 2), s * (y_bore + F.M3.nut_pocket_h))
        # Slot for each plug, open all the way up to the cup's rim (owner, 2026-11-22: nothing above the plug, so the XT30 cable can run straight up).
        part = part - Pos(s * (r_in + r_out) / 2, 0, (h + 1) / 2) * Box(P.J4_CUP_WALL + 4, CUP_WINDOW_W, h + 1)
    for x, y in _ring(4, 19.0, 45):  # RS00 rear cap: 4 x M3 on a 38 mm circle
        part = part - Pos(x, y, -floor / 2) * Cylinder(F.M3.clear_d / 2, floor + 2)
        part = part - Pos(x, y, -floor + F.M3.sink / 2 - 1) * Cylinder(F.M3.cbore_d / 2, F.M3.sink + 2)
    return part


# --- PROTOTYPE (owner, 2026-11-30: "does not inspire strength", after the YAM elbow): the two elbow plates and
# the J4 cup as one printed housing. Figures are the agent's unless marked "owner"; nothing is sized for load.
# Round 1: 12 mm cheeks, 65 mm lobes, main's 36 mm cup, a skin under the floor. Rounds 2 to 5 (slimmer; J4 moved
# back for a stadium outline; sides trimmed round J4; top climbing to the rim): all rejected by the owner.
# Round 6, superseded by round 7 (owner: "round 1 + bevel ... the joint gets thinner as it goes from J3 to J4"; asked which dimension:
# the overall width seen from above): round 1 with its two outside faces angling in from HOUSING_TAPER_X0 to
# the J4 motor's wall at the far end.
# Round 7 (owner, on round 6's fork-end taper: "is it just me or is the side plates very thick"; "drop to 8 ...
# the area around J4 to maybe 75 tapering to 65 ... a sharp chamfer (not too sharp so theres not thin bits) between
# the 90 and the 75"): 8 mm cheeks, 90 mm across the fork; a 45 deg step down to 75 mm; 75 tapering to 65 at the far end.
ELBOW_HOUSING = True  # False: the cup and the two dovetailed plates, as on main
HOUSING_CHEEK_T = 8.0  # owner: each cheek, outside the upper arm (plates were 6): the 608 and its lip, or 3.8 mm under the M4 heads
HOUSING_LOBE_R = P.ELBOW_LOBE_R  # 27.5 (owner, 2026-12-17: 55 mm, 10 less than the upper arm's plates; R_LOBE until then): round end on the J3 axis, both sides alike (plates were 23 and 19)
HOUSING_HX = P.ELBOW_OFFSET - R_LOBE - P.RUN_CLEAR  # 32.5: the block between the cheeks ends here, 1.5 mm clear of the upper arm's plate lobes
HOUSING_CORNER_R = 6.0  # the block's corners in the side view, but the one where the far end face meets the top (the plate on J4's stator face): square (owner, 2026-12-19)
HOUSING_CHAMFER = 2.0  # 45 deg round each cheek's outside face, as the upper arm's motor plates
HOUSING_J4_HY = 37.5  # owner: 75 mm across round J4, where the step ends
HOUSING_END_HY = 32.5  # owner: 65 mm across at the far end (3.85 mm wall on the J4 motor there)
HOUSING_END_CHAMFER = 8.0  # owner, 2026-12-18: the far end's two corners (the end face is the top in the rest pose) cut at 45 deg, 8 mm, the whole height; picked from renders of 4 / 8 / 12 and of an arc about the J4 axis and an R 8 fillet. The cut ends 0.5 mm short of the J4 end piece's corners above it (24.0, 33.05); 11.7 mm of wall left to the motor's bore
# The 45 deg step from the cheeks' outside faces down to HOUSING_J4_HY starts this far toward J4 from the end of
# the fork, so the cheek's root (fork's inside corner to the step) is 8.1 mm, no thinner than the cheek.
HOUSING_STEP_BACK = 3.5
HOUSING_STEP_X0 = HOUSING_HX - HOUSING_STEP_BACK  # 29.0
HOUSING_STEP_X1 = HOUSING_STEP_X0 - (ELBOW_IN + HOUSING_CHEEK_T - HOUSING_J4_HY)  # 21.5


def _housing_half_width(x):
    """Half width (y) of the plan outline at x."""
    y_out, x0, x1, xe = ELBOW_IN + HOUSING_CHEEK_T, HOUSING_STEP_X0, HOUSING_STEP_X1, -HOUSING_HX
    if x >= x0:
        return y_out
    if x >= x1:
        return y_out - (x0 - x)
    return HOUSING_END_HY + (HOUSING_J4_HY - HOUSING_END_HY) * (x - xe) / (x1 - xe)


def _housing_plan(inset=0.0):
    """(x, y) outline seen along the forearm axis: full width along the fork, a 45 deg step down, then straight sides
    tapering to the far end, whose two corners are cut off HOUSING_END_CHAMFER along the end face and along x. inset > 0 moves every side in by that much."""
    c = HOUSING_END_CHAMFER
    xs = (-HOUSING_HX + c, HOUSING_STEP_X1, HOUSING_STEP_X0, P.ELBOW_OFFSET + 100)
    upper = [(-HOUSING_HX, HOUSING_END_HY - c)] + [(x, _housing_half_width(x)) for x in xs]
    plan = Polygon(*([(x, -y) for x, y in upper] + list(reversed(upper))), align=None)  # counter-clockwise: the face looks along +Z
    return offset(plan, amount=-inset, kind=Kind.INTERSECTION) if inset else plan


def _housing_outline(inset=0.0):
    """(x, z) side outline: hull of the lobe on the J3 axis and the block round J4 (floor underside to the cup's rim), moved in by inset."""
    e, hx, r = P.ELBOW_OFFSET, HOUSING_HX, HOUSING_CORNER_R
    z_lo, z_hi = -P.J4_CUP_FLOOR, P.J4_CUP_H
    arc = lambda cx, cz, rad: [
        (cx + rad * math.cos(math.radians(a)), cz + rad * math.sin(math.radians(a))) for a in range(0, 360, 3)
    ]
    pts = arc(e, 0, HOUSING_LOBE_R - inset)
    for cx in (-hx + r, hx - r):
        for cz in (z_lo + r, z_hi - r):
            pts += arc(cx, cz, r - inset)
    pts.append((-hx + inset, z_hi - inset))  # far end face to the top plate's face: a square corner, no HOUSING_CORNER_R
    return Polygon(*_hull(pts), align=None)


def _j4_stator_seats():
    """J4 stator face: 6 x M3 cap screws on the 50 mm circle, down through the housing's plate, heads F.M3.sink below the bearing seat."""
    z_seat = P.J4_STATOR_Z + P.J4_CAP_T
    return [F.seat((x, y, z_seat - F.M3.sink), (0, 0, 1)) for x, y in _ring(6, 25.0, 0)]


def _j3_rotor_seats():
    """J3 rotor: 6 x M4 on a 27 mm circle through the drive cheek, cap heads sunk RS10P_ROTOR_HEAD_SINK below the outside face where it is nearest the cheek's inside (they stand proud)."""
    e = P.ELBOW_OFFSET
    y_face = min(_housing_half_width(e + x) for x, _ in _ring(6, 13.5 + F.M4.cbore_d / 2, 0))
    return [_seat_y(e + x, -y_face + RS10P_ROTOR_HEAD_SINK, z, -1) for x, z in _ring(6, 13.5, 30)]


# --- Hard stops at J3 (owner, 2026-12-16: J3 0 .. 180, that is q3 = 180 folded .. 0 straight; as J2's pads on the fork: part of the
# print, PETG on PETG). Four pads on the block's face toward J3, one beside each cheek for each end: the upper arm's two J3 plates
# land on them. A pad is a box less the plates at J3_STEPS angles from its limit, so what is left meets a plate at the limit and
# nowhere before; it stays inside the cheeks' outline and J3_SWEEP_R off the J3 axis. Nothing sized for load.
J3_FOLD, J3_OPEN = 180.0, 0.0
J3_PAD_Y = (UA_SEAT + 1.0, ELBOW_IN + 0.5)  # 28.5 .. 37.5: 1 mm off the upper arm's body, fused into the cheek (37.0)
J3_SWEEP_R = R_LOBE + P.RUN_CLEAR  # 34.0: round the plates' lobes and the J3 motor
J3_PAD_REACH = 11.0  # pads end this far off the block's face (x = HOUSING_HX): no feather edge along the keep-out circle
J3_SIDE_AIR = 2.0  # a pad is also cut where a plate's outside face passes, this far out in y: it never runs beside a plate
J3_STEPS = (0, 0.5, 1, 1.5, 2, 3, 4, 5, 7, 9, 12, 15, 20, 25, 30, 40, 50, 60, 75, 90)
_J3_CACHE = {}


def ua_j3_plates(q3):
    """The upper arm's two J3 plates in the forearm's frame at q3."""
    if "plates" not in _J3_CACHE:
        _J3_CACHE["plates"] = [s for label, s, _ in upper_arm_parts() if label.startswith("upper_arm_plate_j3")]
    at = Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -q3, 0) * Pos(0, 0, -P.UPPER_ARM_L)
    return [at * s for s in _J3_CACHE["plates"]]


def j3_pads():
    if "pads" in _J3_CACHE:
        return _J3_CACHE["pads"]
    hx, e = HOUSING_HX, P.ELBOW_OFFSET
    silhouette = _prism(_housing_outline(), -60, 60)
    keep_out = _cyl_y(J3_SWEEP_R, -60, 60, e, 0.0)
    out = None
    for limit, away, z0, z1 in ((J3_FOLD, -1, 6.0, P.J4_CUP_H), (J3_OPEN, 1, -45.0, -4.0)):
        plates = [pl for d in J3_STEPS for pl in ua_j3_plates(limit + away * d)]
        for s in (-1, 1):
            ya, yb = sorted((s * J3_PAD_Y[0], s * J3_PAD_Y[1]))
            pad = Pos(hx - 0.5 + (J3_PAD_REACH + 0.5) / 2, (ya + yb) / 2, (z0 + z1) / 2) * Box(J3_PAD_REACH + 0.5, yb - ya, z1 - z0)
            pad = (pad & silhouette) - keep_out
            for pl in plates:
                pad = pad - pl - Pos(0, s * J3_SIDE_AIR, 0) * pl
            out = pad if out is None else out + pad
    _J3_CACHE["pads"] = out
    return out


def _elbow_housing():
    """One part from the J3 axis to J4: two cheeks straddling the upper arm (drive side -Y: 6 x M4 into the
    J3 rotor through a loose spacer; +Y: the 608), and between them, clear of the upper arm's sweep, a block
    round the J4 motor. Outside it is round 7's housing, unchanged (owner, 2026-12-01: only the motor moves).
    J4 hangs from its front face: the block's top is the plate on J4's stator face (6 x M3 on the 50 mm circle,
    heads below the seat) and the thrust bearing's seat, with the rim round the lower washer. The bore under it
    runs out through the underside, solid all round it; the motor goes in from there and its rear end, with both
    plugs, stands out underneath. No separate bearing cap."""
    e, t, hx = P.ELBOW_OFFSET, HOUSING_CHEEK_T, HOUSING_HX
    h, floor = P.J4_CUP_H, P.J4_CUP_FLOOR
    z_face, z_seat = P.J4_STATOR_Z, P.J4_STATOR_Z + P.J4_CAP_T
    r_in = P.RS00_R + P.J4_CUP_FIT
    y_in, y_out = ELBOW_IN, ELBOW_IN + t
    outline = _housing_outline()
    part = None
    for s in (-1, 1):
        cheek = _prism(outline, s * y_in, s * y_out)
        face = max((f for f in cheek.faces() if abs(f.center().Y - s * y_out) < 1e-6), key=lambda f: f.area)
        cheek = chamfer(face.outer_wire().edges(), HOUSING_CHAMFER)
        part = cheek if part is None else part + cheek
    # Owner, 2026-12-02: solid under the old floor too. Before, a 4 mm skin round a hollow open toward J3, left from
    # the cup of rounds 1 to 7, and two pockets beside the bore: the motor's lower end sat in an open shell.
    core = _prism(outline, -y_in, y_in) & (Pos(hx - 100, 0, 0) * Box(200, 2 * y_in, 300))
    part = part + core
    part = part & (Pos(0, 0, -100) * extrude(_housing_plan(), 200))  # the two outside faces angle in toward J4
    part = part - _cyl_z(r_in, -100.0, z_face)  # the motor, from underneath up to its front face
    part = part - _cyl_z(CAP_BORE_R, z_face - 1, h + 1)  # rotor and spacer pass through the plate
    part = part - _cyl_z(CAP_RIM_R, z_seat, h + 1)  # bearing seat inside the rim
    for st in _j4_stator_seats():  # through hole to 1 mm below the stator face, counterbore up through the rim
        part = part - st * F.clearance(F.M3, P.J4_CAP_T - F.M3.sink + 1) - st * F.counterbore(F.M3, above=h + 1 - z_seat)
    # The plug on the J3 side sits below the old floor: a channel for it through the solid there, open underneath and toward J3.
    part = part - Pos((r_in + hx) / 2, 0, -floor - 50) * Box(hx - r_in + 4, CUP_WINDOW_W, 100)
    for st in _j3_rotor_seats():  # through the cheek to 1 mm past its inside face; counterbore out to 1 mm past the outside face
        y_head = -st.position.Y
        part = part - st * F.clearance(F.M4, y_head - y_in + 1) - st * F.counterbore(F.M4, sink=RS10P_ROTOR_HEAD_SINK, above=y_out - y_head - RS10P_ROTOR_HEAD_SINK + 1)
    part = b608_seat(part, e, 0.0, y_out)
    part = part - _j4_dog_pocket()  # J4's hard stop: the spacer's dog runs in it
    part = part + j3_pads()  # J3's hard stops
    return part


def rs10p_spacer(x=0.0):
    """Loose pass-through disc clamped between an RS10P rotor and the wall that drives or is driven by it (no screws of
    its own): one part, printed twice, for J2 (turret fork's -Y wall) and J3 (elbow housing's -Y cheek). Both walls'
    inner faces are at PIVOT_IN and both motors sit alike on the upper arm, so the gap is the same 6.0 mm, and the
    disc fills it (owner, 2026-12-09: 6.0 at both, no pull-in; J2's was drawn 0.3 short, J3's was once a hub on the
    drive plate). Joint axis along Y through (x, 0). A centre boss and three nubs on its rotor side (rs10p_rotor_boss).
    It goes on the rotor before the upper arm is lowered into the fork / slid into the housing."""
    rotor_y = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    part = _cyl_y(17.0, -PIVOT_IN, rotor_y, x, 0.0)
    part = rs10p_rotor_boss(part, Pos(x, rotor_y, 0) * Rot(90, 0, 0))  # motor +Z -> -Y: its X and Y are this frame's X and Z
    for hx, hz in _ring(6, 13.5, 30):  # the rotor's six M4 holes
        part = part - _cyl_y(F.M4.clear_d / 2, -PIVOT_IN - 1, rotor_y + 1, x + hx, hz)
    return part


def _j4_cap():
    """Printed cap on J4's stator face (6 x M3 cap screws on the 50 mm circle, heads below the
    seat). Its top is the seat of the thrust bearing; a low rim centres the lower washer."""
    z, t = P.J4_STATOR_Z, P.J4_CAP_T
    part = _cyl_z(P.RS00_R, z, z + t + CAP_RIM_H) - _cyl_z(CAP_BORE_R, z - 1, z + t + CAP_RIM_H + 1)
    part = part - _cyl_z(CAP_RIM_R, z + t, z + t + CAP_RIM_H + 1)
    for x, y in _ring(6, 25.0, 0):
        part = part - Pos(x, y, z + t / 2) * Cylinder(F.M3.clear_d / 2, t + 2)
        part = part - Pos(x, y, z + t - F.M3.sink + 5) * Cylinder(F.M3.cbore_d / 2, 10)
    return part


ROLL_NECK_R = 3.0  # fillet where each leg's two side faces meet the part it stands on


def _foot_fill(w, r, under_r):
    """(x, z) outline of the fillet at the foot of a leg's side face x = w, radius r, against the
    underside of the part above: flat at z = 0 (under_r = 0), or rounded upward from (w, 0) with
    radius under_r about (w, under_r). The fillet is tangent to the leg's face and to that underside."""
    cx = w + r
    if under_r <= 0:
        zc, tx, tz, under = -r, cx, 0.0, []
    else:
        zc = under_r - math.sqrt((under_r + r) ** 2 - r**2)
        ux, uz = r / (under_r + r), (zc - under_r) / (under_r + r)  # from the underside's centre towards the fillet's
        tx, tz = w + under_r * ux, under_r + under_r * uz
        a1 = math.degrees(math.atan2(uz, ux))
        under = [(w + under_r * math.cos(math.radians(t)), under_r + under_r * math.sin(math.radians(t))) for t in (-90 + (a1 + 90) * k / 6 for k in range(1, 6))]
    f0 = math.degrees(math.atan2(tz - zc, tx - cx))
    arc = [(cx + r * math.cos(math.radians(t)), zc + r * math.sin(math.radians(t))) for t in (f0 + (180 - f0) * k / 12 for k in range(0, 12))]
    return [(w, zc), (w, 0.0)] + under + arc


def roll_leg_seats(ov):
    """Seats of the eight leg screws of add_roll_legs(part, ov), in its frame: M3 cap heads sunk into the legs' outer faces."""
    r_out = FA_BODY_W / 2 + ROLL_LEG_T
    return [_seat_y(x, s * (r_out - F.M3.sink), z, s) for s in (-1, 1) for x in (-BODY_SCREW_X, BODY_SCREW_X) for z in (-ov + SCREW_END, -SCREW_END)]


def roll_leg_joint(name, head_part, ov, at, side=None):
    """The eight leg screws of a part made with add_roll_legs(part, ov) and placed by `at`: M3 into the nuts in the body's pockets.
    side = -1 / +1: only the four of the leg on that Y face (the J5 plates: one leg each)."""
    seats = [st for st in roll_leg_seats(ov) if side is None or st.position.Y * side > 0]
    return F.Joint(name=name, size=F.M3, length=12, seats=tuple(at * st for st in seats), into="nut", head_part=head_part, grip=abs(seats[0].position.Y) - BODY_NUT_Y, nut_part="forearm_body")


def add_roll_legs(part, ov, clip=None, under_r=0.0, foot=True):
    """Add the two legs that hold a part on an end of the forearm's turning body. Drawn with the
    body's end face at z = 0 and the body below: a leg on each of the body's Y faces, 34 x 5.5 mm
    in section right up to the part (owner: no neck), ov long, with one dovetail pin and four M3
    holes, heads in counterbores flush with the leg's outer face; an R3 fillet at the foot of each leg's two side faces, tangent to the part's underside
    (flat, or rounded with radius under_r where it meets the leg) and kept inside clip if given (a
    solid with the outline of the part's underside); the inside corner against the body stays
    square, so the body's plain end face sits flush in it. Printed on its side (owner: the screws'
    axes lie in the bed plane), every layer is a U of the part and its two legs."""
    half, w, r = FA_BODY_W / 2, J4_JOINT_X, ROLL_NECK_R
    R = half + ROLL_LEG_T  # 33.05: the legs' outer faces
    leg = Pos(0, 0, -ov) * extrude(Pos(0, (half + R) / 2) * Rectangle(2 * w, R - half), ov)
    leg = _round_corners(leg, [(-w, -ov, -1, -1), (w, -ov, 1, -1)])
    pts = _foot_fill(w, r, under_r)
    for side in (pts, [(-x, z) for x, z in reversed(pts)]) if foot else ():  # foot=False: plain legs, no fillet at their feet
        # Extruded both ways from the leg's mid-plane: a polygon's winding decides which way a one-sided extrude goes.
        fill = Pos(0, (half + R) / 2, 0) * Rot(90, 0, 0) * extrude(Polygon(*side, align=None), (R - half) / 2, both=True)
        leg = leg + (fill if clip is None else fill & clip)
    part = part + leg + Rot(0, 0, 180) * leg
    for s in (-1, 1):
        part = part + _dt_pin(s, half, -ov + DT_FIT, 0.0, h=BODY_DT_H, root_w=BODY_DT_ROOT)  # stops just short of the socket's blind end
    for st in roll_leg_seats(ov):  # through hole to 1 mm inside the body's face, head counterbore
        part = part - st * F.clearance(F.M3, R - F.M3.sink - half + 1) - st * F.counterbore(F.M3)
    return part


def _roll_end_rotor_seats():
    """J4 rotor: six M3 cap screws on its 27 mm circle, heads in wells in the plate's body-side face (z = 0 in _roll_end's frame), ROLL_END_UNDER_HEAD of plate under them."""
    return [F.seat((x, y, J4_JOINT_T - ROLL_END_UNDER_HEAD), (0, 0, -1)) for x, y in _ring(6, 13.5, 30)]


def _roll_end_at():
    """Places _roll_end (drawn with the body's end face at z = 0, body below) in forearm_roll_parts' frame."""
    return Pos(0, 0, _fa_body_z()[0]) * Rot(180, 0, 0)


def _fa_body_z():
    """Forearm body: its lower end (41.0, on the J4 end piece's plate) and its upper end (179.0: the J5 bracket's floor sits on it). The upper arm's body is 41 .. 179 too: one print."""
    return P.J4_HUB_Z + J4_JOINT_T, P.WRIST_BASE_Z


def _fa_body_seats():
    """Seats of the sixteen leg screws the forearm body takes, in forearm_roll_parts' frame: the J4 end piece's legs at its
    lower end, the J5 bracket's (parts/wrist.py, drawn with the body's upper end at z = 0) at its upper end."""
    legs = roll_leg_seats(J4_JOINT_OV)
    return [_roll_end_at() * st for st in legs] + [Pos(0, 0, _fa_body_z()[1]) * st for st in legs]


def _roll_end(ov):
    """J4 end piece of the turning body, drawn with the body's end face at z = 0 and the body
    below: a plate z = 0 .. J4_JOINT_T on the J4 rotor (through the spacer) and the two legs.
    Plate: a 57 mm square with corners rounded about the same centres as the body's own corners
    (owner: the body's corners stood 1.5 mm proud of a round plate); it covers the body's end
    face and the 57 mm circle over the bearing, and the legs' outer faces are flush with it.
    Six M3 cap screws into the rotor's 27 mm circle, heads in round wells (t - ROLL_END_UNDER_HEAD deep) on the body side
    (owner, 2026-11-22: round, now that the wrist end is a different part and needs no nuts here)."""
    t = J4_JOINT_T
    # 48 x 66.1: the body's section over its seat (square corners, owner 2026-12-02; was 55 with R6), plus the two legs on +/-Y.
    # The legs are as wide as the plate, so there is no fillet at their feet.
    outline = Rectangle(FA_BODY_T, FA_BODY_W + 2 * ROLL_LEG_T)
    part = add_roll_legs(extrude(outline, t), ov, foot=False)
    # Owner, 2026-12-19: MOTOR_PLATE_CHAMFER x 45 deg round both outer +/-Y faces (same as J2/J3/J5 plates),
    # leaving the bottom bearing-side edge (z = t, forearm z = 29) square; holes not chamfered.
    y_out = FA_BODY_W / 2 + ROLL_LEG_T
    for s in (-1, 1):
        face = max((f for f in part.faces() if abs(f.center().Y - s * y_out) < 1e-6 and abs(abs(f.normal_at().Y) - 1) < 1e-6), key=lambda f: f.area)
        edges = [e for e in face.outer_wire().edges() if abs(e.center().Z - t) > 1e-6]
        part = chamfer(edges, MOTOR_PLATE_CHAMFER)
    for st in _roll_end_rotor_seats():  # through the plate to 1 mm past its far face; well to 1 mm past the body-side face
        part = part - st * F.clearance(F.M3, ROLL_END_UNDER_HEAD + 1) - st * F.counterbore(F.M3, sink=t - ROLL_END_UNDER_HEAD)
    return part


def forearm_parts(explode: float = 0.0) -> list:
    """Fixed half of the forearm (on the J3 output): elbow plates, the cup they hold round J4, the
    bearing cap on J4's front, the thrust bearing. Z = forearm axis, J3 axis at x = +ELBOW_OFFSET, z = 0.
    Returns [(label, solid, colour)]."""
    e = P.ELBOW_OFFSET
    drive = _elbow_plate(-1, ELBOW_LOBE_DRIVE, CUP_SEAT)
    rotor_y = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    drive = drive + _cyl_y(17.0, -ELBOW_IN, rotor_y, e, 0.0)  # hub reaching the J3 rotor
    y_out = -ELBOW_IN - PLATE_T
    for x, z in _ring(6, 13.5, 30):  # J3 rotor: 6 x M4 on a 27 mm circle through plate and hub, cap heads sunk flush outside
        drive = drive - _cyl_y(F.M4.clear_d / 2, y_out - 1, rotor_y + 1, e + x, z)
        drive = drive - _cyl_y(F.M4.cbore_d / 2, y_out + F.M4.sink, y_out - 1, e + x, z)
    bearing = _elbow_plate(1, ELBOW_LOBE_BEARING, CUP_SEAT)
    bearing = bearing + _cyl_y(ELBOW_LOBE_BEARING - 3.0, ELBOW_IN + PLATE_T - 0.5, ELBOW_IN + ELBOW_BEARING_T, e, 0.0)
    bearing = b608_seat(bearing, e, 0.0, ELBOW_IN + ELBOW_BEARING_T)  # 608 seat, as at J5
    seat_z = P.J4_STATOR_Z + P.J4_CAP_T
    axk = _cyl_z(P.AXK_OUT_R, seat_z, seat_z + P.AXK_STACK) - _cyl_z(P.AXK_BORE_R, seat_z - 1, seat_z + P.AXK_STACK + 1)

    if ELBOW_HOUSING:  # PROTOTYPE: one housing in place of the cup and the two plates
        return [
            ("forearm_elbow_housing", _elbow_housing(), "DarkOrange"),
            ("forearm_j3_spacer", Pos(0, -explode, 0) * rs10p_spacer(P.ELBOW_OFFSET), "Peru"),  # the same print as j2_spacer
            ("axk3552_j4", axk, "Silver"),  # sits on the housing itself
        ]
    off = Pos(0, 0, -explode)  # exploded: the elbow plates slide off their dovetails along the link
    return [
        ("forearm_j4_mount", _j4_mount(), "LightSteelBlue"),
        ("forearm_plate_j3_drive", off * drive, "DarkOrange"),
        ("forearm_plate_j3_bearing", off * bearing, "Goldenrod"),
        ("forearm_j4_cap", _j4_cap(), "DarkOrange"),
        ("axk3552_j4", axk, "Silver")  # needle cage and both washers, drawn as one ring,
    ]


def forearm_roll_parts() -> list:
    """Turning half of the forearm (on the J4 rotor), drawn in the same frame as forearm_parts at
    q4 = 0. A spacer on the rotor; an end piece (plate + two legs, dovetail + 4 screws each side)
    bolted through the spacer to the rotor, riding on the thrust bearing; the same 55 x 55 body
    with lid as the upper arm's, the same print. The body's upper end takes the J5 bracket's own two legs (parts/wrist.py).
    Returns [(label, solid, colour)]."""
    body, lid = _body(*_fa_body_z(), _fa_body_seats())
    end = _roll_end(J4_JOINT_OV)
    assert abs((P.J4_HUB_Z - P.J4_ROTOR_Z) - P.J1_SPACER_T) < 1e-9, "J4's stack on the rotor is no longer J1's: rs00_thrust_spacer does not fit both"
    spacer = Pos(0, 0, P.J4_ROTOR_Z) * rs00_thrust_spacer()  # the same print as j1_spacer; motor +Z up, as drawn
    return [
        ("forearm_roll_spacer", spacer, "Peru"),
        ("forearm_roll_end_j4", _roll_end_at() * end, "DarkOrange"),
        ("forearm_body", body, "LightSteelBlue"),
        ("forearm_lid", lid, "SteelBlue"),
    ]


def forearm_joints() -> list:
    """Every screw of forearm_parts(), in its frame. The ELBOW_HOUSING = False builders (_elbow_plate, _j4_mount, _j4_cap)
    are dormant: they take the table's sizes but declare no joints."""
    if not ELBOW_HOUSING:
        raise NotImplementedError("ELBOW_HOUSING = False: the dormant builders (_elbow_plate, _j4_mount, _j4_cap) declare no screws; declare them before using that variant")
    return [
        F.Joint(name="elbow_j4_stator", size=F.M3, length=6, seats=tuple(_j4_stator_seats()), into="thread:rs00 stator_front", head_part="forearm_elbow_housing"),
        F.Joint(name="elbow_j3_rotor", size=F.M4, length=16, seats=tuple(_j3_rotor_seats()), into="thread:rs10p rotor", head_part="forearm_elbow_housing"),
    ]


def forearm_roll_joints() -> list:
    """Every screw of forearm_roll_parts(), in its frame. (The J5 plates' leg screws into this body: wrist.j5_plate_joints.)"""
    at = _roll_end_at()
    return [
        F.Joint(name="roll_end_rotor", size=F.M3, length=16, seats=tuple(at * st for st in _roll_end_rotor_seats()), into="thread:rs00 rotor", head_part="forearm_roll_end_j4", pull_in=THRUST_SPACER_SHORT),  # the spacer is drawn THRUST_SPACER_SHORT short of the end piece
        roll_leg_joint("roll_end_legs", "forearm_roll_end_j4", J4_JOINT_OV, at),
        _lid_joint("fa_lid", "forearm_lid", *_fa_body_z()),
    ]
