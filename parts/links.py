"""Step 2: link bodies with bolt-on side plates (shape draft).

Each link = one plain box with rounded long edges (the body) + printed side plates that carry
the actuators and bearings. Plates lie on the two side faces of the body, sit in a shallow
flat part of those faces, edge to edge with the rounded corners; each has one dovetail pin
that slides along the link into a socket cut in the body, so the screws only lock them.

Link frame: long direction +Z, joint (pitch) axis along Y, thickness along X.
Each body is a hollow box, ribbed inside. Its +X face (the one tucked between the two
links when the arm is folded) has a flat lid set inside the rounded edges, end to end, screwed into inserts.
Cable openings, the same at every end: one in the end wall, one in the lid, one in the floor, all one size.
The two bodies are the same thing at two lengths (owner, 2026-11-30).
Screws: M3 through the body's wall into hex nuts in pockets inside it, for the plate screws; M4 cap screws into each RS10P's stator
(motor plates), M3 cap screws into its rear cap (pivot plates), M4 into the J3 rotor (elbow). Every head sits in a round
counterbore; no countersunk screws (owner, 2026-11-24).
"""

import math

from build123d import Axis, Box, Circle, Cylinder, Kind, Polygon, Pos, Rectangle, RectangleRounded, RegularPolygon, Rot, Solid, chamfer, extrude, fillet, offset

import params as P

# --- Section
BODY_T = 46.0  # (historic) 46 mm section: still sets HW, the 34 mm feet of the elbow plates on the J4 cup
# Owner, 2026-11-26: the upper-arm body is a straight 55 x 55 mm box (no waist). Each RS10P's 59.1 mm barrel is
# centred on Y = 0 and cups 2.05 mm into each side plate (a 58 mm x 2.05 mm pocket round the 57 mm barrel).
UA_BODY_T = 55.0
UA_BODY_W = 55.0
# Owner, 2026-11-29 (prototype): the forearm's turning body is the same 55 x 55 section as the upper arm (was 46 x 46).
FA_BODY_T = 55.0  # forearm turning body thickness (X)
FA_BODY_W = 55.0  # forearm turning body width (Y)
# Its end pieces' legs keep their thickness (owner: not to be compromised; 5.5 before, inside the 57 mm circle) and now
# stand outside the body: the J4 end plate is 55 (X) x 66.1 (Y).
ROLL_LEG_T = 5.55  # owner, 2026-11-29: level with the J5 bracket's walls (both 33.05 from the axis); 2.35 mm under the M3 heads (2.3 on the old 5.5 mm legs)
BEVEL = 6.0  # radius of the body's four long edges (owner, 2026-11-21: fillets; was a 45 deg bevel this size)
HALF_T = BODY_T / 2.0
HW = HALF_T - BEVEL  # 17, half width of a 46 mm body's flat side face
UA_HW = UA_BODY_T / 2.0 - BEVEL  # 21.5, half width of the 55 mm upper-arm body's flat side face

# --- Plates
PLATE_T = 6.0
# Upper-arm side plates (owner, 2026-11-24: cap screws, no countersinks): 8 mm so the counterbored heads keep
# 3.8 mm (M4, motor plate) and 3.3 mm (M3, pivot plate, behind the rear-cap pocket) of plate under them (was 6, countersunk).
UA_PLATE_T = 8.0
R_LOBE = P.RS10P_R + P.WALL  # 32.5, round end of every plate (sets the fold clearance)
MOTOR_GAP = P.RS10P_R + P.RUN_CLEAR  # 30, body end stays this far from a housed motor axis
SEAT_L = 40.0  # owner, 2026-11-30: every seat on a body is 40 mm long (upper arm was 45, forearm 36)
UA_OVERLAP = SEAT_L
# Sliding dovetail (owner, 2026-11-21), along the link. The plate carries one dovetail pin; the
# body has the matching undercut socket cut into its side face, so the body's two overhanging
# edges are the tails and nothing stands proud of the body.
DT_H, DT_ROOT = 4.0, 10.0  # pin height and width where it leaves the plate; 45 deg flanks, so 18 mm at its tip (owner: bigger; was 3 / 8 / 14)
DT_FIT = 0.15  # air between the pin and the socket, on every face
# Owner, 2026-11-30 (try): on the two 55 mm bodies the dovetail is slightly larger and the plate screws sit further out
# to the sides. The J4 cup and the elbow plates keep DT_H, DT_ROOT and SCREW_X: their 34 mm feet have no room (the
# heads there already keep only 1.5 mm of wall at the foot's edge). The three figures below are not the owner's.
BODY_DT_H, BODY_DT_ROOT = 4.3, 12.0  # 20.6 mm at its tip (was 4 / 10 / 18). 4.5 deep, as first shown to the owner, left 1.85 mm between socket floor and nut pocket floor; dovetail_check wants 2.0, 4.3 leaves 2.05
BODY_SCREW_X = 16.0  # was 12.6; head 2.6 mm from the edge of the 43 mm flat face
# Plate screws (owner, 2026-11-21): M3 through the body's side wall into a hex nut pushed into a
# pocket from inside the body. No heat-set inserts.
NUT_AF, NUT_H = 5.7, 3.0  # pocket for an M3 hex nut (5.5 across flats, 2.4 thick): across flats, depth
M4_R = 2.2  # M4 through hole
M4_HEAD_R, M4_HEAD_SINK = 3.8, 4.2  # M4 cap head sunk flush
# x = 12.6: beside the dovetail's socket, 1.54 mm of body between them (dovetail_check wants 1.5) (was 13.5, and 11 before that; owner,
# 2026-11-24: moved in so the flush cap heads keep 1.5 mm of wall at the 34 mm foot's edge). 7.5 from the seat's
# ends (was 6): the nut then clears the body's end wall.
SCREW_R, SCREW_X, SCREW_END = 1.7, 12.6, 7.5
# Plate screws' M3 cap heads (5.5 x 3) sit flush in counterbores in every dovetailed plate, foot and leg (owner, 2026-11-24).
PLATE_HEAD_R, PLATE_HEAD_SINK = 2.9, 3.2  # 5.8 mm: 1.5 mm of wall left at the foot's edge
MOTOR_CUP_R = P.RS10P_R + 0.5  # 29: 58 mm cup in each upper-arm plate round the 57 mm motor barrel

# --- Hollow body
WALL_T = 4.0  # floor, lid top, end walls, side walls away from the plates
PLATE_WALL = 9.5  # least side wall behind a plate seat (4.45 mm dovetail socket outside on the two bodies, 3 mm nut pockets inside)
LID_MARGIN = 1.0  # lid edge to the start of the waist's rounded edge
LID_LIP = 2.0  # ledge the lid panel rests on, all round
LID_SCREW_END = 20.0  # end lid screws, from the body's end: their bosses sit between the two rows of plate-screw nuts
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
# (8 x 22 x 7) sits in the straddling part, pressed in from inside against a lip. The upper
# arm's off-side plate has a short boss up to the bearing's inner ring; a sleeve goes in from
# outside and one M3 screw with a washer clamps it.
B608_BORE_R = 11.1  # pocket for the 22 mm outer ring
B608_LIP_R = 9.0  # opening left by the 0.9 mm lip
B608_W = 7.1
PIVOT_BOSS_R = 6.0  # 12 mm stand-off ring against the inner ring
# Owner, 2026-11-26: the pivot plate's outside face stays flat so it prints face down. The 1.5 mm stand-off to
# the 608's inner ring is a separate 12 mm ring at the bottom of the sleeve, pressed into a shallow recess in the
# plate (it goes on before the arm drops into the fork: a ring on the sleeve itself could not pass the 8 mm bore).
PIVOT_RING_RECESS = 0.6  # recess in the plate's outside face that holds the ring
PIVOT_RING_FIT = 0.05  # the recess is this much larger in radius: light press
MOTOR_PLATE_CHAMFER = 2.0  # owner, 2026-11-26: 2 mm x 45 deg round the motor plates' outside face
PIVOT_SLEEVE_R = 3.95  # 8 mm sleeve in the inner ring
PIVOT_INSERT_R = 2.3  # M3 heat-set insert for the clamp screw

# --- Forearm, Y stations
FA_SEAT = -P.J5_STATOR_Y  # 25.05, plate seat on the body = J5 stator face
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


def _round_wire(z, half_t, half_w, r):
    return (Pos(0, 0, z) * RectangleRounded(2 * half_t, 2 * half_w, r)).faces()[0].outer_wire()


def _round_solid(z0, z1, half_t, half_w, r):
    return Pos(0, 0, z0) * extrude(RectangleRounded(2 * half_t, 2 * half_w, r), z1 - z0)


def _dt_pin(s, seat, za, zb, grow=0.0, h=DT_H, root_w=DT_ROOT):
    """Dovetail pin on the plate on side s (+1/-1) of a body face at |y| = seat, along Z from za
    to zb: it leaves the plate root_w wide and widens into the body, h deep. grow > 0 gives the socket
    to cut from the body: every face moved out by grow."""
    q = grow * math.sqrt(2)
    root, tip, y_tip = root_w / 2 + q, root_w / 2 + h + grow + q, seat - h - grow
    # 0.5 past the face: into the plate, or clear of the body
    pts = [(-tip, y_tip), (tip, y_tip), (root, seat), (root, seat + 0.5), (-root, seat + 0.5), (-root, seat)]
    pin = Pos(0, 0, za) * extrude(Polygon(*pts, align=None), zb - za)
    return pin if s > 0 else Rot(0, 0, 180) * pin  # the section is symmetric about x = 0


def _cbore_y(shank_r, head_r, sink, y_face, s, x, z):
    """Cutter for a cap screw along Y: through hole 14 mm deep and a round counterbore sink deep, into a face at y_face that points to s (+1/-1)."""
    return _cyl_y(shank_r, y_face - s * 14, y_face + s, x, z) + _cyl_y(head_r, y_face - s * sink, y_face + s, x, z)


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def _cyl_z(radius, za, zb):
    return Pos(0, 0, (za + zb) / 2) * Cylinder(radius, zb - za)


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


def _plate_sketch(a, ov, hw=HW):
    """Round lobe at the joint axis (origin), tangent taper, tongue from z = a to a + ov."""
    d = math.hypot(hw, a)
    ang = math.atan2(a, hw) - math.acos(R_LOBE / d)
    tx, tz = R_LOBE * math.cos(ang), R_LOBE * math.sin(ang)
    taper = Polygon((tx, tz), (hw, a), (-hw, a), (-tx, tz), align=None)
    return Circle(R_LOBE) + taper + Pos(0, a + ov / 2) * Rectangle(2 * hw, ov)


def _side_plate(s, a, ov, seat, inner, t=PLATE_T, hw=HW):
    """Plate on side s (+1/-1), t thick. Sits on the body at |y| = seat; flat part starts at |y| = inner."""
    y_in, y_out = s * inner, s * (inner + t)
    plate = _prism(_plate_sketch(a, ov, hw), y_in, y_out)
    tongue = Pos(0, a + ov / 2) * Rectangle(2 * hw, ov)
    if inner > seat + 1e-6:  # stepped plate: pad between the body and the flat part
        plate = plate + _prism(tongue, s * seat, y_in)
    plate = plate + _dt_pin(s, seat, a, a + ov - DT_FIT, h=BODY_DT_H, root_w=BODY_DT_ROOT)  # stops just short of the socket's blind end
    for x in (-BODY_SCREW_X, BODY_SCREW_X):
        for z in (a + SCREW_END, a + ov - SCREW_END):
            plate = plate - _cyl_y(SCREW_R, s * seat, s * (inner + t + 1), x, z)
            plate = plate - _cyl_y(PLATE_HEAD_R, s * (inner + t - PLATE_HEAD_SINK), s * (inner + t + 1), x, z)
    plate = _round_corners(plate, [(-hw, a + ov, -1, 1), (hw, a + ov, 1, 1)])
    neck = [e for e in plate.edges().filter_by(Axis.Y) if abs(abs(e.center().X) - hw) < 0.05 and abs(e.center().Z - a) < 0.05]
    return fillet(neck, PLATE_NECK_R) if neck else plate


def _slot_x(xa, xb, z, width, length, r):
    """Cutter for an opening through a wall facing +/-X, from x = xa to xb: width along Y, length along Z, rounded corners."""
    return Pos(xa, 0, z) * Rot(0, 90, 0) * extrude(RectangleRounded(length, width, r), xb - xa)


def _body(z0, z1):
    """Hollow 55 x 55 box z0..z1 with rounded long edges and a lid inset in its +X face. Returns (body, lid).
    Both link bodies are this, at two lengths (owner, 2026-11-30); the two ends are alike.

    Each end: a SEAT_L long plate seat on both Y faces (the body's own side faces, no recess) with the dovetail's
    socket, open at the body's end, and four screw holes with nut pockets; an opening in the end wall, one in the
    floor and one in the lid, all OPEN_W x OPEN_L. Lid: one panel from end face to end face, resting on a ledge and
    on the end walls. Ribs: three lengthwise on the floor, cross ribs on the floor and side walls.
    """
    half = UA_BODY_T / 2.0
    in_t = half - WALL_T
    hw_mid, hw_seat = half - WALL_T, half - PLATE_WALL  # cavity half width: between the seats, behind a seat
    corner = BEVEL - 2 * WALL_T + WALL_T * math.sqrt(2)  # inside corners: 45 deg, 4 mm from the rounded edge
    start, end = z0 + WALL_T, z1 - WALL_T
    a, b, mid, length = z0 + SEAT_L, z1 - SEAT_L, (z0 + z1) / 2, z1 - z0

    body = _round_solid(z0, z1, half, half, BEVEL)
    for s in (-1, 1):  # dovetail sockets: open at the body's end, blind at the other
        for za, zb in ((z0 - 1, a), (b, z1 + 1)):
            body = body - _dt_pin(s, half, za, zb, DT_FIT, BODY_DT_H, BODY_DT_ROOT)
    # Cavity: a plain prism, narrower behind the seats (solid wall for the dovetail and the nuts).
    cavity = _oct_solid(start, a, in_t, hw_seat, corner) + _oct_solid(a, b, in_t, hw_mid, corner) + _oct_solid(b, end, in_t, hw_seat, corner)
    body = body - cavity
    for z in (z0, z1):  # opening through each end wall
        body = body - Pos(0, 0, z - WALL_T - 1) * extrude(RectangleRounded(OPEN_L, OPEN_W, OPEN_R), 2 * WALL_T + 2)

    # Lid: a 2 mm panel in the +X face, end to end, as wide as fits inside the rounded edges; under it a 2 mm plug,
    # LID_LIP narrower each side, between the end walls. The panel rests on the ledge beside the plug and on the end walls.
    lid_half, t = half - BEVEL - LID_MARGIN, WALL_T / 2
    panel = Pos(half - t / 2, 0, mid) * Box(t, 2 * lid_half, length)
    plug = Pos(in_t + t / 2, 0, mid) * Box(t, 2 * (lid_half - LID_LIP), end - start)
    lid = panel + plug
    body = body - Pos(half - t / 2 + 1, 0, mid) * Box(t + 2, 2 * lid_half, length + 2)
    body = body - Pos(in_t + t / 2 + 0.5, 0, mid) * Box(t + 1, 2 * (lid_half - LID_LIP), end - start)

    # Cross ribs on the floor and side walls (open toward the lid): CROSS_PITCH apart over each seat, measured from
    # the body's end; evenly spaced between the seats at the nearest pitch to that.
    n = max(1, round((b - a) / CROSS_PITCH))
    stations = [z0 + k * CROSS_PITCH for k in (1, 2, 3)] + [a + j * (b - a) / n for j in range(1, n)] + [z1 - k * CROSS_PITCH for k in (3, 2, 1)]
    for z in stations:
        slab = (Pos(0, 0, z) * Box(2 * half, 2 * half, RIB_T)) & cavity
        hw = hw_mid if a + RIB_T < z < b - RIB_T else hw_seat
        x_lo = -in_t + CROSS_H
        body = body + (slab - Pos((x_lo + 60) / 2, 0, z) * Box(60 - x_lo, 2 * (hw - CROSS_H), RIB_T + 1))
    # Lengthwise ribs on the floor. The two side ribs run end wall to end wall; the centre one stops at the floor
    # openings, which lie on the centreline.
    slot_in = OPEN_FROM_END + OPEN_L / 2  # inner end of a floor opening, from the body's end
    for y, za, zb in ((-RIB_Y, start, end), (0.0, z0 + slot_in, z1 - slot_in), (RIB_Y, start, end)):
        body = body + Pos(-in_t + RIB_H / 2, y, (za + zb) / 2) * Box(RIB_H, RIB_T, zb - za)

    def lid_screw(y, z, wall_y):
        """Boss under the lid for one screw each side: 9 mm deep at the screw, its underside
        sloping 45 deg down to the side wall."""
        nonlocal body, lid
        y0, y1, deep = y - 4, wall_y + 0.5, 9.0
        pts = [(in_t, y0), (in_t, y1), (in_t - deep - (y1 - y0), y1), (in_t - deep, y0)]
        for s in (-1, 1):
            side = pts if s > 0 else [(x, -yy) for x, yy in reversed(pts)]
            boss = Pos(0, 0, z - 4) * extrude(Polygon(*side, align=None), 8)
            body = body + (boss & cavity)
            body = body - _cyl_x(2.0, in_t - 8, in_t, s * y, z)
            lid = lid - _cyl_x(SCREW_R, in_t - 1, half + 1, s * y, z)

    # Lid screws: a pair at each end, between the two rows of plate-screw nuts, and a pair at mid length.
    for z in (z0 + LID_SCREW_END, mid, z1 - LID_SCREW_END):
        lid_screw(lid_half - 4.0, z, hw_mid)

    # Plate screws: through hole in the side wall and a hex pocket for the nut in the wall's inside face.
    # Cut last, after the ribs and bosses, so none of them is put back in a nut's way.
    nut = RegularPolygon(NUT_AF / math.sqrt(3), 6)
    for s in (-1, 1):
        for x in (-BODY_SCREW_X, BODY_SCREW_X):
            for z in (z0 + SCREW_END, a - SCREW_END, b + SCREW_END, z1 - SCREW_END):
                body = body - _cyl_y(SCREW_R, s * (hw_seat - 1), s * (half + 1), x, z)
                # Cut from 3 mm in front of the wall, so nothing inside stands in the nut's way.
                body = body - _prism(Pos(x, z) * nut, s * (hw_seat - 3), s * (hw_seat + NUT_H))
    # Openings near each end, in the lid and in the floor opposite it (through the cross ribs that cross them).
    for z in (z0 + OPEN_FROM_END, z1 - OPEN_FROM_END):
        lid = lid - _slot_x(in_t - 1, half + 1, z, OPEN_W, OPEN_L, OPEN_R)
        body = body - _slot_x(-half - 1, -in_t + RIB_H + 1, z, OPEN_W, OPEN_L, OPEN_R)
    return body, lid


def _far_end(length):
    """Places an end-local part (tongue toward +Z) at the far joint, tongue toward -Z."""
    return Pos(0, 0, length) * Rot(0, 180, 0)


def pivot_ring(x=0.0, z=0.0):
    """12 mm stand-off ring between the pivot plate and the 608's inner ring, at the bottom of the sleeve; the clamp screw passes through it."""
    y0 = UA_SEAT + UA_PLATE_T - PIVOT_RING_RECESS
    return _cyl_y(PIVOT_BOSS_R, y0, PIVOT_IN, x, z) - _cyl_y(SCREW_R, y0 - 1, PIVOT_IN + 1, x, z)


def pivot_sleeve(x=0.0, z=0.0):
    """8 mm sleeve slipped into a 608's inner ring from outside (+Y), clamped by an M3 screw and washer."""
    part = _cyl_y(PIVOT_SLEEVE_R, PIVOT_IN + 0.2, PIVOT_IN + 6.7, x, z)
    return part - _cyl_y(SCREW_R, PIVOT_IN - 1, PIVOT_IN + 8, x, z)


def b608_seat(part, x=0.0, z=0.0, y_out=None):
    """Cut a 608 pocket (open toward the upper arm, lip on the outside) into a part whose inner face is at PIVOT_IN."""
    y_out = PIVOT_IN + 9.0 if y_out is None else y_out
    part = part - _cyl_y(B608_BORE_R, PIVOT_IN - 1, PIVOT_IN + B608_W, x, z)
    return part - _cyl_y(B608_LIP_R, PIVOT_IN + B608_W - 0.6, y_out + 1, x, z)


def upper_arm_parts(explode: float = 0.0) -> list:
    """J2 axis at z = 0, J3 axis at z = UPPER_ARM_L. Returns [(label, solid, colour)].

    Symmetric end to end (owner, 2026-11-21): each end holds an RS10P between two flat plates,
    rotor through the -Y plate, pivot boss on the +Y plate. The same two plates serve both ends.
    """
    L = P.UPPER_ARM_L
    z0, z1 = MOTOR_GAP, L - MOTOR_GAP
    body, lid = _body(z0, z1)

    motor = _side_plate(-1, MOTOR_GAP, UA_OVERLAP, UA_SEAT, UA_SEAT, UA_PLATE_T, hw=UA_HW)
    y_face = -UA_SEAT - UA_PLATE_T  # outside face, away from the motor
    face = max((f for f in motor.faces() if abs(f.center().Y - y_face) < 1e-6 and abs(abs(f.normal_at().Y) - 1) < 1e-6), key=lambda f: f.area)
    motor = chamfer(face.outer_wire().edges(), MOTOR_PLATE_CHAMFER)
    motor = motor - _cyl_y(MOTOR_CUP_R, -UA_SEAT + 1, P.RS10P_STATOR_Y)  # 2.05 mm cup round the motor's front end
    motor = motor - _cyl_y(20.0, -UA_SEAT + 1, -UA_SEAT - UA_PLATE_T - 1)  # rotor (and the loose disc on it) passes through
    for x, z in _ring(6, 25.5, 30):  # RS10P stator: 6 x M4 cap screws on a 51 mm circle, heads sunk flush (1.5 mm to the part that straddles)
        motor = motor - _cbore_y(M4_R, M4_HEAD_R, M4_HEAD_SINK, -UA_SEAT - UA_PLATE_T, -1, x, z)
    pivot = _side_plate(1, MOTOR_GAP, UA_OVERLAP, UA_SEAT, UA_SEAT, UA_PLATE_T, hw=UA_HW)
    pivot = pivot - _cyl_y(MOTOR_CUP_R, UA_SEAT - 1, UA_SEAT + MOTOR_CUP_DEPTH)  # 2.05 mm cup: the motor's rear cap seats on its floor
    pivot = pivot - _cyl_y(PIVOT_BOSS_R + PIVOT_RING_FIT, UA_SEAT + UA_PLATE_T - PIVOT_RING_RECESS, UA_SEAT + UA_PLATE_T + 1)  # recess for the stand-off ring
    pivot = pivot - _cyl_y(PIVOT_INSERT_R, UA_SEAT + MOTOR_CUP_DEPTH - 1, PIVOT_IN + 1)  # insert for the clamp screw
    for x, z in _ring(4, 19.0, 45):  # RS10P rear cap: 4 x M3 cap screws on a 38 mm circle, heads sunk flush
        pivot = pivot - _cbore_y(SCREW_R, CAP_HEAD_R, CAP_HEAD_SINK, UA_SEAT + UA_PLATE_T, 1, x, z)
    sleeve = pivot_sleeve()
    ring = pivot_ring()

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
        ("upper_arm_ring_j2", off2 * side * ring, "Peru"),
        ("upper_arm_ring_j3", off3 * side * far * ring, "Peru"),
    ]


# --- Forearm (fixed to the J3 output). Frame: forearm axis = Z, J3 axis at x = +ELBOW_OFFSET.
ELBOW_IN = PIVOT_IN  # 37.0, inner face of the elbow plates
ELBOW_OV = 36.0  # as long as the J4 joint's legs (owner: 45 looked far too big next to them)
J4_JOINT_T = 6.0  # plate of the turning body's end pieces
J4_JOINT_OV = SEAT_L  # 40: how far their two legs run along the body
J4_JOINT_X = UA_HW  # 21.5, half width of the two legs: the flat part of the 55 mm body's side face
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
            plate = plate - _cyl_y(SCREW_R, s * seat, s * (ELBOW_IN + PLATE_T + 1), x, z)
            plate = plate - _cyl_y(PLATE_HEAD_R, s * (ELBOW_IN + PLATE_T - PLATE_HEAD_SINK), s * (ELBOW_IN + PLATE_T + 1), x, z)
    return plate


ROLL_POCKET = 3.2  # counterbores for the six M3 cap heads in the J4 end piece
CAP_BORE_R = 18.5  # hole in the bearing cap round the J4 rotor (35 mm)
CAP_RIM_R, CAP_RIM_H = P.THRUST_POCKET_D / 2, P.J4_RIM_H  # rim round the bearing's lower washer and half the needles; bore as J1's pocket (owner: 52.1)
CAP_HEAD_R, CAP_HEAD_SINK = 3.0, 3.2  # M3 cap heads, 0.2 below the bearing seat
ROLL_SPACER_R = 17.4  # spacer on the J4 rotor; the bearing's 35 mm bore runs on it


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
    nut = RegularPolygon(NUT_AF / math.sqrt(3), 6)
    for s in (-1, 1):
        part = part - _dt_pin(s, CUP_SEAT, -floor - 1, h, DT_FIT)
        for x in (-SCREW_X, SCREW_X):
            y_bore = math.sqrt(r_in**2 - x**2)  # bore wall at this screw
            for z in (SCREW_END, h - SCREW_END):
                part = part - _cyl_y(SCREW_R, s * (y_bore - 2), s * (CUP_SEAT + 1), x, z)
                part = part - _prism(Pos(x, z) * nut, s * (y_bore - 2), s * (y_bore + NUT_H))
        # Slot for each plug, open all the way up to the cup's rim (owner, 2026-11-22: nothing above the plug, so the XT30 cable can run straight up).
        part = part - Pos(s * (r_in + r_out) / 2, 0, (h + 1) / 2) * Box(P.J4_CUP_WALL + 4, CUP_WINDOW_W, h + 1)
    for x, y in _ring(4, 19.0, 45):  # RS00 rear cap: 4 x M3 on a 38 mm circle
        part = part - Pos(x, y, -floor / 2) * Cylinder(SCREW_R, floor + 2)
        part = part - Pos(x, y, -floor + 1.6 - 1) * Cylinder(3.0, 3.2 + 2)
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
HOUSING_LOBE_R = R_LOBE  # 32.5: round end on the J3 axis, both sides alike (plates were 23 and 19)
HOUSING_HX = P.ELBOW_OFFSET - R_LOBE - P.RUN_CLEAR  # 32.5: the block between the cheeks ends here, 1.5 mm clear of the upper arm's plate lobes
HOUSING_CORNER_R = 6.0  # the block's four corners in the side view
HOUSING_SKIN = 4.0  # wall under the cup floor, between the cheeks, along the outline's lower edge; walls round the pockets
HOUSING_CHAMFER = 2.0  # 45 deg round each cheek's outside face, as the upper arm's motor plates
HOUSING_POCKET_WALL = 5.0  # wall left round the bore beside the corner pockets
HOUSING_J4_HY = 37.5  # owner: 75 mm across round J4, where the step ends
HOUSING_END_HY = 32.5  # owner: 65 mm across at the far end (3.85 mm wall on the J4 motor there)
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
    tapering to the far end. inset > 0 moves every side in by that much."""
    xs = (-HOUSING_HX, HOUSING_STEP_X1, HOUSING_STEP_X0, P.ELBOW_OFFSET + 100)
    upper = [(x, _housing_half_width(x)) for x in xs]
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
    return Polygon(*_hull(pts), align=None)


def _elbow_housing():
    """One part from the J3 axis to J4: two cheeks straddling the upper arm (drive side -Y: 6 x M4 into the
    J3 rotor through a loose spacer; +Y: the 608), and between them, clear of the upper arm's sweep, a block
    round the J4 motor. Outside it is round 7's housing, unchanged (owner, 2026-12-01: only the motor moves).
    J4 hangs from its front face: the block's top is the plate on J4's stator face (6 x M3 on the 50 mm circle,
    heads below the seat) and the thrust bearing's seat, with the rim round the lower washer. The bore under it
    runs out through the old floor and the skin below; the motor goes in from there and its rear end, with both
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
    core = _prism(outline, -y_in, y_in) & (Pos(hx - 100, 0, 0) * Box(200, 2 * y_in, 300))
    # Under the old floor: hollow, open toward J3, as round 7.
    plan_in = _housing_plan(HOUSING_SKIN)
    hollow = _prism(_housing_outline(HOUSING_SKIN), -y_in, y_in) & (Pos(0, 0, -floor - 50) * Box(300, 2 * y_in, 100))
    core = core - (hollow & (Pos(0, 0, -100) * extrude(plan_in, 200)))  # a wall's thickness inside the angled faces
    part = part + core
    part = part & (Pos(0, 0, -100) * extrude(_housing_plan(), 200))  # the two outside faces angle in toward J4
    part = part - _cyl_z(r_in, -100.0, z_face)  # the motor, from underneath up to its front face
    part = part - _cyl_z(CAP_BORE_R, z_face - 1, h + 1)  # rotor and spacer pass through the plate
    part = part - _cyl_z(CAP_RIM_R, z_seat, h + 1)  # bearing seat inside the rim
    for x, y in _ring(6, 25.0, 0):  # J4 stator face: 6 x M3 cap screws down through the plate, heads below the seat
        part = part - Pos(x, y, 0) * _cyl_z(SCREW_R, z_face - 1, z_seat + 1)
        part = part - Pos(x, y, 0) * _cyl_z(CAP_HEAD_R, z_seat - CAP_HEAD_SINK, h + 1)
    # Two pockets between the bore's wall and the outside walls, on the J3 side only, from the hollow under the old
    # floor up to the plate. Owner, 2026-12-01: none on the far side (they came out as two small holes in the underside).
    for sy in (-1, 1):
        x0, x1 = 12.0, hx - HOUSING_SKIN
        pocket = Pos((x0 + x1) / 2, sy * y_in / 2) * Rectangle(x1 - x0, y_in) - Circle(r_in + HOUSING_POCKET_WALL)
        pocket = pocket & plan_in
        part = part - Pos(0, 0, -floor - 1) * extrude(pocket, z_face + floor + 1)
    # The plug on the J3 side comes down past the skin under the old floor: a slot through the skin for it.
    part = part - Pos((r_in + hx) / 2, 0, -floor - 50) * Box(hx - r_in + 4, CUP_WINDOW_W, 100)
    # J3 rotor: 6 x M4, cap heads sunk M4_HEAD_SINK below the outside face where it is nearest the cheek's inside
    y_face = min(_housing_half_width(e + x) for x, _ in _ring(6, 13.5 + M4_HEAD_R, 0))
    for x, z in _ring(6, 13.5, 30):
        part = part - _cyl_y(M4_R, -y_out - 1, -y_in + 1, e + x, z)
        part = part - _cyl_y(M4_HEAD_R, -y_face + M4_HEAD_SINK, -y_out - 1, e + x, z)
    part = b608_seat(part, e, 0.0, y_out)
    return part


def _j3_spacer():
    """Loose disc between the drive cheek and the J3 rotor (was a hub on the drive plate): it goes on the rotor
    before the upper arm slides into the housing, as j2_spacer in the turret fork."""
    e = P.ELBOW_OFFSET
    rotor_y = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    part = _cyl_y(17.0, -ELBOW_IN, rotor_y, e, 0.0)
    for x, z in _ring(6, 13.5, 30):
        part = part - _cyl_y(M4_R, -ELBOW_IN - 1, rotor_y + 1, e + x, z)
    return part


def _j4_cap():
    """Printed cap on J4's stator face (6 x M3 cap screws on the 50 mm circle, heads below the
    seat). Its top is the seat of the thrust bearing; a low rim centres the lower washer."""
    z, t = P.J4_STATOR_Z, P.J4_CAP_T
    part = _cyl_z(P.RS00_R, z, z + t + CAP_RIM_H) - _cyl_z(CAP_BORE_R, z - 1, z + t + CAP_RIM_H + 1)
    part = part - _cyl_z(CAP_RIM_R, z + t, z + t + CAP_RIM_H + 1)
    for x, y in _ring(6, 25.0, 0):
        part = part - Pos(x, y, z + t / 2) * Cylinder(SCREW_R, t + 2)
        part = part - Pos(x, y, z + t - CAP_HEAD_SINK + 5) * Cylinder(CAP_HEAD_R, 10)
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
        for x in (-BODY_SCREW_X, BODY_SCREW_X):
            for z in (-ov + SCREW_END, -SCREW_END):
                part = part - _cyl_y(SCREW_R, s * (half - 1), s * (R + 1), x, z)
                part = part - _cyl_y(PLATE_HEAD_R, s * (R - PLATE_HEAD_SINK), s * (R + 1), x, z)
    return part


def _roll_end(ov):
    """J4 end piece of the turning body, drawn with the body's end face at z = 0 and the body
    below: a plate z = 0 .. J4_JOINT_T on the J4 rotor (through the spacer) and the two legs.
    Plate: a 57 mm square with corners rounded about the same centres as the body's own corners
    (owner: the body's corners stood 1.5 mm proud of a round plate); it covers the body's end
    face and the 57 mm circle over the bearing, and the legs' outer faces are flush with it.
    Six M3 cap screws into the rotor's 27 mm circle, heads in round counterbores on the body side
    (owner, 2026-11-22: round, now that the wrist end is a different part and needs no nuts here)."""
    t = J4_JOINT_T
    outline = RectangleRounded(FA_BODY_T, FA_BODY_W + 2 * ROLL_LEG_T, BEVEL)  # 55 x 66.1: the body's section, plus the two legs on +/-Y
    part = add_roll_legs(extrude(outline, t), ov, clip=Pos(0, 0, -ROLL_NECK_R) * extrude(outline, ROLL_NECK_R))
    for x, y in _ring(6, 13.5, 30):
        part = part - Pos(x, y, t / 2) * Cylinder(SCREW_R, t + 2)
        part = part - Pos(x, y, (ROLL_POCKET - 1) / 2) * Cylinder(CAP_HEAD_R, ROLL_POCKET + 1)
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
        drive = drive - _cyl_y(M4_R, y_out - 1, rotor_y + 1, e + x, z)
        drive = drive - _cyl_y(M4_HEAD_R, y_out + M4_HEAD_SINK, y_out - 1, e + x, z)
    bearing = _elbow_plate(1, ELBOW_LOBE_BEARING, CUP_SEAT)
    bearing = bearing + _cyl_y(ELBOW_LOBE_BEARING - 3.0, ELBOW_IN + PLATE_T - 0.5, ELBOW_IN + ELBOW_BEARING_T, e, 0.0)
    bearing = b608_seat(bearing, e, 0.0, ELBOW_IN + ELBOW_BEARING_T)  # 608 seat, as at J5
    seat_z = P.J4_STATOR_Z + P.J4_CAP_T
    axk = _cyl_z(P.AXK_OUT_R, seat_z, seat_z + P.AXK_STACK) - _cyl_z(P.AXK_BORE_R, seat_z - 1, seat_z + P.AXK_STACK + 1)

    if ELBOW_HOUSING:  # PROTOTYPE: one housing in place of the cup and the two plates
        return [
            ("forearm_elbow_housing", _elbow_housing(), "DarkOrange"),
            ("forearm_j3_spacer", Pos(0, -explode, 0) * _j3_spacer(), "Peru"),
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
    with lid as the upper arm's, shorter. The body's upper end takes the J5 bracket's own two legs (parts/wrist.py).
    Returns [(label, solid, colour)]."""
    z0 = P.J4_HUB_Z + J4_JOINT_T  # 66.1, body's lower end
    z1 = P.WRIST_BASE_Z  # 180.5, body's upper end: the J5 bracket's floor sits on it
    body, lid = _body(z0, z1)
    end = _roll_end(J4_JOINT_OV)
    spacer = _cyl_z(ROLL_SPACER_R, P.J4_ROTOR_Z, P.J4_HUB_Z)
    for x, y in _ring(6, 13.5, 30):
        spacer = spacer - Pos(x, y, (P.J4_ROTOR_Z + P.J4_HUB_Z) / 2) * Cylinder(SCREW_R, P.J4_HUB_Z - P.J4_ROTOR_Z + 2)
    return [
        ("forearm_roll_spacer", spacer, "Peru"),
        ("forearm_roll_end_j4", Pos(0, 0, z0) * Rot(180, 0, 0) * end, "DarkOrange"),
        ("forearm_body", body, "LightSteelBlue"),
        ("forearm_lid", lid, "SteelBlue"),
    ]
