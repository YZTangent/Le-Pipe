"""Step 2: link bodies with bolt-on side plates (shape draft).

Each link = one plain box with rounded long edges (the body) + printed side plates that carry
the actuators and bearings. Plates lie on the two side faces of the body, sit in a shallow
flat part of those faces, edge to edge with the rounded corners; each has one dovetail pin
that slides along the link into a socket cut in the body, so the screws only lock them.

Link frame: long direction +Z, joint (pitch) axis along Y, thickness along X.
Each body is a hollow box, ribbed inside. Its +X face (the one tucked between the two
links when the arm is folded) has a flat lid set inside the rounded edges, screwed into inserts.
Cable openings: both end walls, plus two slots in the lid and two in the opposite face.
Screws: M3 through the body's wall into hex nuts in pockets inside it, for the plate screws; M4 cap screws into each RS10P's stator
(motor plates), M3 cap screws into its rear cap (pivot plates), M4 into the J3 rotor (elbow). Every head sits in a round
counterbore; no countersunk screws (owner, 2026-11-24).
"""

import math

from build123d import Axis, Box, Circle, Cylinder, Polygon, Pos, Rectangle, RectangleRounded, RegularPolygon, Rot, Solid, chamfer, extrude, fillet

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
UA_OVERLAP = 45.0
FA_OVERLAP = 40.0
# Sliding dovetail (owner, 2026-11-21), along the link. The plate carries one dovetail pin; the
# body has the matching undercut socket cut into its side face, so the body's two overhanging
# edges are the tails and nothing stands proud of the body.
DT_H, DT_ROOT = 4.0, 10.0  # pin height and width where it leaves the plate; 45 deg flanks, so 18 mm at its tip (owner: bigger; was 3 / 8 / 14)
DT_FIT = 0.15  # air between the pin and the socket, on every face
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
PLATE_WALL = 9.5  # least side wall behind a plate seat (4.15 mm dovetail socket outside, 3 mm nut pockets inside)
LID_MARGIN = 1.0  # lid edge to the start of the waist's rounded edge
LID_LIP = 2.0  # ledge the lid panel rests on, all round
LID_END = 6.0  # lid stops this far from each end of the body
LID_SCREW_END = 14.0  # end lid screws, from the lid's end: their bosses sit between the two rows of plate-screw nuts
SLOT_W, SLOT_L, SLOT_FROM_END = 14.0, 24.0, 16.0  # cable slots: start at the end wall (4..28 mm from the end)
UA_WAIST_W = UA_BODY_W  # 55.0: straight end to end, no waist (owner, 2026-11-26)
FA_WAIST_W = 41.0  # forearm body width in the middle (ends stay FA_BODY_W)
# Between a wide stretch and the waist the width follows an S-curve, tangent to both, as long as
# over TAPER (owner, 2026-11-21: 25 mm; 16 was too short, full length left no straight waist).
TAPER = 25.0
BLEND_N = 16  # sections used to build each S-curve
SLOT_CORNER_R = 3.0  # corner radius of the cable slots in the lids and floors
CABLE_CORNER_R = 5.0  # corner radius of the cable opening in each end wall
FA_BASE_L = 20.0  # full-width length at the J4 end of the forearm
SPINE_Y = 13.0  # lengthwise ribs on the floor
RIB_T, RIB_H, RIB_PITCH = 2.0, 4.0, 28.0
CABLE_W, CABLE_H = 30.0, 26.0  # opening in each end wall (Y x X)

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


def _dt_pin(s, seat, za, zb, grow=0.0):
    """Dovetail pin on the plate on side s (+1/-1) of a body face at |y| = seat, along Z from za
    to zb: it leaves the plate DT_ROOT wide and widens into the body. grow > 0 gives the socket
    to cut from the body: every face moved out by grow."""
    q = grow * math.sqrt(2)
    root, tip, y_tip = DT_ROOT / 2 + q, DT_ROOT / 2 + DT_H + grow + q, seat - DT_H - grow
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
    plate = plate + _dt_pin(s, seat, a, a + ov - DT_FIT)  # stops just short of the socket's blind end
    for x in (-SCREW_X, SCREW_X):
        for z in (a + SCREW_END, a + ov - SCREW_END):
            plate = plate - _cyl_y(SCREW_R, s * seat, s * (inner + t + 1), x, z)
            plate = plate - _cyl_y(PLATE_HEAD_R, s * (inner + t - PLATE_HEAD_SINK), s * (inner + t + 1), x, z)
    plate = _round_corners(plate, [(-hw, a + ov, -1, 1), (hw, a + ov, 1, 1)])
    neck = [e for e in plate.edges().filter_by(Axis.Y) if abs(abs(e.center().X) - hw) < 0.05 and abs(e.center().Z - a) < 0.05]
    return fillet(neck, PLATE_NECK_R) if neck else plate


def _blend(za, zb, wa, wb, n=None):
    """(z, half width) sections of an S-curve between two widths: tangent to the wide part at
    one end and to the narrow part at the other, steepest in the middle (half a cosine wave)."""
    n = n or BLEND_N
    return [(za + (zb - za) * i / n, wa + (wb - wa) * (1 - math.cos(math.pi * i / n)) / 2) for i in range(n + 1)]


def _slot_x(x_mid, x_size, z, width, length, r):
    """Cutter for a slot through a wall facing +/-X: width along Y, length along Z, rounded corners."""
    cut = Pos(x_mid, 0, z) * Box(x_size, width - 2 * r, length) + Pos(x_mid, 0, z) * Box(x_size, width, length - 2 * r)
    for sy in (-1, 1):
        for sz in (-1, 1):
            cut = cut + _cyl_x(r, x_mid - x_size / 2, x_mid + x_size / 2, sy * (width / 2 - r), z + sz * (length / 2 - r))
    return cut


def _body(half_w, waist_half, z0, z1, zones, wide=(), end_open=(True, True), half_t=HALF_T):
    """Hollow bevelled box z0..z1 with a lid inset in its +X face. Returns (body, lid).

    zones: plate seats, each (a, b) at the full width, or (a, b, half_width) for a seat on a
    different width, or (a, b, half_width, (z, z)) to also move its two rows of plate screws. wide: full-width stretches with no seat. Everything else is
    the waist: a TAPER long S-curve from each wider neighbour, straight between. Only the
    outside follows that outline: the cavity and the lid are plain rectangles. The plates lie on the body's own side faces (no recess); each seat has
    the dovetail's socket, open at the body's end, and four screw holes with nut pockets, on both sides.
    """
    add = lambda acc, s: s if acc is None else acc + s
    marks = [(zn[0], zn[1], "zone") + 2 * ((zn[2] if len(zn) > 2 else half_w),) for zn in zones]  # seat = the body's face
    screw_z = {zn[0]: (zn[3] if len(zn) > 3 else (zn[0] + SCREW_END, zn[1] - SCREW_END)) for zn in zones}
    marks += [(a, b, "wide", half_w, None) for a, b in wide]
    layout, cur = [], z0
    for m in sorted(marks):
        if m[0] > cur + 1e-6:
            layout.append((cur, m[0], "waist", waist_half, None))
        layout.append(m)
        cur = m[1]
    if cur < z1 - 1e-6:
        layout.append((cur, z1, "waist", waist_half, None))

    def pieces(i):
        """(za, zb, half width at za, half width at zb) pieces of layout entry i."""
        a, b, kind, hw, _ = layout[i]
        if kind != "waist":
            return [(a, b, hw, hw)]
        prev_hw = layout[i - 1][3] if i > 0 else hw
        next_hw = layout[i + 1][3] if i < len(layout) - 1 else hw
        out, s, e = [], a, b
        if prev_hw != hw:
            out.append((a, a + TAPER, prev_hw, hw))
            s = a + TAPER
        if next_hw != hw:
            e = b - TAPER
        out.append((s, e, hw, hw))
        if next_hw != hw:
            out.append((e, b, hw, next_hw))
        return out

    outer = None
    for i in range(len(layout)):
        for za, zb, wa, wb in pieces(i):
            if wa == wb:
                outer = add(outer, _round_solid(za, zb, half_t, wa, BEVEL))
            else:
                outer = add(outer, Solid.make_loft([_round_wire(z, half_t, w, BEVEL) for z, w in _blend(za, zb, wa, wb)]))
    for a, b, kind, hw, st in layout:  # dovetail socket on both sides of each seat
        if kind != "zone":
            continue
        za, zb = (a - 1 if a == z0 else a), (b + 1 if b == z1 else b)  # open at the body's end, blind at the other
        for s in (-1, 1):
            outer = outer - _dt_pin(s, st, za, zb, DT_FIT)

    # Cavity: one plain prism end to end, as wide as the waist allows (owner, 2026-11-21: the
    # inside is a rectangle; all the extra width at the plate seats is solid wall for the
    # dovetail). It only narrows where a seat's wall would otherwise be thinner than PLATE_WALL
    # (the forearm's J4 end, which sits on the waist's own width).
    in_t, hw_waist = half_t - WALL_T, waist_half - WALL_T
    corner = BEVEL - 2 * WALL_T + WALL_T * math.sqrt(2)  # inside corners: 45 deg, 4 mm from the waist's rounded edge
    start, end = z0 + WALL_T, z1 - WALL_T
    runs = []  # (za, zb, half width), neighbours of equal width merged
    for a, b, kind, hw, st in layout:
        hw_c = min(hw_waist, st - PLATE_WALL) if kind == "zone" else hw_waist
        if runs and runs[-1][2] == hw_c:
            runs[-1] = (runs[-1][0], b, hw_c)
        else:
            runs.append((a, b, hw_c))
    cavity = None
    for a, b, hw_c in runs:
        cavity = add(cavity, _oct_solid(max(a, start), min(b, end), in_t, hw_c, corner))
    body = outer - cavity
    for z, is_open in ((z0, end_open[0]), (z1, end_open[1])):  # cable openings through the end walls
        if is_open:
            body = body - Pos(0, 0, z - WALL_T - 1) * extrude(RectangleRounded(CABLE_H, CABLE_W, CABLE_CORNER_R), 2 * WALL_T + 2)

    # Lid: plain rectangular panel in the +X face, as wide as fits inside the waist's rounded edges, on a ledge.
    lz0, lz1 = z0 + LID_END, z1 - LID_END
    half_wall = WALL_T / 2
    x_mid = half_t - half_wall  # panel above, plug below
    lid_half = waist_half - BEVEL - LID_MARGIN

    def lid_shape(x_centre, x_size, inset):
        return Pos(x_centre, 0, (lz0 + lz1) / 2) * Box(x_size, 2 * (lid_half - inset), lz1 - lz0 - 2 * inset)

    body = body - lid_shape(x_mid + half_wall, 2 * half_wall + 2, 0)
    body = body - lid_shape(in_t + half_wall - 0.5, half_wall + 1, LID_LIP)
    lid = lid_shape(x_mid + half_wall / 2, half_wall, 0) + lid_shape(in_t + half_wall / 2, half_wall, LID_LIP)

    # Ribs across the floor and side walls of the waist (open toward the lid).
    for a, b, kind, hw, st in layout:
        if kind != "waist":
            continue
        za, zb = a, b
        n = max(1, int((zb - za) // RIB_PITCH))
        for j in range(n):
            z = za + (j + 1) * (zb - za) / (n + 1)
            slab = _oct_solid(z - RIB_T / 2, z + RIB_T / 2, in_t, hw_waist, corner)
            x_lo = -in_t + RIB_H
            rib = slab - Pos((x_lo + 60) / 2, 0, z) * Box(60 - x_lo, 2 * (hw_waist - RIB_H), RIB_T + 1)
            body = body + rib
    # Lengthwise spines on the floor, end wall to end wall.
    for s in (-1, 1):
        body = body + Pos(-in_t + RIB_H / 2, s * SPINE_Y, (start + end) / 2) * Box(RIB_H, RIB_T, end - start)

    def lid_screw(y, z, wall_y):
        """Boss under the lid for one screw each side: 9 mm deep at the screw, its underside
        sloping 45 deg down to the side wall, so it covers only the lid-side corners of the end walls' cable openings."""
        nonlocal body, lid
        y0, y1, deep = y - 4, wall_y + 0.5, 9.0
        pts = [(in_t, y0), (in_t, y1), (in_t - deep - (y1 - y0), y1), (in_t - deep, y0)]
        for s in (-1, 1):
            side = pts if s > 0 else [(x, -yy) for x, yy in reversed(pts)]
            boss = Pos(0, 0, z - 4) * extrude(Polygon(*side, align=None), 8)
            body = body + (boss & cavity)
            body = body - _cyl_x(2.0, in_t - 8, in_t, s * y, z)
            lid = lid - _cyl_x(SCREW_R, in_t - 1, half_t + 1, s * y, z)

    # Lid screws: one pair at each end, one pair at the middle of each waist, all on one line each side.
    lid_screw_y = lid_half - 4.0
    for z in [lz0 + LID_SCREW_END, lz1 - LID_SCREW_END] + [(a + b) / 2 for a, b, kind, hw, st in layout if kind == "waist"]:
        lid_screw(lid_screw_y, z, hw_waist)

    # Plate screws: through hole in the side wall and a hex pocket for the nut in the wall's inside face.
    # Cut last, after the ribs and bosses, so none of them is put back in a nut's way.
    nut = RegularPolygon(NUT_AF / math.sqrt(3), 6)
    for a, b, kind, hw, st in layout:
        if kind != "zone":
            continue
        y_in = min(hw_waist, st - PLATE_WALL)  # inside face of the wall behind this seat
        for s in (-1, 1):
            for x in (-SCREW_X, SCREW_X):
                for z in screw_z[a]:
                    body = body - _cyl_y(SCREW_R, s * (y_in - 1), s * (st + 1), x, z)
                    # Cut from 3 mm in front of the wall, so nothing inside (a floor spine at the J4 seat) stands in the nut's way.
                    body = body - _prism(Pos(x, z) * nut, s * (y_in - 3), s * (y_in + NUT_H))
    # Cable slots near each end, in the lid and in the floor opposite it.
    for z in (z0 + SLOT_FROM_END, z1 - SLOT_FROM_END):
        lid = lid - _slot_x(half_t - WALL_T / 2, WALL_T + 2, z, SLOT_W, SLOT_L, SLOT_CORNER_R)
        body = body - _slot_x(-half_t + WALL_T / 2, WALL_T + 2, z, SLOT_W, SLOT_L, SLOT_CORNER_R)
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
    body, lid = _body(UA_SEAT, UA_WAIST_W / 2, z0, z1, [(z0, z0 + UA_OVERLAP), (z1 - UA_OVERLAP, z1)], half_t=UA_BODY_T / 2)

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
J4_JOINT_OV = 36.0  # how far their two legs run along the body
J4_JOINT_X = UA_HW  # 21.5, half width of the two legs: the flat part of the 55 mm body's side face
ELBOW_LOBE_DRIVE = 23.0  # elbow drive plate: round end, 46 mm (the six M4 heads on the J3 rotor need 35; owner: a little bigger than 42)
ELBOW_LOBE_BEARING = 19.0  # elbow bearing plate: round end, 38 mm, round the 608 bearing (22 mm); was 34
ELBOW_BEARING_T = 8.0  # thickness round the 608 (7 mm bearing + lip); the rest of the plate stays PLATE_T
J4_JOINT_FILLET = 4.0  # (historic) the upper panel screws sit this much further from the disc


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
CAP_RIM_R, CAP_RIM_H = P.THRUST_POCKET_D / 2, 2.5  # rim round the bearing's lower washer and half the needles; bore as J1's pocket (owner: 52.1)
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
        part = part + _dt_pin(s, half, -ov + DT_FIT, 0.0)  # stops just short of the socket's blind end
        for x in (-SCREW_X, SCREW_X):
            for z in (-ov + SCREW_END, -SCREW_END - J4_JOINT_FILLET):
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
    bolted through the spacer to the rotor, riding on the thrust bearing; a plain 46 x 46 body
    with lid. The body's upper end takes the J5 bracket's own two legs (parts/wrist.py).
    Returns [(label, solid, colour)]."""
    z0 = P.J4_HUB_Z + J4_JOINT_T  # 66.1, body's lower end
    z1 = P.WRIST_BASE_Z  # 175.5, body's upper end: the J5 bracket's floor sits on it
    half, ov = FA_BODY_W / 2, J4_JOINT_OV
    near, far = SCREW_END + J4_JOINT_FILLET, ov - SCREW_END
    body, lid = _body(
        half,
        half,
        z0,
        z1,
        [(z0, z0 + ov, half, (z0 + near, z0 + far)), (z1 - ov, z1, half, (z1 - far, z1 - near))],
        half_t=FA_BODY_T / 2,
        end_open=(False, True),  # J4 end: covered by the end piece; wrist end: the J5 plug's cable comes down through it
    )
    end = _roll_end(ov)
    spacer = _cyl_z(ROLL_SPACER_R, P.J4_ROTOR_Z, P.J4_HUB_Z)
    for x, y in _ring(6, 13.5, 30):
        spacer = spacer - Pos(x, y, (P.J4_ROTOR_Z + P.J4_HUB_Z) / 2) * Cylinder(SCREW_R, P.J4_HUB_Z - P.J4_ROTOR_Z + 2)
    return [
        ("forearm_roll_spacer", spacer, "Peru"),
        ("forearm_roll_end_j4", Pos(0, 0, z0) * Rot(180, 0, 0) * end, "DarkOrange"),
        ("forearm_body", body, "LightSteelBlue"),
        ("forearm_lid", lid, "SteelBlue"),
    ]
