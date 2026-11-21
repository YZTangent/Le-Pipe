"""Step 2: link bodies with bolt-on side plates (shape draft).

Each link = one plain box with rounded long edges (the body) + printed side plates that carry
the actuators and bearings. Plates lie on the two side faces of the body, sit in a shallow
flat part of those faces, edge to edge with the rounded corners, and slide onto a dovetail
along the link that is cut into the body, flush with its face, so the screws only lock them.

Link frame: long direction +Z, joint (pitch) axis along Y, thickness along X.
Each body is a hollow box, ribbed inside. Its +X face (the one tucked between the two
links when the arm is folded) has a flat lid set inside the rounded edges, screwed into inserts.
Cable openings: both end walls, plus two slots in the lid and two in the opposite face.
Screws: M3 inserts in the body for the plate screws; countersunk M4 into each RS10P's stator
(motor plates), countersunk M3 into its rear cap (pivot plates), M4 into the J3 rotor (elbow).
"""

import math

from build123d import Box, Circle, Cone, Cylinder, Polygon, Pos, Rectangle, RectangleRounded, Rot, Solid, extrude

import params as P

# --- Section
BODY_T = 46.0  # body thickness (X), both links; leaves room for the J4 bearing when folded
# Both bodies are 2 x UA_SEAT = 57.6 mm wide at their plate seats (owner, 2026-11-21: no recess,
# the plates lie on the body's own side faces), so that width is set by the RS10P's length.
FA_BODY_W = 55.0  # forearm body width (Y)
BEVEL = 6.0  # radius of the body's four long edges (owner, 2026-11-21: fillets; was a 45 deg bevel this size)
HALF_T = BODY_T / 2.0
HW = HALF_T - BEVEL  # 17, half width of the flat side face the plates sit on

# --- Plates
PLATE_T = 6.0
R_LOBE = P.RS10P_R + P.WALL  # 32.5, round end of every plate (sets the fold clearance)
MOTOR_GAP = P.RS10P_R + P.RUN_CLEAR  # 30, body end stays this far from a housed motor axis
UA_OVERLAP = 45.0
FA_OVERLAP = 40.0
# Sliding dovetail (owner, 2026-11-21), along the link. The tail is part of the body and flush with
# its side face: a channel is cut into the body on each side of it. The plate has two hooked
# ribs that slide in those channels.
DT_H, DT_ROOT = 3.0, 8.0  # tail height and width at its root; 45 deg flanks, so 14 mm at the body's face
DT_CH = 3.0  # width of each channel at the body's face
DT_FIT = 0.15  # air between the plate's ribs and the channels, on every face
INSERT_R, INSERT_L = 2.0, 8.0  # hole for an M3 heat-set insert in the body, under each plate screw
M4_R, M4_CSK_R = 2.2, 4.2  # countersunk (flat head) M4: through hole, head
M3_CSK_R = 3.2  # countersunk M3 head
M4_HEAD_R, M4_HEAD_SINK = 3.8, 4.2  # M4 cap head sunk flush
SCREW_R, SCREW_X, SCREW_END = 1.7, 14.0, 6.0  # x = 14: outside the dovetail's channels (was 11)
REAR_RELIEF = P.RS10P_STATOR_Y + P.RS10P_BODY_L + P.RS10P_STATOR_Y  # 1.5: pocket in the pivot plate; the motor's rear cap seats on its floor (was 2.5, 1 mm of air)

# --- Hollow body
WALL_T = 4.0  # floor, lid top, end walls, side walls away from the plates
PLATE_WALL = 10.0  # side wall behind a plate seat (room for the inserts)
LID_MARGIN = 1.0  # lid edge to the start of the rounded edge
LID_LIP = 2.0  # ledge the lid panel rests on, all round
LID_END = 6.0  # lid stops this far from each end of the body
SLOT_W, SLOT_L, SLOT_FROM_END = 14.0, 24.0, 16.0  # cable slots: start at the end wall (4..28 mm from the end)
UA_WAIST_W = 46.0  # upper arm body width in the middle (ends stay UA_BODY_W)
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
LID_SCREW_INSET = 5.0

# --- Upper arm, Y stations
UA_SEAT = -P.RS10P_STATOR_Y  # 28.8, plate seat on the body = J3 stator face
PIVOT_IN = UA_SEAT + PLATE_T + P.RUN_CLEAR  # 36.3, inner face of whatever straddles the upper arm (fork walls, elbow plates)

# --- Off-side pivot at J2 and J3 (owner, 2026-11-21: same as the J5 coupling). A 608 bearing
# (8 x 22 x 7) sits in the straddling part, pressed in from inside against a lip. The upper
# arm's off-side plate has a short boss up to the bearing's inner ring; a sleeve goes in from
# outside and one M3 screw with a washer clamps it.
B608_BORE_R = 11.1  # pocket for the 22 mm outer ring
B608_LIP_R = 9.0  # opening left by the 0.9 mm lip
B608_W = 7.1
PIVOT_BOSS_R = 6.0  # 12 mm boss against the inner ring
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


def _dt_pair(s, seat, za, zb, fit=0.0):
    """Sliding dovetail on side s (+1/-1) of a body face at |y| = seat, along Z from za to zb.
    fit = 0: the two channels to cut from the body, one each side of the tail.
    fit > 0: the plate's two hooked ribs that slide in them, every face fit clear of the channel."""
    q = fit * math.sqrt(2)
    x_low, x_top, x_out = DT_ROOT / 2 + fit + q, DT_ROOT / 2 + DT_H + q, DT_ROOT / 2 + DT_H + DT_CH - fit
    y_low, y_top = seat - DT_H + fit, seat + 0.5  # 0.5 past the face: into the plate, or clear of the body
    right = [(x_low, y_low), (x_out, y_low), (x_out, y_top), (x_top, y_top), (x_top, seat)]
    left = [(-x, y) for x, y in reversed(right)]
    pair = extrude(Polygon(*right, align=None), zb - za) + extrude(Polygon(*left, align=None), zb - za)
    pair = Pos(0, 0, za) * pair
    return pair if s > 0 else Rot(0, 0, 180) * pair  # the section is symmetric about x = 0


def _csk_y(shank_r, head_r, y_face, s, x, z):
    """Cutter for a countersunk screw along Y: through hole 12 mm deep and a 90 deg cone, head flush with a face at y_face that points to s (+1/-1)."""
    h = head_r - shank_r
    cone = Pos(x, y_face - s * h / 2, z) * Rot(90, 0, 0) * (Cone(head_r, shank_r, h) if s > 0 else Cone(shank_r, head_r, h))
    return cone + _cyl_y(shank_r, y_face - s * 12, y_face + s, x, z) + _cyl_y(head_r, y_face, y_face + s, x, z)


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def _cyl_z(radius, za, zb):
    return Pos(0, 0, (za + zb) / 2) * Cylinder(radius, zb - za)


def _cyl_x(radius, xa, xb, y, z):
    lo, hi = sorted((xa, xb))
    return Pos((lo + hi) / 2, y, z) * Rot(0, 90, 0) * Cylinder(radius, hi - lo)


PLATE_CORNER_R = 6.0  # every square corner of a plate's outline is rounded to this


def _round_corners(part, corners, r=PLATE_CORNER_R):
    """Round outline corners seen from the side. corners: (x, z, sx, sz), with (sx, sz) the
    signs pointing out of the part at that corner."""
    for x, z, sx, sz in corners:
        block = Pos(x - sx * r / 2, 0, z - sz * r / 2) * Box(r, 200, r)
        part = part - (block - _cyl_y(r, -101, 101, x - sx * r, z - sz * r))
    return part


def _plate_sketch(a, ov):
    """Round lobe at the joint axis (origin), tangent taper, tongue from z = a to a + ov."""
    d = math.hypot(HW, a)
    ang = math.atan2(a, HW) - math.acos(R_LOBE / d)
    tx, tz = R_LOBE * math.cos(ang), R_LOBE * math.sin(ang)
    taper = Polygon((tx, tz), (HW, a), (-HW, a), (-tx, tz), align=None)
    return Circle(R_LOBE) + taper + Pos(0, a + ov / 2) * Rectangle(2 * HW, ov)


def _side_plate(s, a, ov, seat, inner):
    """Plate on side s (+1/-1). Sits on the body at |y| = seat; flat part starts at |y| = inner."""
    y_in, y_out = s * inner, s * (inner + PLATE_T)
    plate = _prism(_plate_sketch(a, ov), y_in, y_out)
    tongue = Pos(0, a + ov / 2) * Rectangle(2 * HW, ov)
    if inner > seat + 1e-6:  # stepped plate: pad between the body and the flat part
        plate = plate + _prism(tongue, s * seat, y_in)
    plate = plate + _dt_pair(s, seat, a, a + ov - DT_FIT, DT_FIT)  # hooked ribs, stopping just short of the channels' blind end
    for x in (-SCREW_X, SCREW_X):
        for z in (a + SCREW_END, a + ov - SCREW_END):
            plate = plate - _cyl_y(SCREW_R, s * seat, s * (inner + PLATE_T + 1), x, z)
    return _round_corners(plate, [(-HW, a + ov, -1, 1), (HW, a + ov, 1, 1)])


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


def _body(half_w, waist_half, z0, z1, zones, wide=(), end_open=(True, True)):
    """Hollow bevelled box z0..z1 with a lid inset in its +X face. Returns (body, lid).

    zones: plate seats, each (a, b) at the full width, or (a, b, half_width) for a seat on a
    different width, or (a, b, half_width, (z, z)) to also move its two rows of plate screws. wide: full-width stretches with no seat. Everything else is
    the waist: a TAPER long S-curve from each wider neighbour, straight between. The lid
    follows the outline. The plates lie on the body's own side faces (no recess); each seat has
    the dovetail's two channels, open at the body's end, and four insert holes, on both sides.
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

    def half_w_at(z):
        """Half width of the outline at z."""
        for i in range(len(layout)):
            for za, zb, wa, wb in pieces(i):
                if za <= z <= zb and zb > za:
                    return wa + (wb - wa) * (1 - math.cos(math.pi * (z - za) / (zb - za))) / 2

    def rect_wire(z, x_lo, x_hi, y_half):
        pts = [(x_lo, -y_half), (x_hi, -y_half), (x_hi, y_half), (x_lo, y_half)]
        return (Pos(0, 0, z) * Polygon(*pts, align=None)).faces()[0].outer_wire()

    outer = None
    for i in range(len(layout)):
        for za, zb, wa, wb in pieces(i):
            if wa == wb:
                outer = add(outer, _round_solid(za, zb, HALF_T, wa, BEVEL))
            else:
                outer = add(outer, Solid.make_loft([_round_wire(z, HALF_T, w, BEVEL) for z, w in _blend(za, zb, wa, wb)]))
    for a, b, kind, hw, st in layout:  # dovetail channels and insert holes on both sides of each seat
        if kind != "zone":
            continue
        za, zb = (a - 1 if a == z0 else a), (b + 1 if b == z1 else b)  # open at the body's end, blind at the other
        for s in (-1, 1):
            outer = outer - _dt_pair(s, st, za, zb)
            for x in (-SCREW_X, SCREW_X):
                for z in screw_z[a]:
                    outer = outer - _cyl_y(INSERT_R, s * (st - INSERT_L), s * (st + 1), x, z)

    # Cavity: 4 mm walls, except thick side walls behind the plates.
    in_t, hw_waist = HALF_T - WALL_T, waist_half - WALL_T
    c_of = lambda hw_c, outer_half: BEVEL - 2 * WALL_T + WALL_T * math.sqrt(2) + (hw_c - (outer_half - WALL_T))
    start, end = z0 + WALL_T, z1 - WALL_T
    cavity = None
    for a, b, kind, hw, st in layout:
        hw_c = st - PLATE_WALL if kind == "zone" else hw - WALL_T
        cavity = add(cavity, _oct_solid(max(a, start), min(b, end), in_t, hw_c, c_of(hw_c, hw)))
    body = outer - cavity
    for z, is_open in ((z0, end_open[0]), (z1, end_open[1])):  # cable openings through the end walls
        if is_open:
            body = body - Pos(0, 0, z - WALL_T - 1) * extrude(RectangleRounded(CABLE_H, CABLE_W, CABLE_CORNER_R), 2 * WALL_T + 2)

    # Lid: flat panel inside the bevels of the +X face, same outline as the body, on a ledge.
    lz0, lz1 = z0 + LID_END, z1 - LID_END
    half_wall = WALL_T / 2
    x_mid = HALF_T - half_wall  # panel above, plug below

    def lid_shape(x_centre, x_size, inset):
        shape = None
        margin = BEVEL + LID_MARGIN + inset
        for i in range(len(layout)):
            for za, zb, wa, wb in pieces(i):
                za, zb = max(za, lz0), min(zb, lz1)
                za += inset if za == lz0 else 0
                zb -= inset if zb == lz1 else 0
                if wa == wb:
                    shape = add(shape, Pos(x_centre, 0, (za + zb) / 2) * Box(x_size, 2 * (wa - margin), zb - za))
                else:
                    x_lo, x_hi = x_centre - x_size / 2, x_centre + x_size / 2
                    shape = add(
                        shape,
                        Solid.make_loft([rect_wire(z, x_lo, x_hi, w - margin) for z, w in _blend(za, zb, wa, wb)]),
                    )
        return shape

    body = body - lid_shape(x_mid + half_wall, 2 * half_wall + 2, 0)
    body = body - lid_shape(in_t + half_wall - 0.5, half_wall + 1, LID_LIP)
    lid = lid_shape(x_mid + half_wall / 2, half_wall, 0) + lid_shape(in_t + half_wall / 2, half_wall, LID_LIP)

    # Ribs across the floor and side walls of the waist (open toward the lid). The cavity keeps
    # the waist's width over the whole waist stretch, so the ribs are all alike.
    for a, b, kind, hw, st in layout:
        if kind != "waist":
            continue
        za, zb = a, b
        n = max(1, int((zb - za) // RIB_PITCH))
        for j in range(n):
            z = za + (j + 1) * (zb - za) / (n + 1)
            slab = _oct_solid(z - RIB_T / 2, z + RIB_T / 2, in_t, hw_waist, c_of(hw_waist, waist_half))
            x_lo = -in_t + RIB_H
            rib = slab - Pos((x_lo + 60) / 2, 0, z) * Box(60 - x_lo, 2 * (hw_waist - RIB_H), RIB_T + 1)
            body = body + rib
    # Lengthwise spines on the floor, end wall to end wall.
    for s in (-1, 1):
        body = body + Pos(-in_t + RIB_H / 2, s * SPINE_Y, (start + end) / 2) * Box(RIB_H, RIB_T, end - start)

    def lid_screw(y, z, wall_y):
        nonlocal body, lid
        for s in (-1, 1):
            column = Pos(0, s * (y - 4 + wall_y) / 2, z) * Box(2 * in_t, wall_y - y + 4, 8)
            body = body + (column & cavity)
            body = body - _cyl_x(2.0, in_t - 8, in_t, s * y, z)
            lid = lid - _cyl_x(SCREW_R, in_t - 1, HALF_T + 1, s * y, z)

    # Lid screws: one pair at each end, one pair at the middle of each waist.
    for z, hw in ((lz0 + 6, layout[0][3]), (lz1 - 6, layout[-1][3])):
        lid_screw(hw - BEVEL - LID_SCREW_INSET, z, hw - WALL_T)
    for a, b, kind, hw, st in layout:
        if kind == "waist":
            lid_screw(half_w_at((a + b) / 2) - BEVEL - LID_MARGIN - 4.0, (a + b) / 2, hw_waist)

    # Cable slots near each end, in the lid and in the floor opposite it.
    for z in (z0 + SLOT_FROM_END, z1 - SLOT_FROM_END):
        lid = lid - _slot_x(HALF_T - WALL_T / 2, WALL_T + 2, z, SLOT_W, SLOT_L, SLOT_CORNER_R)
        body = body - _slot_x(-HALF_T + WALL_T / 2, WALL_T + 2, z, SLOT_W, SLOT_L, SLOT_CORNER_R)
    return body, lid


def _far_end(length):
    """Places an end-local part (tongue toward +Z) at the far joint, tongue toward -Z."""
    return Pos(0, 0, length) * Rot(0, 180, 0)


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
    body, lid = _body(UA_SEAT, UA_WAIST_W / 2, z0, z1, [(z0, z0 + UA_OVERLAP), (z1 - UA_OVERLAP, z1)])

    motor = _side_plate(-1, MOTOR_GAP, UA_OVERLAP, UA_SEAT, UA_SEAT)
    motor = motor - _cyl_y(20.0, -UA_SEAT + 1, -UA_SEAT - PLATE_T - 1)  # rotor (and the loose disc on it) passes through
    for x, z in _ring(6, 25.5, 30):  # RS10P stator: 6 x M4 on a 51 mm circle, countersunk flush (1.5 mm to the part that straddles)
        motor = motor - _csk_y(M4_R, M4_CSK_R, -UA_SEAT - PLATE_T, -1, x, z)
    pivot = _side_plate(1, MOTOR_GAP, UA_OVERLAP, UA_SEAT, UA_SEAT)
    pivot = pivot - _cyl_y(P.RS10P_R + 0.5, UA_SEAT - 1, UA_SEAT + REAR_RELIEF)  # room for the motor's rear cap
    pivot = pivot + _cyl_y(PIVOT_BOSS_R, UA_SEAT + PLATE_T - 0.5, PIVOT_IN)  # boss up to the 608's inner ring
    pivot = pivot - _cyl_y(PIVOT_INSERT_R, UA_SEAT + REAR_RELIEF - 1, PIVOT_IN + 1)  # insert for the clamp screw
    for x, z in _ring(4, 19.0, 45):  # RS10P rear cap: 4 x M3 on a 38 mm circle, countersunk flush
        pivot = pivot - _csk_y(SCREW_R, M3_CSK_R, UA_SEAT + PLATE_T, 1, x, z)
    sleeve = pivot_sleeve()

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


# --- Forearm (fixed to the J3 output). Frame: forearm axis = Z, J3 axis at x = +ELBOW_OFFSET.
ELBOW_IN = PIVOT_IN  # 36.3, inner face of the elbow plates
ELBOW_OV = 45.0
J4_JOINT_T = 6.0  # end plate between the body and the J4 motor's rear cap
J4_JOINT_OV = 36.0  # how far its two legs run along the body
J4_JOINT_X = HW  # 17, half width of the two panels: the flat part of the body's side face
J4_JOINT_BLEND = 7.0  # length under the disc over which each panel changes from the disc's cylinder to flat
ELBOW_LOBE_DRIVE = 18.5  # elbow drive plate: round end just covers the six M4 heads on the J3 rotor (owner, 2026-11-21: was 21)
ELBOW_LOBE_BEARING = 17.0  # elbow bearing plate: round end just bigger than the 608 bearing (22 mm)
ELBOW_BEARING_T = 8.0  # thickness round the 608 (7 mm bearing + lip); the rest of the plate stays PLATE_T
J4_JOINT_FILLET = 4.0  # (historic) the upper panel screws sit this much further from the disc
PAD_CHAMFER = 4.0  # the pad meets the plate through a 45 deg slope this tall
FOOT_R = 10.0  # corner radius of the plate's foot over the pad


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


def _xz_wire(y, x0, x1, z0, z1):
    face = Pos(0, y, 0) * Rot(90, 0, 0) * Polygon((x0, z0), (x1, z0), (x1, z1), (x0, z1), align=None)
    return face.faces()[0].outer_wire()


def _elbow_plate(s, lobe_r):
    """Dog-leg plate on side s: round lobe on the J3 axis tapering straight down to a
    rounded foot over the forearm body's side face (teardrop outline)."""
    e, ov, g = P.ELBOW_OFFSET, ELBOW_OV, PAD_CHAMFER
    z1 = ov - 1.5  # pad stops 1.5 mm short so its slope stays inside the body's recess
    arc = lambda cx, cz, r: [
        (cx + r * math.cos(math.radians(a)), cz + r * math.sin(math.radians(a))) for a in range(0, 360, 5)
    ]
    fx, fz0, fz1 = HW + g - FOOT_R, -g + FOOT_R, z1 + g - FOOT_R  # centres of the foot's corners
    foot = arc(-fx, fz0, FOOT_R) + arc(fx, fz0, FOOT_R) + arc(fx, fz1, FOOT_R) + arc(-fx, fz1, FOOT_R)
    sketch = Polygon(*_hull(arc(e, 0, lobe_r) + foot), align=None) + Pos(e, 0) * Circle(lobe_r)
    plate = _prism(sketch, s * ELBOW_IN, s * (ELBOW_IN + PLATE_T))
    y_mid = ELBOW_IN - g
    pad = Pos(0, s * (UA_SEAT + y_mid) / 2, z1 / 2) * Box(2 * HW, y_mid - UA_SEAT, z1)
    slope = Solid.make_loft(
        [_xz_wire(s * y_mid, -HW, HW, 0, z1), _xz_wire(s * ELBOW_IN, -HW - g, HW + g, -g, z1 + g)]
    )
    plate = plate + pad + (slope & _prism(sketch, s * y_mid, s * ELBOW_IN))
    plate = plate + _dt_pair(s, UA_SEAT, 0, z1, DT_FIT)  # hooked ribs under the whole pad
    for x in (-SCREW_X, SCREW_X):
        for z in (SCREW_END, ov - SCREW_END):
            plate = plate - _cyl_y(SCREW_R, s * UA_SEAT, s * (ELBOW_IN + PLATE_T + 1), x, z)
    return plate


def _j4_joint(z_end, seat):
    """Forearm body to J4: a 57 mm disc on the J4 motor's rear cap and two flat panels on the
    body's side faces. Right under the disc each panel is the slice of the disc's own cylinder
    outside the seat; over J4_JOINT_BLEND a cone opens that slice out to the full flat panel."""
    t, ov, w, r, R = J4_JOINT_T, J4_JOINT_OV, J4_JOINT_X, J4_JOINT_FILLET, P.RS00_R
    z_blend, z_low = z_end - J4_JOINT_BLEND, z_end - ov
    flat_sec = Pos(0, (seat + R) / 2) * Rectangle(2 * w, R - seat)
    # Flat panel all the way; over the last J4_JOINT_BLEND a cone trims its outer corners down to the disc's circle.
    leg = Pos(0, 0, z_low) * extrude(flat_sec, z_end - z_low)
    cone = Pos(0, 0, (z_blend + z_end) / 2) * Cone(math.hypot(w, R), R, J4_JOINT_BLEND)
    leg = leg - (Pos(0, 0, (z_blend + z_end) / 2) * Box(100, 100, J4_JOINT_BLEND) - cone)
    leg = _round_corners(leg, [(-w, z_low, -1, -1), (w, z_low, 1, -1)])
    joint = _cyl_z(R, z_end, z_end + t) + leg + Rot(0, 0, 180) * leg
    for s in (-1, 1):
        # Inside corner is square: the body ends in a flat face against the disc (owner).
        joint = joint + _dt_pair(s, seat, z_low + DT_FIT, z_end, DT_FIT)  # hooked ribs, stopping just short of the channels' blind end
        for x in (-SCREW_X, SCREW_X):
            for z in (z_end - ov + SCREW_END, z_end - SCREW_END - r):
                joint = joint - _cyl_y(SCREW_R, s * (seat - 1), s * (R + 1), x, z)
    for k in range(4):  # RS00 rear cap: 4 x M3 on a 38 mm circle; heads sit flush on the body side
        ang = math.radians(45 + 90 * k)
        x, y = 19.0 * math.cos(ang), 19.0 * math.sin(ang)
        joint = joint - Pos(x, y, z_end + t / 2) * Cylinder(SCREW_R, t + 2)
        joint = joint - Pos(x, y, z_end + 1.6) * Cylinder(3.0, 3.2)
    return joint


def forearm_parts(explode: float = 0.0) -> list:
    """Forearm, fixed to the J3 output. Z = forearm axis, J3 axis at x = +ELBOW_OFFSET, z = 0.
    Returns [(label, solid, colour)]."""
    e = P.ELBOW_OFFSET
    z_end = P.J4_STATOR_Z - P.RS00_BODY_L - J4_JOINT_T  # body end; the joint plate fills the rest
    # At the J4 end the body stays at its waist width; the joint piece sits on that.
    j4_half = UA_WAIST_W / 2
    j4_screws = (z_end - J4_JOINT_OV + SCREW_END, z_end - SCREW_END - J4_JOINT_FILLET)
    body, lid = _body(
        UA_SEAT,
        UA_WAIST_W / 2,
        0.0,
        z_end,
        [(0.0, ELBOW_OV), (z_end - J4_JOINT_OV, z_end, j4_half, j4_screws)],
        end_open=(True, False),  # the joint plate covers the J4 end
    )
    joint = _j4_joint(z_end, j4_half)
    drive = _elbow_plate(-1, ELBOW_LOBE_DRIVE)
    rotor_y = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    drive = drive + _cyl_y(17.0, -ELBOW_IN, rotor_y, e, 0.0)  # hub reaching the J3 rotor
    y_out = -ELBOW_IN - PLATE_T
    for x, z in _ring(6, 13.5, 30):  # J3 rotor: 6 x M4 on a 27 mm circle through plate and hub, cap heads sunk flush outside
        drive = drive - _cyl_y(M4_R, y_out - 1, rotor_y + 1, e + x, z)
        drive = drive - _cyl_y(M4_HEAD_R, y_out + M4_HEAD_SINK, y_out - 1, e + x, z)
    bearing = _elbow_plate(1, ELBOW_LOBE_BEARING)
    bearing = bearing + _cyl_y(ELBOW_LOBE_BEARING - 3.0, ELBOW_IN + PLATE_T - 0.5, ELBOW_IN + ELBOW_BEARING_T, e, 0.0)
    bearing = b608_seat(bearing, e, 0.0, ELBOW_IN + ELBOW_BEARING_T)  # 608 seat, as at J5

    off = Pos(0, 0, -explode)  # exploded: the elbow plates slide off their dovetails along the link
    return [
        ("forearm_body", body, "LightSteelBlue"),
        ("forearm_lid", Pos(explode, 0, 0) * lid, "SteelBlue"),
        ("forearm_plate_j3_drive", off * drive, "DarkOrange"),
        ("forearm_plate_j3_bearing", off * bearing, "Goldenrod"),
        ("forearm_j4_joint", Pos(0, 0, explode) * joint, "DarkOrange"),
    ]
