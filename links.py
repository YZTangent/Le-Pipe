"""Step 2: link bodies with bolt-on side plates (shape draft).

Each link = one plain bevelled box (the body) + printed side plates that carry the
actuators and bearings. Plates lie on the two side faces of the body, sit in a shallow
recess and have a key, so the screws only clamp.

Link frame: long direction +Z, joint (pitch) axis along Y, thickness along X.
Each body is a hollow box, ribbed inside. Its +X face (the one tucked between the two
links when the arm is folded) has a flat lid set inside the bevels, screwed into inserts.
Cable openings: both end walls, plus two slots in the lid and two in the opposite face.
Not modelled yet: plate screws/inserts in the body, motor bolt circles.
"""

import math

from build123d import Box, Circle, Cone, Cylinder, Polygon, Pos, Rectangle, Rot, Solid, extrude, loft

import params as P

# --- Section
BODY_T = 46.0  # body thickness (X), both links; leaves room for the J4 bearing when folded
UA_BODY_W = 60.0  # upper arm body width (Y)
FA_BODY_W = 55.0  # forearm body width (Y)
BEVEL = 6.0
HALF_T = BODY_T / 2.0
HW = HALF_T - BEVEL  # 17, half width of the flat side face the plates sit on

# --- Plates
PLATE_T = 6.0
R_LOBE = P.RS10P_R + P.WALL  # 32.5, round end of every plate (sets the fold clearance)
MOTOR_GAP = P.RS10P_R + P.RUN_CLEAR  # 30, body end stays this far from a housed motor axis
UA_OVERLAP = 45.0
FA_OVERLAP = 40.0
KEY_W, KEY_D, KEY_END = 16.0, 3.0, 12.0
SCREW_R, SCREW_X, SCREW_END = 1.7, 11.0, 6.0
REAR_RELIEF = 2.5  # pocket in the off-side plate for a motor's rear cap

# --- Hollow body
WALL_T = 4.0  # floor, lid top, end walls, side walls away from the plates
PLATE_WALL = 10.0  # side wall behind a plate seat (room for the key pocket and inserts)
LID_MARGIN = 1.0  # lid edge to the start of the bevel
LID_LIP = 2.0  # ledge the lid panel rests on, all round
LID_END = 6.0  # lid stops this far from each end of the body
SLOT_W, SLOT_L, SLOT_FROM_END = 14.0, 24.0, 16.0  # cable slots: start at the end wall (4..28 mm from the end)
UA_WAIST_W = 46.0  # upper arm body width in the middle (ends stay UA_BODY_W)
FA_WAIST_W = 41.0  # forearm body width in the middle (ends stay FA_BODY_W)
TAPER = 8.0  # length of each transition between end width and waist
FA_BASE_L = 20.0  # full-width length at the J4 end of the forearm
SPINE_Y = 13.0  # lengthwise ribs on the floor
RIB_T, RIB_H, RIB_PITCH = 2.0, 4.0, 28.0
CABLE_W, CABLE_H = 30.0, 26.0  # opening in each end wall (Y x X)
LID_SCREW_INSET = 5.0

# --- Upper arm, Y stations
UA_SEAT = -P.RS10P_STATOR_Y  # 28.8, plate seat on the body = J3 stator face
TURRET_SWING_R = P.RS10P_R + P.WALL + P.RUN_CLEAR  # 34, body starts here at the shoulder
UA_J2_DRIVE_IN = UA_SEAT + P.RS_HUB_WEB + P.RUN_CLEAR  # 36.3, outside the turret's stator wall
UA_J2_BEARING_IN = UA_SEAT + P.RS10P_ROTOR_H + 1.0 + P.WALL + P.RUN_CLEAR  # 36.8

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
    key = Pos(0, a + ov / 2) * Rectangle(KEY_W, ov - 2 * KEY_END)
    plate = plate + _prism(key, s * (seat - KEY_D), s * seat)
    for x in (-SCREW_X, SCREW_X):
        for z in (a + SCREW_END, a + ov - SCREW_END):
            plate = plate - _cyl_y(SCREW_R, s * seat, s * (inner + PLATE_T + 1), x, z)
    return _round_corners(plate, [(-HW, a + ov, -1, 1), (HW, a + ov, 1, 1)])


def _body(half_w, waist_half, z0, z1, seat, zones, wide=(), end_open=(True, True)):
    """Hollow bevelled box z0..z1 with a lid inset in its +X face. Returns (body, lid).

    zones: plate seats, each (a, b) at the full width, or (a, b, half_width, seat) for a
    seat on a different width. wide: full-width stretches with no seat. Everything else is
    the waist, with a taper wherever it meets a wider stretch. The lid follows the outline.
    """
    add = lambda acc, s: s if acc is None else acc + s
    marks = [(zn[0], zn[1], "zone") + ((zn[2], zn[3]) if len(zn) > 2 else (half_w, seat)) for zn in zones]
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

    def rect_wire(z, x_lo, x_hi, y_half):
        pts = [(x_lo, -y_half), (x_hi, -y_half), (x_hi, y_half), (x_lo, y_half)]
        return (Pos(0, 0, z) * Polygon(*pts, align=None)).faces()[0].outer_wire()

    outer = None
    for i in range(len(layout)):
        for za, zb, wa, wb in pieces(i):
            if wa == wb:
                outer = add(outer, _oct_solid(za, zb, HALF_T, wa, BEVEL))
            else:
                outer = add(outer, Solid.make_loft([_oct_wire(za, HALF_T, wa, BEVEL), _oct_wire(zb, HALF_T, wb, BEVEL)]))
    for a, b, kind, hw, st in layout:  # plate recess + key pocket on both sides of each seat
        if kind != "zone":
            continue
        mid, length = (a + b) / 2, b - a
        for s in (-1, 1):
            depth = hw + 1 - st
            outer = outer - Pos(0, s * (st + depth / 2), mid) * Box(BODY_T + 2, depth, length)
            outer = outer - Pos(0, s * (st - KEY_D / 2), mid) * Box(KEY_W, KEY_D, length - 2 * KEY_END)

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
            body = body - Pos(0, 0, z) * Box(CABLE_H, CABLE_W, 2 * WALL_T + 2)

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
                        Solid.make_loft([rect_wire(za, x_lo, x_hi, wa - margin), rect_wire(zb, x_lo, x_hi, wb - margin)]),
                    )
        return shape

    body = body - lid_shape(x_mid + half_wall, 2 * half_wall + 2, 0)
    body = body - lid_shape(in_t + half_wall - 0.5, half_wall + 1, LID_LIP)
    lid = lid_shape(x_mid + half_wall / 2, half_wall, 0) + lid_shape(in_t + half_wall / 2, half_wall, LID_LIP)

    # Ribs across the floor and side walls of the waist (open toward the lid).
    for i, (a, b, kind, hw, st) in enumerate(layout):
        if kind != "waist":
            continue
        za, zb = [(p[0], p[1]) for p in pieces(i) if p[2] == p[3]][0]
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
            lid_screw(waist_half - BEVEL - LID_MARGIN - 4.0, (a + b) / 2, hw_waist)

    # Cable slots near each end, in the lid and in the floor opposite it.
    for z in (z0 + SLOT_FROM_END, z1 - SLOT_FROM_END):
        lid = lid - Pos(HALF_T - WALL_T / 2, 0, z) * Box(WALL_T + 2, SLOT_W, SLOT_L)
        body = body - Pos(-HALF_T + WALL_T / 2, 0, z) * Box(WALL_T + 2, SLOT_W, SLOT_L)
    return body, lid


def _far_end(length):
    """Places an end-local part (tongue toward +Z) at the far joint, tongue toward -Z."""
    return Pos(0, 0, length) * Rot(0, 180, 0)


def upper_arm_parts(explode: float = 0.0) -> list:
    """J2 axis at z = 0, J3 axis at z = UPPER_ARM_L. Returns [(label, solid, colour)]."""
    L = P.UPPER_ARM_L
    z0, z1 = TURRET_SWING_R, L - MOTOR_GAP
    body, lid = _body(
        UA_BODY_W / 2, UA_WAIST_W / 2, z0, z1, UA_SEAT, [(z0, z0 + UA_OVERLAP), (z1 - UA_OVERLAP, z1)]
    )

    # Shoulder end: stepped plates that straddle the turret.
    j2_drive = _side_plate(-1, z0, UA_OVERLAP, UA_SEAT, UA_J2_DRIVE_IN)
    rotor_y = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    j2_drive = j2_drive + _cyl_y(17.0, -UA_J2_DRIVE_IN, rotor_y)  # hub reaching the J2 rotor
    j2_bearing = _side_plate(1, z0, UA_OVERLAP, UA_SEAT, UA_J2_BEARING_IN)
    j2_bearing = j2_bearing - _cyl_y(21.12, UA_J2_BEARING_IN - 1, UA_J2_BEARING_IN + PLATE_T + 1)

    # Elbow end: flat plates with the J3 motor between them.
    j3_motor = _side_plate(-1, MOTOR_GAP, UA_OVERLAP, UA_SEAT, UA_SEAT)
    j3_motor = j3_motor - _cyl_y(20.0, -UA_SEAT + 1, -UA_SEAT - PLATE_T - 1)  # rotor passes through
    j3_bearing = _side_plate(1, MOTOR_GAP, UA_OVERLAP, UA_SEAT, UA_SEAT)
    j3_bearing = j3_bearing - _cyl_y(P.RS10P_R + 0.5, UA_SEAT - 1, UA_SEAT + REAR_RELIEF)
    j3_bearing = j3_bearing + _cyl_y(15.0, UA_SEAT + PLATE_T, UA_SEAT + PLATE_T + 7.0)  # bearing journal

    out = lambda s: Pos(0, s * explode, 0)
    return [
        ("upper_arm_body", body, "LightSteelBlue"),
        ("upper_arm_lid", Pos(explode, 0, 0) * lid, "SteelBlue"),
        ("upper_arm_plate_j2_drive", out(-1) * j2_drive, "DarkOrange"),
        ("upper_arm_plate_j2_bearing", out(1) * j2_bearing, "Goldenrod"),
        ("upper_arm_plate_j3_motor", out(-1) * _far_end(L) * j3_motor, "DarkOrange"),
        ("upper_arm_plate_j3_bearing", out(1) * _far_end(L) * j3_bearing, "Goldenrod"),
    ]


# --- Forearm (fixed to the J3 output). Frame: forearm axis = Z, J3 axis at x = +ELBOW_OFFSET.
ELBOW_IN = UA_SEAT + PLATE_T + P.RUN_CLEAR  # 36.3, inner face of the elbow plates
ELBOW_OV = 45.0
J4_JOINT_T = 6.0  # end plate between the body and the J4 motor's rear cap
J4_JOINT_OV = 36.0  # how far its two legs run along the body
J4_JOINT_X = 20.0  # half width; the whole piece is one U section extruded across this width
J4_JOINT_FILLET = 4.0  # inside corner chamfer of the U; the body end has the matching chamfer
J4_JOINT_OUTER = 6.0  # outside corner chamfer of the U
PAD_CHAMFER = 4.0  # the pad meets the plate through a 45 deg slope this tall
FOOT_R = 10.0  # corner radius of the plate's foot over the pad
J4_SIDE_CLEAR = 0.2  # air between the J4 motor's barrel and the legs beside it
J4_RING_HX = P.WRIST_BRACKET_HX  # half width of the ring across its flats: 60 mm, same as the wrist bracket
J4_FRONT_BLEND = 16.0  # length over which the front legs change from curved shell to flat plate
J4_HEAD_SINK = 3.2  # head recesses in the ring (M3 cap heads, 3 mm tall)
J4_LEG_SINK = 2.4  # head recesses in the front legs' flat part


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


def _elbow_plate(s):
    """Dog-leg plate on side s: round lobe on the J3 axis tapering straight down to a
    rounded foot over the forearm body's side face (teardrop outline)."""
    e, ov, g = P.ELBOW_OFFSET, ELBOW_OV, PAD_CHAMFER
    z1 = ov - 1.5  # pad stops 1.5 mm short so its slope stays inside the body's recess
    arc = lambda cx, cz, r: [
        (cx + r * math.cos(math.radians(a)), cz + r * math.sin(math.radians(a))) for a in range(0, 360, 5)
    ]
    fx, fz0, fz1 = HW + g - FOOT_R, -g + FOOT_R, z1 + g - FOOT_R  # centres of the foot's corners
    foot = arc(-fx, fz0, FOOT_R) + arc(fx, fz0, FOOT_R) + arc(fx, fz1, FOOT_R) + arc(-fx, fz1, FOOT_R)
    sketch = Polygon(*_hull(arc(e, 0, R_LOBE) + foot), align=None) + Pos(e, 0) * Circle(R_LOBE)
    plate = _prism(sketch, s * ELBOW_IN, s * (ELBOW_IN + PLATE_T))
    y_mid = ELBOW_IN - g
    pad = Pos(0, s * (UA_SEAT + y_mid) / 2, z1 / 2) * Box(2 * HW, y_mid - UA_SEAT, z1)
    slope = Solid.make_loft(
        [_xz_wire(s * y_mid, -HW, HW, 0, z1), _xz_wire(s * ELBOW_IN, -HW - g, HW + g, -g, z1 + g)]
    )
    plate = plate + pad + (slope & _prism(sketch, s * y_mid, s * ELBOW_IN))
    key = Pos(0, ov / 2) * Rectangle(KEY_W, ov - 2 * KEY_END)
    plate = plate + _prism(key, s * (UA_SEAT - KEY_D), s * UA_SEAT)
    for x in (-SCREW_X, SCREW_X):
        for z in (SCREW_END, ov - SCREW_END):
            plate = plate - _cyl_y(SCREW_R, s * UA_SEAT, s * (ELBOW_IN + PLATE_T + 1), x, z)
    return plate


def _j4_joint(z_end, seat):
    """Small U-shaped piece: flat plate bolted to the J4 motor's rear cap, two legs on the
    body's side faces. Constant U section across its width, so it prints on its side with
    every layer running continuously round the corners."""
    t, ov, hx, r = J4_JOINT_T, J4_JOINT_OV, J4_JOINT_X, J4_JOINT_FILLET
    y_out = seat + PLATE_T
    lt = y_out - seat
    joint = Pos(0, 0, z_end + t / 2) * Box(2 * hx, 2 * y_out, t)  # corners chamfered below
    for s in (-1, 1):
        joint = joint + Pos(0, s * (seat + lt / 2), z_end - ov / 2) * Box(2 * hx, lt, ov)
        # Inside corner: 45 deg fill that nests exactly against the body's chamfered end corner.
        corner = Pos(0, s * (seat - r / 2), z_end - r / 2) * Box(2 * hx, r, r)
        d = r * math.sqrt(2)
        joint = joint + (corner - Pos(0, s * (seat - r), z_end - r) * Rot(45, 0, 0) * Box(2 * hx + 2, d, d))
        # Outside corner: matching 45 deg chamfer, so the wall keeps its thickness round the bend.
        d = J4_JOINT_OUTER * math.sqrt(2)
        joint = joint - Pos(0, s * y_out, z_end + t) * Rot(45, 0, 0) * Box(2 * hx + 2, d, d)
        joint = joint + Pos(0, s * (seat - KEY_D / 2), z_end - ov / 2) * Box(KEY_W, KEY_D, ov - 2 * KEY_END)
        for x in (-SCREW_X, SCREW_X):
            for z in (z_end - ov + SCREW_END, z_end - SCREW_END - r):
                joint = joint - _cyl_y(SCREW_R, s * (seat - 1), s * (y_out + 1), x, z)
    for k in range(4):  # RS00 rear cap: 4 x M3 on a 38 mm circle; heads sit flush on the body side
        ang = math.radians(45 + 90 * k)
        x, y = 19.0 * math.cos(ang), 19.0 * math.sin(ang)
        joint = joint - Pos(x, y, z_end + t / 2) * Cylinder(SCREW_R, t + 2)
        joint = joint - Pos(x, y, z_end + 1.6) * Cylinder(3.0, 3.2)
    return _round_corners(
        joint, [(sx * hx, z, sx, sz) for sx in (-1, 1) for z, sz in ((z_end - ov, -1), (z_end + t, 1))]
    )


def _j4_front(z_end):
    """NOT USED since 2026-11-20 (owner dropped the wrap round J4); kept for reference.
    C-shaped piece over the J4 motor's output face: a round ring bolted to the stator front
    (6 x M3) and two legs down the motor's +/-Y sides. Ring and upper legs share one outer
    cylinder (radius J4_SEAT_R, the circle the wrist bracket's corners sweep) and hug the
    barrel. Over the last J4_FRONT_BLEND mm of the motor each leg lofts from that curved shell
    to a flat plate, which then lies on the rear joint's leg."""
    zf, zt = P.J4_STATOR_Z, P.J4_STATOR_Z + P.J4_FRONT_T
    z_rear = P.J4_STATOR_Z - P.RS00_BODY_L
    z_blend = z_rear + J4_FRONT_BLEND
    z_low = z_end - J4_JOINT_OV
    R, r_in, w = P.J4_SEAT_R, P.RS00_R + J4_SIDE_CLEAR, J4_JOINT_X
    arc_sec = (Circle(R) - Circle(r_in)) & (Pos(0, R) * Rectangle(2 * w, 2 * R))  # curved section, +Y side
    flat_sec = Pos(0, (r_in + R) / 2) * Rectangle(2 * w, R - r_in)  # flat section, tangent to the cylinder
    leg = Pos(0, 0, z_blend) * extrude(arc_sec, zf - z_blend)
    leg = leg + loft([Pos(0, 0, z_rear) * flat_sec.faces()[0], Pos(0, 0, z_blend) * arc_sec.faces()[0]])
    leg = leg + Pos(0, 0, z_low) * extrude(flat_sec, z_rear - z_low)
    leg = _round_corners(leg, [(-w, z_low, -1, -1), (w, z_low, 1, -1)])
    # Ring: round on the two leg sides, cut flat on the two open sides just outside the screw recesses.
    ring = _cyl_z(R, zf, zt) & (Pos(0, 0, (zf + zt) / 2) * Box(2 * J4_RING_HX, 4 * R, zt - zf))
    part = ring + leg + Rot(0, 0, 180) * leg
    part = part - _cyl_z(19.0, zf - 1, zt + 1)  # rotor and spacer pass through
    for k in range(6):  # J4 stator front: 6 x M3 on a 50 mm circle, heads sunk flush
        ang = math.radians(60 * k)
        x, y = 25 * math.cos(ang), 25 * math.sin(ang)
        part = part - _cyl_z(SCREW_R, zf - 1, zt + 1).moved(Pos(x, y, 0))
        part = part - _cyl_z(3.0, zt - J4_HEAD_SINK, zt + 1).moved(Pos(x, y, 0))
    for s in (-1, 1):  # same four body screws per side as the rear joint, through both
        for x in (-SCREW_X, SCREW_X):
            for z in (z_end - J4_JOINT_OV + SCREW_END, z_end - SCREW_END - J4_JOINT_FILLET):
                part = part - _cyl_y(SCREW_R, s * (r_in - 1), s * (R + 1), x, z)
                part = part - _cyl_y(3.0, s * (R - J4_LEG_SINK), s * (R + 1), x, z)
    return part


def forearm_parts(explode: float = 0.0) -> list:
    """Forearm, fixed to the J3 output. Z = forearm axis, J3 axis at x = +ELBOW_OFFSET, z = 0.
    Returns [(label, solid, colour)]."""
    e = P.ELBOW_OFFSET
    z_end = P.J4_STATOR_Z - P.RS00_BODY_L - J4_JOINT_T  # body end; the joint plate fills the rest
    # At the J4 end the body stays at its waist width; the joint piece sits on that.
    j4_half = UA_WAIST_W / 2
    j4_seat = j4_half - 1.2
    body, lid = _body(
        UA_BODY_W / 2,
        UA_WAIST_W / 2,
        0.0,
        z_end,
        UA_SEAT,
        [(0.0, ELBOW_OV), (z_end - J4_JOINT_OV, z_end, j4_half, j4_seat)],
        end_open=(True, False),  # the joint plate covers the J4 end
    )
    c = J4_JOINT_FILLET
    for s in (-1, 1):  # chamfer the body's end corners so the joint's inside fillet has room
        body = body - Pos(0, s * j4_seat, z_end) * Rot(45, 0, 0) * Box(BODY_T + 2, c * math.sqrt(2), c * math.sqrt(2))
    joint = _j4_joint(z_end, j4_seat)
    drive = _elbow_plate(-1)
    rotor_y = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    drive = drive + _cyl_y(17.0, -ELBOW_IN, rotor_y, e, 0.0)  # hub reaching the J3 rotor
    bearing = _elbow_plate(1)
    bearing = bearing - _cyl_y(21.12, ELBOW_IN - 1, ELBOW_IN + PLATE_T + 1, e, 0.0)  # 6806 seat

    out = lambda s: Pos(0, s * explode, 0)
    return [
        ("forearm_body", body, "LightSteelBlue"),
        ("forearm_lid", Pos(explode, 0, 0) * lid, "SteelBlue"),
        ("forearm_plate_j3_drive", out(-1) * drive, "DarkOrange"),
        ("forearm_plate_j3_bearing", out(1) * bearing, "Goldenrod"),
        ("forearm_j4_joint", Pos(0, 0, explode) * joint, "DarkOrange"),
    ]
