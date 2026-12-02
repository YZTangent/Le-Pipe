"""Fit check for the plates on the two link bodies. Writes dovetail_check.txt.

Sliding dovetail, each of the 8 joints: 4 upper arm plates, the 2 elbow plates on the cup round J4,
the turning forearm body's J4 end piece and the J5 bracket (one dovetail pin on the plate; the matching undercut
socket is cut into the body's face, nothing proud of the body):
- overlap with the body while the plate is drawn off along the link, every 5 mm: must be 0;
- overlap when seated: must be 0;
- overlap with the seated plate pushed 1 mm along +/-X and +/-Y: must be > 0 (the socket holds it).
Screws: a pin down the axis of every screw must pass through its hole in the plate and into the
hole it screws into (through the body's wall to its nut pocket, motor's tapped hole) without
touching either part; a nut-sized disc must sit in each pocket, or (links.PLATE_INSERTS) each insert bore must be
open with whole plastic round it.
"""
import math
import sys

from build123d import Pos, Rot

from parts import links, wrist
import params as P
import lib.robstride_rs10p as RS10P
from lib.robstride_rs10p import robstride_rs10p

out, fails = [], 0
TOL = 0.01  # mm3


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


def pins(radius, ya, yb, points):
    shape = None
    for x, z in points:
        pin = links._cyl_y(radius, ya, yb, x, z)
        shape = pin if shape is None else shape + pin
    return shape


L, E, SEAT, T = P.UPPER_ARM_L, P.ELBOW_OFFSET, links.UA_SEAT, links.PLATE_T
T_UA = links.UA_PLATE_T  # upper-arm side plates
ua = {label: solid for label, solid, _ in links.upper_arm_parts()}
fa = {label: solid for label, solid, _ in links.forearm_parts()}  # fixed half: elbow plates, cup round J4
fr = {label: solid for label, solid, _ in links.forearm_roll_parts()}  # turning half: body, its J4 end piece
fr_z0, fr_z1 = P.J4_HUB_Z + links.J4_JOINT_T, P.WRIST_BASE_Z
w4 = {label: Pos(0, 0, fr_z1) * solid for label, solid, _ in wrist.j5_bracket_parts()}  # J5 bracket, on the body's upper end
# Screws on the two 55 mm bodies sit further out than those on the J4 cup's 34 mm feet (owner, 2026-11-30).
rows = lambda z_a, z_b, sx=links.BODY_SCREW_X: [(x, z) for x in (-sx, sx) for z in (z_a, z_b)]  # noqa: E731
ua_rows_j2 = rows(links.MOTOR_GAP + links.SCREW_END, links.MOTOR_GAP + links.UA_OVERLAP - links.SCREW_END)
ua_rows_j3 = [(x, L - z) for x, z in ua_rows_j2]
elbow_rows = rows(links.SCREW_END, links.ELBOW_OV - links.SCREW_END, links.SCREW_X)
end_near, end_far = links.SCREW_END, links.J4_JOINT_OV - links.SCREW_END
end_rows_j4 = rows(fr_z0 + end_near, fr_z0 + end_far)
end_rows_wrist = rows(fr_z1 - end_far, fr_z1 - end_near)
# Inside face of the wall each screw goes through (its nut pocket is cut into that face).
UA_WALL_IN = links.UA_BODY_W / 2 - links.WALL_T  # upper-arm cavity wall
FA_WALL_IN = links.FA_BODY_W / 2 - links.WALL_T  # forearm cavity wall
BODY_IN = min(UA_WALL_IN, SEAT - links.PLATE_WALL)  # upper-arm wall behind a plate seat
WAIST_IN = min(FA_WALL_IN, links.FA_BODY_W / 2 - links.PLATE_WALL)  # forearm wall behind a seat
CUP_IN = math.sqrt((P.RS00_R + P.J4_CUP_FIT) ** 2 - links.SCREW_X**2)  # the cup's bore, at the screws
# (plate, its group, body, the body's group, direction along Z in which the plate comes off, seat length, sides it sits on, face it sits on, its screws, inside face of the wall behind it)
JOINTS = [
    ("upper_arm_plate_j2_motor", ua, "upper_arm_body", ua, -1, links.UA_OVERLAP, (-1,), SEAT, ua_rows_j2, BODY_IN),
    ("upper_arm_plate_j2_pivot", ua, "upper_arm_body", ua, -1, links.UA_OVERLAP, (1,), SEAT, ua_rows_j2, BODY_IN),
    ("upper_arm_plate_j3_motor", ua, "upper_arm_body", ua, 1, links.UA_OVERLAP, (-1,), SEAT, ua_rows_j3, BODY_IN),
    ("upper_arm_plate_j3_pivot", ua, "upper_arm_body", ua, 1, links.UA_OVERLAP, (1,), SEAT, ua_rows_j3, BODY_IN),
    ("forearm_roll_end_j4", fr, "forearm_body", fr, -1, links.J4_JOINT_OV, (-1, 1), links.FA_BODY_W / 2, end_rows_j4, WAIST_IN),
    ("wrist_j5_bracket", w4, "forearm_body", fr, 1, links.J4_JOINT_OV, (-1, 1), links.FA_BODY_W / 2, end_rows_wrist, WAIST_IN),
]

if not links.ELBOW_HOUSING:  # the one-piece elbow housing has no dovetails: these two joints are gone
    JOINTS += [
        ("forearm_plate_j3_drive", fa, "forearm_j4_mount", fa, -1, links.ELBOW_OV, (-1,), links.CUP_SEAT, elbow_rows, CUP_IN),
        ("forearm_plate_j3_bearing", fa, "forearm_j4_mount", fa, -1, links.ELBOW_OV, (1,), links.CUP_SEAT, elbow_rows, CUP_IN),
    ]

for where, dt_h, dt_root, screw_x in (
    ("the two bodies", links.BODY_DT_H, links.BODY_DT_ROOT, links.BODY_SCREW_X),
    ("J4 cup", links.DT_H, links.DT_ROOT, links.SCREW_X),
):
    tip = dt_root + 2 * dt_h
    socket_half = tip / 2 + links.DT_FIT * (1 + 2**0.5)
    inserts = links.PLATE_INSERTS and where == "the two bodies"
    hole_r = links.PLATE_INSERT_R if inserts else links.SCREW_R
    wall = screw_x - hole_r - socket_half
    out.append(
        f"{where}: pin (plate): {dt_h:.1f} mm tall, {dt_root:.1f} mm wide where it leaves the plate, {tip:.1f} mm at its tip, 45 deg flanks; "
        f"socket: {links.DT_FIT:.2f} mm clear on every face, {2 * socket_half:.2f} mm at its widest, {dt_h + links.DT_FIT:.2f} mm deep; screws at x = +/-{screw_x:.1f}"
    )
    expect(wall >= 1.5, f"{where}: body left between the socket and each {'insert bore' if inserts else 'screw hole'} beside it: {wall:.2f} mm (at least 1.5)")
if links.PLATE_INSERTS:
    r, depth, lead = links.PLATE_INSERT_R, links.PLATE_INSERT_DEPTH, links.PLATE_INSERT_LEAD
    to_face = links.UA_BODY_T / 2 - links.BODY_SCREW_X - r
    expect(to_face >= 3.0, f"the two bodies: heat-set inserts, bore {2 * r:.2f} x {depth:.1f} mm with a {lead:.1f} mm lead-in, in the seat face; body left between a bore and the floor / lid face: {to_face:.2f} mm (at least 3.0), {to_face - lead:.2f} at the lead-in")
    behind = links.PLATE_WALL - depth
    expect(behind >= 2.0, f"the two bodies: seat wall left behind an insert bore: {behind:.2f} mm (at least 2.0), with a {2 * links.SCREW_R:.1f} mm hole through it")
    web = links.UA_BODY_T / 2 - links.WALL_T - links.BODY_SCREW_X - links.SCREW_R
    expect(web >= 0.8 - 1e-9, f"the two bodies: body left between that hole and the recess for the lid's plug: {web:.2f} mm (at least 0.8: two 0.4 mm lines)")
else:
    nut_to_socket = links.PLATE_WALL - links.NUT_H - (links.BODY_DT_H + links.DT_FIT)
    expect(nut_to_socket >= 2.0, f"the two bodies: nut pocket floor to socket floor, measured through the wall (they are side by side, not in line), {nut_to_socket:.2f} mm (at least 2.0)")
head_edge = links.UA_HW - links.BODY_SCREW_X - links.PLATE_HEAD_R
expect(head_edge >= 1.5, f"the two bodies: plate left between a screw head's counterbore and the edge of the {2 * links.UA_HW:.0f} mm tongue or leg: {head_edge:.2f} mm (at least 1.5)")

for plate_name, group, body_name, body_group, sign, length, sides, seat, screw_xz, y_in in JOINTS:
    plate, body = group[plate_name], body_group[body_name]
    expect(plate.is_valid and len(plate.solids()) == 1, f"{plate_name}: valid={plate.is_valid} solids={len(plate.solids())}")
    seated = ov(plate, body)
    expect(seated < TOL, f"{plate_name}: seated, overlap {seated:.3f} mm3")
    steps = [5.0 * k for k in range(1, int(length // 5) + 3)]
    path = [ov(Pos(0, 0, sign * d) * plate, body) for d in steps]
    expect(max(path) < TOL, f"{plate_name}: drawn off along {'+' if sign > 0 else '-'}Z by {steps[0]:.0f} .. {steps[-1]:.0f} mm, largest overlap {max(path):.3f} mm3")
    for axis, move in (("+X", (1, 0, 0)), ("-X", (-1, 0, 0)), ("+Y", (0, 1, 0)), ("-Y", (0, -1, 0))):
        v = ov(Pos(*move) * plate, body)
        expect(v > 1.0, f"{plate_name}: pushed 1 mm along {axis}, overlap {v:.1f} mm3 (must be > 0)")
    for s in sides:  # plate screws: M3 through the plate into the body (insert bores, or holes to nut pockets)
        pin = pins(1.5, s * (y_in - 2), s * (seat + 4), screw_xz)  # the screw: plate, wall, out into the cavity
        side = '+' if s > 0 else '-'
        if links.PLATE_INSERTS and body_name in ("upper_arm_body", "forearm_body"):
            # The bore: a 4.0 mm pin fills it without touching the body; a 1 mm thick sleeve of body 0.6 mm outside
            # the bore, below the lead-in, is all there (nothing else cuts into the plastic round an insert).
            r, depth = links.PLATE_INSERT_R, links.PLATE_INSERT_DEPTH
            bore = pins(2.0, s * (seat - depth + 0.1), s * (seat + 1), screw_xz)
            y_a, y_b = s * (seat - depth + 0.2), s * (seat - 0.8)
            sleeve = pins(r + 1.6, y_a, y_b, screw_xz) - pins(r + 0.6, y_a - s, y_b + s, screw_xz)
            held = ov(sleeve, body) / sleeve.volume
            expect(
                ov(pin, plate) < TOL and ov(pin, body) < TOL and ov(bore, body) < TOL and held > 0.999,
                f"{plate_name}: 4 plate screws on the {side}Y side, pin vs plate {ov(pin, plate):.3f}, vs body {ov(pin, body):.3f}, 4.0 mm pin in the insert bores vs body {ov(bore, body):.3f} mm3; body round the bores {100 * held:.1f} % whole",
            )
            continue
        nuts = pins(2.75, s * (y_in - 2), s * (y_in + 2.4), screw_xz)  # an M3 nut (5.5 across flats) seated in its pocket
        expect(
            ov(pin, plate) < TOL and ov(pin, body) < TOL and ov(nuts, body) < TOL,
            f"{plate_name}: 4 plate screws on the {side}Y side, pin vs plate {ov(pin, plate):.3f}, vs body {ov(pin, body):.3f}, nut vs body {ov(nuts, body):.3f} mm3",
        )

# Motors. Upper arm frame: RS10P across the link at J2 (z = 0) and J3 (z = L), rotor on -Y.
motor = Pos(0, P.RS10P_STATOR_Y, 0) * Rot(90, 0, 0) * robstride_rs10p()
y_rear = P.RS10P_STATOR_Y + P.RS10P_BODY_L
for joint, z in (("j2", 0.0), ("j3", L)):
    m = Pos(0, 0, z) * motor
    mp, pp = ua[f"upper_arm_plate_{joint}_motor"], ua[f"upper_arm_plate_{joint}_pivot"]
    front = pins(1.5, -SEAT - T_UA - 1, P.RS10P_STATOR_Y + 4, [(x, z + dz) for x, dz in links._ring(6, 25.5, 30)])
    expect(ov(front, mp) < TOL and ov(front, m) < TOL, f"{joint} motor plate: 6 x M4 into the stator, pin vs plate {ov(front, mp):.3f}, vs motor {ov(front, m):.3f} mm3")
    # The RS10P model has no rear holes cut in it; lib/robstride_rs10p.py only lists where they are
    # (motor x, y -> link x, z). So: pins at the listed places must pass through the plate's holes.
    rear = pins(1.1, y_rear, SEAT + T_UA + 1, [(x, z + dz) for x, dz, _ in RS10P.robstride_rs10p_stator_mount_holes("rear")])
    expect(ov(rear, pp) < TOL, f"{joint} pivot plate: 4 x M3 at the rear cap holes listed in the motor model (not cut in it), pin vs plate {ov(rear, pp):.3f} mm3")
    expect(ov(mp, m) < TOL and ov(pp, m) < TOL and mp.distance_to(m) < 0.01, f"{joint}: motor vs motor plate {ov(mp, m):.3f} (gap {mp.distance_to(m):.3f}), vs pivot plate {ov(pp, m):.3f} mm3")
    expect(pp.distance_to(m) < 0.01, f"{joint}: pivot plate to the motor's rear cap {pp.distance_to(m):.3f} mm (seated: 0)")
# Forearm frame at q3 = 0: J3 axis at x = E.
m3 = Pos(E, 0, 0) * motor
drive = fa["forearm_elbow_housing"] if links.ELBOW_HOUSING else fa["forearm_plate_j3_drive"]
y_rotor = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
rotor = pins(1.5, -links.ELBOW_IN - T - 1, y_rotor + 4, [(E + x, z) for x, z in links._ring(6, 13.5, 30)])
expect(ov(rotor, drive) < TOL and ov(rotor, m3) < TOL, f"elbow drive {'cheek of the housing' if links.ELBOW_HOUSING else 'plate'}: 6 x M4 into the J3 rotor, pin vs plate {ov(rotor, drive):.3f}, vs motor {ov(rotor, m3):.3f} mm3")

if links.ELBOW_HOUSING:
    sp = fa["forearm_j3_spacer"]
    expect(ov(rotor, sp) < TOL and ov(sp, m3) < TOL and ov(sp, drive) < TOL, f"J3 spacer: pins vs spacer {ov(rotor, sp):.3f}, spacer vs motor {ov(sp, m3):.3f}, vs housing {ov(sp, drive):.3f} mm3; gap to the rotor {sp.distance_to(m3):.3f}, to the cheek {sp.distance_to(drive):.3f} mm")

out.append(f"FAILURES: {fails}")
open("checks/dovetail_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
