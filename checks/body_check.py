"""Outline check for the two link bodies. Writes body_check.txt.
- width across Y at stations along the body: plain full-width seats (no recess, nothing proud),
  25 mm S-curves, straight waist between (upper arm); the forearm's turning body is 46 mm all along;
- the four long edges are R6 fillets, not 45 deg bevels (a point between the old bevel and the
  fillet arc must be inside the body, a point just outside the arc must not);
- the cavity is one plain rectangle end to end.
"""
import math
import sys

from build123d import Box, Pos, Vector

from parts import links
import params as P

out, fails = [], 0


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")


def width(body, z):
    cut = body & (Pos(0, 0, z) * Box(200, 200, 0.2))
    return cut.bounding_box().size.Y


def s_curve(z, za, zb, wa, wb):
    return wa + (wb - wa) * (1 - math.cos(math.pi * (z - za) / (zb - za))) / 2


ua = {label: solid for label, solid, _ in links.upper_arm_parts()}["upper_arm_body"]
fa = {label: solid for label, solid, _ in links.forearm_roll_parts()}["forearm_body"]
ua_z0, ua_z1 = links.MOTOR_GAP, P.UPPER_ARM_L - links.MOTOR_GAP
ua_a, ua_b, ua_mid = ua_z0 + links.UA_OVERLAP, ua_z1 - links.UA_OVERLAP, (ua_z0 + ua_z1) / 2
fa_z0, fa_end = P.J4_HUB_Z + links.J4_JOINT_T, P.WRIST_BASE_Z  # the turning body
fa_a, fa_b = fa_z0 + links.J4_JOINT_OV, fa_end - links.J4_JOINT_OV  # between the seats of the J4 end piece and the J5 bracket
W, N, T = 2 * links.UA_SEAT, links.UA_WAIST_W, links.TAPER
FN = links.FA_BODY_W

for name, body, T_, W_ in (("upper_arm_body", ua, links.UA_BODY_T, 2 * links.UA_SEAT), ("forearm_body", fa, links.FA_BODY_T, FN)):
    expect(body.is_valid and len(body.solids()) == 1, f"{name}: valid={body.is_valid} solids={len(body.solids())}")
    size = body.bounding_box().size
    expect(abs(size.Y - W_) < 0.01 and abs(size.X - T_) < 0.01, f"{name}: {size.X:.2f} x {size.Y:.2f} overall; nothing stands proud of the {T_:.0f} x {W_:.1f} section")

# In the seats: full width (no recess). Along each S-curve: the curve. Between the curves: the waist.
stations = [("upper_arm_body", ua, z, W) for z in (ua_z0 + 1, ua_a - 1, ua_b + 1, ua_z1 - 1)]
stations += [("upper_arm_body", ua, z, s_curve(z, ua_a, ua_a + T, W, N)) for z in (ua_a + 5, ua_a + T / 2, ua_a + T - 5)]
stations += [("upper_arm_body", ua, z, s_curve(z, ua_b, ua_b - T, W, N)) for z in (ua_b - 5, ua_b - T / 2, ua_b - T + 5)]
stations += [("upper_arm_body", ua, z, N) for z in (ua_a + T + 1, ua_mid, ua_b - T - 1)]
stations += [("forearm_body", fa, z, FN) for z in (fa_z0 + 1, fa_a - 1, fa_a + 1, (fa_a + fa_b) / 2 + 6, fa_b - 1, fa_b + 1, fa_end - 1)]
for name, body, z, want in stations:
    got = width(body, z)
    expect(abs(got - want) < 0.3, f"{name}: width at z = {z:6.1f} is {got:.2f} mm (wanted {want:.2f})")

# Corner of the section on the floor side (-X, +Y): arc centre is BEVEL in from both faces.
r = links.BEVEL
for name, body, z, half_t, half_w in (
    ("upper_arm_body", ua, ua_mid, links.UA_BODY_T / 2, N / 2),
    ("upper_arm_body", ua, ua_z0 + 20.0, links.UA_BODY_T / 2, W / 2),  # in a plate seat: the rounded edge runs to the body's end
    ("forearm_body", fa, fa_b - 6, links.FA_BODY_T / 2, FN / 2),
    ("forearm_body", fa, fa_z0 + 20.0, links.FA_BODY_T / 2, FN / 2),  # in an end piece's seat
):
    solid = body.solids()[0]
    for rad, want in ((r - 0.5, True), (r + 0.5, False)):
        d = rad / math.sqrt(2)
        pt = Vector(-(half_t - r + d), half_w - r + d, z)
        got = solid.is_inside(pt)
        expect(got == want, f"{name}: point {rad:.1f} mm from the corner's arc centre at z = {z:.1f}: inside={got} (R{r:.0f} fillet: {want})")

# Inside: one plain rectangle end to end (probe points beside the side wall, away from ribs and
# lid-screw columns); in the forearm's turning body it steps in at the two seats.
ua_in = N / 2 - links.WALL_T
ua_seat_in = min(ua_in, W / 2 - links.PLATE_WALL)
fa_in = FN / 2 - links.WALL_T
j4_half = FN / 2 - links.PLATE_WALL
probes = [("upper_arm_body", ua, z, ua_in) for z in (85.0, 105.0, 130.0)]
probes += [("upper_arm_body", ua, z, ua_seat_in) for z in (40.0, 60.0, 160.0, 180.0)]
probes += [("forearm_body", fa, z, fa_in) for z in (fa_a + 6, fa_a + 12, fa_b - 12, fa_b - 6)]
probes += [("forearm_body", fa, z, j4_half) for z in (fa_z0 + 6, fa_z0 + 24, fa_end - 24, fa_end - 6)]
for name, body, z, half in probes:
    solid = body.solids()[0]
    hollow, wall = not solid.is_inside(Vector(0, half - 0.1, z)), solid.is_inside(Vector(0, half + 0.1, z))
    expect(hollow and wall, f"{name}: inside wall at z = {z:5.1f} is at y = {half:.1f} (hollow just inside: {hollow}, solid just outside: {wall})")

out.append(f"FAILURES: {fails}")
open("checks/body_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
