"""Outline check for the two link bodies. Writes body_check.txt.
- width across Y at stations along the body: full-length S-curves, no straight waist;
- the four long edges are R6 fillets, not 45 deg bevels (a point between the old bevel and the
  fillet arc must be inside the body, a point just outside the arc must not).
"""
import math
import sys

from build123d import Box, Pos, Vector

import links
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
fa = {label: solid for label, solid, _ in links.forearm_parts()}["forearm_body"]
ua_z0, ua_z1 = links.MOTOR_GAP, P.UPPER_ARM_L - links.MOTOR_GAP
ua_a, ua_b, ua_mid = ua_z0 + links.UA_OVERLAP, ua_z1 - links.UA_OVERLAP, (ua_z0 + ua_z1) / 2
fa_end = P.J4_STATOR_Z - P.RS00_BODY_L - links.J4_JOINT_T
fa_a, fa_b = links.ELBOW_OV, fa_end - links.J4_JOINT_OV
W, N = links.UA_BODY_W, links.UA_WAIST_W

for name, body in (("upper_arm_body", ua), ("forearm_body", fa)):
    expect(body.is_valid and len(body.solids()) == 1, f"{name}: valid={body.is_valid} solids={len(body.solids())}")

stations = [("upper_arm_body", ua, z, s_curve(z, ua_a, ua_mid, W, N)) for z in (ua_a + 5, (ua_a + ua_mid) / 2, ua_mid - 5, ua_mid)]
stations += [("upper_arm_body", ua, z, s_curve(z, ua_b, ua_mid, W, N)) for z in (ua_b - 5, (ua_b + ua_mid) / 2)]
stations += [("forearm_body", fa, z, s_curve(z, fa_a, fa_b, W, N)) for z in (fa_a + 5, (fa_a + fa_b) / 2, fa_b - 5, fa_b - 0.5)]
for name, body, z, want in stations:
    got = width(body, z)
    expect(abs(got - want) < 0.3, f"{name}: width at z = {z:6.1f} is {got:.2f} mm (S-curve: {want:.2f})")

# Corner of the section on the floor side (-X, +Y): arc centre is BEVEL in from both faces.
r = links.BEVEL
for name, body, z, half_w in (("upper_arm_body", ua, ua_mid, N / 2), ("forearm_body", fa, fa_b - 0.5, s_curve(fa_b - 0.5, fa_a, fa_b, W, N) / 2)):
    solid = body.solids()[0]
    for rad, want in ((r - 0.5, True), (r + 0.5, False)):
        d = rad / math.sqrt(2)
        pt = Vector(-(links.HALF_T - r + d), half_w - r + d, z)
        got = solid.is_inside(pt)
        expect(got == want, f"{name}: point {rad:.1f} mm from the corner's arc centre at z = {z:.1f}: inside={got} (R{r:.0f} fillet: {want})")

out.append(f"FAILURES: {fails}")
open("body_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
