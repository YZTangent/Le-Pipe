"""Check for the two link bodies. Writes body_check.txt.
Both bodies are one builder (owner, 2026-11-30) and one print (owner, 2026-12-11); 48 x 55 since 2026-12-02:
- each is one valid solid, 48 (X) x 55 (Y) all along, nothing proud of that section;
- over each seat the four corners are square; between the seats the long edges are 6 x 45 deg chamfers; over the last 6 mm
  of a seat the leg is 6 - sqrt(36 - t^2), t mm into that stretch (the tongue's end corner);
- the cavity wall is at 18.0 behind the two 40 mm seats and at 23.5 between them;
- the lid runs from end face to end face and lies on the body (no gap, no overlap);
- each end has an opening in the end wall (a U, closed by a tab on the lid), the floor and the lid; the floor and lid
  openings' two corners nearer the body's end are square, the other two rounded;
- three lengthwise ribs, 7 mm tall; the centre one stops at the floor openings; the side ones have a gap at each lower nut
  and so start 11.5 mm from each end, not at the end wall;
- lid screws: head counterbore whole, 1.8 mm of lid under it, boss under it;
- a bent XT30 plug, 10 mm off the barrel, on the body-facing socket of J2 and of J3 clears the body, lid and plates;
- the upper arm's body and the forearm's are the same solid, and so are the two lids.
"""
import math
import sys

from build123d import Box, Pos, Vector

import fasteners as F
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


ua_parts = {label: solid for label, solid, _ in links.upper_arm_parts()}
fa_parts = {label: solid for label, solid, _ in links.forearm_roll_parts()}
BODIES = (
    ("upper_arm_body", ua_parts["upper_arm_body"], ua_parts["upper_arm_lid"], links.MOTOR_GAP, P.UPPER_ARM_L - links.MOTOR_GAP),
    ("forearm_body", fa_parts["forearm_body"], fa_parts["forearm_lid"], P.J4_HUB_Z + links.J4_JOINT_T, P.WRIST_BASE_Z),
)
R, SEAT_L = links.BEVEL, links.SEAT_L
HX, HY = links.UA_BODY_T / 2, links.UA_BODY_W / 2
IN_T = HX - links.WALL_T  # floor and lid side of the cavity
IN_MID, IN_SEAT = HY - links.WALL_T, HY - links.PLATE_WALL  # side walls: between the seats, behind a seat


def corner(solid, name, z, rho, what):
    """Corner of the section on the floor side (-X, +Y) at z: 45 deg chamfer of leg rho (0: square)."""
    if rho < 0.05:
        got = solid.is_inside(Vector(-HX + 0.15, HY - 0.15, z))
        expect(got, f"{name}: {what}, z = {z:.1f}: point 0.2 mm inside the square corner: inside={got}")
        return
    mx, my = -(HX - rho / 2), HY - rho / 2
    for off, want in ((-0.3, True), (0.3, False)):
        d = off / math.sqrt(2)
        got = solid.is_inside(Vector(mx - d, my + d, z))
        expect(got == want, f"{name}: {what}, z = {z:.1f}: point {off:+.2f} mm off a {rho:.2f} x 45 deg chamfer: inside={got} (wanted {want})")


for name, body, lid, z0, z1 in BODIES:
    solid, lid_solid = body.solids()[0], lid.solids()[0]
    a, b, mid = z0 + SEAT_L, z1 - SEAT_L, (z0 + z1) / 2
    expect(body.is_valid and len(body.solids()) == 1, f"{name}: valid={body.is_valid} solids={len(body.solids())}, {z1 - z0:.1f} mm long")
    size = body.bounding_box().size
    expect(abs(size.X - 2 * HX) < 0.01 and abs(size.Y - 2 * HY) < 0.01, f"{name}: {size.X:.2f} (X) x {size.Y:.2f} (Y) overall; nothing stands proud of the {2 * HX:.0f} x {2 * HY:.0f} section")
    for z in (z0 + 1, a - 1, a + 1, mid + 6, b - 1, b + 1, z1 - 1):
        got = width(body, z)
        expect(abs(got - 2 * HY) < 0.3, f"{name}: width at z = {z:6.1f} is {got:.2f} mm (wanted {2 * HY:.2f})")

    corner(solid, name, mid + 6, R, "between the seats")
    corner(solid, name, z0 + 20.0, 0.0, "in the lower seat")
    corner(solid, name, z1 - 20.0, 0.0, "in the upper seat")
    for t in (3.0, 5.0):  # t mm into the last 6 mm of a seat
        rho = R - math.sqrt(R * R - t * t)
        corner(solid, name, a - R + t, rho, f"fade at the lower seat's end, {t:.0f} mm in")
        corner(solid, name, b + R - t, rho, f"fade at the upper seat's end, {t:.0f} mm in")

    # Cavity side walls, probed 8 mm below the centreline (under the lid-screw bosses' slopes, over the ribs) between
    # the cross ribs (they stand at 13.3, 26.7 and 40 mm from each end, then evenly between the seats).
    n = max(1, round((b - a) / links.CROSS_PITCH))
    probes = [(z, IN_SEAT) for d in (6.0, 20.0, 33.0) for z in (z0 + d, z1 - d)]
    probes += [(a + (j + 0.5) * (b - a) / n, IN_MID) for j in range(n) if abs(a + (j + 0.5) * (b - a) / n - mid) > 5]  # not at the mid lid-screw boss
    for z, half in sorted(probes):
        hollow, wall = not solid.is_inside(Vector(-8.0, half - 0.1, z)), solid.is_inside(Vector(-8.0, half + 0.1, z))
        expect(hollow and wall, f"{name}: inside wall at z = {z:5.1f} is at y = {half:.1f} (hollow just inside: {hollow}, solid just outside: {wall})")

    # Lid: end face to end face, lying on the body.
    lb = lid.bounding_box()
    expect(abs(lb.min.Z - z0) < 0.01 and abs(lb.max.Z - z1) < 0.01, f"{name}: lid runs z = {lb.min.Z:.1f} .. {lb.max.Z:.1f} (body {z0:.1f} .. {z1:.1f})")
    both = body & lid
    overlap, gap = (0.0 if both is None else both.volume), body.distance_to(lid)
    expect(overlap < 0.01 and gap < 0.01, f"{name}: lid on the body: overlap {overlap:.3f} mm3, gap {gap:.3f} mm")
    expect(abs(lb.max.X - HX) < 0.01, f"{name}: lid's face at x = {lb.max.X:.2f} (body's {HX:.2f}): nothing proud")
    x_ledge = HX - links.WALL_T / 2  # underside of the lid's panel
    for what, y, z in (("ledge beside the plug, mid length", HY - R - links.LID_MARGIN - 1.0, mid + 6), ("end wall", 15.0, z0 + 2.0), ("end wall", 15.0, z1 - 2.0)):
        under, over = solid.is_inside(Vector(x_ledge - 0.1, y, z)), lid_solid.is_inside(Vector(x_ledge + 0.1, y, z))
        expect(under and over, f"{name}: lid panel rests on the {what} at z = {z:.1f}: body just under it {under}, lid just above {over}")

    # Openings, the same at both ends: end wall (a U closed by the lid's tab), floor, lid.
    w, length = links.OPEN_W, links.OPEN_L
    for end, z_wall, z_slot in (("lower", z0 + links.WALL_T / 2, z0 + links.OPEN_FROM_END), ("upper", z1 - links.WALL_T / 2, z1 - links.OPEN_FROM_END)):
        in_wall = [solid.is_inside(Vector(sx * (length / 2 - 1), sy * (w / 2 - 1), z_wall)) for sx in (-1, 1) for sy in (-1, 1)]
        out_wall = [solid.is_inside(Vector(-length / 2 - 1, 0, z_wall))] + [solid.is_inside(Vector(0, sy * (w / 2 + 1), z_wall)) for sy in (-1, 1)]
        above = [solid.is_inside(Vector(x, sy * (w / 2 - 1), z_wall)) for x in (length / 2 + 1, HX - 0.5) for sy in (-1, 1)]
        expect(not any(in_wall) and all(out_wall) and not any(above), f"{name}: {end} end wall opening {w:.0f} (Y) x {length:.0f} (X): open inside it {not any(in_wall)}, wall under and beside it {all(out_wall)}, no wall above it (a U) {not any(above)}")
        tab = [lid_solid.is_inside(Vector(x, sy * (w / 2 - 1), z_wall)) for x in (length / 2 + 0.5, HX - links.WALL_T / 2 - 0.5) for sy in (-1, 1)]
        clear = lid_solid.is_inside(Vector(length / 2 - 0.5, 0, z_wall))
        expect(all(tab) and not clear, f"{name}: {end} lid tab fills the U from the lid down to x = {length / 2:.0f}: tab there {all(tab)}, opening below it clear {not clear}")
        for part, part_name, x in ((solid, "floor", -HX + links.WALL_T / 2), (lid_solid, "lid", HX - links.WALL_T / 4)):
            inside = [part.is_inside(Vector(x, sy * (w / 2 - 1), z_slot + sz * (length / 2 - 1))) for sy in (-1, 1) for sz in (-1, 1)]
            outside = [part.is_inside(Vector(x, sy * (w / 2 + 1), z_slot)) for sy in (-1, 1)]
            expect(not any(inside) and all(outside), f"{name}: {end} {part_name} opening {w:.0f} (Y) x {length:.0f} (Z): open inside it {not any(inside)}, {part_name} just outside it {all(outside)}")
            toward = -1 if end == "lower" else 1  # the body's end, where the motor is
            near = [part.is_inside(Vector(x, sy * (w / 2 - 0.3), z_slot + toward * (length / 2 - 0.3))) for sy in (-1, 1)]
            far = [part.is_inside(Vector(x, sy * (w / 2 - 0.3), z_slot - toward * (length / 2 - 0.3))) for sy in (-1, 1)]
            expect(not any(near) and all(far), f"{name}: {end} {part_name} opening: its two corners nearer the body's end square {not any(near)}, the other two rounded {all(far)}")

    # Lengthwise ribs, probed between two cross ribs.
    z_rib = a + 0.5 * (b - a) / n
    h = links.RIB_H
    for y in (-links.RIB_Y, 0.0, links.RIB_Y):
        top, above = solid.is_inside(Vector(-IN_T + h - 0.2, y, z_rib)), solid.is_inside(Vector(-IN_T + h + 0.2, y, z_rib))
        beside = solid.is_inside(Vector(-IN_T + h - 0.2, y + links.RIB_T / 2 + 0.3, z_rib))
        expect(top and not above and not beside, f"{name}: lengthwise rib at y = {y:5.1f}, z = {z_rib:.1f}: {h:.0f} mm tall ({top}, nothing above {not above}), {links.RIB_T:.0f} mm thick ({not beside})")
    # The side ribs' first gap (beside the end row of nuts) starts 3.5 mm from the body's end, inside the end wall, so
    # they no longer reach the end walls: they start where that gap ends.
    first = links.SCREW_END + links.RIB_NOTCH / 2
    for y, d, want, why in ((links.RIB_Y, first + 1.0, True, "side ribs start past the end nuts' gap"), (0.0, links.WALL_T + 1.0, False, "the centre one stops at the floor opening")):
        for z in (z0 + d, z1 - d):
            got = solid.is_inside(Vector(-IN_T + h - 0.2, y, z))
            expect(got == want, f"{name}: rib at y = {y:4.1f} present {d:.1f} mm from the body's end at z = {z:.1f}: {got} (wanted {want}: {why})")
    for z in (z0 + links.SCREW_END, a - links.SCREW_END, b + links.SCREW_END, z1 - links.SCREW_END):
        gone = [solid.is_inside(Vector(-IN_T + 1.0, sy * links.RIB_Y, z)) for sy in (-1, 1)]
        expect(not any(gone), f"{name}: side ribs cut away beside the lower nuts at z = {z:.1f}: {not any(gone)}")
    nut_low = IN_T - links.BODY_SCREW_X - F.M3.nut_pocket_af / math.sqrt(3)
    expect(nut_low >= 0.5, f"{name}: nut pocket's corner to the floor / the lid's plug: {nut_low:.2f} mm (at least 0.5)")

    # Lid screws: probes on a 2.3 mm circle round the screw (between the 3.1 mm hole and the 5.8 mm counterbore).
    y_s, sink = HY - R - links.LID_MARGIN - links.LID_SCREW_IN, F.M3.sink
    x_top = IN_T - links.LID_PAD  # underside of the lid's pad = top of the boss
    for z in (z0 + links.LID_SCREW_END, mid, z1 - links.LID_SCREW_END):
        for sy in (-1, 1):
            ring = [(sy * y_s + 2.3 * math.cos(t), z + 2.3 * math.sin(t)) for t in (0.5, 2.1, 3.7, 5.3)]
            head = [lid_solid.is_inside(Vector(HX - sink + 0.2, y, zz)) for y, zz in ring]
            under = [lid_solid.is_inside(Vector(x, y, zz)) for y, zz in ring for x in (HX - sink - 0.2, x_top + 0.2)]
            boss = [solid.is_inside(Vector(x_top - 0.2, y, zz)) for y, zz in ring]
            rim = [lid_solid.is_inside(Vector(HX - sink + 0.2, sy * y_s + 3.3 * math.cos(t), z + 3.3 * math.sin(t))) for t in (0.0, 1.57, 3.14, 4.71)]
            ok = not any(head) and all(under) and all(boss) and all(rim)
            expect(ok, f"{name}: lid screw at y = {sy * y_s:5.1f}, z = {z:.1f}: counterbore {sink:.1f} deep open {not any(head)}, lid under the head {HX - sink - x_top:.1f} mm {all(under)}, boss under the lid {all(boss)}, counterbore's wall whole {all(rim)}")
    clear = not solid.is_inside(Vector(-IN_T + h + 0.5, links.RIB_Y, mid))
    expect(clear, f"{name}: mid lid-screw boss ends above the side rib: {clear}")

# A bent XT30 (2+2) plug on the socket of J2 and of J3 that faces the body: the lib's plug keep-out, stretched to
# J5_PLUG_H (owner: 10 mm) off the barrel. In the upper arm's frame; J2 axis at z = 0, J3 at UPPER_ARM_L.
import lib.robstride_rs10p as RS10P

kos = RS10P.keepout_solids()
frames = P.frames()
mounts, to_link = P.motor_mounts(frames), frames["L2"].inverse()
reach = P.RS10P_R + P.J5_PLUG_H
for joint, ko, axis_z, sgn in (("J2", "xt30_pos_y_plug", 0.0, 1), ("J3", "xt30_neg_y_plug", P.UPPER_ARM_L, -1)):
    bb = (to_link * (mounts[f"rs10p_{joint.lower()}"] * kos[ko])).bounding_box()
    z_near = bb.min.Z if sgn > 0 else bb.max.Z
    z_far = axis_z + sgn * reach
    plug = Pos((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (z_near + z_far) / 2) * Box(bb.size.X, bb.size.Y, abs(z_far - z_near))
    expect(abs(abs(z_near - axis_z) - 26.5) < 1.0, f"{joint}: body-facing plug starts {abs(z_near - axis_z):.1f} mm from the axis, x {bb.min.X:.1f} .. {bb.max.X:.1f}, y {bb.min.Y:.1f} .. {bb.max.Y:.1f}, ends {reach:.1f} mm from the axis")
    for label in ("upper_arm_body", "upper_arm_lid", f"upper_arm_plate_{joint.lower()}_motor", f"upper_arm_plate_{joint.lower()}_pivot"):
        part = ua_parts[label]
        both = plug & part
        vol, dist = (0.0 if both is None else both.volume), plug.distance_to(part)
        need = 1.5 if "body" in label or "lid" in label else 0.5
        expect(vol < 0.01 and dist >= need - 1e-6, f"{joint}: plug against {label}: overlap {vol:.1f} mm3, clearance {dist:.2f} mm (at least {need})")

# The two bodies are one print, as are the two lids (owner, 2026-12-11): each is drawn at 41 .. 179 along its own link.
def _vol(shape):
    return 0.0 if shape is None else sum(s.volume for s in shape.solids())


for kind in ("body", "lid"):
    ua_s, fa_s = ua_parts[f"upper_arm_{kind}"], fa_parts[f"forearm_{kind}"]
    apart = _vol(ua_s - fa_s) + _vol(fa_s - ua_s)
    expect(
        abs(ua_s.volume - fa_s.volume) < 0.01 and apart < 0.01,
        f"upper_arm_{kind} and forearm_{kind} are the same solid: volumes {ua_s.volume:.2f} / {fa_s.volume:.2f}, not shared {apart:.3f} mm3 (under 0.01)",
    )

out.append(f"FAILURES: {fails}")
open("checks/body_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
