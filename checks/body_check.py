"""Check for the two link bodies. Writes body_check.txt.
Both bodies are one builder at two lengths (owner, 2026-11-30):
- each is one valid solid, 55 x 55 all along, nothing proud of that section;
- the four long edges are R6 fillets, not 45 deg bevels (a point between the old bevel and the
  fillet arc must be inside the body, a point just outside the arc must not);
- the cavity wall is at 18.0 behind the two 40 mm seats and at 23.5 between them;
- the lid runs from end face to end face and lies on the body (no gap, no overlap);
- each end has an opening in the end wall, the floor and the lid;
- three lengthwise ribs, 7 mm tall; the centre one stops at the floor openings.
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


ua_parts = {label: solid for label, solid, _ in links.upper_arm_parts()}
fa_parts = {label: solid for label, solid, _ in links.forearm_roll_parts()}
BODIES = (
    ("upper_arm_body", ua_parts["upper_arm_body"], ua_parts["upper_arm_lid"], links.MOTOR_GAP, P.UPPER_ARM_L - links.MOTOR_GAP),
    ("forearm_body", fa_parts["forearm_body"], fa_parts["forearm_lid"], P.J4_HUB_Z + links.J4_JOINT_T, P.WRIST_BASE_Z),
)
SIDE, R, SEAT_L = links.UA_BODY_T, links.BEVEL, links.SEAT_L
HALF = SIDE / 2
IN_T = HALF - links.WALL_T  # floor and lid side of the cavity
IN_MID, IN_SEAT = HALF - links.WALL_T, HALF - links.PLATE_WALL  # side walls: between the seats, behind a seat

for name, body, lid, z0, z1 in BODIES:
    solid, lid_solid = body.solids()[0], lid.solids()[0]
    a, b, mid = z0 + SEAT_L, z1 - SEAT_L, (z0 + z1) / 2
    expect(body.is_valid and len(body.solids()) == 1, f"{name}: valid={body.is_valid} solids={len(body.solids())}, {z1 - z0:.1f} mm long")
    size = body.bounding_box().size
    expect(abs(size.Y - SIDE) < 0.01 and abs(size.X - SIDE) < 0.01, f"{name}: {size.X:.2f} x {size.Y:.2f} overall; nothing stands proud of the {SIDE:.0f} x {SIDE:.0f} section")
    for z in (z0 + 1, a - 1, a + 1, mid + 6, b - 1, b + 1, z1 - 1):
        got = width(body, z)
        expect(abs(got - SIDE) < 0.3, f"{name}: width at z = {z:6.1f} is {got:.2f} mm (wanted {SIDE:.2f})")

    # Corner of the section on the floor side (-X, +Y): arc centre is BEVEL in from both faces.
    for z in (mid + 6, z0 + 20.0):  # between the seats; in a seat (the rounded edge runs to the body's end)
        for rad, want in ((R - 0.5, True), (R + 0.5, False)):
            d = rad / math.sqrt(2)
            got = solid.is_inside(Vector(-(HALF - R + d), HALF - R + d, z))
            expect(got == want, f"{name}: point {rad:.1f} mm from the corner's arc centre at z = {z:.1f}: inside={got} (R{R:.0f} fillet: {want})")

    # Cavity side walls, probed on x = 0 between the cross ribs (they stand at 13.3, 26.7 and 40 mm from each end,
    # then evenly between the seats).
    n = max(1, round((b - a) / links.CROSS_PITCH))
    probes = [(z, IN_SEAT) for d in (6.0, 20.0, 33.0) for z in (z0 + d, z1 - d)]
    probes += [(a + (j + 0.5) * (b - a) / n, IN_MID) for j in range(n) if abs(a + (j + 0.5) * (b - a) / n - mid) > 5]  # not at the mid lid-screw boss
    for z, half in sorted(probes):
        hollow, wall = not solid.is_inside(Vector(0, half - 0.1, z)), solid.is_inside(Vector(0, half + 0.1, z))
        expect(hollow and wall, f"{name}: inside wall at z = {z:5.1f} is at y = {half:.1f} (hollow just inside: {hollow}, solid just outside: {wall})")

    # Lid: end face to end face, lying on the body.
    lb = lid.bounding_box()
    expect(abs(lb.min.Z - z0) < 0.01 and abs(lb.max.Z - z1) < 0.01, f"{name}: lid runs z = {lb.min.Z:.1f} .. {lb.max.Z:.1f} (body {z0:.1f} .. {z1:.1f})")
    both = body & lid
    overlap, gap = (0.0 if both is None else both.volume), body.distance_to(lid)
    expect(overlap < 0.01 and gap < 0.01, f"{name}: lid on the body: overlap {overlap:.3f} mm3, gap {gap:.3f} mm")
    x_ledge = HALF - links.WALL_T / 2  # underside of the lid's panel
    for what, y, z in (("ledge beside the plug, mid length", HALF - R - links.LID_MARGIN - 1.0, mid + 6), ("end wall", 15.0, z0 + 2.0), ("end wall", 15.0, z1 - 2.0)):
        under, over = solid.is_inside(Vector(x_ledge - 0.1, y, z)), lid_solid.is_inside(Vector(x_ledge + 0.1, y, z))
        expect(under and over, f"{name}: lid panel rests on the {what} at z = {z:.1f}: body just under it {under}, lid just above {over}")

    # Openings, the same at both ends: end wall, floor, lid.
    w, length = links.OPEN_W, links.OPEN_L
    for end, z_wall, z_slot in (("lower", z0 + links.WALL_T / 2, z0 + links.OPEN_FROM_END), ("upper", z1 - links.WALL_T / 2, z1 - links.OPEN_FROM_END)):
        in_wall = [solid.is_inside(Vector(sx * (length / 2 - 1), sy * (w / 2 - 1), z_wall)) for sx in (-1, 1) for sy in (-1, 1)]
        out_wall = [solid.is_inside(Vector(sx * (length / 2 + 1), 0, z_wall)) for sx in (-1, 1)] + [solid.is_inside(Vector(0, sy * (w / 2 + 1), z_wall)) for sy in (-1, 1)]
        expect(not any(in_wall) and all(out_wall), f"{name}: {end} end wall opening {w:.0f} (Y) x {length:.0f} (X): open inside it {not any(in_wall)}, wall just outside it {all(out_wall)}")
        for part, part_name, x in ((solid, "floor", -HALF + links.WALL_T / 2), (lid_solid, "lid", HALF - links.WALL_T / 4)):
            inside = [part.is_inside(Vector(x, sy * (w / 2 - 1), z_slot + sz * (length / 2 - 1))) for sy in (-1, 1) for sz in (-1, 1)]
            outside = [part.is_inside(Vector(x, sy * (w / 2 + 1), z_slot)) for sy in (-1, 1)]
            expect(not any(inside) and all(outside), f"{name}: {end} {part_name} opening {w:.0f} (Y) x {length:.0f} (Z): open inside it {not any(inside)}, {part_name} just outside it {all(outside)}")

    # Lengthwise ribs, probed between two cross ribs.
    z_rib = a + 0.5 * (b - a) / n
    h = links.RIB_H
    for y in (-links.RIB_Y, 0.0, links.RIB_Y):
        top, above = solid.is_inside(Vector(-IN_T + h - 0.2, y, z_rib)), solid.is_inside(Vector(-IN_T + h + 0.2, y, z_rib))
        beside = solid.is_inside(Vector(-IN_T + h - 0.2, y + links.RIB_T / 2 + 0.3, z_rib))
        expect(top and not above and not beside, f"{name}: lengthwise rib at y = {y:5.1f}, z = {z_rib:.1f}: {h:.0f} mm tall ({top}, nothing above {not above}), {links.RIB_T:.0f} mm thick ({not beside})")
    for y, want in ((links.RIB_Y, True), (0.0, False)):
        for z in (z0 + links.WALL_T + 1.0, z1 - links.WALL_T - 1.0):
            got = solid.is_inside(Vector(-IN_T + h - 0.2, y, z))
            expect(got == want, f"{name}: rib at y = {y:4.1f} present 1 mm from the end wall at z = {z:.1f}: {got} (wanted {want}: side ribs run wall to wall, the centre one stops at the floor opening)")

out.append(f"FAILURES: {fails}")
open("checks/body_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
