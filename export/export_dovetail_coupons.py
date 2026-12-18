"""Test prints of the sliding dovetail (prototype, branch explore/s-curve-proto; owner, 2026-12-17: small cutouts, so the
dovetail can be tried without printing a whole plate and body). Cut from the real parts: the upper arm body's +Y side
wall at its J2 end and the pivot plate's tongue on it, with links.DT_FLANK and links.DT_FIT as they stand.

  full   the whole 40 mm seat: socket with its blind end, the four M3 holes, counterbores and nut pockets
  short  12 mm from between the two rows of screws: pin and socket only, open at both ends

Written to exports/stl/test/ as they would lie on the bed: the plate pieces outside face down, pin up; the body pieces
as link_body.stl is written (lid side up), so the socket runs level along a standing wall. Run from the top folder:
PYTHONPATH=. fluentcad-py export/export_dovetail_coupons.py -> exports/export_dovetail_coupons.txt"""
import os

from build123d import Box, Pos, Rot, export_stl

from parts import links as K

OUT = "exports/stl/test"
A, OV = K.MOTOR_GAP, K.SEAT_L  # 41, 40: the seat runs z = 41 .. 81 from the J2 axis
SEAT, T, HW = K.UA_SEAT, K.UA_PLATE_T, K.UA_HW  # 27.5, 8, 24
WALL = K.PLATE_WALL  # 9.5: the solid side wall behind the seat


def _window(za, zb, ya, yb):
    return Pos(0, (ya + yb) / 2, (za + zb) / 2) * Box(2 * HW + 2, yb - ya, zb - za)


def _on_bed(part, turn):
    part = turn * part
    bb = part.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * part


PLATE_DOWN = Rot(-90, 0, 0)  # +Y (the +Y plate's outside face) -> -Z
BODY_AS_PRINTED = Rot(0, -90, 0)  # +X (lid side) -> +Z, as export_arm.TURN_LID_UP
Z_SHORT = (A + OV / 2 - 6, A + OV / 2 + 6)  # 55 .. 67: between the screw rows at 48.5 and 73.5

parts = {label: solid for label, solid, _ in K.upper_arm_parts()}
body, plate = parts["upper_arm_body"], parts["upper_arm_plate_j2_pivot"]
cuts = {
    "plate_full": (plate & _window(A, A + OV + 1, SEAT - 6, SEAT + T + 1), PLATE_DOWN),
    "body_full": (body & _window(A - 1, A + OV + 6, SEAT - WALL, SEAT + 1), BODY_AS_PRINTED),
    "plate_short": (plate & _window(*Z_SHORT, SEAT - 6, SEAT + T + 1), PLATE_DOWN),
    "body_short": (body & _window(*Z_SHORT, SEAT - WALL, SEAT + 1), BODY_AS_PRINTED),
}

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    lines = [f"Dovetail test prints. links.DT_FLANK = {K.DT_FLANK!r}, DT_FIT = {K.DT_FIT}, pin {K.BODY_DT_H} deep, {K.BODY_DT_ROOT} at the root, {K.BODY_DT_ROOT + 2 * K.BODY_DT_H:.1f} at the tip", ""]
    fails = 0
    for name, (cut, turn) in cuts.items():
        laid = _on_bed(cut, turn)
        bb = laid.bounding_box()
        path = f"{OUT}/dovetail_test_{name}.stl"
        ok = export_stl(laid, path, tolerance=0.01, angular_tolerance=0.1)
        good = cut.is_valid and len(cut.solids()) == 1 and ok
        fails += not good
        lines.append(f"{'ok  ' if good else 'FAIL'} {path}: {len(cut.solids())} solid, valid {cut.is_valid}, {cut.volume:.0f} mm3, {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} on the bed")
    lines.append("")
    for size in ("full", "short"):
        p, b = cuts[f"plate_{size}"][0], cuts[f"body_{size}"][0]
        seated = (p & b).volume
        out = [(Pos(dx, dy, 0) * p & b).volume for dx, dy in ((0.5, 0), (-0.5, 0), (0, 0.5))]  # 0.5 mm sideways each way, 0.5 mm off the seat
        good = seated < 1e-3 and all(v > 1e-3 for v in out)
        fails += not good
        lines.append(f"{'ok  ' if good else 'FAIL'} {size}: seated overlap {seated:.4f} mm3; moved 0.5 mm in +X / -X / off the seat it overlaps {out[0]:.2f} / {out[1]:.2f} / {out[2]:.2f} mm3 (held)")
    lines.append(f"FAILURES: {fails}")
    text = "\n".join(lines) + "\n"
    open("exports/export_dovetail_coupons.txt", "w").write(text)
    print(text)
    raise SystemExit(1 if fails else 0)
