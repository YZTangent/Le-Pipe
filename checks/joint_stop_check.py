"""Hard stops at J1, J3 and J4 (docs/changes/2026-12-17-joint-stops-j1-j3-j4-requirement-plan.md). Writes joint_stop_check.txt.

- the changed and new parts are one valid solid each;
- J4 +/-90: the spacer's dog on the ends of the elbow housing's pocket;
- J1 +/-210: the dog on the loose shuttle, the shuttle on the base sleeve's fixed block;
- J3 q3 = 180 and 0: the upper arm's two J3 plates on the elbow housing's pads;
- J5 +/-120: the two J5 plates on the tabs under the J6 carrier's bridge;
- J6 +/-180: the loose shuttle on the set screw in J6's face and on the end of its pocket in the disc.
At each limit the faces touch (0 mm) without cutting in; one degree inside they are clear, one degree past they cut in.
Gaps are B-Rep distances, overlaps volumes of the common solid, of the pairs named. FAILURES counts what is not so.
"""
import sys

from build123d import Pos, Rot

import arm
import params as P
from parts import links as K, shoulder as S
import lib.mgn7c_linear_guide  # noqa: F401
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

out, fails = [], []
TOUCH, CLEAR, CUT = 1e-4, 0.02, 0.05  # mm, mm, mm3


def say(s=""):
    out.append(s)
    print(s, flush=True)


def vol(a, b):
    c = a & b
    return 0.0 if c is None else c.volume


def solid(name, s):
    say(f"  {name}: solids={len(s.solids())} valid={s.is_valid} volume {s.volume / 1000:.2f} cm3")
    if len(s.solids()) != 1 or not s.is_valid:
        fails.append(f"{name} is not one valid solid")
    return s


def judge(what, gap, overlap, want):
    """want: 'touch' (0 mm, no overlap), 'clear' (a gap, no overlap), 'cut' (overlap), 'free' (no overlap)."""
    ok = {"touch": gap < TOUCH and overlap < CUT, "clear": gap > CLEAR and overlap < CUT, "cut": overlap > CUT, "free": overlap < CUT}[want]
    if not ok:
        fails.append(f"{what}: wanted {want}, got {gap:.3f} mm / {overlap:.2f} mm3")
    return f"{gap:.3f} / {overlap:.2f}" + ("" if ok else " FAIL")


say("format: gap mm / overlap mm3")
say("parts")
spacer = solid("rs00_thrust_spacer", K.rs00_thrust_spacer())
sleeve = solid("base_sleeve", S.base_sleeve())
shuttle = solid("j1_shuttle", S.j1_shuttle())
housing = solid("forearm_elbow_housing", K._elbow_housing())
rs00 = arm._rs00_pocket_ring()

say(f"J4: dog +/-{K.DOG_HALF:g} deg at the spacer, +/-{K.DOG_TIP_HALF_W:g} mm at r {K.DOG_R:g}, z {K.DOG_Z[0]:g} .. {K.DOG_Z[1]:g}, at {K.DOG_AT:g} deg on the spacer; pocket to r {K.DOG_POCKET_R:g}")
motor = Pos(0, 0, P.J4_STATOR_Z) * rs00
seat = P.J4_STATOR_Z + P.J4_CAP_T
axk = K._cyl_z(P.AXK_OUT_R, seat, seat + P.AXK_STACK) - K._cyl_z(P.AXK_BORE_R, seat - 1, seat + P.AXK_STACK + 1)
for q in (-91, -90, -89, -45, 0, 45, 89, 90, 91):
    sp = Pos(0, 0, P.J4_ROTOR_Z) * Rot(0, 0, q) * spacer
    want = "cut" if abs(q) > 90 else "touch" if abs(q) == 90 else "clear"
    say(f"  q4 {q:4d}: spacer~housing {judge(f'J4 q4 {q} spacer~housing', sp.distance_to(housing), vol(sp, housing), want)}; spacer~rs00_j4 {judge(f'J4 q4 {q} spacer~motor', 1, vol(sp, motor), 'free')}; spacer~bearing {judge(f'J4 q4 {q} spacer~bearing', 1, vol(sp, axk), 'free')}")

say(f"J1: block +/-{S.J1_BLOCK_HALF:g} deg about {K.DOG_AT:g}, z {S.J1_BLOCK_Z[0]:g} .. {S.J1_BLOCK_Z[1]:g}; shuttle {S.J1_SHUTTLE_ARC:g} deg; travel {S.J1_TRAVEL:g} deg")
at = Pos(0, 0, P.J1_ROTOR_Z)
motor = Pos(0, 0, P.J1_STATOR_Z) * rs00
low = S._washer(P.J1_SEAT_Z, P.J1_SEAT_Z + P.AS3552_T)
for q in (-211, -210, -209, -116, -115, -60, 0, 60, 115, 116, 209, 210, 211):
    sp = at * Rot(0, 0, q) * spacer
    a = S.j1_shuttle_angle(q)
    sh = at * Rot(0, 0, a) * shuttle
    pushing = abs(q) > 115
    want = "cut" if abs(q) > 210 else "touch" if abs(q) == 210 else "clear"
    row = [
        f"spacer~shuttle {judge(f'J1 q1 {q} spacer~shuttle', sp.distance_to(sh), vol(sp, sh), 'touch' if pushing else 'free')}",
        f"shuttle~sleeve {judge(f'J1 q1 {q} shuttle~sleeve', sh.distance_to(sleeve), vol(sh, sleeve), want)}",
        f"spacer~sleeve {judge(f'J1 q1 {q} spacer~sleeve', 1, vol(sp, sleeve), 'free')}",
        f"shuttle~rs00_j1 {judge(f'J1 q1 {q} shuttle~motor', 1, vol(sh, motor), 'free')}",
        f"shuttle~washer {judge(f'J1 q1 {q} shuttle~washer', 1, vol(sh, low), 'free')}",
        f"spacer~rs00_j1 {judge(f'J1 q1 {q} spacer~motor', 1, vol(sp, motor), 'free')}",
    ]
    say(f"  q1 {q:4d} (shuttle at {a:6.1f}): " + "; ".join(row))

say(f"J3: fold stop q3 = {K.J3_FOLD:g}, open stop q3 = {K.J3_OPEN:g}; pads |y| {K.J3_PAD_Y[0]:g} .. {K.J3_PAD_Y[1]:g}")
pads = K.j3_pads()
bb = pads.bounding_box()
say(f"  pads: {len(pads.solids())} solids, {pads.volume / 1000:.2f} cm3, x {bb.min.X:.1f} .. {bb.max.X:.1f}, z {bb.min.Z:.1f} .. {bb.max.Z:.1f}")
for q in (181, 180, 179, 177.5, 172, 160, 90, 20, 8, 2.5, 1, 0, -1):
    want = "cut" if q > 180 or q < 0 else "touch" if q in (180, 0) else "clear"
    say(f"  q3 {q:6.1f}: " + "; ".join(f"{n}~housing {judge(f'J3 q3 {q} {n}', pl.distance_to(housing), vol(pl, housing), want)}" for n, pl in zip(("plate_j3_motor", "plate_j3_pivot"), K.ua_j3_plates(q))))
ua = [(label, s) for label, s, _ in K.upper_arm_parts()]
ua.append(("rs10p_j3", Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * arm._rs10p_dowel_ring()))
say("  q3 sweep, pads against every upper-arm part and the J3 motor (largest overlap mm3, its part):")
for q in (180, 165, 150, 120, 90, 60, 30, 15, 0):
    place = Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -q, 0) * Pos(0, 0, -P.UPPER_ARM_L)
    worst = max(((vol(pads, place * s), label) for label, s in ua), key=lambda t: t[0])
    say(f"    q3 {q:5.1f}: {judge(f'J3 pads sweep q3 {q} {worst[1]}', 1, worst[0], 'free').split(' / ')[1]} {worst[1]}")

# --- J5 and J6 (docs/changes/2026-12-17-wrist-stops-j5-j6-requirement-plan.md)
from parts import gripper as G, wrist as W  # noqa: E402
from checks import j5_sweep_check as C5  # noqa: E402

lim = W.J5_HALF_RANGE
say(f"J5: tabs under the J6 carrier's bridge, limits +/-{lim:g}")
carrier = solid("wrist_j6_carrier", W.j6_carrier())
tabs = W._j5_tabs()
say(f"  tabs: {len(tabs.solids())} solids, {tabs.volume / 1000:.2f} cm3")
j5m = P.j5_motor_at() * rs00
body = [(label, Pos(0, 0, -P.WRIST_BASE_Z) * s) for label, s, _ in K.forearm_roll_parts() if label in ("forearm_body", "forearm_lid")]
for q in (-lim - 1, -lim, -lim + 1, -lim + 2.5, -lim + 8, -90, -60, -30, 0, 30, 60, 90, lim - 8, lim - 2.5, lim - 1, lim, lim + 1):
    br = W.j5_plates_at(q)  # the two J5 plates as one shape ("bracket" in the rows below: one part until 2026-12-19)
    want = "cut" if abs(q) > lim else "touch" if abs(q) == lim else "clear"
    place = Rot(0, -q, 0) * Pos(0, 0, -P.J4_TO_J5)
    say(f"  q5 {q:7.1f}: carrier~bracket {judge(f'J5 q5 {q} carrier~bracket', carrier.distance_to(br), vol(carrier, br), want)}; carrier~rs00_j5 {judge(f'J5 q5 {q} carrier~motor', 1, vol(carrier, place * j5m), 'free')}")
for q in (-lim, lim):
    place = Rot(0, -q, 0) * Pos(0, 0, -P.J4_TO_J5)
    say(f"  q5 {q:7.1f}: " + "; ".join(f"carrier~{label} {judge(f'J5 q5 {q} carrier~{label}', carrier.distance_to(place * s), vol(carrier, place * s), 'free')}" for label, s in body))
    _, _, found, _ = C5.at(("home", int(q)))
    say(f"  q5 {q:7.1f}, home pose, everything on J5's output against everything else: " + ("no overlap" if not found else "; ".join(found)))
    if found:
        fails.append(f"J5 q5 {q} home pose: " + "; ".join(found))

say(f"J6: screw at {G.STOP_HOLE:g} deg, {G.STOP_SCREW_PROUD:g} proud; shuttle +/-{G.SHUTTLE_HALF:g} deg; pocket +/-{G.SHUTTLE_HALF + G.SHUTTLE_PLAY:.3f} deg about {G.STOP_POCKET_AT:g}; limits +/-180")
disc = solid("grip_j6_disc", G.j6_disc())
ring = solid("grip_ring", G.ring())
sh0 = solid("j6_shuttle", G.j6_shuttle())
bb = sh0.bounding_box()
say(f"  shuttle box {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
screw, el05 = G.j6_stop_screw(), arm._el05_no_pins()
say(f"  disc~ring {judge('J6 disc~ring', disc.distance_to(ring), vol(disc, ring), 'free')}; disc~el05_j6 {judge('J6 disc~el05', 1, vol(disc, el05), 'free')}; ring~screw {judge('J6 ring~screw', ring.distance_to(screw), vol(ring, screw), 'clear')}")
for q in (-181, -180, -179, -135, -90, -45, 0, 45, 90, 135, 179, 180, 181):
    sh, d = Rot(0, 0, G.j6_shuttle_angle(q)) * sh0, Rot(0, 0, q) * disc
    want = "cut" if abs(q) > 180 else "touch" if abs(q) == 180 else "clear"
    row = [
        f"shuttle~screw {judge(f'J6 q6 {q} shuttle~screw', sh.distance_to(screw), vol(sh, screw), want)}",
        f"shuttle~disc {judge(f'J6 q6 {q} shuttle~disc', sh.distance_to(d), vol(sh, d), 'touch' if q else 'free')}",
        f"disc~screw {judge(f'J6 q6 {q} disc~screw', d.distance_to(screw), vol(d, screw), 'clear')}",
        f"shuttle~el05_j6 {judge(f'J6 q6 {q} shuttle~el05', sh.distance_to(el05), vol(sh, el05), 'clear')}",
    ]
    say(f"  q6 {q:5d} (shuttle at {G.j6_shuttle_angle(q) % 360:6.1f}): " + "; ".join(row))

say(f"FAILURES: {len(fails)}")
for f in fails:
    say("  " + f)
open("checks/joint_stop_check.txt", "w").write("\n".join(out) + "\n")
sys.exit(1 if fails else 0)
