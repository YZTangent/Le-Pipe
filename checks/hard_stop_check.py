"""Hard-stop prototypes (parts/hard_stops.py). Writes hard_stop_check.txt.

For each joint: the new parts are valid single solids; at each limit the stop faces touch (gap 0) without cutting in,
one degree short they are clear, one degree past they cut in; in between nothing new overlaps.
Gaps are B-Rep distances, overlaps are volumes of the common solid. Only the pairs named are checked: this is not
arm.py's all-pairs clash check, which has not been run on these parts.
"""
import sys

from build123d import Pos, Rot

import params as P
from parts import d405_mount, gripper, hard_stops as H, links as K, shoulder as S, wrist as W
import lib.mgn7c_linear_guide  # noqa: F401
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs10p  # noqa: F401
from lib.robstride_el05 import robstride_el05
from lib.robstride_rs00 import robstride_rs00
from lib.robstride_rs10p import robstride_rs10p
import arm

out = []


def say(s=""):
    out.append(s)
    print(s, flush=True)


def vol(a, b):
    c = a & b
    return 0.0 if c is None else c.volume


def solid(name, s):
    say(f"  {name}: solids={len(s.solids())} valid={s.is_valid} volume {s.volume / 1000:.2f} cm3")
    return s


def pair(name, a, b, gap=True):
    return f"{name} " + (f"{a.distance_to(b):.3f} / " if gap else "") + f"{vol(a, b):.2f}"


which = sys.argv[1:] or ["j4", "j1", "j3", "j5", "j6a", "j6b"]
say("format: gap mm / overlap mm3 (overlap alone where no gap is given)")

if "j4" in which or "j1" in which:
    say("spacer")
    spacer = solid("rs00_thrust_spacer + dog", H.thrust_spacer_dog())
    rs00 = arm._rs00_pocket_ring()

if "j4" in which:
    say(f"J4: dog +/-{H.DOG_HALF:g} deg at the spacer (r {K.THRUST_SPACER_R:g}), +/-{H.DOG_TIP_HALF_W:g} mm at its tip (r {H.DOG_R:g}), z {H.DOG_Z[0]:g} .. {H.DOG_Z[1]:g} above the rotor; pocket r {H.POCKET_R:g}, what the dog sweeps over +/-{H.J4_HALF_RANGE:g} deg")
    housing = solid("forearm_elbow_housing + pocket", H.elbow_housing_stops(j3=False))
    motor = Pos(0, 0, P.J4_STATOR_Z) * rs00
    seat = P.J4_STATOR_Z + P.J4_CAP_T
    axk = K._cyl_z(P.AXK_OUT_R, seat, seat + P.AXK_STACK) - K._cyl_z(P.AXK_BORE_R, seat - 1, seat + P.AXK_STACK + 1)
    for q in (-91, -90, -89, -45, 0, 45, 89, 90, 91):
        sp = Pos(0, 0, P.J4_ROTOR_Z) * Rot(0, 0, q) * spacer
        say(f"  q4 {q:4d}: " + pair("spacer~housing", sp, housing) + "; " + pair("spacer~rs00_j4", sp, motor, gap=False) + "; " + pair("spacer~axk3552", sp, axk, gap=False))

if "j1" in which:
    say(f"J1: block +/-{H.J1_BLOCK_HALF:g} deg, z {H.J1_BLOCK_Z[0]:g} .. {H.J1_BLOCK_Z[1]:g}; shuttle {H.J1_SHUTTLE_ARC:g} deg; travel {H.J1_TRAVEL:g} deg")
    sleeve = solid("base_sleeve + ring and block", H.j1_base_sleeve())
    shuttle = solid("j1_shuttle", H.j1_shuttle())
    at = Pos(0, 0, P.J1_ROTOR_Z)
    motor = Pos(0, 0, P.J1_STATOR_Z) * rs00
    low = S._washer(P.J1_SEAT_Z, P.J1_SEAT_Z + P.AS3552_T)
    for q in (-211, -210, -209, -116, -115, 0, 115, 116, 209, 210, 211):
        sp = at * Rot(0, 0, q) * spacer
        a = H.j1_shuttle_angle(q)
        sh = at * Rot(0, 0, a) * shuttle
        say(f"  q1 {q:4d} (shuttle at {a:6.1f}): " + "; ".join((pair("spacer~shuttle", sp, sh), pair("shuttle~sleeve", sh, sleeve), pair("spacer~sleeve", sp, sleeve, gap=False), pair("shuttle~rs00_j1", sh, motor, gap=False), pair("shuttle~washer", sh, low, gap=False))))

if "j3" in which:
    say(f"J3: fold stop at q3 = {H.J3_FOLD:g}, open stop at q3 = {H.J3_OPEN:g} (sim {180 - H.J3_OPEN:g}); pads |y| {H.J3_PAD_Y[0]:g} .. {H.J3_PAD_Y[1]:g}")
    plain = K._elbow_housing()
    say("  main's housing against the two J3 plates, toward the open end (overlap mm3):")
    say("    " + "; ".join(f"q3 {q}: {sum(vol(plain, pl) for pl in H._ua_j3_plates(q)):.1f}" for q in (-10, -12, -14, -16, -18, -20)))
    housing = solid("forearm_elbow_housing + J3 pads", H.elbow_housing_stops(j4=False))
    pads = H._j3_pads()
    bb = pads.bounding_box()
    say(f"  pads: {len(pads.solids())} solids, {pads.volume / 1000:.2f} cm3, x {bb.min.X:.1f} .. {bb.max.X:.1f}, z {bb.min.Z:.1f} .. {bb.max.Z:.1f}")
    for q in (181, 180, 179.75, 179, 177.5, 172, 160, 20, H.J3_OPEN + 8, H.J3_OPEN + 2.5, H.J3_OPEN + 1, H.J3_OPEN + 0.25, H.J3_OPEN, H.J3_OPEN - 1):
        say(f"  q3 {q:6.1f}: " + "; ".join(pair(n, pl, housing) for n, pl in zip(("plate_j3_motor~housing", "plate_j3_pivot~housing"), H._ua_j3_plates(q))))
    ua = [(label, s) for label, s, _ in K.upper_arm_parts()]
    ua.append(("rs10p_j3", Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * arm._rs10p_dowel_ring()))
    say("  q3 sweep, pads against every upper-arm part and the J3 motor (largest overlap mm3, its part):")
    for q in (180, 150, 120, 90, 60, 30, 0, H.J3_OPEN):
        at = Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -q, 0) * Pos(0, 0, -P.UPPER_ARM_L)
        worst = max(((vol(pads, at * s), label) for label, s in ua), key=lambda t: t[0])
        say(f"    q3 {q:6.1f}: {worst[0]:.2f} {worst[1]}")

if "j5" in which:
    say(f"J5: stop blocks under the bridge over the bracket's two walls, cut to the bracket's sweep; nothing inside r {H.J5_SWEEP_R:g}; bracket round end r {W.BR_LOBE:g}, bridge underside {P.J6_FACE_Z - P.EL05_BODY_L - P.J6_BRIDGE_T:g} from the J5 axis")
    blocks = H._j5_blocks()
    bb = blocks.bounding_box()
    say(f"  blocks: {len(blocks.solids())} solids, {blocks.volume / 1000:.2f} cm3, x {bb.min.X:.1f} .. {bb.max.X:.1f}, |y| to {bb.max.Y:.2f}, z {bb.min.Z:.1f} .. {bb.max.Z:.1f}; each solid mm3: " + ", ".join(f"{s.volume:.0f}" for s in blocks.solids()))
    carrier = solid("wrist_j6_carrier + stop blocks", H.j6_carrier_stops())
    bracket = W.j5_bracket()
    motor = P.j5_motor_at() * arm._rs00_pocket_ring()
    plain = W.j6_carrier()
    lim = H.J5_HALF_RANGE
    say("  main's carrier against the bracket (gap mm / overlap mm3): " + "; ".join(f"q5 {q}: {pair('', plain, Rot(0, -q, 0) * Pos(0, 0, -P.J4_TO_J5) * bracket).strip()}" for q in (lim - 2, lim - 1, lim - 0.5, lim, -lim)))
    say(f"  material cut off main's carrier at the limits: {(plain - carrier).volume:.2f} mm3")
    body = [(label, Pos(0, 0, -P.WRIST_BASE_Z) * s) for label, s, _ in K.forearm_roll_parts() if label in ("forearm_body", "forearm_lid")]
    for q in (-lim, lim):
        at = Rot(0, -q, 0) * Pos(0, 0, -P.J4_TO_J5)
        say(f"  q5 {q:6.1f}: " + "; ".join(pair(f"carrier~{label}", carrier, at * s) for label, s in body))
    for q in (-lim - 1, -lim, -lim + 0.25, -lim + 1, -lim + 2.5, -lim + 8, -90, -60, 0, 60, 90, lim - 8, lim - 2.5, lim - 1, lim - 0.25, lim, lim + 1):
        at = Rot(0, -q, 0) * Pos(0, 0, -P.J4_TO_J5)  # the bracket's frame seen from the carrier's
        say(f"  q5 {q:6.2f}: " + pair("carrier~bracket", carrier, at * bracket) + "; " + pair("carrier~rs00_j5", carrier, at * motor, gap=False))

if "j6a" in which or "j6b" in which:
    el05 = arm._el05_no_pins()
    up = Pos(0, 0, H.J6_RAISE)

if "j6a" in which:
    say(f"J6 A: grub screw at {H.J6_PIN_ANGLE:g} deg, {H.J6_PIN_PROUD:g} proud; step from r {H.J6_GROOVE_R[0]:g} out through the rim of a flange r {H.J6_FLANGE_R:g} (flush with the barrel, no outer wall), z {H.J6_FLANGE_Z[0]:g} .. {H.J6_FLANGE_Z[1]:g}; everything on the rotor {H.J6_RAISE:g} further out")
    disc = solid("grip_j6_disc + flange and groove", H.j6a_disc())
    pin = H.j6a_pin()
    ring = H.j6_ring_raised()
    say("  " + pair("disc~el05_j6", disc, el05, gap=False) + "; " + pair("disc~ring", disc, ring, gap=False) + "; " + pair("ring~pin", ring, pin, gap=False))
    for q in (-91, -90, -89, -45, 0, 45, 89, 90, 91):
        say(f"  q6 {q:4d}: " + pair("disc~pin", Rot(0, 0, q) * disc, pin))

if "j6b" in which:
    say(f"J6 B: plate {H.J6_PLATE_T:g} thick with ears to r {H.J6_EAR_R:g}; tooth +/-{H.J6_TOOTH_HALF:g} deg under the +X pad; everything on the rotor {H.J6_RAISE:g} further out")
    plate = solid("j6_stop_plate", H.j6b_plate())
    ring = solid("grip_ring + tooth", H.j6b_ring())
    disc = solid("grip_j6_disc on a taller boss", H.j6b_disc())
    cam = [(label, up * s) for label, s, _ in d405_mount.parts()]
    say("  " + pair("plate~el05_j6", plate, el05) + "; " + pair("plate~disc", plate, disc, gap=False) + "; " + pair("ring~el05_j6", ring, el05, gap=False))
    for q in (-91, -90, -89, -45, 0, 45, 89, 90, 91):
        say(f"  q6 {q:4d}: " + pair("ring~plate", Rot(0, 0, q) * ring, plate) + "; " + "; ".join(pair(f"{label}~plate", Rot(0, 0, q) * s, plate, gap=False) for label, s in cam))

if "j6p" in which or "j6s" in which or "j6t" in which:
    el05 = arm._el05_no_pins()

if "j6p" in which:
    lim = H.J6P_LIMIT
    say(f"J6 P (two steel pins): grub screw at {H.J6_STOP_HOLE:g} deg, {H.J6_PIN_PROUD:g} proud; {2 * H.J6P_DOWEL_R:g} mm dowel radial in the flange at {H.J6P_DOWEL_AT:g}, z {H.J6P_DOWEL_Z:g}; limit +/-{lim:.2f} deg; raise {H.J6P_RAISE:g}")
    disc = solid("grip_j6_disc + flange, step all round, dowel bore", H.j6p_disc())
    grub, dowel, ring = H.j6p_grub(), H.j6p_dowel(), H.j6_ring_at(H.J6P_RAISE)
    say("  " + pair("disc~el05_j6", disc, el05, gap=False) + "; " + pair("disc~ring", disc, ring, gap=False) + "; " + pair("ring~grub", ring, grub) + "; " + pair("dowel~el05_j6", dowel, el05))
    for q in (-lim - 1, -lim, -lim + 1, -90, 0, 90, lim - 1, lim, lim + 1):
        say(f"  q6 {q:8.2f}: " + pair("dowel~grub", Rot(0, 0, q) * dowel, grub) + "; " + pair("disc~grub", Rot(0, 0, q) * disc, grub))

if "j6s" in which:
    say(f"J6 S (ball): {2 * H.J6S_BALL_R:g} mm ball on r {H.J6S_TRACK_R:g}; plate {H.J6S_PLATE_T:g}, gap {H.J6S_GAP:g}, flange {H.J6S_FLANGE_T:g}, grooves {H.J6S_DEPTH:g} deep, each 180 deg of ball travel; raise {H.J6S_RAISE:g}")
    plate = solid("j6_ball_plate", H.j6s_plate())
    disc = solid("grip_j6_disc + flange and groove", H.j6s_disc())
    ring = H.j6_ring_at(H.J6S_RAISE)
    say("  " + pair("plate~el05_j6", plate, el05) + "; " + pair("plate~disc", plate, disc) + "; " + pair("disc~el05_j6", disc, el05, gap=False) + "; " + pair("disc~ring", disc, ring) + "; " + pair("ring~plate", ring, plate))
    for q in (-181, -180, -179, -135, -90, -45, 0, 45, 90, 135, 179, 180, 181):
        ball, d = H.j6s_ball(H.j6s_ball_angle(q)), Rot(0, 0, q) * disc
        say(f"  q6 {q:5d} (ball at {H.j6s_ball_angle(q) % 360:5.1f}): " + pair("ball~plate", ball, plate) + "; " + pair("ball~disc", ball, d) + "; " + pair("disc~plate", d, plate, gap=False))

if "j6t" in which:
    say(f"J6 T (printed shuttle): screw at {H.J6_STOP_HOLE:g} deg, {H.J6T_PIN_PROUD:g} proud; shuttle +/-{H.J6T_HALF:g} deg, foot r {H.J6T_FOOT_R[0]:g} .. {H.J6T_FOOT_R[1]:g} z {H.J6T_FOOT_Z[0]:g} .. {H.J6T_FOOT_Z[1]:g}, tongue r {H.J6T_TONGUE_R[0]:g} .. {H.J6T_TONGUE_R[1]:g} z to {H.J6T_TONGUE_Z[1]:g}; pocket +/-{H.J6T_HALF + H.J6T_PLAY:.3f} deg; raise {H.J6T_RAISE:g}")
    disc = solid("grip_j6_disc + flange, step, pocket", H.j6t_disc())
    shuttle = solid("j6_shuttle", H.j6t_shuttle())
    bb = shuttle.bounding_box()
    say(f"  shuttle box {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
    pin, ring = H.j6t_pin(), H.j6_ring_at(H.J6T_RAISE)
    say("  " + pair("disc~el05_j6", disc, el05, gap=False) + "; " + pair("disc~ring", disc, ring, gap=False) + "; " + pair("ring~pin", ring, pin))
    for q in (-181, -180, -179, -135, -90, -45, 0, 45, 90, 135, 179, 180, 181):
        sh, d = Rot(0, 0, H.j6t_shuttle_angle(q)) * shuttle, Rot(0, 0, q) * disc
        say(f"  q6 {q:5d} (shuttle at {H.j6t_shuttle_angle(q) % 360:6.1f}): " + pair("shuttle~pin", sh, pin) + "; " + pair("shuttle~disc", sh, d) + "; " + pair("disc~pin", d, pin) + "; " + pair("shuttle~el05_j6", sh, el05))

name = "checks/hard_stop_check" + ("" if not sys.argv[1:] else "_" + "_".join(which)) + ".txt"
open(name, "w").write("\n".join(out) + "\n")
