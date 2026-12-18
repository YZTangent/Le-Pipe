"""Render helper (PROTOTYPE): J6 to +/-180, two drafts. CONCEPT = "p": two steel pins (+/-173.8). "s": a ball in two half-grooves (+/-180).
Left: J6 with what is fixed to it. Middle: the disc turned over. Right: assembled at the + limit, a wedge cut out of disc and ring over the stop."""
from build123d import Color, Compound, Pos, Rot

from parts import hard_stops as H
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401
from lib.robstride_el05 import robstride_el05

CONCEPT = "p"
PITCH = 68.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


def build(concept=CONCEPT):
    motor, out, at = robstride_el05(), [], Pos(2 * PITCH, 0, 0)
    if concept == "p":
        disc, ring, grub, dowel, q = H.j6p_disc(), H.j6_ring_at(H.J6P_RAISE), H.j6p_grub(), H.j6p_dowel(), H.J6P_LIMIT
        window = H._wedge(H.J6_STOP_HOLE - 40, H.J6_STOP_HOLE + 40, -5, 40)
        flip = Pos(PITCH, 0, 12) * Rot(180, 0, 0)
        out += [_c(Pos(0, 0, 0) * motor, "el05_j6_bare", "SlateGray"), _c(Pos(0, 0, 0) * grub, "grub_screw_bare", "Red")]
        out += [_c(flip * disc, "grip_j6_disc_turned_over", "Tomato"), _c(flip * dowel, "dowel_turned_over", "Yellow")]
        out += [_c(at * motor, "el05_j6", "SlateGray"), _c(at * grub, "grub_screw", "Red"), _c(at * Rot(0, 0, q) * dowel, "dowel", "Yellow"),
                _c(at * (Rot(0, 0, q) * disc - window), "grip_j6_disc", "Tomato"), _c(at * (Rot(0, 0, q) * ring - window), "grip_ring", "Goldenrod")]
    elif concept == "t":
        # Left: J6, its screw, the shuttle against the screw as at q6 = +180 (disc off). Middle: the disc turned over, the shuttle at
        # the end of its pocket. Front: the shuttle alone, four times its size. Right: assembled at +180.
        from build123d import scale
        disc, ring, pin, shuttle, q = H.j6t_disc(), H.j6_ring_at(H.J6T_RAISE), H.j6t_pin(), H.j6t_shuttle(), 180.0
        a = H.j6t_shuttle_angle(q)
        flip = Pos(PITCH, 0, 12) * Rot(180, 0, 0)
        out += [_c(Pos(0, 0, 0) * motor, "el05_j6_bare", "SlateGray"), _c(Pos(0, 0, 0) * pin, "screw_bare", "Red"), _c(Rot(0, 0, a) * shuttle, "j6_shuttle_on_screw", "Lime")]
        out += [_c(flip * disc, "grip_j6_disc_turned_over", "Tomato"), _c(flip * Rot(0, 0, H.J6T_POCKET_AT - H.J6T_PLAY) * shuttle, "j6_shuttle_in_pocket", "Lime")]
        out += [_c(Pos(PITCH, -55, 0) * scale(Pos(-20.2, 0, 0) * shuttle, 4), "j6_shuttle_x4", "Lime")]
        out += [_c(at * motor, "el05_j6", "SlateGray"), _c(at * pin, "screw", "Red"), _c(at * Rot(0, 0, a) * shuttle, "j6_shuttle", "Lime"),
                _c(at * Rot(0, 0, q) * disc, "grip_j6_disc", "Tomato"), _c(at * Rot(0, 0, q) * ring, "grip_ring", "Goldenrod")]
    else:
        disc, ring, plate, q = H.j6s_disc(), H.j6_ring_at(H.J6S_RAISE), H.j6s_plate(), 180.0
        a = H.j6s_ball_angle(q)
        window = H._wedge(a - 40, a + 40, H.J6S_PLATE_T + 0.01, 40)
        flip = Pos(PITCH, 0, 14) * Rot(180, 0, 0)
        out += [_c(Pos(0, 0, 0) * motor, "el05_j6_bare", "SlateGray"), _c(Pos(0, 0, 0) * plate, "ball_plate_bare", "DeepSkyBlue"), _c(H.j6s_ball(H.J6S_GROOVE_AT - 90), "ball_bare", "Red")]
        out += [_c(flip * disc, "grip_j6_disc_turned_over", "Tomato")]
        out += [_c(at * motor, "el05_j6", "SlateGray"), _c(at * plate, "ball_plate", "DeepSkyBlue"), _c(at * H.j6s_ball(a), "ball", "Red"),
                _c(at * (Rot(0, 0, q) * disc - window), "grip_j6_disc", "Tomato"), _c(at * (Rot(0, 0, q) * ring - window), "grip_ring", "Goldenrod")]
    asm = Compound(children=out)
    asm.label = f"hard_stop_j6_180_{concept}"
    return asm


assembly = build()
