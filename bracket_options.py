"""Sketches only (not used by the arm): three ways to add volume under the wrist bracket's end walls."""
from build123d import Box, Cone, Pos

import links as K
import params as P
import wrist as W


def build(opt):
    a, z0, hx = P.J4_TO_J5, P.J4_SPACER_T, W.BR_LOBE
    y_out, y_in = W.Y_NEG - W.WALL_T, W.Y_NEG
    yp_in, yp_out = W.Y_POS, W.Y_POS + W.WALL_POS_T
    part = W.j5_bracket()
    for ya, yb, y_face, s in ((y_out, y_in, y_out, -1), (yp_in, yp_out, yp_out, 1)):
        fill = Pos(0, (ya + yb) / 2, (z0 + a) / 2) * Box(2 * hx, yb - ya, a - z0)  # block under the wall
        if opt in ("A", "B"):
            r = 12.0 if opt == "A" else abs(y_face) - hx  # B: just enough to land on the 57 mm circle
            r = min(r, yb - ya) if opt == "A" else r
            corner = Pos(0, y_face - s * r / 2, z0 + r / 2) * Box(2 * hx + 2, r, r)
            fill = fill - (corner - K._cyl_x(r, -hx - 2, hx + 2, y_face - s * r, z0 + r))
        else:  # C: keep the face on J4 a 57 mm circle; the fill flares out from it at 45 deg
            h = a - z0
            fill = fill & (Pos(0, 0, z0 + h / 2) * Cone(hx, hx + h, h))
        fill = fill - K._cyl_y(hx, ya - 1, yb + 1, 0, a)  # only the wedge OUTSIDE the wall's own circle: keeps every hole open
        part = part + fill
    return part
