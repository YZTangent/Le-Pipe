"""MGN7 rail and MGN7C carriage, envelope models for the gripper prototype.

Dimensions are the HIWIN MG-series catalogue values for MGN7C / MGN7R as I remember them;
NOT yet checked against the catalogue PDF. The rail and carriage outlines agree with the
Maker Arm meshes (rail 160 x 7 x 4.8, carriage 22.5 x 17, top 8 mm above the rail seat).

Frame: origin at the middle of the rail's underside, X along the rail, Z up.
"""

from build123d import Box, Cylinder, Pos

RAIL_W, RAIL_H = 7.0, 4.8
RAIL_PITCH, RAIL_END = 15.0, 5.0  # hole pitch, first hole from the rail end
RAIL_HOLE_R, RAIL_CBORE_R, RAIL_CBORE_H = 1.2, 2.1, 2.3  # M2

CAR_L, CAR_W = 22.5, 17.0
CAR_TOP, CAR_GAP = 8.0, 1.5  # carriage top and underside, above the rail seat
CAR_HOLES_XY = [(sx * 4.0, sy * 6.0) for sx in (-1, 1) for sy in (-1, 1)]  # 4 x M2, 8 along x 12 across
CAR_HOLE_R, CAR_HOLE_DEPTH = 1.0, 2.5


def rail_hole_xs(length: float) -> list[float]:
    n = int(round((length - 2 * RAIL_END) / RAIL_PITCH)) + 1
    return [-length / 2 + RAIL_END + RAIL_PITCH * k for k in range(n)]


def mgn7_rail(length: float = 160.0):
    rail = Pos(0, 0, RAIL_H / 2) * Box(length, RAIL_W, RAIL_H)
    for x in rail_hole_xs(length):
        rail = rail - Pos(x, 0, RAIL_H / 2) * Cylinder(RAIL_HOLE_R, RAIL_H + 2)
        rail = rail - Pos(x, 0, RAIL_H - RAIL_CBORE_H / 2 + 0.5) * Cylinder(RAIL_CBORE_R, RAIL_CBORE_H + 1)
    return rail


def mgn7c_carriage():
    """Centred on x = 0; slide it with Pos(x, 0, 0)."""
    h = CAR_TOP - CAR_GAP
    car = Pos(0, 0, CAR_GAP + h / 2) * Box(CAR_L, CAR_W, h)
    car = car - Pos(0, 0, (RAIL_H + 0.3) / 2) * Box(CAR_L + 2, RAIL_W + 0.5, RAIL_H + 0.3)  # slot over the rail
    for x, y in CAR_HOLES_XY:
        car = car - Pos(x, y, CAR_TOP - CAR_HOLE_DEPTH / 2 + 0.5) * Cylinder(CAR_HOLE_R, CAR_HOLE_DEPTH + 1)
    return car
