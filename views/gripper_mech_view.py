"""Render helper and overlap check: gripper mechanism on its motor. OPENING = jaw gap in mm
(default params.GRIP_DEFAULT_OPEN: closed)."""
import math
import os

from build123d import Color, Compound, Rot

from parts import gripper_mech as M
import params as P
import lib.mgn7c_linear_guide  # noqa: F401  (named here so the sandbox bundler ships it; it only follows the entry script's imports into lib/)
from lib.robstride_el05 import robstride_el05

OPENING = float(os.environ.get("OPENING", str(P.GRIP_DEFAULT_OPEN)))


def build(opening: float = OPENING) -> Compound:
    motor = Rot(0, 0, M.MOTOR_ANGLE) * robstride_el05()
    motor.label, motor.color = "el05_grip", Color("DimGray")
    children = [motor]
    for label, solid, color in M.parts(opening):
        solid.label, solid.color = label, Color(color)
        children.append(solid)
    asm = Compound(children=children)
    asm.label = "gripper_mechanism"
    return asm


def check() -> None:
    """Print the linkage numbers and every pair of parts that overlaps, at five openings."""
    print(f"crank radius {M.CRANK_R}, rod {M.ROD_L:.2f}, crank angle {M.PHI_OPEN:.1f} (open) .. {M.PHI_CLOSED:.1f} (closed)")
    for opening in (0.0, 26.0, 52.5, 79.0, M.JAW_OPEN):
        phi = M.phi_at(opening)
        d = 1e-3  # mm of jaw travel per radian of crank, by finite difference
        gain = (M.stroke_at(phi - d) - M.stroke_at(phi + d)) / (2 * math.radians(d))
        force = 1.8 / (2 * gain / 1000)
        print(f"opening {opening:6.1f} (between pads {max(opening - 2 * (M.PAD_T - M.PAD_SINK), 0):5.1f}): crank {phi:6.1f} deg, grip force at 1.8 N.m = {force:5.1f} N")
        solids = [(label, solid) for label, solid, _ in M.parts(opening)] + [("el05_grip", Rot(0, 0, M.MOTOR_ANGLE) * robstride_el05())]
        for i in range(len(solids)):
            for j in range(i + 1, len(solids)):
                a, b = solids[i], solids[j]
                if a[0].startswith("grip_pad") and b[0].startswith("grip_pad"):
                    continue  # the two rubber pads press on each other when closed
                ba, bb = a[1].bounding_box(), b[1].bounding_box()
                if not ba.intersects(bb):
                    continue
                common = a[1] & b[1]
                vol = common.volume if common is not None else 0.0
                if vol > 0.01:
                    print(f"   OVERLAP {a[0]} / {b[0]}: {vol:.2f} mm3")
    # Open stop: the crank lands on the carrier's two gussets at full open and cannot turn further.
    carrier = M.carrier()
    for label, phi in (("full open", M.PHI_OPEN), ("1 mm short of full open", M.phi_at(M.JAW_OPEN - 1.0)), ("1 deg past full open", M.PHI_OPEN - 1.0)):
        crank = Rot(0, 0, -phi) * M.crank()
        common = crank & carrier
        vol = common.volume if common is not None else 0.0
        print(f"open stop, crank {phi:6.2f} deg ({label}): gap to the carrier {crank.distance_to(carrier):.3f} mm, overlap {vol:.2f} mm3")


assembly = build()

if __name__ == "__main__":
    check()
