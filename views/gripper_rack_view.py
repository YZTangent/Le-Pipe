"""Render helper and overlap/kinematics check for the rack-and-pinion gripper prototype.

OPENING env var sets jaw gap in mm (default 52.5 mm mid-open, or pass 0 / 105).
EXPLODE env var (mm) lifts fingers, rack-blocks, carriages, rail, and pinion along Z for inspection.
"""
import math
import os

from build123d import Color, Compound, Cylinder, Pos, Rot

from parts import gripper_rack as M
import lib.mgn7c_linear_guide  # noqa: F401
from lib.robstride_el05 import robstride_el05

OPENING = float(os.environ.get("OPENING", "52.5"))
EXPLODE = float(os.environ.get("EXPLODE", "0.0"))

EXPLODE_Z = {
    "grip_carrier": 0.0,
    "grip_pinion": 0.6,
    "mgn7_rail": 1.4,
    "mgn7c_carriage_a": 2.0,
    "mgn7c_carriage_b": 2.0,
    "grip_rack_block_a": 2.8,
    "grip_rack_block_b": 2.8,
    "grip_finger_a": 4.0,
    "grip_finger_b": 4.0,
    "grip_pad_a": 4.0,
    "grip_pad_b": 4.0,
    "grip_end_block_a": 0.0,
    "grip_end_block_b": 0.0,
}


def build(opening: float = OPENING, explode: float = EXPLODE) -> Compound:
    motor = Rot(0, 0, M.MOTOR_ANGLE) * robstride_el05()
    motor.label, motor.color = "el05_grip", Color("DimGray")
    children = [motor]
    for label, solid, color in M.parts(opening):
        dz = explode * EXPLODE_Z.get(label, 0.0)
        s = Pos(0, 0, dz) * solid if dz else solid
        s.label, s.color = label, Color(color)
        children.append(s)
    asm = Compound(children=children)
    asm.label = "gripper_rack_prototype"
    return asm


def check() -> int:
    """Verify validity, gear mesh clearance, and pairwise intersections across the full stroke."""
    force_cont = 1.8 / (2.0 * M.R_PITCH / 1000.0)
    force_peak = 6.0 / (2.0 * M.R_PITCH / 1000.0)
    print(f"=== Rack-and-Pinion Gripper Prototype Check ===")
    print(f"Module {M.GEAR_MOD} mm, Pinion {M.PINION_TEETH}T (r_p={M.R_PITCH:.2f}, r_a={M.R_ADD:.2f}, r_f={M.R_ROOT:.3f} mm)")
    print(f"Rack {M.RACK_TEETH}T, backlash={M.GEAR_BACKLASH:.2f} mm, Y_back={M.Y_RACK_BACK:.2f} mm")
    print(f"Z stackup: ring={M.Z_RING:.1f}, racks={M.Z_GEAR0:.1f}..{M.Z_GEAR1:.1f}, pinion teeth={M.Z_TEETH0:.1f}..{M.Z_GEAR1:.1f}, rail_seat={M.Z_SEAT:.1f}, car_top={M.Z_CAR_TOP:.1f}, finger_base={M.Z_BLOCK1:.1f} mm")
    print(f"Force (constant across stroke): {force_cont:.1f} N @ 1.8 Nm cont, {force_peak:.1f} N @ 6.0 Nm peak")
    print(f"Pinion rotation for 0..{M.JAW_OPEN:.1f} mm: 0.0 .. {M.pinion_angle_deg(M.JAW_OPEN):.1f} deg")

    # 1. Static rotor-fit check (pinion vs full EL05 including its 3 protruding dowel pins)
    motor_full = robstride_el05()
    pinion_0 = Rot(0, 0, -M.PINION_HOLE_CLOCK) * M.pinion()  # the pinion's rotor pattern is turned against its teeth: turned back, its pin pockets sit on the motor model's pins
    pin_common = pinion_0 & motor_full
    pin_vol = pin_common.volume if pin_common is not None else 0.0
    print(f"rotor-fit check (pinion on EL05 w/ dowel pins): overlap = {pin_vol:.4f} mm3")

    # 2. Full-stroke check (strip rotor dowel pins from static motor model, as in arm.py, since rotor turns with pinion)
    motor_no_pins = Rot(0, 0, M.MOTOR_ANGLE) * (motor_full - Pos(0, 0, 5.0) * Cylinder(20.0, 10.0))
    total_overlaps = 1 if pin_vol > 0.01 else 0
    for opening in (0.0, 26.25, 52.5, 78.75, M.JAW_OPEN):
        theta = M.pinion_angle_deg(opening)
        solids = [(label, solid) for label, solid, _ in M.parts(opening)] + [("el05_grip", motor_no_pins)]
        if opening == 0.0:
            for label, solid in solids:
                bb = solid.bounding_box()
                print(
                    f"  part {label:20s}: solids={len(solid.solids())} valid={solid.is_valid} "
                    f"size={bb.max.X - bb.min.X:.1f} x {bb.max.Y - bb.min.Y:.1f} x {bb.max.Z - bb.min.Z:.1f}"
                )
        pose_overlaps = []
        for i in range(len(solids)):
            for j in range(i + 1, len(solids)):
                a, b = solids[i], solids[j]
                if a[0].startswith("grip_pad") and b[0].startswith("grip_pad"):
                    continue
                ba, bb = a[1].bounding_box(), b[1].bounding_box()
                if not ba.intersects(bb):
                    continue
                common = a[1] & b[1]
                vol = common.volume if common is not None else 0.0
                if vol > 0.01:
                    pose_overlaps.append((a[0], b[0], vol))
        smap = dict(solids)
        d_pa = smap["grip_pinion"].distance_to(smap["grip_rack_block_a"])
        d_pb = smap["grip_pinion"].distance_to(smap["grip_rack_block_b"])
        d_pc = smap["grip_pinion"].distance_to(smap["grip_carrier"])
        d_pr = smap["grip_pinion"].distance_to(smap["mgn7_rail"])
        d_ac = smap["grip_rack_block_a"].distance_to(smap["grip_carrier"])
        d_ab = smap["grip_rack_block_a"].distance_to(smap["grip_rack_block_b"])
        status = "OK" if not pose_overlaps else f"OVERLAP ({len(pose_overlaps)})"
        print(
            f"opening {opening:6.2f} mm (theta={theta:6.1f} deg): {status} | "
            f"gaps: pin-rack=({d_pa:.3f},{d_pb:.3f}) pin-car={d_pc:.2f} pin-rail={d_pr:.2f} "
            f"rackA-carrier={d_ac:.2f} rackA-B={d_ab:.2f} mm"
        )
        for x, y, v in pose_overlaps:
            print(f"   OVERLAP {x} / {y}: {v:.3f} mm3")
            total_overlaps += 1
    print(f"TOTAL OVERLAPS: {total_overlaps}")
    return total_overlaps


assembly = build()

if __name__ == "__main__":
    rc = check()
    raise SystemExit(1 if rc else 0)
