#!/usr/bin/env python3
"""robstride_piper_arm_v2 — whole arm: base, turret, links, wrist, gripper joint, camera mount, gripper.

`assembly` is the home pose. `build(pose)` gives any pose in params.POSES.
Running this file checks every pose for intersections and writes skeleton_check.txt.
"""

import itertools

from build123d import Box, Color, Compound, Cylinder, Pos, Rot

from parts import links
from parts import shoulder
from parts import wrist
from parts import d405_mount
from parts import gripper
from parts import gripper_mech
import lib.mgn7c_linear_guide  # noqa: F401  (named here so the sandbox bundler ships it)
import params as P
import lib.robstride_rs00 as RS00
from lib.robstride_el05 import robstride_el05
from lib.robstride_rs00 import robstride_rs00
from lib.robstride_rs10p import robstride_rs10p

MOTOR_FN = {"rs00": robstride_rs00, "rs10p": robstride_rs10p, "el05": robstride_el05}
MOTOR_COLOR = {"rs00": "DimGray", "rs10p": "DarkSlateGray", "el05": "SlateGray"}
_STOCK = {}


def _stock(kind: str):
    if kind not in _STOCK:
        _STOCK[kind] = MOTOR_FN[kind]()
    return _STOCK[kind]


def _el05_no_pins():
    """EL05 without the three pins on its rotor. The motor models do not turn their rotors, so
    at any J6 angle other than 0 the pins would falsely cut into the face plate that in reality
    turns with them. roll_check.py shows the pins are the only overlap, and none at q6 = 0."""
    if "el05_no_pins" not in _STOCK:
        _STOCK["el05_no_pins"] = _stock("el05") - Pos(0, 0, 5.0) * Cylinder(20.0, 10.0)
    return _STOCK["el05_no_pins"]


def _rs00_pocket_ring():
    """RS00 with the ring its three rotor pockets sweep (r 6.5 .. 16, 3.3 mm deep) cut away. For
    J5 only: the spacer's lugs sit in those pockets and turn with the rotor, but the motor model
    does not turn its rotor, so at any J5 angle other than 0 the lugs would falsely cut into the
    rotor between the pockets. j5_fit_check.py checks the lugs against the real pockets at q5 = 0."""
    if "rs00_pocket_ring" not in _STOCK:
        d = RS00.ROTOR_POCKET_DEPTH
        ring = Cylinder(RS00.ROTOR_POCKET_R_OUT, d) - Cylinder(RS00.ROTOR_POCKET_R_IN, d)
        _STOCK["rs00_pocket_ring"] = _stock("rs00") - Pos(0, 0, RS00.ROTOR_FACE_Z - d / 2) * ring
    return _STOCK["rs00_pocket_ring"]


def _link_stock():
    if "ua" not in _STOCK:
        _STOCK["ua"], _STOCK["fa"] = links.upper_arm_parts(), links.forearm_parts()
        _STOCK["fr"] = links.forearm_roll_parts()
        # No spacer under the wrist bracket any more: the roll body's end piece reaches up to its floor.
        _STOCK["w4"] = [p for p in wrist.j5_bracket_parts() if p[0] != "wrist_j4_spacer"]
        _STOCK["w5"] = wrist.j6_carrier_parts()
        _STOCK["w6"] = gripper.j6_parts() + d405_mount.parts()  # joint, then the camera mount on the ring's -X pad
        _STOCK["grip"] = gripper_mech.parts()  # jaws at params.GRIP_DEFAULT_OPEN (closed)
        _STOCK["grip_open"] = gripper_mech.parts(gripper_mech.JAW_OPEN)  # for the clash check only
        _STOCK["base"], _STOCK["turret"] = shoulder.base_parts(), shoulder.turret_parts()
    return tuple(_STOCK[k] for k in ("base", "turret", "ua", "fa", "fr", "w4", "w5", "w6", "grip"))


def _labelled(shape, label: str, color: str):
    shape.label = label
    shape.color = Color(color)
    return shape


def build_motors(pose: str) -> list:
    mounts = P.motor_mounts(P.frames(**P.POSES[pose]))
    out = []
    for label, loc in mounts.items():
        kind = label.split("_")[0]
        shape = _el05_no_pins() if kind == "el05" else _stock(kind)  # J6 and gripper: both rotors carry a part that turns
        if label == "rs00_j5":
            shape = _rs00_pocket_ring()  # the J5 spacer's lugs turn with the rotor
        out.append(_labelled(loc * shape, label, MOTOR_COLOR[kind]))
    return out


GRIP_MOVING = ("grip_crank", "grip_rod", "mgn7c_carriage", "grip_jaw_block", "grip_finger", "grip_pad")


def build_links(pose: str, jaws_open: bool = False) -> list:
    f = P.frames(**P.POSES[pose])
    base, turret, ua, fa, fr, w4, w5, w6, grip = _link_stock()
    if jaws_open:
        grip = _STOCK["grip_open"]
    out = [_labelled(f["L0"] * s, label, color) for label, s, color in base]  # fixed to the table
    out += [_labelled(f["L1"] * Pos(0, 0, P.J2_AXIS_Z) * s, label, color) for label, s, color in turret]  # on J1's output
    out += [_labelled(f["L2"] * s, label, color) for label, s, color in ua]  # carries the J2 motor's body
    out += [_labelled(f["L3F"] * s, label, color) for label, s, color in fa]  # fixed to J3's output
    roll = f["L4"] * Pos(0, 0, -P.WRIST_BASE_Z)  # L3F turned by q4 about the forearm axis
    out += [_labelled(roll * s, label, color) for label, s, color in fr]  # on J4's output
    out += [_labelled(f["L4"] * s, label, color) for label, s, color in w4]  # on the roll body's far end
    out += [_labelled(f["L5"] * s, label, color) for label, s, color in w5]  # on J5's output
    out += [_labelled(f["L6"] * s, label, color) for label, s, color in w6]  # on J6's output
    # Gripper motor's output face; the rail carrier is fixed to that motor, rail turned by GRIP_RAIL_CLOCK.
    at_grip = f["L6"] * Pos(0, 0, P.GRIP_FACE_Z) * Rot(0, 0, P.GRIP_RAIL_CLOCK)
    out += [_labelled(at_grip * s, label, color) for label, s, color in grip]
    return out


def build(pose: str = "home") -> Compound:
    f = P.frames(**P.POSES[pose])
    motors = Compound(children=build_motors(pose))
    motors.label = "actuators"
    printed = Compound(children=build_links(pose))
    printed.label = "printed_links"

    def axis(label, loc, length=150.0):
        return _labelled(loc * Cylinder(1.2, length), label, "OrangeRed")

    y_axis = Rot(90, 0, 0)
    axes = Compound(
        children=[
            axis("axis_j1", f["L0"] * Pos(0, 0, 60), 160),
            axis("axis_j2", f["L1"] * Pos(0, 0, P.J2_AXIS_Z) * y_axis),
            axis("axis_j3", f["L2"] * Pos(0, 0, P.UPPER_ARM_L) * y_axis),
            axis("axis_j4", f["L3F"] * Pos(0, 0, P.FOREARM_L / 2), P.FOREARM_L),
            axis("axis_j5", f["L4"] * Pos(0, 0, P.J4_TO_J5) * y_axis),
            axis("axis_j6", f["L5"] * Pos(0, 0, P.J6_FACE_Z + 60), 200),
        ]
    )
    axes.label = "joint_axes"

    table = _labelled(Pos(0, 0, -1) * Box(200, 200, 2), "ref_table", "Gainsboro")
    asm = Compound(children=[printed, motors, axes, table])
    asm.label = "robstride_piper_arm_v2"
    return asm


assembly = build("home")


def check_clashes(threshold_mm3: float = 0.5) -> int:
    """Pairwise intersection volume between all motors and printed parts in every pose.
    The gripper is checked twice: jaws closed (as drawn) against everything, then its moving
    parts with the jaws fully open against everything (reported with '(open)')."""
    clashes = 0
    for pose in P.POSES:
        parts = build_motors(pose) + build_links(pose)
        moving = lambda p: p.label.startswith(GRIP_MOVING)  # noqa: E731
        opened = [p for p in build_links(pose, jaws_open=True) if moving(p)]
        for p in opened:
            p.label += " (open)"
        fixed = [p for p in parts if not moving(p)]
        pairs = list(itertools.combinations(parts, 2))
        pairs += [(a, b) for a in opened for b in fixed] + list(itertools.combinations(opened, 2))
        found = []
        for a, b in pairs:
            if a.label.startswith("grip_pad") and b.label.startswith("grip_pad"):
                continue  # the two rubber pads press on each other when the jaws are closed
            ba, bb = a.bounding_box(), b.bounding_box()
            if any(
                lo_a > hi_b or lo_b > hi_a
                for lo_a, hi_a, lo_b, hi_b in zip(ba.min, ba.max, bb.min, bb.max)
            ):
                continue
            common = a & b
            vol = common.volume if common is not None else 0.0
            if vol > threshold_mm3:
                found.append((a.label, b.label, vol))
        clashes += len(found)
        status = "CLASH " + "; ".join(f"{x}~{y} {v:.0f} mm3" for x, y, v in found) if found else "clear"
        print(f"pose {pose:10s}: {status}")
    return clashes


if __name__ == "__main__":
    import contextlib
    import io
    import os

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        print(f"J2 axis height            : {P.J2_AXIS_Z:.1f} mm")
        print(f"J4 rotor face (from J3)   : {P.J4_ROTOR_Z:.1f} mm")
        print(f"Wrist frame -> J5 axis    : {P.J4_TO_J5:.1f} mm")
        print(f"J5 axis -> rail seat      : {P.J5_AXIS_TO_RAIL:.1f} mm")
        print(f"J5 axis -> fingertips     : {P.J6_FACE_Z + P.GRIP_FACE_Z + gripper_mech.Z_BLOCK1 + P.JAW_L:.1f} mm")
        print(f"Elbow offset              : {P.ELBOW_OFFSET:.1f} mm")
        for group in _link_stock():
            for label, s, _ in group:
                bb = s.bounding_box()
                print(
                    f"{label:28s} solids={len(s.solids())} valid={s.is_valid} "
                    f"size={bb.max.X - bb.min.X:.1f} x {bb.max.Y - bb.min.Y:.1f} x {bb.max.Z - bb.min.Z:.1f}"
                )
        n = check_clashes()
        print(f"CLASHES (motors + printed parts): {n}")
    print(buf.getvalue())
    os.makedirs("checks", exist_ok=True)  # checks/ was missing in the sandbox when this script was the one run
    with open("checks/skeleton_check.txt", "w") as fh:
        fh.write(buf.getvalue())
