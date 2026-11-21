#!/usr/bin/env python3
"""robstride_piper_arm_v2 — whole arm: base, turret, links, wrist, gripper joint.

`assembly` is the home pose. `build(pose)` gives any pose in params.POSES.
Running this file checks every pose for intersections and writes skeleton_check.txt.
"""

import itertools

from build123d import Box, Color, Compound, Cylinder, Pos, Rot

import links
import shoulder
import wrist
import gripper
import params as P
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


def _link_stock():
    if "ua" not in _STOCK:
        _STOCK["ua"], _STOCK["fa"] = links.upper_arm_parts(), links.forearm_parts()
        _STOCK["w4"], _STOCK["w5"] = wrist.j5_bracket_parts(), wrist.j6_carrier_parts()
        _STOCK["w6"] = gripper.j6_parts()
        _STOCK["base"], _STOCK["turret"] = shoulder.base_parts(), shoulder.turret_parts()
    return tuple(_STOCK[k] for k in ("base", "turret", "ua", "fa", "w4", "w5", "w6"))


def _labelled(shape, label: str, color: str):
    shape.label = label
    shape.color = Color(color)
    return shape


def build_motors(pose: str) -> list:
    mounts = P.motor_mounts(P.frames(**P.POSES[pose]))
    out = []
    for label, loc in mounts.items():
        kind = label.split("_")[0]
        shape = _el05_no_pins() if label == "el05_j6" else _stock(kind)
        out.append(_labelled(loc * shape, label, MOTOR_COLOR[kind]))
    return out


def build_links(pose: str) -> list:
    f = P.frames(**P.POSES[pose])
    base, turret, ua, fa, w4, w5, w6 = _link_stock()
    out = [_labelled(f["L0"] * s, label, color) for label, s, color in base]  # fixed to the table
    out += [_labelled(f["L1"] * Pos(0, 0, P.J2_AXIS_Z) * s, label, color) for label, s, color in turret]  # on J1's output
    out += [_labelled(f["L2"] * s, label, color) for label, s, color in ua]  # carries the J2 motor's body
    out += [_labelled(f["L3F"] * s, label, color) for label, s, color in fa]  # fixed to J3's output
    out += [_labelled(f["L4"] * s, label, color) for label, s, color in w4]  # on J4's output
    out += [_labelled(f["L5"] * s, label, color) for label, s, color in w5]  # on J5's output
    out += [_labelled(f["L6"] * s, label, color) for label, s, color in w6]  # on J6's output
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

    # Gripper placeholders only: rail line and the two fingers at full opening.
    half = P.JAW_OPEN_MM / 2 + 5
    jaw_z = P.RAIL_PLANE_Z + P.JAW_L / 2
    gripper_ref = Compound(
        children=[
            _labelled(f["L6"] * Pos(0, 0, P.RAIL_PLANE_Z) * Box(160, 7, 5), "ref_rail_160", "Goldenrod"),
            _labelled(f["L6"] * Pos(half, 0, jaw_z) * Box(10, 22, P.JAW_L), "ref_jaw_a", "Peru"),
            _labelled(f["L6"] * Pos(-half, 0, jaw_z) * Box(10, 22, P.JAW_L), "ref_jaw_b", "Peru"),
        ]
    )
    gripper_ref.label = "gripper_reference"

    table = _labelled(Pos(0, 0, -1) * Box(200, 200, 2), "ref_table", "Gainsboro")
    asm = Compound(children=[printed, motors, axes, gripper_ref, table])
    asm.label = "robstride_piper_arm_v2"
    return asm


assembly = build("home")


def check_clashes(threshold_mm3: float = 0.5) -> int:
    """Pairwise intersection volume between all motors and printed parts in every pose."""
    clashes = 0
    for pose in P.POSES:
        parts = build_motors(pose) + build_links(pose)
        found = []
        for a, b in itertools.combinations(parts, 2):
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

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        print(f"J2 axis height            : {P.J2_AXIS_Z:.1f} mm")
        print(f"J4 output -> J5 axis      : {P.J4_TO_J5:.1f} mm")
        print(f"J5 axis -> rail plane     : {P.J5_AXIS_TO_RAIL:.1f} mm (includes {P.CRANK_GAP_EST:.0f} mm estimate)")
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
    with open("skeleton_check.txt", "w") as fh:
        fh.write(buf.getvalue())
