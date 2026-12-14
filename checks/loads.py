"""Static loads: what each joint holds against gravity in every pose. Writes checks/loads.txt.

Masses: motors from their spec sheets (lib/*_spec.json); printed parts = model volume x PETG
density x SOLID_FRACTION (a guess, not a slicer number), but for wrist_j5_rest_ring, counted as solid TPU; rail and carriages from the HIWIN
catalogue as remembered. Not counted: screws, nuts, bearings, cables, plugs.
Joint k holds every part on link k and beyond. Arm still, gravity along -Z, no friction.
"""

import os

from build123d import CenterOf, Pos, Rot, Vector

import arm
import params as P
from parts import gripper_rack
import lib.mgn7c_linear_guide  # noqa: F401  (named here so the sandbox bundler ships it)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

G = 9.81
PETG = 1.27e-6  # kg / mm3
TPU = 1.21e-6  # kg / mm3, printed solid (wrist_j5_rest_ring)
SOLID_FRACTION = 0.7  # guess: thick walls, some infill
MOTOR = {  # kind: (kg, centre of mass z in the motor's frame, rated N.m, peak N.m)  from lib/*_spec.json
    "rs00": (0.310, -24.5, 5.0, 14.0),
    "rs10p": (0.460, -29.2, 14.0, 42.0),
    "el05": (0.242, -21.5, 1.8, 6.0),
}
RAIL_KG_PER_M, CARRIAGE_KG = 0.22, 0.010  # HIWIN MGN7 / MGN7C, from memory
PAYLOADS = (0.0, 0.5, 1.0)  # kg at the fingertips

# Link index of each frame group, in arm._link_stock() order: base, turret, upper arm, forearm (fixed), forearm (turning), L4, L5, L6, gripper
GROUP_LINK = (0, 1, 2, 3, 4, 4, 5, 6, 6)
STEEL = 7.85e-6  # kg / mm3
D405_KG = 0.060  # Intel RealSense D405, from memory of its datasheet (not checked)
AXK_CAGE_KG = 0.008  # AXK3552 needle cage: a guess
AXK_KG = 0.026  # AXK3552 + two AS3552 washers: steel volume of the washers + the cage
MOTOR_LINK = {"rs00_j1": 0, "rs10p_j2": 2, "rs10p_j3": 2, "rs00_j4": 3, "rs00_j5": 4, "el05_j6": 5, "el05_grip": 6}
JOINT_MOTOR = {1: "rs00", 2: "rs10p", 3: "rs10p", 4: "rs00", 5: "rs00", 6: "el05"}


def part_mass(label: str, shape) -> float:
    if label.startswith("mgn7_rail"):
        return RAIL_KG_PER_M * gripper_rack.RAIL_L / 1000.0
    if label.startswith("mgn7c_carriage"):
        return CARRIAGE_KG
    if label.startswith("d405_camera"):
        return D405_KG
    if label.startswith("axk3552_j4"):  # drawn as one ring: cage and both washers
        return AXK_KG
    if label.startswith("axk3552"):  # J1: the needle cage alone
        return AXK_CAGE_KG
    if label.startswith("as3552"):  # J1: a steel washer
        return shape.volume * STEEL
    if label == "wrist_j5_rest_ring":
        return shape.volume * TPU
    return shape.volume * PETG * SOLID_FRACTION


def local_items() -> list:
    """(label, kg, centre of mass in its group's frame, group number), built once."""
    out = []
    for g, group in enumerate(arm._link_stock()):
        for label, shape, _ in group:
            out.append((label, part_mass(label, shape), shape.center(CenterOf.MASS), g))
    return out


def group_frames(f: dict) -> list:
    """World placement of each group, the same as arm.build_links uses."""
    return [
        f["L0"],
        f["L1"] * Pos(0, 0, P.J2_AXIS_Z),
        f["L2"],
        f["L3F"],
        f["L4"] * Pos(0, 0, -P.WRIST_BASE_Z),
        f["L4"],
        f["L5"],
        f["L6"],
        f["L6"] * Pos(0, 0, P.GRIP_FACE_Z) * Rot(0, 0, P.GRIP_RAIL_CLOCK),
    ]


def at(loc, v) -> Vector:
    return (loc * Pos(v.X, v.Y, v.Z)).position


def masses(pose: dict, items: list) -> list:
    """(label, kg, world centre of mass, link index) for every part and motor."""
    f = P.frames(**pose)
    gf = group_frames(f)
    out = [(label, kg, at(gf[g], c), GROUP_LINK[g]) for label, kg, c, g in items]
    for label, loc in P.motor_mounts(f).items():
        kg, cz = MOTOR[label.split("_")[0]][:2]
        out.append((label, kg, at(loc, Vector(0, 0, cz)), MOTOR_LINK[label]))
    return out


def joints(pose: dict) -> dict:
    """joint number: (point on the axis, unit axis). J4's point is its rotor face."""
    f = P.frames(**pose)
    y, z = Vector(0, 1, 0), Vector(0, 0, 1)
    spec = {1: ("L1", z), 2: ("L2", y), 3: ("L3", y), 4: ("L4", z), 5: ("L5", y), 6: ("L6", z)}
    out = {k: (f[name].position, at(f[name], ax) - f[name].position) for k, (name, ax) in spec.items()}
    out[4] = (at(f["L3F"], Vector(0, 0, P.J4_ROTOR_Z)), out[4][1])  # J4's rotor face, back at the elbow
    return out


def fingertip(pose: dict) -> Vector:
    f = P.frames(**pose)
    return at(f["L6"], Vector(0, 0, P.GRIP_FACE_Z + gripper_rack.Z_BLOCK1 + P.JAW_L))


def moment(mass_list: list, first_link: int, origin: Vector, payload: float, tip: Vector) -> Vector:
    """Moment about origin (N.m) of the weight of every part on first_link and beyond, plus the payload."""
    total = Vector(0, 0, 0)
    loads = [(kg, c) for _, kg, c, link in mass_list if link >= first_link] + [(payload, tip)]
    for kg, c in loads:
        total += (c - origin).cross(Vector(0, 0, -kg * G)) * 1e-3
    return total


def main() -> list:
    out = []
    items = local_items()
    out.append(f"Assumed: PETG {PETG * 1e6:.2f} g/cm3 x {SOLID_FRACTION} solid (wrist_j5_rest_ring: TPU {TPU * 1e6:.2f} g/cm3, solid); no screws, nuts, bearings or cables.")
    out.append("")
    out.append("Masses (g)")
    home = masses(P.POSES["home"], items)
    for link in range(7):
        rows = [(label, kg) for label, kg, _, ln in home if ln == link]
        out.append(f"  link {link}: {sum(kg for _, kg in rows) * 1000:7.1f}   " + ", ".join(f"{label} {kg * 1000:.0f}" for label, kg in rows))
    out.append(f"  moving (link 1 and beyond): {sum(kg for _, kg, _, ln in home if ln >= 1) * 1000:.0f}")
    out.append("")

    worst = {k: (0.0, "") for k in range(1, 7)}
    j4_worst = (0.0, "")
    for name, pose in P.POSES.items():
        ml, jt, tip = masses(pose, items), joints(pose), fingertip(pose)
        out.append(f"pose {name}: holding torque about each joint axis, N.m, payload {' / '.join(f'{p:g}' for p in PAYLOADS)} kg")
        for k, (origin, axis) in jt.items():
            torques = [moment(ml, k, origin, p, tip).dot(axis) for p in PAYLOADS]
            out.append(f"  J{k}: " + " / ".join(f"{t:7.2f}" for t in torques))
            if abs(torques[0]) > abs(worst[k][0]):
                worst[k] = (torques[0], name)
        origin, axis = jt[4]
        bends = []
        for p in PAYLOADS:
            m = moment(ml, 4, origin, p, tip)
            bends.append((m - axis * m.dot(axis)).length)
        out.append("  J4 face, bending moment: " + " / ".join(f"{b:5.2f}" for b in bends))
        out.append(f"  thrust bearing, push on one side = pull on the rotor (bending / {P.AXK_TRACK_R} mm), N: " + " / ".join(f"{b / P.AXK_TRACK_R * 1000:5.0f}" for b in bends))
        if bends[0] > j4_worst[0]:
            j4_worst = (bends[0], name)
        out.append("")

    out.append("Worst pose per joint, no payload, against the motor's rated / peak torque")
    for k, (t, name) in worst.items():
        rated, peak = MOTOR[JOINT_MOTOR[k]][2:]
        out.append(f"  J{k}: {abs(t):6.2f} N.m in '{name}'   rated {rated:g}, peak {peak:g}   {abs(t) / rated * 100:5.1f} % of rated")
    out.append(f"  J4 face bending, no payload: {j4_worst[0]:.2f} N.m in '{j4_worst[1]}'")
    out.append("")

    out.append("Payload at the fingertips that brings a joint to its rated torque")
    for k in (2, 3, 5):
        name = worst[k][1]
        pose = P.POSES[name]
        ml, (origin, axis), tip = masses(pose, items), joints(pose)[k], fingertip(pose)
        t0 = abs(moment(ml, k, origin, 0.0, tip).dot(axis))
        per_kg = abs(moment([], k, origin, 1.0, tip).dot(axis))
        rated = MOTOR[JOINT_MOTOR[k]][2]
        out.append(f"  J{k} in '{name}': {t0:.2f} N.m unloaded + {per_kg:.2f} N.m per kg -> {(rated - t0) / per_kg:.2f} kg")
    return out


if __name__ == "__main__":
    lines = main()
    print("\n".join(lines))
    os.makedirs("checks", exist_ok=True)
    open("checks/loads.txt", "w").write("\n".join(lines) + "\n")
