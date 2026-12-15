#!/usr/bin/env python3
"""Writes the simulation model of the arm from arm.py / params.py: meshes, MJCF, URDF.

    python sim/build_model.py          (from the repository root; about 2 minutes)

Everything under sim/meshes/, sim/le_pipe.xml, sim/scene.xml, sim/pick_place.xml and
sim/le_pipe.urdf is written by this file. Do not edit those by hand.

Joint values. The model's joint values s are zero in the CAD pose 'rest' (docs/adr/0001):
    q1 = s1, q2 = s2 - 90, q3 = 180 - s3, q4 = s4, q5 = s5, q6 = s6      (q as in params.frames)
Ranges (owner, 2026-11-27, deg): J1 -210..210, J2 0..180, J3 0..270, J4, J5, J6 -90..90.

Bodies. base, link1..link6 with frames L0, L1, L2, L3, L4, L5, L6 of params.frames (link3 is L3,
on the J3 axis, not L3F), then on link6: jaw_a, jaw_b (slides) and pinion (hinge), the rack-and-pinion
gripper of parts/gripper_rack.py. Every part is on the link checks/loads.py puts it on.

Not modelled: screws, cables, plugs, motor friction, backlash, the motors' torque-speed curve.
The motors' rotors do not turn; each motor is one rigid piece on the link that carries its body.
"""

import hashlib
import json
import math
import os
import shutil
import sys
import tempfile

import numpy as np
import trimesh

SIM = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(SIM)
sys.path.insert(0, ROOT)

from build123d import Pos, Rot, export_stl  # noqa: E402
from PIL import ImageColor  # noqa: E402

import arm  # noqa: E402
import params as P  # noqa: E402
from checks import loads  # noqa: E402
from parts import gripper_rack as GM  # noqa: E402

sys.path.insert(0, SIM)
from conventions import (  # noqa: E402
    AXIS, DEG, FRAME, JAW_STROKE, JOINT_MOTOR, MM, PINION_M_PER_RAD, PINION_MAX, RANGE_DEG, REST_STOPS, cad_angles, loads_masses, mat, sim_angles,
)

# --- Actuators. kp, kv, armature from the `mujoco` block of lib/*_spec.json; peak torque as the limit.
# RS00: its spec has no rotor inertia; 0.004 kg.m2 is ASSUMED (between the EL05's 0.0045 and the RS10P's 0.00625).
# No-load speed from the specs (rpm), for the URDF's velocity limit only.
MOTOR_SIM = {
    "rs00": dict(kp=120.0, kv=2.0, armature=0.004, peak=14.0, rpm=315.0),
    "rs10p": dict(kp=250.0, kv=6.0, armature=0.00625, peak=42.0, rpm=125.0),
    "el05": dict(kp=60.0, kv=1.5, armature=0.0045, peak=6.0, rpm=430.0),
}
# Gripper actuator: a position servo on the mean jaw travel (m). Force limit on that mean travel:
# 80 N, i.e. 40 N per jaw. ASSUMED, kept from the crank-slider gripper so the motions compare; on the
# 7.2 mm pinion the EL05's rated 1.8 N.m is 125 N per jaw and its peak 6 N.m 417 N, friction aside.
# The jaws' free speed is capped by a damper on each slide: 40 N / JAW_DAMPING = 0.1 m/s (ASSUMED; the
# real speed is not known). A damper on the joint, not kv on the servo: the servo's force is clipped
# at its limit, and a clipped damping term chatters at this step size.
# The gripper motor's rotor inertia (EL05 spec) sits on the pinion.
# 400 (was 200 with the crank): through the 7.2 mm pinion the rotor's inertia is 87 kg at each jaw (5 kg on the
# 30.5 mm crank); with 200 the jaws overshot and took over 1.5 s to settle, with 400 they settle in 1.3 s.
GRIP_KP, GRIP_KV, GRIP_FORCE, JAW_DAMPING = 4000.0, 0.0, 80.0, 400.0
PAD_PROUD = 0.5  # mm: the pads' collision boxes stand this far proud of the gripping face (the drawn pads are flush)
PAD_FRICTION = "1.5 0.02 0.001"  # rubber; ASSUMED

# --- Collision pieces
STL_TOL, STL_ANG = 0.05, 0.3  # mm, rad: visual meshes (the print exports use 0.01 / 0.1)
COACD_OVER = 0.20  # a part whose convex hull is more than this much bigger than itself is split
COACD_THRESHOLD, COACD_MAX = 0.06, 10
# Body pairs that never collide. base/link1: the J1 spacer runs through the sleeve's flange and the
# thrust bearing (MuJoCo drops parent-child pairs by itself, except when the parent is fixed to the
# world). jaw_a/jaw_b: the jaws meet at the closed stop, which is the joints' lower limit.
EXCLUDE = [("base", "link1"), ("jaw_a", "jaw_b")]
# Internal / non-colliding parts:
# - grip_pinion: runs in mesh with the racks (the constraint stands for the teeth).
# - grip_pad: gets analytical boxes proud of the gripping face.
# - forearm_roll_spacer: enclosed inside the J4 rotor/cap/bearing stack on link3; at J3 = 270 deg
#   its rotor lugs sit at 0.00 mm from upper_arm_body (link2), so CoACD's 0.76 mm hull bulge clipped it.
NO_COLLISION = ("grip_pinion", "grip_pad", "forearm_roll_spacer")


def quat(r: np.ndarray):
    """Rotation matrix -> (w, x, y, z)."""
    from scipy.spatial.transform import Rotation

    x, y, z, w = Rotation.from_matrix(r).as_quat()
    return (w, x, y, z) if w >= 0 else (-w, -x, -y, -z)


def rpy(r: np.ndarray):
    """Rotation matrix -> URDF roll, pitch, yaw (fixed axes X, Y, Z)."""
    from scipy.spatial.transform import Rotation

    return Rotation.from_matrix(r).as_euler("xyz")


def fmt(v, n=9):
    return " ".join(f"{x:.{n}g}" if abs(x) > 1e-12 else "0" for x in v)


# ---------------------------------------------------------------------------------------------
# Parts -> bodies
# ---------------------------------------------------------------------------------------------
def gripper_frame(f):
    return f["L6"] * Pos(0, 0, P.GRIP_FACE_Z) * Rot(0, 0, P.GRIP_RAIL_CLOCK)


def body_frames(f) -> dict:
    """World placement of every body's frame, gripper closed."""
    g = gripper_frame(f)
    out = {"base": f["L0"]}
    out.update({f"link{k}": f[FRAME[k]] for k in range(1, 7)})
    out["jaw_a"] = g * Pos(GM.CAR_X0, 0, 0)  # at the carriage centre; slides along its +X
    out["jaw_b"] = g * Rot(0, 0, 180) * Pos(GM.CAR_X0, 0, 0)
    out["pinion"] = g  # on the motor axis; parts() draws it unturned when closed
    return out


PARENT = {
    "link1": "base", "link2": "link1", "link3": "link2", "link4": "link3", "link5": "link4", "link6": "link5",
    "jaw_a": "link6", "jaw_b": "link6", "pinion": "link6",
}
BODIES = ["base", "link1", "link2", "link3", "link4", "link5", "link6", "jaw_a", "jaw_b", "pinion"]


def grip_body(label: str) -> str:
    if label == "grip_pinion":
        return "pinion"
    if label.startswith(("mgn7c_carriage", "grip_rack_block", "grip_finger", "grip_pad")):
        return "jaw_" + label[-1]
    if label.startswith(("grip_carrier", "mgn7_rail", "grip_end_cover")):
        return "link6"
    raise ValueError(f"gripper part {label!r} has no body: build_model.py does not know this gripper")


def collect_parts():
    """[(label, body, world Location at q = 0, shape in that location's frame, colour, kg)]."""
    f = P.frames()
    out = []
    groups = arm._link_stock()
    for g, (group, at) in enumerate(zip(groups, loads.group_frames(f))):
        for label, shape, color in group:
            body = grip_body(label) if g == 8 else ("base" if loads.GROUP_LINK[g] == 0 else f"link{loads.GROUP_LINK[g]}")
            out.append((label, body, at, shape, color, loads.part_mass(label, shape)))
    for label, at in P.motor_mounts(f).items():
        kind = label.split("_")[0]
        link = loads.MOTOR_LINK[label]
        out.append((label, "base" if link == 0 else f"link{link}", at, arm._stock(kind), arm.MOTOR_COLOR[kind], loads.MOTOR[kind][0]))
    return out, f


def to_mesh(shape, tmp: str) -> trimesh.Trimesh:
    path = os.path.join(tmp, "part.stl")
    export_stl(shape, path, tolerance=STL_TOL, angular_tolerance=STL_ANG)
    mesh = trimesh.load(path, force="mesh")
    mesh.apply_scale(MM)
    mesh.merge_vertices()
    return mesh


def convex_pieces(mesh: trimesh.Trimesh, label: str, cache: str) -> list:
    """Convex collision pieces of one part: its hull, or a CoACD split if the hull is much bigger."""
    hull = mesh.convex_hull
    vol = mesh.volume if mesh.is_volume else None
    if label.startswith(("rs00", "rs10p", "el05")) or vol is None or hull.volume / vol - 1.0 < COACD_OVER:
        return [hull]
    key = hashlib.sha1(mesh.vertices.tobytes() + mesh.faces.tobytes() + f"{COACD_THRESHOLD}{COACD_MAX}".encode()).hexdigest()[:16]
    path = os.path.join(cache, f"{label}_{key}.npz")
    if os.path.exists(path):
        data = np.load(path)
        raw = [(data[f"v{k}"], data[f"f{k}"]) for k in range(len(data.files) // 2)]
    else:
        import coacd

        coacd.set_log_level("error")
        raw = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), threshold=COACD_THRESHOLD, max_convex_hull=COACD_MAX)
        np.savez(path, **{f"v{k}": v for k, (v, _) in enumerate(raw)}, **{f"f{k}": fc for k, (_, fc) in enumerate(raw)})
    pieces = [trimesh.Trimesh(v, fc).convex_hull for v, fc in raw]
    return [p for p in pieces if p.volume > 1e-10]  # drop slivers under 0.1 cm3 / 1000


def trim_to_barrel(piece: trimesh.Trimesh, point: np.ndarray, axis: np.ndarray, radius: float) -> trimesh.Trimesh:
    """A rest stop's convex piece, cut back to planes tangent to the barrel it lands on (axis through `point`).

    The ring's pad and the carrier's tab are hollowed to the J2 motor's barrel; a convex piece fills the hollow and
    would sit up to 0.6 mm inside the barrel in the rest pose. Each cut is tangent at the piece's deepest point, so
    what is left reaches the barrel there at most (it touches or stands just clear). Tested at the piece's vertices,
    face centres and edge midpoints; a piece still inside after 12 cuts (one or two are needed) is an error."""
    for _ in range(12):
        pts = np.vstack([piece.vertices, piece.triangles_center, piece.vertices[piece.edges_unique].mean(axis=1)])
        v = pts - point
        radial = v - np.outer(v @ axis, axis)
        dist = np.linalg.norm(radial, axis=1)
        k = int(dist.argmin())
        if dist[k] > radius - 1e-6:  # within 1 um of the barrel: done
            break
        n = radial[k] / dist[k]
        # the convex piece's part beyond the tangent plane: its vertices there and where its edges cross the plane
        side = (piece.vertices - point) @ n - radius
        a, b = piece.edges_unique.T
        cross = side[a] * side[b] < 0
        t = side[a][cross] / (side[a][cross] - side[b][cross])
        on_plane = piece.vertices[a[cross]] + t[:, None] * (piece.vertices[b[cross]] - piece.vertices[a[cross]])
        piece = trimesh.points.PointCloud(np.vstack([piece.vertices[side >= 0], on_plane])).convex_hull
    else:
        raise ValueError("build_model.py could not trim a rest stop's collision piece clear of the barrel in 12 cuts")
    return piece


def inertia_of(mesh: trimesh.Trimesh, kg: float):
    """(centre of mass, 3x3 inertia about it) of the part as a uniform solid of mass kg."""
    solid = mesh if mesh.is_volume else mesh.convex_hull
    solid = solid.copy()
    solid.density = kg / solid.volume
    return np.array(solid.center_mass), np.array(solid.moment_inertia)


def combine(items):
    """[(kg, com, I about com)] -> (kg, com, I about the combined com)."""
    kg = sum(m for m, _, _ in items)
    com = sum(m * c for m, c, _ in items) / kg
    total = np.zeros((3, 3))
    for m, c, i in items:
        d = c - com
        total += i + m * (d @ d * np.eye(3) - np.outer(d, d))
    return kg, com, total


# ---------------------------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------------------------
def build():
    vis_dir, col_dir, cache = (os.path.join(SIM, "meshes", "visual"), os.path.join(SIM, "meshes", "collision"), os.path.join(SIM, ".cache"))
    for d in (vis_dir, col_dir):
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
    os.makedirs(cache, exist_ok=True)

    parts, f0 = collect_parts()
    frames0 = body_frames(f0)
    rest = body_frames(P.frames(**cad_angles([0, 0, 0, 0, 0, 0])))

    # Rest stops: the J2 motor's barrel (axis = J2's, along L2's Y) in the rest pose, in each stopped part's body frame.
    barrel_at, barrel_parts = mat(P.frames(**cad_angles([0, 0, 0, 0, 0, 0]))["L2"]), {b for a, b in REST_STOPS if a == "rs10p_j2"}
    if len(barrel_parts) != len(REST_STOPS):
        raise ValueError("build_model.py trims rest stops against the J2 motor's barrel only: conventions.REST_STOPS names another")

    model = {b: dict(visual=[], collision=[], inertia=[], boxes=[]) for b in BODIES}
    report, trimmed = [], []
    with tempfile.TemporaryDirectory() as tmp:
        for label, body, at, shape, color, kg in parts:
            local = frames0[body].inverse() * at  # part's group frame in its body's frame
            mesh = to_mesh(local * shape, tmp)
            mesh.export(os.path.join(vis_dir, label + ".stl"))
            rgba = [c / 255.0 for c in ImageColor.getrgb(color)] + [1.0]
            model[body]["visual"].append((label, rgba))
            model[body]["inertia"].append((kg, *inertia_of(mesh, kg)))
            pieces = []
            if not label.startswith(NO_COLLISION):
                pieces = convex_pieces(mesh, label, cache)
                if label in barrel_parts:
                    to_body = np.linalg.inv(mat(rest[body])) @ barrel_at
                    before = [p.volume for p in pieces]
                    pieces = [trim_to_barrel(p, to_body[:3, 3], to_body[:3, 1], P.RS10P_R * MM) for p in pieces]
                    trimmed += [f"{label}_c{k} {v0 * 1e9:.1f} -> {p.volume * 1e9:.1f} mm3" for k, (v0, p) in enumerate(zip(before, pieces)) if abs(v0 - p.volume) > 1e-15]
                for k, piece in enumerate(pieces):
                    name = f"{label}_c{k}"
                    piece.export(os.path.join(col_dir, name + ".stl"))
                    model[body]["collision"].append(name)
            if label.startswith("grip_pad"):
                lo, hi = mesh.bounds
                lo, hi = lo.copy(), hi.copy()
                # Jaw frame: gripping face looks along -X. Tip width (20 mm), not the pad's widest (27.4).
                lo[0] -= PAD_PROUD * MM
                hi[0] += 2.0 * MM  # 2 mm back into the finger
                lo[1], hi[1] = -GM.FINGER_TIP_W / 2 * MM, GM.FINGER_TIP_W / 2 * MM
                model[body]["boxes"].append((label + "_box", (lo + hi) / 2, (hi - lo) / 2))
            report.append(f"{label:28s} {body:6s} {kg * 1000:7.1f} g  faces {len(mesh.faces):6d}  watertight {mesh.is_volume!s:5s}  collision pieces {len(pieces)}")

    inertial = {b: combine(model[b]["inertia"]) for b in BODIES}
    rel = {b: np.linalg.inv(mat(rest[PARENT[b]])) @ mat(rest[b]) for b in PARENT}
    # tool centre point: on the tool axis, mid-height of the pads; axes of the gripper frame (X along the rail)
    tcp = np.linalg.inv(mat(f0["L6"])) @ mat(gripper_frame(f0) * Pos(0, 0, GM.Z_BLOCK1 + GM.FINGER_L - GM.PAD_H / 2))

    write_mjcf(model, inertial, rel, tcp)
    write_urdf(model, inertial, rel, tcp)
    write_scenes()

    moving = sum(inertial[b][0] for b in BODIES if b != "base")
    # The same sums straight from the part list (checks/loads.py's masses of the CAD as it is now), for verify.py
    cad_moving = sum(kg for _, body, _, _, _, kg in parts if body != "base")
    cad_base = sum(kg for _, body, _, _, _, kg in parts if body == "base")
    lines = [
        "sim/build_model.py",
        f"parts {len(parts)}, visual meshes {len(parts)}, collision meshes {sum(len(model[b]['collision']) for b in BODIES)}",
        "body masses (g): " + ", ".join(f"{b} {inertial[b][0] * 1000:.1f}" for b in BODIES),
        f"moving mass (all but base): {moving * 1000:.1f} g   (part list: {cad_moving * 1000:.1f}; checks/loads.txt as committed: {loads_masses()[0]:g})",
        f"gripper: rack and pinion, jaw travel = {PINION_M_PER_RAD / MM:g} mm per rad of pinion turn (exact in the MJCF and in the URDF's mimic)",
        f"pinion turn closed -> open: {PINION_MAX / DEG:.2f} deg",
        "rest stops' collision pieces cut back to the J2 motor's barrel: " + ("; ".join(trimmed) or "none"),
        "",
    ] + report
    open(os.path.join(SIM, "build_model.txt"), "w").write("\n".join(lines) + "\n")
    json.dump(
        dict(cad_moving_g=cad_moving * 1000, cad_base_g=cad_base * 1000, tcp_in_link6=tcp.tolist(),
             gripper_in_link6=(np.linalg.inv(mat(f0["L6"])) @ mat(gripper_frame(f0))).tolist(), jaw_stroke_m=JAW_STROKE, range_deg={f"joint{k}": v for k, v in RANGE_DEG.items()}),
        open(os.path.join(SIM, "model_info.json"), "w"), indent=1,
    )
    print("\n".join(lines[:9]))


# ---------------------------------------------------------------------------------------------
# MJCF
# ---------------------------------------------------------------------------------------------
def write_mjcf(model, inertial, rel, tcp):
    o = []
    o.append("<!-- Written by sim/build_model.py. Do not edit. Joint value 0 = CAD pose 'rest' (docs/adr/0001). -->")
    o.append('<mujoco model="le_pipe">')
    o.append('  <compiler angle="radian" meshdir="meshes" autolimits="true"/>')
    o.append('  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>')
    o.append('  <size memory="64M"/>')
    o.append("  <default>")
    o.append('    <default class="le_pipe">')
    o.append('      <joint damping="0.05" solreflimit="0.004 1" solimplimit="0.98 0.99 0.001"/>')
    o.append('      <default class="visual"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/></default>')
    o.append('      <default class="collision"><geom type="mesh" group="3" density="0" rgba="0.9 0.3 0.3 0.4" condim="4" friction="0.8 0.01 0.001"/></default>')
    o.append(f'      <default class="pad"><geom type="box" group="3" density="0" rgba="0.3 0.9 0.3 0.6" condim="4" friction="{PAD_FRICTION}" solref="0.004 1" priority="1"/></default>')
    for kind, m in MOTOR_SIM.items():
        o.append(f'      <default class="{kind}"><joint armature="{m["armature"]:g}"/><position kp="{m["kp"]:g}" kv="{m["kv"]:g}" forcerange="{-m["peak"]:g} {m["peak"]:g}"/></default>')
    o.append(f'      <default class="jaw"><joint type="slide" axis="1 0 0" damping="{JAW_DAMPING:g}"/></default>')
    o.append(f'      <default class="pinion"><joint type="hinge" axis="0 0 1" armature="{MOTOR_SIM["el05"]["armature"]:g}" damping="1e-3"/></default>')
    o.append("    </default>")
    o.append("  </default>")
    o.append("  <asset>")
    for b in BODIES:
        for label, _ in model[b]["visual"]:
            o.append(f'    <mesh name="{label}" file="visual/{label}.stl"/>')
        for name in model[b]["collision"]:
            o.append(f'    <mesh name="{name}" file="collision/{name}.stl"/>')
    o.append("  </asset>")
    o.append("  <worldbody>")

    children = {b: [c for c in BODIES if PARENT.get(c) == b] for b in BODIES}

    def joint_xml(b):
        if b.startswith("link"):
            k = int(b[-1])
            lo, hi = (x * DEG for x in RANGE_DEG[k])
            return f'<joint name="joint{k}" class="{JOINT_MOTOR[k]}" axis="{fmt(AXIS[k])}" range="{lo:.9g} {hi:.9g}"/>'
        if b.startswith("jaw"):
            return f'<joint name="{b}" class="jaw" range="0 {JAW_STROKE:.6g}"/>'
        return f'<joint name="pinion" class="pinion" range="-0.05 {PINION_MAX + 0.05:.6g}"/>'

    def body_xml(b, ind):
        pad = "  " * ind
        if b == "base":
            o.append(f'{pad}<body name="base" childclass="le_pipe">')
        else:
            t = rel[b]
            o.append(f'{pad}<body name="{b}" pos="{fmt(t[:3, 3])}" quat="{fmt(quat(t[:3, :3]))}">')
            o.append(f"{pad}  {joint_xml(b)}")
        kg, com, i = inertial[b]
        o.append(f'{pad}  <inertial pos="{fmt(com)}" mass="{kg:.6g}" fullinertia="{fmt([i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]])}"/>')
        for label, rgba in model[b]["visual"]:
            o.append(f'{pad}  <geom class="visual" mesh="{label}" rgba="{fmt(rgba, 3)}"/>')
        for name in model[b]["collision"]:
            o.append(f'{pad}  <geom class="collision" mesh="{name}"/>')
        for name, pos, half in model[b]["boxes"]:
            o.append(f'{pad}  <geom name="{name}" class="pad" pos="{fmt(pos)}" size="{fmt(half)}"/>')
        if b == "link6":
            o.append(f'{pad}  <site name="tcp" pos="{fmt(tcp[:3, 3])}" quat="{fmt(quat(tcp[:3, :3]))}" size="0.004" rgba="1 0 0 0.5" group="4"/>')
        for c in children[b]:
            body_xml(c, ind + 1)
        o.append(f"{pad}</body>")

    body_xml("base", 2)
    o.append("  </worldbody>")
    o.append("  <contact>")
    for a, b in EXCLUDE:
        o.append(f'    <exclude body1="{a}" body2="{b}"/>')
    o.append("  </contact>")
    o.append("  <tendon>")
    o.append('    <fixed name="grip"><joint joint="jaw_a" coef="0.5"/><joint joint="jaw_b" coef="0.5"/></fixed>')
    o.append("  </tendon>")
    o.append("  <equality>")
    o.append("    <!-- rack and pinion: jaw travel (m) = pitch radius x pinion turn (rad) -->")
    for j in ("jaw_a", "jaw_b"):
        o.append(f'    <joint joint1="{j}" joint2="pinion" polycoef="0 {PINION_M_PER_RAD:.9g} 0 0 0" solref="0.004 1" solimp="0.998 0.999 0.0001"/>')
    o.append("  </equality>")
    o.append("  <actuator>")
    for k in range(1, 7):
        lo, hi = (x * DEG for x in RANGE_DEG[k])
        o.append(f'    <position name="joint{k}" joint="joint{k}" class="{JOINT_MOTOR[k]}" ctrlrange="{lo:.9g} {hi:.9g}"/>')
    o.append(f'    <!-- gripper: control = travel of each jaw from closed, m (0 closed, {JAW_STROKE:g} = {GM.JAW_OPEN:g} mm open) -->')
    o.append(f'    <position name="gripper" tendon="grip" kp="{GRIP_KP:g}" kv="{GRIP_KV:g}" ctrlrange="0 {JAW_STROKE:.6g}" forcerange="{-GRIP_FORCE:g} {GRIP_FORCE:g}"/>')
    o.append("  </actuator>")
    o.append("  <sensor>")
    for k in range(1, 7):
        o.append(f'    <jointpos name="joint{k}_pos" joint="joint{k}"/>')
    for k in range(1, 7):
        o.append(f'    <actuatorfrc name="joint{k}_torque" actuator="joint{k}"/>')
    o.append('    <tendonpos name="jaw_travel" tendon="grip"/>')
    o.append('    <framepos name="tcp_pos" objtype="site" objname="tcp"/>')
    o.append("  </sensor>")
    o.append("</mujoco>")
    open(os.path.join(SIM, "le_pipe.xml"), "w").write("\n".join(o) + "\n")


HOME = sim_angles(**P.POSES["home"])
WORK = sim_angles(**P.POSES["work"])


def write_scenes():
    def camera(name, pos, look_at):
        f = np.array(look_at, dtype=float) - np.array(pos)
        f /= np.linalg.norm(f)
        right = np.cross(f, (0, 0, 1))
        right /= np.linalg.norm(right)
        return f'<camera name="{name}" pos="{fmt(pos, 4)}" xyaxes="{fmt(right, 4)} {fmt(np.cross(right, f), 4)}" fovy="45"/>'

    def key(name, s, extra=""):
        q = " ".join(f"{x * DEG:.6g}" for x in s)
        grip = " ".join("0" for b in BODIES if not b.startswith(("base", "link")))  # the gripper's joints, closed
        return f'    <key name="{name}" qpos="{q} {grip}{extra}" ctrl="{q} 0"/>'

    common = """  <statistic center="0.15 0 0.2" extent="0.9"/>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="135" elevation="-20"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.55 0.55 0.55" specular="0.1 0.1 0.1"/>
    <map znear="0.005"/>
    <quality shadowsize="4096"/>
    <rgba haze="0.9 0.92 0.95 1"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.9 0.92 0.95" rgb2="0.6 0.68 0.78" width="256" height="1536"/>
    <texture name="board" type="2d" builtin="checker" rgb1="0.82 0.82 0.8" rgb2="0.74 0.74 0.72" width="256" height="256"/>
    <material name="board" texture="board" texuniform="true" texrepeat="10 10"/>
  </asset>"""
    floor = """    <light pos="0.4 -0.6 1.6" dir="-0.2 0.35 -1" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <light pos="-0.6 0.6 1.4" dir="0.35 -0.35 -1" diffuse="0.3 0.3 0.3" castshadow="false"/>
    <!-- the board the base stands on; 0.1 m squares -->
    <geom name="floor" type="plane" size="0 0 0.05" material="board" friction="1 0.01 0.001" condim="4"/>"""
    rest = [0, 0, 0, 0, 0, 0]

    scene = f"""<!-- Written by sim/build_model.py. Arm on a floor. -->
<mujoco model="le_pipe scene">
  <include file="le_pipe.xml"/>
{common}
  <worldbody>
{floor}
  </worldbody>
  <keyframe>
{key("rest", rest)}
{key("home", HOME)}
{key("work", WORK)}
  </keyframe>
</mujoco>
"""
    open(os.path.join(SIM, "scene.xml"), "w").write(scene)

    cube = f' {CUBE_XY[0]:g} {CUBE_XY[1]:g} {CUBE / 2:g} 1 0 0 0'
    pick = f"""<!-- Written by sim/build_model.py. Arm, a {CUBE * 1000:g} mm cube ({CUBE_KG * 1000:g} g) and a target mark. Run sim/pick_place.py. -->
<mujoco model="le_pipe pick and place">
  <include file="le_pipe.xml"/>
{common}
  <worldbody>
{floor}
    {camera("overview", (0.80, -0.72, 0.52), (0.17, 0.02, 0.13))}
    <camera name="top" pos="0.2 0 1.1" xyaxes="0 -1 0 1 0 0" fovy="45"/>
    <geom name="target" type="cylinder" pos="{TARGET_XY[0]:g} {TARGET_XY[1]:g} 0.0005" size="0.035 0.0005" rgba="0.1 0.7 0.2 1" contype="0" conaffinity="0"/>
    <body name="cube" pos="{CUBE_XY[0]:g} {CUBE_XY[1]:g} {CUBE / 2:g}">
      <freejoint name="cube"/>
      <geom name="cube" type="box" size="{CUBE / 2:g} {CUBE / 2:g} {CUBE / 2:g}" mass="{CUBE_KG:g}" rgba="0.85 0.2 0.15 1" friction="1 0.01 0.001" condim="4" solref="0.004 1"/>
    </body>
  </worldbody>
  <keyframe>
{key("rest", rest, cube)}
{key("home", HOME, cube)}
  </keyframe>
</mujoco>
"""
    open(os.path.join(SIM, "pick_place.xml"), "w").write(pick)


CUBE, CUBE_KG = 0.04, 0.05
CUBE_XY, TARGET_XY = (0.29, -0.14), (0.26, 0.18)  # both inside the reach of the tool pointing straight down at the height it crosses at


# ---------------------------------------------------------------------------------------------
# URDF
# ---------------------------------------------------------------------------------------------
def write_urdf(model, inertial, rel, tcp):
    o = ['<?xml version="1.0"?>']
    o.append("<!-- Written by sim/build_model.py. Do not edit. Joint value 0 = CAD pose 'rest' (docs/adr/0001).")
    o.append("     Gripper: jaw_a is the driven joint (m of travel per jaw); jaw_b and the pinion mimic it. -->")
    o.append('<robot name="le_pipe">')
    o.append("  <!-- read by MuJoCo only: keep the mesh paths and the visual geometry, do not merge links -->")
    o.append('  <mujoco><compiler strippath="false" discardvisual="false" fusestatic="false" balanceinertia="false"/></mujoco>')
    colors = {}
    for b in BODIES:
        for label, rgba in model[b]["visual"]:
            colors.setdefault(tuple(round(c, 3) for c in rgba), f"color{len(colors)}")
    for rgba, name in colors.items():
        o.append(f'  <material name="{name}"><color rgba="{fmt(rgba, 3)}"/></material>')
    for b in BODIES:
        kg, com, i = inertial[b]
        o.append(f'  <link name="{b}">')
        o.append("    <inertial>")
        o.append(f'      <origin xyz="{fmt(com)}" rpy="0 0 0"/>')
        o.append(f'      <mass value="{kg:.6g}"/>')
        o.append(f'      <inertia ixx="{i[0, 0]:.9g}" ixy="{i[0, 1]:.9g}" ixz="{i[0, 2]:.9g}" iyy="{i[1, 1]:.9g}" iyz="{i[1, 2]:.9g}" izz="{i[2, 2]:.9g}"/>')
        o.append("    </inertial>")
        for label, rgba in model[b]["visual"]:
            mat_name = colors[tuple(round(c, 3) for c in rgba)]
            o.append(f'    <visual name="{label}"><geometry><mesh filename="meshes/visual/{label}.stl"/></geometry><material name="{mat_name}"/></visual>')
        for name in model[b]["collision"]:
            o.append(f'    <collision name="{name}"><geometry><mesh filename="meshes/collision/{name}.stl"/></geometry></collision>')
        for name, pos, half in model[b]["boxes"]:
            o.append(f'    <collision name="{name}"><origin xyz="{fmt(pos)}" rpy="0 0 0"/><geometry><box size="{fmt(2 * half)}"/></geometry></collision>')
        o.append("  </link>")
    o.append('  <link name="tcp"/>')

    def origin(t):
        return f'<origin xyz="{fmt(t[:3, 3])}" rpy="{fmt(rpy(t[:3, :3]))}"/>'

    for b in BODIES[1:]:
        t = rel[b]
        if b.startswith("link"):
            k = int(b[-1])
            m = MOTOR_SIM[JOINT_MOTOR[k]]
            lo, hi = (x * DEG for x in RANGE_DEG[k])
            o.append(f'  <joint name="joint{k}" type="revolute">')
            o.append(f"    {origin(t)}")
            o.append(f'    <parent link="{PARENT[b]}"/><child link="{b}"/>')
            o.append(f'    <axis xyz="{fmt(AXIS[k])}"/>')
            o.append(f'    <limit lower="{lo:.9g}" upper="{hi:.9g}" effort="{m["peak"]:g}" velocity="{m["rpm"] * 2 * math.pi / 60:.4g}"/>')
            o.append('    <dynamics damping="0.05"/>')
            o.append("  </joint>")
            continue
        if b.startswith("jaw"):
            o.append(f'  <joint name="{b}" type="prismatic">')
            o.append(f"    {origin(t)}")
            o.append(f'    <parent link="{PARENT[b]}"/><child link="{b}"/>')
            o.append('    <axis xyz="1 0 0"/>')
            o.append(f'    <limit lower="0" upper="{JAW_STROKE:.6g}" effort="{GRIP_FORCE / 2:g}" velocity="0.2"/>')
            if b == "jaw_b":
                o.append('    <mimic joint="jaw_a" multiplier="1" offset="0"/>')
        else:
            lo, hi = -0.05, PINION_MAX + 0.05
            o.append(f'  <joint name="{b}" type="revolute">')
            o.append(f"    {origin(t)}")
            o.append(f'    <parent link="{PARENT[b]}"/><child link="{b}"/>')
            o.append('    <axis xyz="0 0 1"/>')
            o.append(f'    <limit lower="{lo:.6g}" upper="{hi:.6g}" effort="6" velocity="45"/>')
            o.append(f'    <mimic joint="jaw_a" multiplier="{1.0 / PINION_M_PER_RAD:.9g}" offset="0"/>')
        o.append("  </joint>")
    o.append('  <joint name="tcp" type="fixed">')
    o.append(f"    {origin(tcp)}")
    o.append('    <parent link="link6"/><child link="tcp"/>')
    o.append("  </joint>")
    o.append("</robot>")
    open(os.path.join(SIM, "le_pipe.urdf"), "w").write("\n".join(o) + "\n")


if __name__ == "__main__":
    build()
