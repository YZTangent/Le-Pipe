"""Check of every declared screw (fasteners.Joint) against the assembled arm. Writes fastener_check.txt and
exports/bom_fasteners.txt.

Arm at 'home', jaws closed; the gripper's moving screws (gripper_rack.moving_joints) are tested a second time with
the jaws open ('(open)'). Each screw is modelled as a head (size.head_d x size.head_h) on its seat and a shank
(size.d x declared length); a countersunk head as a cone below its seat, the face it is flush with. One line per
joint and rule:
1. names unique; length one of the lengths allowed for the size (fasteners.allowed_lengths: the owner's for M3 and
   M4, M2's own; only a 'free:' joint may leave it undeclared; an accessory's screws marked counted=False are
   outside this rule and the BOM's totals, and still tested); insert lengths one of fasteners.insert_lengths(size)
   (M3 and M2 inserts); nuts are M3 (the only size rule 6 and the BOM know);
2. head: with its declared washer under it, overlaps no part and no motor; a ring head_d wide round the hole,
   0.1 mm under the seat, lies at least 90 % in the part the head is declared to sit in;
   a countersunk head (fasteners: head 'countersunk') is tested as a cone, head_d wide at its seat and narrowing
   below it to the thread: it overlaps no part and no motor (its countersink is wider than it); what it bears on is
   the countersink's cone, so a conical shell 0.1 mm outside the countersink, over the head's depth, lies at least
   90 % in the declared part; the stack under it (3) is counted from the countersink's foot, the head fills the rest;
3. shank (length less the washer, where the tightened screw puts it): overlaps no part and no motor, except that
   a screw into a motor's thread is not tested against that one motor (threads are drawn as tap-drill holes, or
   not drawn at all: see 4);
   Stack, for every tested joint: the air along the screw between its seat and the thread, insert mouth or nut
   must equal what the joint declares (pull_in the screw closes + gap that stays + bought parts not drawn); any
   other air fails. Lower limits are tested on the joint as drawn, tip limits with pull_in closed.
4. thread (a motor's, or an MGN7C carriage's): every screw lies within 0.05 mm of its own hole of the named motor and group, and its seat does not
   lie inside the motor. A rotor's holes may be turned about the motor's axis, all by one angle (the motor models
   do not turn their rotors): the 0.05 mm then counts along the arc at the hole's radius. Where the hole is not
   drawn in the motor model (found by probing the model on the hole's axis) the line says so: the result then
   rests on the lib's figures alone.
   Figures per hole group come from lib/robstride_*.py and lib/*_spec.json (named on the line):
   start = how far below the hole's face the thread begins (largest figure given; 0 where none is);
   limit = how far past the face the tip may go: the smaller of the maker's stated limit and the hole's floor in
   the STEP (smallest figure given for each).
   Lower limit, joint as drawn: (length - grip) - start >= min(min_engage, T - 0.3), T being the thread's length
   in the STEP (floor - start); where T - 0.3 is the smaller, the line says the thread is shorter than the
   engagement normally asked and gives T, both limits and both margins.
   Upper limit, joint tightened: length - (grip - pull_in) <= limit.
5. insert: from its mouth (seat moved in by the declared grip) a pin 0.1 mm narrower than the size's bore and
   L + 0.3 long (through bore: L long) overlaps nothing; a sleeve 0.6 to 1.6 mm outside the bore over L (through
   bore: over L - 0.5 if the plastic is that much shorter) is at least 99.9 % one part; engagement = length - grip,
   at most L, >= min(min_engage, L); a blind bore's tip stops 0.3 short of its bottom (L + 0.5); a blind bore with a
   narrower relief hole below it ('relieved'): the tip may pass the bottom, and a pin of the screw's clearance size
   less 0.1, from the bottom to 0.3 past the tip, must overlap nothing; blind, relieved or through is found per bore;
6. nut: a disc 5.5 x 2.4 at the declared grip overlaps nothing; a ring under the nut's near face lies at least
   90 % in the part it is declared to bear on; there is plastic between head and nut (or one of them bears on a
   bought part that is not drawn); the tip reaches the nut's far face;
7. free: listed with its reason; only its head is tested, its result is 'not tested';
8. no part file defines a screw, head, insert, nut or clearance size of its own, or passes one as a bare number
   (a lint for the common forms, tried on sample lines first on every run; fasteners.py says what it misses);
9. every screw-sized hole and insert bore in the printed parts lies on the axis of a declared screw or insert, and
   every declared screw has a hole of its size on its axis: the BOM quantities are counted from those.
"""
import dataclasses
import glob
import json
import math
import os
import re
import sys

OUT_TXT, OUT_BOM = "checks/fastener_check.txt", "exports/bom_fasteners.txt"
for _path in (OUT_TXT, OUT_BOM):  # before anything that can fail: an old result must not outlive a run that dies half way
    if os.path.exists(_path):
        os.remove(_path)

from build123d import Cone, Cylinder, GeomType, Pos, Vector  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface  # noqa: E402

import arm  # noqa: E402
import fasteners as F  # noqa: E402
import lib.robstride_el05 as EL05  # noqa: E402
import lib.robstride_rs00 as RS00  # noqa: E402
import lib.robstride_rs10p as RS10P  # noqa: E402
import params as P  # noqa: E402
import lib.mgn7c_linear_guide as MGN7  # noqa: E402
from parts import d405_mount, gripper, gripper_mech, gripper_rack, shoulder, wrist  # noqa: E402

TOL = 0.01  # mm3: overlaps below this are none
EPS = 1e-6  # mm, on comparisons of lengths
AXIS_TOL = 0.05  # mm, screw to hole: the play a 3.1 / 4.1 mm hole gives its screw. Across the axis, and for a rotor along the arc at the hole's radius after the one common turn
TURN_SHOWN = 0.05  # deg: a rotor's common turn is printed from this size up
AIR_TOL = 0.02  # mm: air in a stack against what the joint declares
THREAD_PROBE = 0.5  # mm into the thread: where the motor model is probed on a hole's axis to see whether the hole is drawn
SINK_OVER_HEAD = 0.2  # mm: a counterbore is this much deeper than its head is tall
TIP_ROOM = 0.3  # mm, tip to the bottom of a blind insert bore; below a relieved bore, how far past the tip the relief hole is tested
SHORT_THREAD_ROOM = 0.3  # mm: a thread shorter than min_engage is to be taken whole less this. The plan's figure (docs/changes/2026-12-04-fasteners-plan.md, note under the Task 3 table); not the owner's and not a maker's
BEAR_MIN = 0.90  # share of the ring under a head or a nut that must be in the part it bears on
BEAR_T = 0.1  # mm, thickness of that ring; round a countersunk head, of the conical shell outside its countersink (across the axis)
HEAD_SHORT = {"countersunk": "csk"}  # head styles as the summary table's 11-wide screw column shows them; the BOM gives the word in full
SLEEVE_MIN = 0.999  # share of the sleeve round an insert that must be one part
SLEEVE_IN, SLEEVE_OUT = 0.6, 1.6  # mm outside the bore's wall: the sleeve
PIN_SLACK = 0.1  # mm: the pin tried in an insert bore is this much narrower than the bore
PIN_OVER = 0.3  # mm: in a blind bore the pin is this much longer than the insert
PROBE_R, PROBE_L, PROBE_PAST = 0.5, 0.6, 0.3  # mm: pin tried on the axis past a bore's bottom: plastic there is a blind bore. If the axis is open, a second pin of the bore's own width (less PIN_SLACK) there tells relieved from through
TUBE_GAP, TUBE_WALL = 0.1, 0.3  # mm: tube round a screw (outside its hole) along which plastic and air are measured
HOLE_ARC_MIN = math.pi  # rad: a cylindrical face counts as a hole only if it wraps more than this (fillets do not)
NOT_PRINTED = ("as3552_j1_lower", "axk3552_j1", "as3552_j1_upper", "axk3552_j4", "mgn7_rail", "mgn7c_carriage_a", "mgn7c_carriage_b", "d405_camera_stand_in", "grip_pad_a", "grip_pad_b", "j6_stop_screw")  # bought parts drawn as envelopes: their own holes are not ours to account for

out, fails = [], 0


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")
    return bool(ok)


def note(text):
    out.append(f"     {text}")


def mm(value, sign=False):
    """A length to 0.01 mm, without a minus sign on what rounds to zero."""
    value = 0.0 if abs(value) < 0.005 else value
    return f"{value:+.2f}" if sign else f"{value:.2f}"


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


def boxed(solids):
    return [(s, s.bounding_box()) for s in solids]


def hits(shape, solids):
    """[(label, mm3)] of the solids that shape overlaps by more than TOL."""
    sb = shape.bounding_box()
    found = []
    for s, bb in solids:
        if any(lo_a > hi_b or lo_b > hi_a for lo_a, hi_a, lo_b, hi_b in zip(sb.min, sb.max, bb.min, bb.max)):
            continue
        v = ov(shape, s)
        if v > TOL:
            found.append((s.label, v))
    return found


def listed(found):
    worst = {}
    for label, v in found:
        worst[label] = max(v, worst.get(label, 0.0))
    return "none" if not worst else "; ".join(f"{k} {v:.3f} mm3" for k, v in sorted(worst.items()))


def z_dir(seat):
    return (seat * Pos(0, 0, 1)).position - seat.position


def tube_plastic(seat, size, length, parts):
    """mm of plastic along a tube round the screw's hole, from the seat down `length`."""
    ri = size.clear_d / 2 + TUBE_GAP
    ro = ri + TUBE_WALL
    tube = seat * (Pos(0, 0, -length / 2) * (Cylinder(ro, length) - Cylinder(ri, length)))
    return sum(v for _, v in hits(tube, parts)) / (math.pi * (ro**2 - ri**2))


def bearing_share(at, size_in_d, size_out_d, host, parts):
    """Share of a ring size_in_d .. size_out_d wide and BEAR_T thick, just under `at` (its -Z side), that lies in the part labelled host."""
    ring = at * (Pos(0, 0, -BEAR_T / 2) * (Cylinder(size_out_d / 2, BEAR_T) - Cylinder(size_in_d / 2, BEAR_T)))
    solid = [s for s, _ in parts if s.label == host]
    return ov(ring, solid[0]) / ring.volume if solid else 0.0


def cone_bearing_share(at, size, host, parts):
    """Share of a conical shell BEAR_T thick (across the axis) just outside the countersink of a countersunk screw seated at `at`, over the depth of the head's cone, that lies in the part labelled host."""
    depth, wide = F.countersunk_head_depth(size), F.countersink_d(size) / 2
    narrow = wide - depth * math.tan(math.radians(F.CSK_ANGLE / 2))  # the countersink's radius at the head's foot
    shell = at * (Pos(0, 0, -depth / 2) * (Cone(narrow + BEAR_T, wide + BEAR_T, depth) - Cone(narrow, wide, depth)))
    solid = [s for s, _ in parts if s.label == host]
    return ov(shell, solid[0]) / shell.volume if solid else 0.0


def stack_air(seat, size, grip, parts):
    """mm of air along the screw between its seat and `grip` below it. Under a countersunk head the stack is counted from the countersink's foot: above it the head fills the countersink."""
    if size.head != "countersunk":
        return grip - tube_plastic(seat, size, grip, parts)
    skip = F.countersink_depth(size)
    return (grip - skip) - tube_plastic(seat * Pos(0, 0, -skip), size, grip - skip, parts) if grip - skip > TOL else 0.0


# --- Motor holes, placed as params.motor_mounts places the motors; thread figures from the lib modules and specs
LIBS = {"rs00": RS00, "rs10p": RS10P, "el05": EL05, "mgn7c": MGN7}
LIB_FILES = {"rs00": "lib/robstride_rs00.py", "rs10p": "lib/robstride_rs10p.py", "el05": "lib/robstride_el05.py", "mgn7c": "lib/mgn7c_linear_guide.py"}
# Per motor and hole group, the lib constants that give: the maker's limit on how far a screw may go past the hole's face;
# the hole's floor in the STEP; where the thread starts below the face (only where it does not start at the face);
# and the spec's fasteners[] entry (id, which '+ a to b mm' in its text) with the maker's advised engagement.
THREAD_SOURCES = {
    ("rs00", "stator_front"): dict(limit="STATOR_FRONT_MAX_ENGAGEMENT_MM", floor="STATOR_FRONT_HOLE_DEPTH", advice=("m3_shcs", 0)),
    ("rs00", "stator_rear"): dict(limit="STATOR_REAR_MAX_ENGAGEMENT_MM", floor="STATOR_REAR_HOLE_DEPTH", advice=("m3_shcs", 1)),
    ("rs00", "rotor"): dict(limit="ROTOR_MOUNT_MAX_ENGAGEMENT_MM", floor="ROTOR_MOUNT_STEP_BORE_DEPTH", advice=("m3_shcs", 0)),
    ("rs10p", "rotor"): dict(limit="ROTOR_MOUNT_MIN_THREAD_DEPTH", floor="ROTOR_MOUNT_STEP_BORE_DEPTH", advice=("m4_shcs_rotor", 0)),
    ("rs10p", "stator_front"): dict(limit="STATOR_FRONT_MIN_THREAD_DEPTH", floor="STATOR_FRONT_STEP_BORE_DEPTH", advice=("m4_shcs_stator_front", 0)),
    ("rs10p", "stator_rear"): dict(limit="STATOR_REAR_MIN_THREAD_DEPTH", floor="STATOR_REAR_STEP_BORE_DEPTH", advice=("m3_shcs_stator_rear", 0)),
    ("el05", "rotor"): dict(limit="ROTOR_MOUNT_MAX_SCREW_PROTRUSION", floor="ROTOR_MOUNT_DEPTH"),
    ("el05", "stator_front"): dict(limit="STATOR_FRONT_MAX_SCREW_PROTRUSION", floor="STATOR_FRONT_MOUNT_STEP_DEPTH"),
    ("el05", "stator_rear"): dict(limit="STATOR_REAR_MAX_SCREW_PROTRUSION", floor="STATOR_REAR_STEP_TOTAL_DEPTH", start="STATOR_REAR_CBORE_DEPTH"),
    # MGN7C carriage's four M2 threads: the lib has one figure, the hole's depth as drawn ("as I remember", not checked against the catalogue); it serves as limit and floor
    ("mgn7c", "carriage"): dict(limit="CAR_HOLE_DEPTH", floor="CAR_HOLE_DEPTH"),
}


def _group(hole_id):
    g = re.sub(r"_?\d+$", "", hole_id)
    return "rotor" if g.startswith("rotor") else g


def thread_figures(kind, group, pos, axis, spec_hole, spec):
    """Where the thread of one motor hole starts and how far a screw may go, each with every figure the lib module and
    the spec give for it: dict(start, starts, maker, makers, floor, floors, limit, advice, also)."""
    src, lib = THREAD_SOURCES[(kind, group)], LIBS[kind]
    name = LIB_FILES[kind]
    makers = [(f"{name} {src['limit']}", getattr(lib, src["limit"]))]
    floors = [(f"{name} {src['floor']}", getattr(lib, src["floor"]))]
    starts = [(f"{name} {src['start']}", getattr(lib, src["start"]))] if "start" in src else []
    also = []
    coaxial = [b for b in spec.get("non_mounting_bores", []) if math.hypot(b["location_mm"][0] - pos[0], b["location_mm"][1] - pos[1]) < 0.01 and b.get("axis") == list(axis)]
    below = [(b, (b["location_mm"][2] - pos[2]) * axis[2]) for b in coaxial]  # how far below the hole's face each of those bores begins
    tap = [(b, off) for b, off in below if off > 0.01]
    if spec_hole is not None:
        if "max_screw_engagement_mm" in spec_hole:
            makers.append(("spec max_screw_engagement_mm", spec_hole["max_screw_engagement_mm"]))
        if tap:  # the spec's depth_mm is the entry bore above a tap bore: a figure for where the thread starts
            starts.append(("spec mounting_holes depth_mm (entry bore)", spec_hole["depth_mm"]))
        else:
            floors.append(("spec mounting_holes depth_mm", spec_hole["depth_mm"]))
        if "datasheet_thread_depth_mm" in spec_hole:
            also.append(f"datasheet depth {spec_hole['datasheet_thread_depth_mm']}")
    for b, off in below:
        tag = re.sub(r"_?\d+$", "", b["id"])
        if off > 0.01:
            starts.append((f"spec non_mounting_bores {tag} begins", round(off, 3)))
            floors.append((f"spec non_mounting_bores {tag} ends", round(off + b["depth_mm"], 3)))
        elif abs(off) <= 0.01:
            floors.append((f"spec non_mounting_bores {tag} depth_mm", b["depth_mm"]))
    advice = None
    if "advice" in src:
        fastener_id, nth = src["advice"]
        text = next(f["screw"] for f in spec["fasteners"] if f["id"] == fastener_id)
        ranges = re.findall(r"\+ (\d+(?:\.\d+)?) to (\d+(?:\.\d+)?) mm", text)
        advice = tuple(float(v) for v in ranges[nth])
    start = max((v for _, v in starts), default=0.0)
    maker, floor = min(v for _, v in makers), min(v for _, v in floors)
    return dict(start=start, starts=starts, maker=maker, makers=makers, floor=floor, floors=floors, limit=min(maker, floor), advice=advice, also=also)


def motor_holes():
    """[dict(motor, kind, group, mouth, inward, axis_o, axis_d, fig)] for every mounting hole of every motor."""
    table = []
    for label, loc in P.motor_mounts(P.frames(**P.POSES["home"])).items():
        kind = label.split("_")[0]
        with open(f"lib/robstride_{kind}_spec.json") as fh:
            spec = json.load(fh)
        holes = [(_group(h["id"]), tuple(h["location_mm"]), tuple(h["axis"]), h) for h in spec["mounting_holes"]]
        if kind == "rs10p":  # the rear cap's four M3 holes are in the lib module, not in the spec's mounting_holes
            holes += [("stator_rear", (x, y, RS10P.STATOR_REAR_FACE_Z), (0.0, 0.0, 1.0), None) for x, y in RS10P.STATOR_REAR_HOLES_XY]
        o, d = loc.position, z_dir(loc)
        for group, pos, axis, spec_hole in holes:
            mouth = (loc * Pos(*pos)).position
            inward = (loc * Pos(*axis)).position - o
            table.append(dict(motor=label, kind=kind, group=group, mouth=mouth, inward=inward, axis_o=o, axis_d=d, fig=thread_figures(kind, group, pos, axis, spec_hole, spec)))
    return table


def carriage_holes(opening):
    """The MGN7C carriages' M2 threads at a given jaw opening, as motor_holes() gives a motor's: each carriage's four holes, from its top face down."""
    table = []
    for label, placement in gripper_rack.carriage_placements(opening):
        loc = arm.link_frame("grip") * placement
        o, d = loc.position, z_dir(loc)
        fig = thread_figures("mgn7c", "carriage", (0.0, 0.0, MGN7.CAR_TOP), (0.0, 0.0, -1.0), None, {})
        for x, y in MGN7.CAR_HOLES_XY:
            table.append(dict(motor=label, kind="mgn7c", group="carriage", mouth=(loc * Pos(x, y, MGN7.CAR_TOP)).position, inward=d * -1, axis_o=o, axis_d=d, fig=fig))
    return table


def match_thread(j, holes):
    """The motor holes the screws of a 'thread' joint go into: dict(motor, turn, pairs=[(hole, seat-to-face mm)]) for
    the motor on which every screw finds its own hole of the declared kind and group within AXIS_TOL, or None.
    A rotor's holes are tried at every turn about the motor's axis that puts the first screw on a hole; the same
    turn then holds for all, and each screw's distance to its hole is the arc at the hole's radius and the radial
    offset together. A stator's holes are not turned. A seat inside the motor (more than AXIS_TOL) matches nothing."""
    d = z_dir(j.seats[0]) * -1
    best = None
    for motor in sorted({h["motor"] for h in holes}):
        cand = [h for h in holes if h["motor"] == motor and f"{h['kind']} {h['group']}" == j.target and h["inward"].dot(d) > 0.999]
        if not cand:
            continue
        o, a = cand[0]["axis_o"], cand[0]["axis_d"]
        radial = lambda p: (p - o) - a * (p - o).dot(a)  # noqa: E731
        u = radial(cand[0]["mouth"]).normalized()
        v = a.cross(u)
        polar = lambda p: (radial(p).length, math.degrees(math.atan2(radial(p).dot(v), radial(p).dot(u))))  # noqa: E731
        wrap = lambda t: (t + 180.0) % 360.0 - 180.0  # noqa: E731
        seat_pol, hole_pol = [polar(s.position) for s in j.seats], [polar(h["mouth"]) for h in cand]
        turns = sorted({round(wrap(seat_pol[0][1] - hp[1]), 6) for hp in hole_pol}, key=abs) if cand[0]["group"] == "rotor" else [0.0]
        for turn in turns:
            pairs = []
            for seat, (r, ang) in zip(j.seats, seat_pol, strict=True):
                k = min(range(len(cand)), key=lambda i: abs(wrap(ang - turn - hole_pol[i][1])))
                arc = math.radians(abs(wrap(ang - turn - hole_pol[k][1]))) * hole_pol[k][0]
                along = (cand[k]["mouth"] - seat.position).dot(d)
                if math.hypot(arc, r - hole_pol[k][0]) <= AXIS_TOL and along >= -AXIS_TOL:
                    pairs.append((k, along))
            if len(pairs) == len(j.seats) and len({k for k, _ in pairs}) == len(pairs):  # every screw on a hole of its own
                found = dict(motor=motor, turn=turn, pairs=[(cand[k], along) for k, along in pairs])
                reach = max(abs(along) for _, along in found["pairs"])
                if best is None or reach < best[0]:
                    best = (reach, found)
                break
    return None if best is None else best[1]


_DRAWN = {}


def hole_drawn(hole, solids):
    """Is this hole drawn in the model of the motor (or carriage) it is in? Probed on its axis, THREAD_PROBE into the thread: solid there means it is not."""
    key = (hole["motor"], hole["group"])
    if key not in _DRAWN:
        solid = next(s for s, _ in solids if s.label == hole["motor"])
        _DRAWN[key] = not solid.is_inside(hole["mouth"] + hole["inward"] * (hole["fig"]["start"] + THREAD_PROBE))
    return _DRAWN[key]


def insert_bores(name, mouths, length, parts, size=F.M3):
    """(ok, text, kind per bore): each bore is there, deep enough for an insert of `size`, `length` long, and walled
    all round. The kind is found per bore, by pins tried past its bottom: 'blind' (plastic on the axis), 'relieved'
    (blind, with a narrower hole below it: the axis is open, the bore's full width is not) or 'through' (open at
    full width). The pins are tried against every part, so a through bore that another part closes right behind it,
    but for a narrower hole, is 'relieved' too (none in the arm on 2026-12-08). A through bore's pin is the insert's length, and its sleeve may be F.INSERT_EXTRA shorter than the
    insert if the plastic is."""
    r = F.insert_bore_d(size) / 2
    kinds, pin_hits, shares, short = [], [], [], 0
    for m in mouths:

        def past(radius, m=m):
            return bool(hits(m * (Pos(0, 0, -(length + F.INSERT_EXTRA + PROBE_PAST + PROBE_L / 2)) * Cylinder(radius, PROBE_L)), parts))

        kind = "blind" if past(PROBE_R) else "relieved" if past(r - PIN_SLACK / 2) else "through"
        kinds.append(kind)
        pin_l = length if kind == "through" else length + PIN_OVER
        pin_hits += hits(m * (Pos(0, 0, -pin_l / 2) * Cylinder(r - PIN_SLACK / 2, pin_l)), parts)

        def walled(over, m=m):
            sleeve = m * (Pos(0, 0, -over / 2) * (Cylinder(r + SLEEVE_OUT, over) - Cylinder(r + SLEEVE_IN, over)))
            return max((v for _, v in hits(sleeve, parts)), default=0.0) / sleeve.volume

        share = walled(length)
        if kind == "through" and share < SLEEVE_MIN:
            share, short = walled(length - F.INSERT_EXTRA), short + 1
        shares.append(share)
    ok = not pin_hits and min(shares) >= SLEEVE_MIN
    words = ", ".join(f"{n} {word}" for n, word in ((kinds.count("blind"), "blind"), (kinds.count("relieved"), "blind with a relief hole below"), (kinds.count("through"), "through bore")) if n)
    shorter = f" ({short} of them over {length - F.INSERT_EXTRA:.1f} mm: the plastic is shorter than the insert)" if short else ""
    text = f"{name}: {len(mouths)} bore(s) for a {length} mm insert ({words}): pin {2 * r - PIN_SLACK:.1f} wide, {length + PIN_OVER:.1f} long in a blind bore and {length:.1f} in a through bore, overlaps: {listed(pin_hits)} (nothing wanted); sleeve round the bore {100 * min(shares):.2f} % one part (at least {100 * SLEEVE_MIN:.1f}){shorter}"
    return ok, text, kinds


def tried(j, verdict):
    """What each allowed length would do in this joint, by verdict(length) -> words."""
    return "; ".join(f"{j.size.name}x{length}: {verdict(length)}" for length in F.allowed_lengths(j.size))


def shank_meets(j, length, parts, motors):
    """What a screw of this length would run into, tightened: the listed() text, or '' if nothing."""
    trial = dataclasses.replace(j, length=length)
    found = [hit for seat in j.seats for hit in hits(seat * Pos(0, 0, -j.pull_in) * trial.shank(), parts + motors)]
    return listed(found) if found else ""


def check_joint(j, parts, motors, holes, tag=""):
    """Rules 2 to 7 for one placed joint. Returns a row for the summary table."""
    name = j.name + tag
    row = dict(name=name, grip=None, air=None, tip=None, engage=None, room=None)
    ok = True
    washer = f" on a {j.washer} mm washer (not drawn; taken as wide as the head)" if j.washer else ""
    declared_air = j.pull_in + j.gap + j.undrawn
    air_words = f"declared: {mm(j.pull_in)} the screw closes + {mm(j.gap)} fit that stays + {mm(j.undrawn)} bought parts not drawn = {mm(declared_air)} (the air must equal it)"
    below = None if j.length is None else j.length - j.washer  # shank below the seat

    # 2. head
    countersunk = j.size.head == "countersunk"  # a cone below the seat, in a countersink (fasteners.Joint allows no washer under it)
    head_hits, bear = [], []
    for seat in j.seats:
        head_hits += hits(seat * j.head(), parts + motors)
        if j.head_bought is None:
            bear.append(cone_bearing_share(seat, j.size, j.head_part, parts) if countersunk else bearing_share(seat, j.size.clear_d, j.size.head_d, j.head_part, parts))
    if countersunk:
        ok &= expect(not head_hits, f"{name}: countersunk head {j.size.head_d:.1f} x {j.size.head_h:.1f}, flush with its seat ({len(j.seats)} off): its cone ({j.size.head_d:.1f} to {j.size.d:.1f} mm wide over the {F.countersunk_head_depth(j.size):.1f} mm below the seat) overlaps: {listed(head_hits)} (nothing wanted)")
    else:
        ok &= expect(not head_hits, f"{name}: head {j.size.head_d:.1f} x {j.size.head_h:.1f}{washer} on its seat ({len(j.seats)} off) overlaps: {listed(head_hits)} (nothing wanted)")
    if j.head_bought:
        note(f"{name}: head bears on {j.head_bought}, which is not drawn: not tested")
    elif countersunk:
        ok &= expect(min(bear) >= BEAR_MIN, f"{name}: cone the head bears on (a shell {BEAR_T} mm thick just outside the {F.countersink_d(j.size):.1f} mm countersink, over the head's {F.countersunk_head_depth(j.size):.1f} mm) in {j.head_part}: {100 * min(bear):.1f} % (at least {100 * BEAR_MIN:.0f})")
        note(f"{name}: the stack under the head is counted from the countersink's foot, {mm(F.countersink_depth(j.size))} mm below the seat: above it the head fills the countersink")
    else:
        ok &= expect(min(bear) >= BEAR_MIN, f"{name}: ring under the head ({j.size.clear_d:.1f} to {j.size.head_d:.1f} mm) in {j.head_part}: {100 * min(bear):.1f} % (at least {100 * BEAR_MIN:.0f})")

    found = match_thread(j, holes) if j.kind == "thread" else None

    # 3. shank, where the tightened screw puts it
    if j.length is not None:
        if j.kind == "thread":
            against = [m for m in parts + motors if found is not None and m[0].label != found["motor"]] if found else parts
            scope = f"every part and motor but {found['motor']}, whose thread it enters" if found else "parts"
        else:
            against, scope = parts + motors, "parts and motors"
        shank_hits = []
        for seat in j.seats:
            shank_hits += hits(seat * Pos(0, 0, -j.pull_in) * j.shank(), against)
        ok &= expect(not shank_hits, f"{name}: shank {j.size.d:.1f} x {j.length}{', less the washer,' if j.washer else ''} tightened, overlaps: {listed(shank_hits)} (nothing wanted; tested against {scope})")
    else:
        note(f"{name}: length not declared: shank not tested")

    if j.kind == "thread":  # 4
        if found is None:
            return dict(row, ok=expect(False, f"{name}: no motor has a '{j.target}' hole for every one of these {len(j.seats)} screws: each screw its own hole within {AXIS_TOL} mm (across the axis; a rotor's also along the arc at the hole's radius, all at one turn), its seat not inside the motor") and False)
        drawn = hole_drawn(found["pairs"][0][0], parts + motors)
        turned = f", the rotor's holes turned {found['turn']:+.2f} deg from the model's" if abs(found["turn"]) >= TURN_SHOWN else ""
        evidence = "" if drawn else "; THESE HOLES ARE NOT DRAWN IN THE MOTOR MODEL: their place and depth rest on the lib's figures alone"
        rotor = "; across the axis and along the arc at the hole's radius, all screws at one turn of the rotor" if found["pairs"][0][0]["group"] == "rotor" else ""
        ok &= expect(True, f"{name}: {len(j.seats)} of {len(j.seats)} screws each on its own '{j.target}' hole of {found['motor']}, within {AXIS_TOL} mm{rotor}{turned}{evidence}")
        figs = [h["fig"] for h, _ in found["pairs"]]
        same = all(f == figs[0] for f in figs)
        start, limit, floor = max(f["start"] for f in figs), min(f["limit"] for f in figs), min(f["floor"] for f in figs)
        fig = figs[0]
        grips = [along for _, along in found["pairs"]]
        airs = [stack_air(seat, j.size, g, parts) if g > TOL else 0.0 for seat, g in zip(j.seats, grips, strict=True)]
        thread = floor - start  # T: the thread's length in the STEP
        lo = min(j.size.min_engage, thread - SHORT_THREAD_ROOM)
        tip_drawn, tip_tight = below - max(grips), below - (min(grips) - j.pull_in)
        engaged = tip_drawn - start
        row.update(grip=max(grips), air=max(airs), tip=tip_tight, engage=engaged, room=limit - tip_tight)
        quote = lambda items: ", ".join(f"{v} ({k})" for k, v in items)  # noqa: E731
        advice = f"; maker's advice: thickness + {fig['advice'][0]} to {fig['advice'][1]}" if fig["advice"] else ""
        also = f"; {'; '.join(fig['also'])}" if fig["also"] else ""
        differ = "" if same else "; FIGURES DIFFER between this joint's holes: the largest start and the smallest limit are used"
        note(f"{name}: thread starts {start} below the hole's face [{quote(fig['starts']) or 'at the face: tap drill from the face'}]; maker's limit {fig['maker']} [{quote(fig['makers'])}]; floor in the STEP {fig['floor']} [{quote(fig['floors'])}]; limit used {limit}{advice}{also}{differ}{'' if drawn else '; hole not drawn in the motor model'}")
        ok &= expect(min(grips) >= -EPS and all(abs(a - declared_air) <= AIR_TOL for a in airs), f"{name}: stack under the head: seat to hole face {mm(min(grips))} .. {mm(max(grips))} mm (0 or more wanted: a seat inside the motor fails); air in it {mm(min(airs))} .. {mm(max(airs))} mm; {air_words}")
        short = thread - SHORT_THREAD_ROOM < j.size.min_engage
        shallow = f" (THREAD SHORTER THAN THE {j.size.min_engage:.1f} mm NORMALLY ASKED: it is {mm(thread)} long in the STEP (floor {floor} - start {start}), so the whole thread less {SHORT_THREAD_ROOM} is wanted; maker's limit for the tip {fig['maker']}; margin to that limit {mm(limit - tip_tight, sign=True)}; an ok here is a short engagement, not a comfortable fit)" if short else ""
        low_ok = expect(engaged >= lo - EPS, f"{name}: as drawn, tip {mm(tip_drawn)} mm past the hole's face, {mm(engaged)} mm in thread: at least {mm(lo)} wanted; margin {mm(engaged - lo, sign=True)}{shallow}")
        high_ok = expect(tip_tight <= limit + EPS, f"{name}: tightened, tip {mm(tip_tight)} mm past the hole's face: at most {mm(limit)} allowed; margin {mm(limit - tip_tight, sign=True)}")
        if countersunk:  # a head smaller than nominal sits deeper in the countersink, and the tip with it
            deeper = F.countersunk_sink_max(j.size)
            high_ok &= expect(tip_tight + deeper <= limit + EPS, f"{name}: with the smallest head the tables allow ({F.countersunk_head_min_d(j.size)} mm across) the screw sits {mm(deeper)} mm deeper in its {F.countersink_d(j.size):.1f} mm countersink: tip {mm(tip_tight + deeper)} mm past the hole's face: at most {mm(limit)} allowed; margin {mm(limit - tip_tight - deeper, sign=True)}")
        ok &= low_ok and high_ok
        if not (low_ok and high_ok):  # what each allowed length would do here

            def verdict(length):
                tip, in_thread = length - j.washer - (min(grips) - j.pull_in), length - j.washer - max(grips) - start
                if in_thread < lo - EPS:
                    return f"tip {mm(tip)}, {mm(lo - in_thread)} short of the {mm(lo)} wanted"
                if tip <= limit + EPS:
                    return f"tip {mm(tip)}, fits"
                if abs(limit - floor) < EPS:
                    return f"tip {mm(tip)}, {mm(tip - limit)} past the limit and the hole's floor {mm(limit)}: it would bottom before the head seats"
                beyond = f"{mm(tip - floor)} past the hole's floor {mm(floor)}: it would bottom before the head seats" if tip > floor + EPS else f"{mm(floor - tip)} short of the hole's floor {mm(floor)}"
                return f"tip {mm(tip)}, {mm(tip - limit)} past the limit {mm(limit)}, {beyond}"

            fit_lo, fit_hi = max(grips) + j.washer + start + lo, min(grips) - j.pull_in + j.washer + limit
            note(f"{name}: a length of {mm(fit_lo)} to {mm(fit_hi)} would fit. " + tried(j, verdict))
    elif j.kind == "insert":  # 5
        length = j.insert_length  # fasteners.Joint refuses a size with no insert, and a length that is not one of its size's
        mouths = [seat * Pos(0, 0, -j.grip) for seat in j.seats]
        airs = [stack_air(seat, j.size, j.grip, parts) for seat in j.seats]
        ok &= expect(all(abs(a - declared_air) <= AIR_TOL for a in airs), f"{name}: stack under the head: seat to the insert's mouth {mm(j.grip)} mm; air in it {mm(min(airs))} .. {mm(max(airs))} mm; {air_words}")
        bores_ok, text, kinds = insert_bores(name, mouths, length, parts, j.size)
        blind = [k == "blind" for k in kinds]
        ok &= expect(bores_ok, text)
        engage, engage_tight = below - j.grip, below - (j.grip - j.pull_in)
        engaged = min(engage, length)  # a screw that runs on past the insert is in thread over the insert's length, no more
        lo, bottom = min(j.size.min_engage, length), length + F.INSERT_EXTRA
        row.update(grip=j.grip, air=max(airs), tip=engage_tight, engage=engaged)
        beyond = f" (the screw runs {mm(engage)} mm past the mouth: the insert's whole length is engaged)" if engage > length + EPS else ""
        low_ok = expect(engaged >= lo - EPS, f"{name}: as drawn, screw {j.length}{f' less the {j.washer} washer' if j.washer else ''} less the grip {mm(j.grip)}: {mm(engaged)} mm in the {length} mm insert{beyond}: at least {mm(lo)} wanted; margin {mm(engaged - lo, sign=True)}")
        high_ok = True
        if any(blind):
            row.update(room=bottom - TIP_ROOM - engage_tight)
            high_ok = expect(engage_tight <= bottom - TIP_ROOM + EPS, f"{name}: tightened, tip {mm(engage_tight)} mm past the mouth; {blind.count(True)} blind bore(s), {bottom:.1f} deep: tip stops {mm(bottom - engage_tight)} mm short of the bottom (at least {TIP_ROOM})")
        relieved = [m for m, k in zip(mouths, kinds, strict=True) if k == "relieved"]

        def relief_meets(tip):
            """(what a pin of the screw's clearance size less PIN_SLACK meets below the relieved bores, the pin's length): from the bores' bottom to TIP_ROOM past a tip `tip` below the mouth. Length 0 or less: the tip and its room stay in the bore."""
            reach = tip + TIP_ROOM - bottom
            if reach <= EPS:
                return [], reach
            pin = Pos(0, 0, -(bottom + reach / 2)) * Cylinder((j.size.clear_d - PIN_SLACK) / 2, reach)
            return [hit for m in relieved for hit in hits(m * pin, parts + motors)], reach

        if relieved:
            relief_hits, reach = relief_meets(engage_tight)
            if reach > EPS:
                high_ok &= expect(not relief_hits, f"{name}: tightened, tip {mm(engage_tight)} mm past the mouth; {len(relieved)} blind bore(s), {bottom:.1f} deep, with a relief hole below: all {length} mm of the insert engaged, tip {mm(engage_tight - length)} mm past the insert; a pin {j.size.clear_d - PIN_SLACK:.1f} wide from the bore's bottom to {TIP_ROOM} past the tip ({mm(reach)} long) overlaps: {listed(relief_hits)} (nothing wanted: the relief hole is at least {j.size.clear_d - PIN_SLACK:.1f} mm wide that far)")
            else:
                note(f"{name}: {len(relieved)} blind bore(s) with a relief hole below: tightened, tip {mm(engage_tight)} mm past the mouth stops {mm(bottom - engage_tight)} mm short of the bore's bottom")
        if kinds.count("through"):
            note(f"{name}: {kinds.count('through')} through bore(s): no bottom for the tip to stop short of; the shank line above tests what lies behind (tightened, tip {mm(engage_tight)} mm past the mouth)")
        ok &= low_ok and high_ok
        if not (low_ok and high_ok):

            def verdict(n):
                e = n - j.washer - j.grip
                if e < lo - EPS:
                    return f"{mm(e)} in the insert, {mm(lo - e)} short of the {mm(lo)} wanted"
                if any(blind) and e + j.pull_in > bottom - TIP_ROOM + EPS:
                    return f"{mm(e)} in the insert, tip {mm(e + j.pull_in - (bottom - TIP_ROOM))} too near the blind bore's bottom"
                if relieved and relief_meets(e + j.pull_in)[0]:
                    return f"{mm(e)} in the insert, but past the bore's bottom the relief hole is too narrow or too short: a {j.size.clear_d - PIN_SLACK:.1f} mm pin to {TIP_ROOM} past the tip meets {listed(relief_meets(e + j.pull_in)[0])}"
                met = shank_meets(j, n, parts, motors)
                return f"{mm(e)} in the insert, but the shank meets {met}" if met else f"{mm(e)} in the insert, fits"

            if all(blind):
                upper = f" and at most {mm(j.grip - j.pull_in + j.washer + bottom - TIP_ROOM)}"
            elif "through" in kinds:
                upper = ", and short enough to miss what lies behind the through bore"
            else:
                upper = f", and short enough that the tip and {TIP_ROOM} mm beyond it stay in the relief hole"
            note(f"{name}: a length of at least {mm(j.grip + j.washer + lo)} is wanted{upper}. " + tried(j, verdict))
    elif j.kind == "nut":  # 6
        ok &= expect(j.size is F.M3, f"{name}: nut joints are M3 (this one: {j.size.name}): the nut's size and the BOM line know no other size")
        nut_hits, shares, airs = [], [], []
        for seat in j.seats:
            near = seat * Pos(0, 0, -j.grip)  # the nut's face nearer the head
            nut_hits += hits(near * (Pos(0, 0, -F.NUT_M3_H / 2) * Cylinder(F.NUT_M3_AF / 2, F.NUT_M3_H)), parts + motors)
            if j.nut_bought is None:
                shares.append(bearing_share(near * Pos(0, 0, BEAR_T), j.size.clear_d, F.NUT_M3_AF, j.nut_part, parts))
            airs.append(stack_air(seat, j.size, j.grip, parts))
        past = below - j.grip - F.NUT_M3_H
        row.update(grip=j.grip, air=max(airs), tip=below - (j.grip - j.pull_in), engage=F.NUT_M3_H if past >= -EPS else below - j.grip, room=past)
        ok &= expect(all(abs(a - declared_air) <= AIR_TOL for a in airs), f"{name}: stack between head and nut: {mm(j.grip)} mm; air in it {mm(min(airs))} .. {mm(max(airs))} mm; {air_words}")
        ok &= expect(not nut_hits, f"{name}: nut ({F.NUT_M3_AF} x {F.NUT_M3_H} disc) {mm(j.grip)} mm from the seat overlaps: {listed(nut_hits)} (nothing wanted)")
        if j.nut_bought:
            note(f"{name}: nut bears on {j.nut_bought}, which is not drawn: not tested")
        else:
            ok &= expect(min(shares) >= BEAR_MIN, f"{name}: ring under the nut ({j.size.clear_d:.1f} to {F.NUT_M3_AF:.1f} mm) in {j.nut_part}: {100 * min(shares):.1f} % (at least {100 * BEAR_MIN:.0f})")
        reach_ok = expect(past >= -EPS, f"{name}: as drawn, screw {j.length}{f' less the {j.washer} washer' if j.washer else ''}, grip {mm(j.grip)} to the nut: tip {mm(past, sign=True)} mm past the nut's far face (0 or more wanted); tightened {mm(past + j.pull_in, sign=True)}")
        ok &= reach_ok
        if not reach_ok:

            def verdict(n):
                e = n - j.washer - j.grip - F.NUT_M3_H
                if e < -EPS:
                    return f"tip {mm(-e)} short of the nut's far face"
                met = shank_meets(j, n, parts, motors)
                return f"tip {mm(e, sign=True)} past the nut, but the shank meets {met}" if met else f"tip {mm(e, sign=True)} past the nut, fits"

            note(f"{name}: a length of at least {mm(j.grip + j.washer + F.NUT_M3_H)} is wanted. " + tried(j, verdict))
    elif j.kind == "free":  # 7
        note(f"{name}: free, not tested beyond its head: {j.target}")
    else:
        ok &= expect(False, f"{name}: into = {j.into!r}: no rule for this kind")
    row["ok"] = ok
    return row


# --- 8. The grep gate's patterns
LEGACY = (1.55, 1.7, 2.0, 2.025, 2.2, 2.25, 2.3, 2.9, 2.95, 3.0, 3.1, 3.6, 3.8)  # sizes the part files had before the table
SIZE_WORDS = ("SCREW", "HEAD", "INSERT", "NUT", "CLEAR")
SIZE_SUFFIXES = ("_R", "_D", "_AF", "_W", "_H", "_T", "_BORE", "_DIA")
ALLOWED_NAMES = {  # (file, name): why it may stay
    ("parts/gripper_mech.py", "FINGER_HEAD_R"): "room round a head on the finger; also a fillet radius, it shapes the finger",
    ("parts/gripper_mech.py", "NUT_H"): "depth of the crank's nut pockets, 2.6: not the table's pocket depth, the crank is 5 mm thick",
    ("parts/gripper.py", "NUT_R"): "where the nut slots sit, from the axis: a position, not a size",
    ("parts/gripper.py", "NUT_W"): "the nut slot's width: reads F.M3.nut_pocket_af",
    ("parts/gripper.py", "NUT_T"): "the nut slot's thickness, 2.7 for a 2.4 nut: a slot, not the table's pocket",
    ("parts/gripper.py", "NUT_HALF_H"): "the nut slot's half height: the nut rests on its lower corner",
}
ASSIGN = re.compile(r"^\s*((?:[A-Z][A-Z0-9_]*\s*,\s*)*[A-Z][A-Z0-9_]*)\s*=(?!=)")
NUMBER = r"(\d+(?:\.\d+)?)"
BARE = re.compile(r"(?:\b(?:Cylinder|Circle|RegularPolygon|_hole|_radial)|_cyl(?:_[xyz])?)\(\s*" + NUMBER + r"\s*(?:/\s*2(?:\.0)?\s*)?[,)]|\bradius\s*=\s*" + NUMBER)


def table_literals():
    """Every size in fasteners.py, as a diameter and as a radius, and the sizes the part files used to carry."""
    diameters = {F.insert_bore_d(size) for size in F.INSERT_SIZES} | {F.NUT_M3_AF, F.NUT_M3_AC, F.M2_PILOT_D}
    diameters |= {F.countersink_d(size) for size in F.SIZES if size.head == "countersunk"}
    for size in F.SIZES:
        diameters |= {v for v in (size.clear_d, size.cbore_d, size.head_d, size.nut_pocket_af) if v is not None}
    return sorted({round(v, 4) for v in diameters} | {round(v / 2, 4) for v in diameters} | set(LEGACY))


def forbidden_name(name):
    return (name.endswith(SIZE_SUFFIXES) and any(w in name for w in SIZE_WORDS)) or re.fullmatch(r"M\d+_[RD]", name) is not None


def gate(path, line, literals):
    """Why this line of a part file is not allowed, or None."""
    m = ASSIGN.match(line)
    if m:
        names = [n.strip() for n in m.group(1).split(",")]
        bad = [n for n in names if forbidden_name(n) and (path, n) not in ALLOWED_NAMES]
        if bad:
            return f"defines {', '.join(bad)}"
    for m in BARE.finditer(line):
        value = float(m.group(1) or m.group(2))
        if round(value, 4) in literals:
            return f"passes {value} as a bare size"
    return None


GATE_SAMPLES = (  # (line, must it be caught)
    ("SCREW_R = 1.7", True),
    ("    M3_R, M4_R = 1.7, 2.2", True),
    ("PLATE_HEAD_D = 5.8", True),
    ("LEG_T, NUT_POCKET_R = 8.0, 2.85", True),
    ("    part = part - Pos(x, y, 0) * Cylinder(1.55, 10)", True),
    ("    part = part - K._cyl_y(2.9, 0, 1, x, z)", True),
    ("    part = part - _cyl(3.1 / 2, 0, 1)", True),
    ("    part = part - _cyl_z(2.05, 0, 1)", True),
    ("    tool = Cylinder(radius=1.9, height=5.5)", True),
    ("    part = part - _hole(2.05, -1, 9, x, y)", True),
    ("    part = part - _radial(1.55, 0, 20, a, z)", True),
    ("    section = Circle(1.55) + Rectangle(2, 2)", True),
    ("    nut = RegularPolygon(2.85, 6)", True),
    ("INSERT_BORE = 4.05", True),
    ("M3_HEAD_DIA = 6.0", True),
    ("NUT_AF, NUT_POCKET_H = 5.7, 3.0", True),
    ("PLATE_SCREW_W = 3.4", True),
    ("HEAD_T = 3.0", True),
    ("    section = Circle(R_LOBE) + taper", False),
    ("    nut = RegularPolygon(F.M3.nut_pocket_af / math.sqrt(3), 6)", False),
    ("LID_INSERT_L = 8", False),
    ("    ok = SCREW_R == 1.7", False),
    ("SCREW_R == 1.7", False),
    ("SCREW_X, SCREW_END = 12.6, 7.5", False),
    ("ROTOR_HEAD_SINK = 3.5", False),
    ("    part = part - st * F.clearance(F.M3, 6) - st * F.counterbore(F.M3)", False),
    ("    part = part - Pos(x, y, 0) * Cylinder(F.M3.clear_d / 2, 10)", False),
    ("    part = part - _cyl_y(20.0, 0, 1)", False),
    ("    if SCREW_R == 1.7:", False),
    ("CUP_R = BRG_R_OUT + 3.0", False),
)

# --- Build
os.makedirs(os.path.dirname(OUT_BOM), exist_ok=True)
parts = boxed(arm.build_links("home"))
motors = boxed(arm.build_motors("home"))
joints = arm.build_joints("home")
holes = motor_holes() + carriage_holes(P.GRIP_DEFAULT_OPEN)
out.append(f"arm at home: {len(parts)} parts, {len(motors)} motors, {len(joints)} joints, {sum(len(j.seats) for j in joints)} screws, {len(holes)} motor holes")
out.append("sizes: " + "; ".join(f"{s.name} hole {s.clear_d} head {s.head_d} x {s.head_h}" + (f", countersink {F.countersink_d(s)} x {F.CSK_ANGLE:.0f} deg" if s.head == "countersunk" else f" in a {s.cbore_d} x {s.sink} counterbore" if s.cbore_d else ", no counterbore") for s in F.SIZES) + f"; insert bores {', '.join(f'{s.name} {F.insert_bore_d(s)}' for s in F.INSERT_SIZES)}, blind depth L + {F.INSERT_EXTRA}; washer M3 {F.WASHER_M3_T} thick (from memory; no joint uses one)")
groups = {}
for h in holes:
    groups.setdefault((h["motor"], h["group"]), h)
not_drawn = sorted(f"{motor} {group}" for (motor, group), h in groups.items() if not hole_drawn(h, parts + motors))
out.append(f"threaded holes (motors and the two MGN7C carriages): {len(groups) - len(not_drawn)} of {len(groups)} hole groups are drawn in the models (as tap-drill holes; probed on each hole's axis). Not drawn: {', '.join(not_drawn) or 'none'}: a screw into one of those is tested against the lib's figures alone, with no geometry behind them")

# --- 1. declarations
out.append("-- 1. declarations")
names = [j.name for j in joints]
expect(len(set(names)) == len(names), f"joint names unique: {len(names)} names, {len(set(names))} different")
for size in F.SIZES:
    if size.sink is not None:
        expect(abs(size.sink - (size.head_h + SINK_OVER_HEAD)) < EPS, f"{size.name}: counterbore depth {size.sink} = head height {size.head_h} + {SINK_OVER_HEAD}")
for j in joints:
    length_ok = j.length in F.allowed_lengths(j.size) or (j.kind == "free" and j.length is None) or not j.counted
    insert_ok = j.kind != "insert" or j.insert_length in F.insert_lengths(j.size)
    shown = f"x {j.length}" if j.length is not None else "length not declared"
    text = f"{j.name}: {len(j.seats)} x {j.size.name} {shown}{f', washer {j.washer}' if j.washer else ''}, into {j.into}; head in {j.head_part} (lengths allowed for {j.size.name}: {F.allowed_lengths(j.size)}, inserts {', '.join(f'{s.name} {F.insert_lengths(s)}' for s in F.INSERT_SIZES)})"
    if j.kind == "free" and length_ok:
        note(f"{text}: declared free, NOT TESTED for fit" + ("" if j.counted else "; an accessory, not counted"))
    elif not j.counted:
        note(f"{text}: an accessory, NOT COUNTED: outside the allowed lengths and the BOM's totals (owner, 2026-12-06); still tested below")
    else:
        expect(j.kind in F.JOINT_KINDS and length_ok and insert_ok, text)

# --- 2 to 7
out.append("-- 2 to 7. each joint")
rows = [check_joint(j, parts, motors, holes) for j in joints]
out.append("-- gripper's moving screws again, jaws open")
parts_open = boxed(arm.build_links("home", jaws_open=True))
open_joints = arm.build_moving_joints("home", jaws_open=True)
holes_open = motor_holes() + carriage_holes(gripper_rack.JAW_OPEN)
rows_open = [check_joint(j, parts_open, motors, holes_open, " (open)") for j in open_joints]

# --- Pad inserts: all twelve bores, with or without a screw
out.append("-- accessory pads' insert bores")
pad_mouths = [arm.link_frame("w6") * m for m in gripper.pad_insert_mouths()]
pads_ok, pads_text, _ = insert_bores("pads", pad_mouths, gripper.PAD_INSERT_L, parts)
expect(pads_ok, pads_text)

# --- 8. grep gate
out.append("-- 8. no fastener sizes in the part files")
literals = table_literals()
missed = [line for line, caught in GATE_SAMPLES if (gate("sample", line, literals) is not None) != caught]
expect(not missed, f"the gate's own test: {len(GATE_SAMPLES)} sample lines ({sum(c for _, c in GATE_SAMPLES)} that must be caught, {sum(not c for _, c in GATE_SAMPLES)} that must pass); wrongly judged: {missed or 'none'}")
bad = []
for path in sorted(glob.glob("parts/*.py")):
    with open(path) as fh:
        for n, line in enumerate(fh, 1):
            why = gate(path, line, literals)
            if why:
                bad.append(f"{path}:{n} {why}: {line.strip()[:70]}")
expect(not bad, f"parts/*.py: lines that define a size name (one of {', '.join(SIZE_WORDS)} in it and ending {', '.join(SIZE_SUFFIXES)}; or M<n>_R / _D) or pass a table size to Cylinder, Circle, RegularPolygon, _cyl, _cyl_x/y/z, _hole or _radial as a bare first argument, '<size> / 2' or radius=: {bad or 'none'} (a lint for these forms, not a proof: see fasteners.py)")
note(f"sizes looked for as bare numbers: {literals}")
out.append("allowed names (stay in their part files):")
for (path, const), why in ALLOWED_NAMES.items():
    module = {"parts/gripper_mech.py": gripper_mech, "parts/gripper.py": gripper, "parts/wrist.py": wrist}[path]
    note(f"{path} {const} = {getattr(module, const)}: {why}")
out.append("parts/gripper_mech.py (the crank-slider gripper) is NOT PART OF THE ARM since 2026-12-06 (arm.py builds parts/gripper_rack.py): its screws are not declared to the arm, not tested and not in the BOM; the file still builds and takes its sizes from the table, and the grep above covers it")
out.append("not from the table (stay in their part files):")
for mod, const, why in (
    (shoulder, "CAP_ACCESS_R", "scallop in the pocket rim above each J1 stator screw's head"),
    (d405_mount, "CUP_HOLE_R", "camera screws' holes, as in the reference mesh"),
    (d405_mount, "DRIVER_R", "room for a driver over a cap head"),
    (shoulder, "ROTOR_HEAD_SINK", "depth, not F.M3.sink"),
    (wrist, "J5_WALL_SINK", "depth, not F.M3.sink"),
    (gripper, "RING_REAR_SINK", "depth, not F.M3.sink"),
    (gripper_mech, "CARRIAGE_HEAD_SINK", "depth, not F.M2.sink (crank-slider gripper, not in the arm)"),
    (gripper_rack, "FINGER_M2_SEAT", "finger under the M2 heads, on the pocket's floor"),
    (gripper_rack, "Z_FLANGE", "pinion's flange; the countersunk M4 heads are flush with its top"),
    (gripper, "M4_UNDER_HEAD", "disc under the J6 rotor screws' heads"),
    (gripper_mech, "M4_UNDER_HEAD", "crank under the rotor screws' heads (crank-slider gripper, not in the arm)"),
    (gripper_mech, "PIN_LIP_R", "lip on the crank under each rod bearing (crank-slider gripper, not in the arm)"),
):
    note(f"{mod.__name__.split('.')[-1]}.{const} = {getattr(mod, const)}: {why}")


# --- 9. holes cut against screws declared
def hole_faces(solid, radii):
    """[(radius, point on the axis, axis direction, face centre)] of the solid's cylindrical faces of these radii that are holes: concave, wrapping more than HOLE_ARC_MIN."""
    found = []
    for face in solid.faces():
        if face.geom_type != GeomType.CYLINDER:
            continue
        surface = BRepAdaptor_Surface(face.wrapped)
        radius = surface.Cylinder().Radius()
        if not any(abs(radius - r) < 1e-3 for r in radii) or surface.LastUParameter() - surface.FirstUParameter() <= HOLE_ARC_MIN:
            continue
        axis = surface.Cylinder().Axis()
        a, e = Vector(axis.Location().X(), axis.Location().Y(), axis.Location().Z()), Vector(axis.Direction().X(), axis.Direction().Y(), axis.Direction().Z())
        centre = face.center()
        on_face = face.position_at(0.5, 0.5)
        radial = (on_face - a) - e * (on_face - a).dot(e)
        if face.normal_at(on_face).dot(radial) < 0:  # material outside the cylinder: a hole, not a pin or a rounded edge
            found.append((radius, a, e, centre))
    return found


def on_axis(point, direction, a, e):
    """Is the line through a along e the line through point along direction, within AXIS_TOL?"""
    rel = a - point
    return abs(direction.dot(e)) > 0.999 and (rel - direction * rel.dot(direction)).length <= AXIS_TOL


out.append("-- 9. holes cut against screws and inserts declared")
all_radii = sorted({size.clear_d / 2 for size in F.SIZES} | {F.M2_PILOT_D / 2})  # a 2.0 mm pilot hole in a printed part is looked for, and no joint can claim it (since 2026-12-08 no screw of the arm cuts its own thread)
drawn = [(s.label, hole_faces(s, all_radii)) for s, _ in parts]
seat_axes = [(j, seat.position, z_dir(seat)) for j in joints for seat in j.seats]
unclaimed = []
for label, faces in drawn:
    if label in NOT_PRINTED:
        continue
    for radius, a, e, centre in faces:
        if not any(on_axis(o, d, a, e) and abs(radius - j.size.clear_d / 2) < 1e-3 for j, o, d in seat_axes):
            unclaimed.append(f"{label}: {2 * radius:.1f} mm hole at ({centre.X:.1f}, {centre.Y:.1f}, {centre.Z:.1f})")
expect(not unclaimed, f"printed parts: holes of a screw's size ({', '.join(f'{2 * r:.1f}' for r in all_radii)} mm) that lie on no declared screw's axis: {unclaimed or 'none'}")
holed = {}
for j in joints:
    holed[j.name] = sum(any(on_axis(seat.position, z_dir(seat), a, e) and abs(radius - j.size.clear_d / 2) < 1e-3 for _, faces in drawn for radius, a, e, _ in faces) for seat in j.seats)
    if j.kind == "free" and holed[j.name] < len(j.seats):
        note(f"{j.name}: {holed[j.name]} of {len(j.seats)} screws have a {j.size.clear_d} mm hole on their axis (free: its holes are not the table's size)")
    else:
        expect(holed[j.name] == len(j.seats), f"{j.name}: {holed[j.name]} of {len(j.seats)} screws have a hole of their size ({j.size.clear_d:.1f} mm) on their axis in a drawn part")
insert_mouths = [(j.name, j.size, j.insert_length, seat * Pos(0, 0, -j.grip)) for j in joints if j.kind == "insert" for seat in j.seats]
on_pad = lambda m: any((m.position - p.position).length < 0.01 for p in pad_mouths)  # noqa: E731
insert_mouths += [("pads without a screw", F.M3, gripper.PAD_INSERT_L, m) for m in pad_mouths if not any((m.position - q.position).length < 0.01 for _, _, _, q in insert_mouths)]
bored = {}  # (joint, size, insert length): per mouth, is there a bore of the size's width under it
for size in F.INSERT_SIZES:
    bore_d = F.insert_bore_d(size)
    bores = [(label, face) for label, faces in ((s.label, hole_faces(s, [bore_d / 2])) for s, _ in parts) if label not in NOT_PRINTED for face in faces]
    mouths_of = [(name, length, m) for name, sz, length, m in insert_mouths if sz is size]
    stray = [f"{label}: at ({c.X:.1f}, {c.Y:.1f}, {c.Z:.1f})" for label, (_, a, e, c) in bores if not any(on_axis(m.position, z_dir(m), a, e) for _, _, m in mouths_of)]
    expect(not stray, f"printed parts: {bore_d} mm bores ({size.name} inserts) that lie on no declared insert's axis: {stray or 'none'}")
    for name, length, m in mouths_of:
        has = any(on_axis(m.position, z_dir(m), a, e) and -(length + F.INSERT_EXTRA + 1.0) <= (c - m.position).dot(z_dir(m)) <= 0.0 for _, (_, a, e, c) in bores)
        bored.setdefault((name, size, length), []).append(has)
for (name, size, length), has in bored.items():
    expect(all(has), f"{name}: {sum(has)} of {len(has)} declared {size.name} x {length} mm inserts have a {F.insert_bore_d(size)} mm bore under their mouth")

# --- Summary table
out.append("-- joints (mm; air: in the stack under the head; tip: past the hole's face / insert's mouth / nut's near face, tightened; engaged: in thread, insert or nut; room: to the limit, the bore's bottom less 0.3, or past the nut)")
out.append(f"     {'name':20s} {'screw':11s} {'qty':>3s}  {'into':26s} {'grip':>6s} {'air':>5s} {'tip':>6s} {'engaged':>7s} {'room':>6s}  result")
fmt = lambda v, w=6: " " * (w - 1) + "-" if v is None else f"{mm(v):>{w}s}"  # noqa: E731
for j, row in zip(joints, rows, strict=True):
    screw = f"{j.size.name.split()[0]}x{j.length if j.length is not None else '?'}" + ("" if j.size.head == "cap" else f" {HEAD_SHORT.get(j.size.head, j.size.head)}")
    result = "FAIL" if not row["ok"] else ("not tested" if j.kind == "free" else "ok")
    out.append(f"     {j.name:20s} {screw:11s} {len(j.seats):3d}  {j.into.split(' (')[0].split(',')[0][:26]:26s} {fmt(row['grip'])} {fmt(row['air'], 5)} {fmt(row['tip'])} {fmt(row['engage'], 7)} {fmt(row['room'])}  {result}")
for j, row in zip(open_joints, rows_open, strict=True):
    result = "FAIL" if not row["ok"] else ("not tested" if j.kind == "free" else "ok")
    out.append(f"     {row['name']:66s} {result}")

# --- BOM, from the same joints (nuts: M3 only; inserts: M3 and M2)
screws, inserts, nuts, unchecked, accessories = {}, {}, [], [], []
heads = {size.name: size.head for size in F.SIZES}
pad_used = []
for j in joints:
    n = len(j.seats)
    length = f" x {j.length}" if j.length is not None else ", length not declared"
    if not j.counted:
        accessories.append(f"  {j.size.name}{length}   qty {n:<3d}  {j.name}: into {j.into}")
    elif j.kind == "free":
        unchecked.append(f"  {j.size.name}{length}   qty {n:<3d}  {j.name}: {j.target}")
    elif j.length is not None:
        screws.setdefault((j.size.name, j.length), []).append((j.name, n))
    if j.kind == "insert":
        if all(on_pad(seat * Pos(0, 0, -j.grip)) for seat in j.seats):
            pad_used.append((j.name, n))
        else:
            inserts.setdefault((j.size.name, j.insert_length), []).append((j.name, n))
    if j.kind == "nut":
        nuts.append((j.name, n))
pad_detail = ": " + ", ".join([f"{name} uses {n}" for name, n in pad_used] + [f"{len(pad_mouths) - sum(n for _, n in pad_used)} unused"])
inserts.setdefault((F.M3.name, gripper.PAD_INSERT_L), []).append(("accessory pads", len(pad_mouths)))
where = lambda items: ", ".join(f"{name} ({n}){pad_detail if name == 'accessory pads' else ''}" for name, n in items)  # noqa: E731
bom = ["screws"]
for (size, length), items in sorted(screws.items()):
    bom.append(f"  {size.split()[0]} x {length:<3d} {heads[size]} head   qty {sum(n for _, n in items):<3d}  {where(items)}")
bom.append("lengths in use: " + "; ".join(f"{cls}: {', '.join(str(n) for n in sorted({length for (size, length) in screws if size.split()[0] == cls}))}" for cls in sorted({size.split()[0] for size, _ in screws})))
bom.append("inserts")
bom.append(f"  ({'; '.join(f'{s.name}: {F.insert_od(s)} mm outside, bore {F.insert_bore_d(s)}' for s in F.INSERT_SIZES)})")
for (size_name, length), items in sorted(inserts.items()):
    bom.append(f"  {size_name} x {length:<3d} qty {sum(n for _, n in items):<3d}  {where(items)}")
bom.append("nuts")
bom.append(f"  M3 hex     qty {sum(n for _, n in nuts):<3d}  {where(nuts)}")
bom.append("not checked (length not declared; only the head is tested)")
bom += unchecked
bom.append("accessories, not counted (owner, 2026-12-06: outside the totals above and the allowed lengths)")
bom += accessories
out.append("-- BOM (exports/bom_fasteners.txt)")
out += bom
# Cross-check against what is cut (rule 9), not against the list the BOM was summed from.
cut = {}
for j in joints:
    if j.length is not None and j.counted and j.kind != "free":
        cut[(j.size.name, j.length)] = cut.get((j.size.name, j.length), 0) + holed[j.name]
listed_qty = {key: sum(n for _, n in items) for key, items in screws.items()}
expect(cut == listed_qty, f"BOM cross-check, screws: holes of the screw's size found on declared axes, by size and length: {dict(sorted(cut.items()))}; BOM: {dict(sorted(listed_qty.items()))}")
bores_found = {}
for (name, size, length), has in bored.items():
    bores_found[(size.name, length)] = bores_found.get((size.name, length), 0) + sum(has)
insert_qty = {key: sum(n for _, n in items) for key, items in inserts.items()}
expect(bores_found == insert_qty, f"BOM cross-check, inserts: bores found under declared mouths, by size and insert length: {dict(sorted(bores_found.items()))}; BOM: {dict(sorted(insert_qty.items()))}")
note("nuts have no feature of their own to count in every joint (ring_side's three sit in slots, not pockets): their BOM line is the sum over 'nut' joints, each tested by rule 6")
bom.append(f"checks/fastener_check.txt: FAILURES: {fails}" + (" (this list is of screws as declared, fitting or not)" if fails else ""))

out.append(f"FAILURES: {fails}")
print("\n".join(out))
with open(OUT_TXT, "w") as fh:
    fh.write("\n".join(out) + "\n")
with open(OUT_BOM, "w") as fh:
    fh.write("\n".join(bom) + "\n")
sys.exit(1 if fails else 0)
