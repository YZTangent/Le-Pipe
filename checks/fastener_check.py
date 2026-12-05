"""Check of every declared screw (fasteners.Joint) against the assembled arm. Writes fastener_check.txt and
exports/bom_fasteners.txt.

Arm at 'home', jaws closed; the gripper's moving screws are tested a second time with the jaws open ('(open)').
Each screw is modelled as a head (size.head_d x size.head_h) on its seat and a shank (size.d x declared length).
One line per joint and rule:
1. names unique; length one of fasteners.SCREW_LENGTHS (a 'free:' joint may leave it undeclared); insert lengths
   one of fasteners.INSERT_LENGTHS;
2. head: overlaps no part and no motor; a ring head_d wide round the hole, 0.1 mm under the seat, lies at least
   90 % in the part the head is declared to sit in;
3. shank: overlaps no part; a screw into a nut or an insert must miss the motors too (a screw into a motor's
   thread is not tested against motors: their threads are drawn as tap-drill holes);
4. thread: the screw's axis passes within 0.2 mm of a hole of the named motor and group (a rotor's holes may be
   turned about the motor's axis: the motor models do not turn their rotors); engagement = length - (seat to the
   hole's mouth); min(min_engage, depth - 0.3) <= engagement <= depth - 0.3 (a thread shallower than min_engage
   is taken whole, less 0.3: the line says so), depth being the SMALLEST figure given for
   that hole (lib/*_spec.json depth_mm, its max_screw_engagement_mm / datasheet_thread_depth_mm, the maker's
   drawing quoted in its 'thread' text; RS10P rear cap: lib/robstride_rs10p.py);
5. insert: from its mouth (seat moved in by the declared grip) a pin 3.7 mm wide and L + 0.3 long (through
   bore: L long) overlaps nothing; a sleeve 0.6 to 1.6 mm outside the bore over L (through bore: over L - 0.5 if
   the plastic is that much shorter) is at least 99.9 % one part; engagement = length - grip >= min(min_engage, L);
   where the bore is blind the tip stops 0.3 short of its bottom (L + 0.5); a through bore has no such test;
6. nut: a disc 5.5 x 2.4 at the declared grip overlaps nothing; the tip reaches the nut's far face;
7. free: listed with its reason, not tested for engagement;
8. no part file defines a screw, head, insert or clearance radius of its own, or passes one as a bare number.
"""
import glob
import json
import math
import re
import sys

from build123d import Cylinder, Pos

import arm
import fasteners as F
import lib.robstride_rs10p as RS10P
import params as P
from parts import d405_mount, gripper, gripper_mech, shoulder, wrist

out, fails = [], 0
TOL = 0.01  # mm3
EPS = 1e-6  # mm, on comparisons of lengths
AXIS_TOL = 0.2  # mm, screw axis to the motor hole's axis
TIP_ROOM = 0.3  # mm, tip to the bottom of a blind thread or bore
BEAR_MIN = 0.90  # share of the ring under the head that must be in the head's part
SLEEVE_MIN = 0.999  # share of the sleeve round an insert that must be one part
OPEN_MOVING = ("crank_", "rod_pin_", "carriage_", "finger_")  # joints that move with the jaws


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")


def note(text):
    out.append(f"     {text}")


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


# --- Motor holes, placed as params.motor_mounts places the motors
def _group(hole_id):
    g = re.sub(r"_?\d+$", "", hole_id)
    return "rotor" if g.startswith("rotor") else g


def _depths(hole):
    figures = {"spec depth_mm": hole["depth_mm"]}
    for key in ("max_screw_engagement_mm", "datasheet_thread_depth_mm"):
        if key in hole:
            figures[key] = hole[key]
    drawing = re.search(r"drawing[^;)]*depth (\d+(?:\.\d+)?) mm", hole.get("thread", ""))
    if drawing:
        figures["maker's drawing"] = float(drawing.group(1))
    return figures


def motor_holes():
    """[dict(motor, kind, group, mouth, inward, axis_o, axis_d, depths)] for every mounting hole of every motor."""
    table = []
    for label, loc in P.motor_mounts(P.frames(**P.POSES["home"])).items():
        kind = label.split("_")[0]
        spec = json.load(open(f"lib/robstride_{kind}_spec.json"))
        holes = [(_group(h["id"]), h["location_mm"], h["axis"], _depths(h)) for h in spec["mounting_holes"]]
        if kind == "rs10p":  # the rear cap's four M3 holes are in the lib module, not in the spec's mounting_holes
            rear = {"maker's drawing (lib STATOR_REAR_MIN_THREAD_DEPTH)": RS10P.STATOR_REAR_MIN_THREAD_DEPTH, "STEP bore (lib STATOR_REAR_STEP_BORE_DEPTH)": RS10P.STATOR_REAR_STEP_BORE_DEPTH}
            holes += [("stator_rear", (x, y, RS10P.STATOR_REAR_FACE_Z), (0, 0, 1), rear) for x, y in RS10P.STATOR_REAR_HOLES_XY]
        o = loc.position
        d = z_dir(loc)
        for group, pos, axis, depths in holes:
            mouth = (loc * Pos(*pos)).position
            inward = (loc * Pos(*axis)).position - o
            table.append(dict(motor=label, kind=kind, group=group, mouth=mouth, inward=inward, axis_o=o, axis_d=d, depths=depths))
    return table


def find_hole(seat, holes):
    """The motor hole this screw goes into: (hole, off-axis mm, seat-to-mouth mm, rotor turn deg or None), or None."""
    o, d = seat.position, z_dir(seat) * -1
    best = None
    for h in holes:
        if h["inward"].dot(d) < 0.99:
            continue
        rel = h["mouth"] - o
        along = rel.dot(d)
        off = (rel - d * along).length
        turn = None
        if off > AXIS_TOL and h["group"] == "rotor":  # same circle about the motor's axis: the rotor turned
            def radial(p):
                r = p - h["axis_o"]
                return r - h["axis_d"] * r.dot(h["axis_d"])
            ra, rb = radial(o), radial(h["mouth"])
            if abs(ra.length - rb.length) <= AXIS_TOL and ra.length > 1e-6:
                off = abs(ra.length - rb.length)
                turn = math.degrees(math.acos(max(-1.0, min(1.0, ra.dot(rb) / (ra.length * rb.length)))))
        key = (off > AXIS_TOL, round(abs(along), 3) if off <= AXIS_TOL else off, turn or 0.0)  # on the axis: the nearest mouth (a rotor's: the least turned); else the least off
        if along > -0.5 and (best is None or key < best[0]):
            best = (key, (h, off, along, turn))
    return None if best is None else best[1]


def check_joint(j, parts, motors, holes, tag=""):
    """Rules 2 to 7 for one placed joint. Returns a row for the summary table."""
    name = j.name + tag
    known = j.length != F.LENGTH_UNKNOWN
    kind = j.into.split(":")[0]
    row = dict(name=name, grip=None, engage=None, depth=None)
    n_before = fails

    # 2. head
    head_hits, bear = [], []
    for seat in j.seats:
        head_hits += hits(seat * j.head(), parts + motors)
        if not j.head_part.startswith("bought:"):
            ring = seat * (Pos(0, 0, -0.05) * (Cylinder(j.size.head_d / 2, 0.1) - Cylinder(j.size.clear_d / 2, 0.1)))
            host = [s for s, _ in parts if s.label == j.head_part]
            bear.append(ov(ring, host[0]) / ring.volume if host else 0.0)
    expect(not head_hits, f"{name}: head {j.size.head_d:.1f} x {j.size.head_h:.1f} on its seat ({len(j.seats)} off) overlaps: {listed(head_hits)} (nothing wanted)")
    if j.head_part.startswith("bought:"):
        note(f"{name}: head bears on {j.head_part[7:]}, which is not drawn: not tested")
    else:
        expect(min(bear) >= BEAR_MIN, f"{name}: ring under the head ({j.size.clear_d:.1f} to {j.size.head_d:.1f} mm) in {j.head_part}: {100 * min(bear):.1f} % (at least {100 * BEAR_MIN:.0f})")

    # 3. shank
    if known:
        shank_hits = []
        against = parts if kind == "thread" else parts + motors
        for seat in j.seats:
            shank_hits += hits(seat * j.shank(), against)
        expect(not shank_hits, f"{name}: shank {j.size.d:.1f} x {j.length} overlaps: {listed(shank_hits)} (nothing wanted; tested against parts{'' if kind == 'thread' else ' and motors'})")
    else:
        note(f"{name}: length not declared: shank not tested")

    if kind == "thread":  # 4
        want = j.into.split(":", 1)[1]
        found = [find_hole(seat, holes) for seat in j.seats]
        matched = [f for f in found if f is not None and f[1] <= AXIS_TOL and f"{f[0]['kind']} {f[0]['group']}" == want]
        off = max((f[1] for f in matched), default=float("nan"))
        turns = sorted({round(f[3], 1) for f in matched if f[3] is not None})
        where = sorted({f[0]["motor"] for f in matched})
        turned = f"; rotor's holes turned {turns} deg from the model's" if turns else ""
        expect(len(matched) == len(j.seats), f"{name}: {len(matched)} of {len(j.seats)} screws on a '{want}' hole of {where or 'no motor'}, axis at most {off:.2f} mm off (within {AXIS_TOL}){turned}")
        if matched:
            grips = [f[2] for f in matched]
            figures = matched[0][0]["depths"]
            depth = min(figures.values())
            engage = [j.length - g for g in grips]
            lo, hi = min(j.size.min_engage, depth - TIP_ROOM), depth - TIP_ROOM
            quoted = ", ".join(f"{k} {v}" for k, v in figures.items())
            row.update(grip=max(grips), engage=min(engage), depth=depth)
            shallow = f" (thread {depth:.1f} deep, shallower than the {j.size.min_engage:.1f} asked: whole thread less {TIP_ROOM} wanted; margin {min(engage) - lo:+.2f})" if depth < j.size.min_engage else ""
            expect(min(engage) >= lo - EPS, f"{name}: grip {min(grips):.2f} .. {max(grips):.2f}, engagement {min(engage):.2f} mm in a thread {depth:.1f} deep ({quoted}): at least {lo:.2f} wanted{shallow}")
            expect(max(engage) <= hi + EPS, f"{name}: tip stops {depth - max(engage):.2f} mm short of the thread's bottom (at least {TIP_ROOM}: engagement at most {hi:.2f})")
    elif kind == "insert":  # 5
        length = int(j.into.split(":")[1])
        r = F.INSERT_M3_BORE_D / 2
        mouths = [seat * Pos(0, 0, -j.grip) for seat in j.seats]
        engage = j.length - j.grip
        blind = all(hits(m * (Pos(0, 0, -(length + F.INSERT_EXTRA + 0.6)) * Cylinder(0.5, 0.6)), parts) for m in mouths)
        row.update(grip=j.grip, engage=engage, depth=length + F.INSERT_EXTRA if blind else float(length))
        expect(*insert_bores(name, mouths, length, parts, through=not blind))
        expect(engage >= min(j.size.min_engage, length) - EPS, f"{name}: grip {j.grip:.2f}, engagement {engage:.2f} mm in a {length} mm insert: at least {min(j.size.min_engage, length):.2f} wanted")
        if blind:
            bottom = length + F.INSERT_EXTRA
            expect(engage <= bottom - TIP_ROOM + EPS, f"{name}: bore blind, {bottom:.1f} deep: tip stops {bottom - engage:.2f} mm short of its bottom (at least {TIP_ROOM})")
        else:
            note(f"{name}: through bore: no bottom for the tip to stop short of; the shank line above tests what lies behind it (tip {engage:.2f} mm past the mouth)")
    elif kind == "nut":  # 6
        nut_hits = []
        for seat in j.seats:
            nut_hits += hits(seat * (Pos(0, 0, -(j.grip + F.NUT_M3_H / 2)) * Cylinder(F.NUT_M3_AF / 2, F.NUT_M3_H)), parts + motors)
        past = j.length - j.grip - F.NUT_M3_H
        row.update(grip=j.grip, engage=j.length - j.grip, depth=F.NUT_M3_H)
        expect(not nut_hits, f"{name}: nut ({F.NUT_M3_AF} x {F.NUT_M3_H} disc) {j.grip:.2f} mm from the seat overlaps: {listed(nut_hits)} (nothing wanted)")
        expect(past >= -EPS, f"{name}: grip {j.grip:.2f} to the nut; tip {past:+.2f} mm past the nut's far face (0 or more wanted)")
    else:  # 7
        note(f"{name}: free, not tested for engagement: {j.into.split(':', 1)[1]}")
    row["ok"] = fails == n_before
    return row


def insert_bores(name, mouths, length, parts, through=False):
    """(ok, text): the bores at these mouths are there, deep enough for an insert `length` long, and walled all round.
    through: the bore is open at its far end; the pin is the insert's length, and the sleeve may be 0.5 mm shorter
    than the insert if the plastic is."""
    r = F.INSERT_M3_BORE_D / 2
    pin_l = length if through else length + 0.3

    def walled(over):
        share = []
        for m in mouths:
            sleeve = m * (Pos(0, 0, -over / 2) * (Cylinder(r + 1.6, over) - Cylinder(r + 0.6, over)))
            share.append(max((v for _, v in hits(sleeve, parts)), default=0.0) / sleeve.volume)
        return min(share)

    pin_hits = []
    for m in mouths:
        pin_hits += hits(m * (Pos(0, 0, -pin_l / 2) * Cylinder(r - 0.05, pin_l)), parts)
    over, share = length, walled(length)
    if through and share < SLEEVE_MIN:
        over, share = length - F.INSERT_EXTRA, walled(length - F.INSERT_EXTRA)
    ok = not pin_hits and share >= SLEEVE_MIN
    kind = "through bore" if through else "blind bore"
    return ok, f"{name}: {len(mouths)} {kind}(s) for a {length} mm insert: pin {2 * r - 0.1:.1f} x {pin_l:.1f} overlaps: {listed(pin_hits)} (nothing wanted); sleeve round the bore over {over:.1f} mm {100 * share:.2f} % one part (at least {100 * SLEEVE_MIN:.1f})"


# --- Build
parts = boxed(arm.build_links("home"))
motors = boxed(arm.build_motors("home"))
joints = arm.build_joints("home")
holes = motor_holes()
out.append(f"arm at home: {len(parts)} parts, {len(motors)} motors, {len(joints)} joints, {sum(len(j.seats) for j in joints)} screws, {len(holes)} motor holes")
out.append(f"sizes: " + "; ".join(f"{s.name} hole {s.clear_d} head {s.head_d} x {s.head_h} in a {s.cbore_d} x {s.sink} counterbore" for s in (F.M2, F.M3, F.M4)) + f"; insert bore {F.INSERT_M3_BORE_D}, depth L + {F.INSERT_EXTRA}")

# --- 1. declarations
out.append("-- 1. declarations")
names = [j.name for j in joints]
expect(len(set(names)) == len(names), f"joint names unique: {len(names)} names, {len(set(names))} different")
for j in joints:
    free = j.into.startswith("free:")
    length_ok = j.length in F.SCREW_LENGTHS or (free and j.length == F.LENGTH_UNKNOWN)
    insert_ok = not j.into.startswith("insert:") or int(j.into.split(":")[1]) in F.INSERT_LENGTHS
    shown = f"x {j.length}" if j.length != F.LENGTH_UNKNOWN else "length not declared"
    expect(length_ok and insert_ok, f"{j.name}: {len(j.seats)} x {j.size.name} {shown}, into {j.into}; head in {j.head_part} (lengths allowed {F.SCREW_LENGTHS}, inserts {F.INSERT_LENGTHS})")

# --- 2 to 7
out.append("-- 2 to 7. each joint")
rows = [check_joint(j, parts, motors, holes) for j in joints]
out.append("-- gripper's moving screws again, jaws open")
parts_open = boxed(arm.build_links("home", jaws_open=True))
rows_open = [check_joint(j, parts_open, motors, holes, " (open)") for j in arm.build_joints("home", jaws_open=True) if j.name.startswith(OPEN_MOVING)]

# --- Pad inserts: all twelve bores, with or without a screw
out.append("-- accessory pads' insert bores")
at_l6 = arm._link_frames(P.frames(**P.POSES["home"]))[7]
pad_mouths = [at_l6 * m for m in gripper.pad_insert_mouths()]
expect(*insert_bores("pads", pad_mouths, gripper.PAD_INSERT_L, parts))

# --- 8. grep gate
out.append("-- 8. no fastener sizes in the part files")
NAME = re.compile(r"^[A-Z0-9_]*(SCREW_R|M[234]_R|HEAD_R|INSERT_R|CLEAR_R)\b.*=")
ALLOWED = ("FINGER_HEAD_R",)
BARE = re.compile(r"(Cylinder|_cyl(_[xyz])?)\(\s*(1\.55|1\.7|2\.0|2\.025|2\.2|2\.25|2\.3|2\.9|2\.95|3\.0|3\.1|3\.6|3\.8)\s*[,)]")
bad = []
for path in sorted(glob.glob("parts/*.py")):
    for n, line in enumerate(open(path), 1):
        if (NAME.match(line) and not line.startswith(ALLOWED)) or BARE.search(line):
            bad.append(f"{path}:{n}: {line.strip()[:80]}")
expect(not bad, f"parts/*.py: lines defining a screw, head, insert or clearance radius, or passing one as a bare number: {bad or 'none'} (allowed: {', '.join(ALLOWED)})")
out.append("not from the table (stay in their part files):")
for mod, const, why in (
    (shoulder, "CAP_ACCESS_R", "scallop in the pocket rim above each J1 stator screw's head"),
    (shoulder, "FLANGE_HOLE_R", "M5 holes to the board"),
    (d405_mount, "CUP_HOLE_R", "camera screws' holes, as in the reference mesh"),
    (d405_mount, "DRIVER_R", "room for a driver over a cap head"),
    (gripper_mech, "FINGER_HEAD_R", "room round a head on the finger; also a fillet radius"),
    (shoulder, "ROTOR_HEAD_SINK", "depth, not F.M3.sink"),
    (wrist, "J5_STATOR_SINK", "depth, not F.M3.sink"),
    (wrist, "SLEEVE_HEAD_H", "depth, not F.M3.sink"),
    (gripper_mech, "CARRIAGE_HEAD_SINK", "depth, not F.M2.sink"),
    (gripper_mech, "NUT_H", "crank nut pocket's depth, not F.M3.nut_h"),
    (gripper, "M4_UNDER_HEAD", "disc under the J6 rotor screws' heads"),
    (gripper_mech, "M4_UNDER_HEAD", "crank under the rotor screws' heads"),
    (gripper, "NUT_T", "nut slot's thickness"),
    (gripper, "NUT_HALF_H", "nut slot's half height"),
):
    note(f"{mod.__name__.split('.')[-1]}.{const} = {getattr(mod, const)}: {why}")

# --- Summary table
out.append("-- joints")
out.append(f"     {'name':20s} {'screw':8s} {'qty':>3s}  {'into':26s} {'grip':>6s} {'engage':>6s} {'depth':>5s}  result")
fmt = lambda v: "     -" if v is None else f"{v:6.2f}"  # noqa: E731
for j, row in zip(joints, rows):
    screw = f"{j.size.name}x{j.length}" if j.length != F.LENGTH_UNKNOWN else f"{j.size.name}x?"
    out.append(f"     {j.name:20s} {screw:8s} {len(j.seats):3d}  {j.into.split(' (')[0][:26]:26s} {fmt(row['grip'])} {fmt(row['engage'])} {fmt(row['depth'])[1:]}  {'ok' if row['ok'] else 'FAIL'}")
for row in rows_open:
    out.append(f"     {row['name']:58s} {'ok' if row['ok'] else 'FAIL'}")

# --- BOM, from the same joints
screws, inserts, nuts, unchecked = {}, {}, [], []
pad_used = []
for j in joints:
    n = len(j.seats)
    if j.into.startswith("free:"):
        length = f" x {j.length}" if j.length != F.LENGTH_UNKNOWN else ", length not declared"
        unchecked.append(f"  {j.size.name}{length}   qty {n:<3d}  {j.name}: {j.into[5:]}")
    if j.length != F.LENGTH_UNKNOWN:
        screws.setdefault((j.size.name, j.length), []).append((j.name, n))
    if j.into.startswith("insert:"):
        mouths = [seat * Pos(0, 0, -j.grip) for seat in j.seats]
        on_pad = all(any((m.position - p.position).length < 0.01 for p in pad_mouths) for m in mouths)
        if on_pad:
            pad_used.append((j.name, n))
        else:
            inserts.setdefault(int(j.into.split(":")[1]), []).append((j.name, n))
    if j.into == "nut":
        nuts.append((j.name, n))
used = ", ".join(f"{n} of them take {name}" for name, n in pad_used)
inserts.setdefault(gripper.PAD_INSERT_L, []).append((f"accessory pads: {used}" if used else "accessory pads", len(pad_mouths)))
where = lambda items: ", ".join(f"{name} ({n})" for name, n in items)  # noqa: E731
bom = ["screws"]
for (size, length), items in sorted(screws.items()):
    bom.append(f"  {size} x {length:<3d} cap head   qty {sum(n for _, n in items):<3d}  {where(items)}")
bom.append("inserts")
for length, items in sorted(inserts.items()):
    bom.append(f"  M3 x {length:<3d} qty {sum(n for _, n in items):<3d}  {where(items)}")
bom.append("nuts")
bom.append(f"  M3 hex     qty {sum(n for _, n in nuts):<3d}  {where(nuts)}")
bom.append("not checked")
bom += unchecked
out.append("-- BOM (exports/bom_fasteners.txt)")
out += bom
listed_screws = sum(n for items in screws.values() for _, n in items)
undeclared = sum(len(j.seats) for j in joints if j.length == F.LENGTH_UNKNOWN)
total = sum(len(j.seats) for j in joints)
expect(listed_screws + undeclared == total, f"BOM cross-check: {listed_screws} screws listed by size and length + {undeclared} of undeclared length = {listed_screws + undeclared}; seats declared {total}")
if fails:
    bom.append(f"checks/fastener_check.txt: FAILURES: {fails} (this list is of screws as declared, fitting or not)")
else:
    bom.append("checks/fastener_check.txt: FAILURES: 0")

out.append(f"FAILURES: {fails}")
print("\n".join(out))
open("checks/fastener_check.txt", "w").write("\n".join(out) + "\n")
open("exports/bom_fasteners.txt", "w").write("\n".join(bom) + "\n")
sys.exit(1 if fails else 0)
