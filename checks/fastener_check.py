"""Check of every declared screw (fasteners.Joint) against the assembled arm. Writes fastener_check.txt and
exports/bom_fasteners.txt.

Arm at 'home', jaws closed; the gripper's moving screws (gripper_mech.moving_joints) are tested a second time with
the jaws open ('(open)'). Each screw is modelled as a head (size.head_d x size.head_h) on its seat and a shank
(size.d x declared length). One line per joint and rule:
1. names unique; length one of fasteners.SCREW_LENGTHS (only a 'free:' joint may leave it undeclared); insert
   lengths one of fasteners.INSERT_LENGTHS; inserts and nuts are M3 (the only size these rules and the BOM know);
2. head: overlaps no part and no motor; a ring head_d wide round the hole, 0.1 mm under the seat, lies at least
   90 % in the part the head is declared to sit in;
3. shank: overlaps no part; a screw into a nut or an insert must miss the motors too (a screw into a motor's
   thread is not tested against motors: their threads are drawn as tap-drill holes);
4. thread: every screw's axis lies within 0.05 mm of its own hole of the named motor and group (a rotor's holes
   may be turned about the motor's axis, all by one angle: the motor models do not turn their rotors).
   Figures per hole group come from lib/robstride_*.py and lib/*_spec.json (named on the line):
   start = how far below the hole's face the thread begins (largest figure given; 0 where none is);
   limit = how far past the face the tip may go: the smaller of the maker's stated limit and the hole's floor in
   the STEP (smallest figure given for each).
   Stack: the air along the screw between seat and hole face must equal the joint's declared pull_in (a spacer
   drawn short, which the screws close); any other air fails.
   Lower limit, joint as drawn: (length - grip) - start >= min(min_engage, T - 0.3), T being the thread's length
   in the STEP (floor - start); where T - 0.3 is the smaller, the line says the thread is shorter than the
   engagement normally asked and gives T, both limits and both margins.
   Upper limit, joint tightened: length - (grip - air) <= limit.
5. insert: from its mouth (seat moved in by the declared grip) a pin 3.7 mm wide and L + 0.3 long (through
   bore: L long) overlaps nothing; a sleeve 0.6 to 1.6 mm outside the bore over L (through bore: over L - 0.5 if
   the plastic is that much shorter) is at least 99.9 % one part; engagement = length - grip >= min(min_engage, L);
   a blind bore's tip stops 0.3 short of its bottom (L + 0.5); blind or through is found per bore;
6. nut: a disc 5.5 x 2.4 at the declared grip overlaps nothing; a ring under the nut's near face lies at least
   90 % in the part it is declared to bear on; there is plastic between head and nut (or one of them bears on a
   bought part that is not drawn); the tip reaches the nut's far face;
7. free: listed with its reason, not tested for engagement;
8. no part file defines a screw, head, insert, nut or clearance size of its own, or passes one as a bare number
   (the patterns are tried on sample lines first, on every run);
9. every screw-sized hole and insert bore in the printed parts lies on the axis of a declared screw or insert, and
   every declared screw has a hole of its size on its axis: the BOM quantities are counted from those.
"""
import glob
import json
import math
import os
import re
import sys

from build123d import Cylinder, GeomType, Pos, Vector
from OCP.BRepAdaptor import BRepAdaptor_Surface

import arm
import fasteners as F
import lib.robstride_el05 as EL05
import lib.robstride_rs00 as RS00
import lib.robstride_rs10p as RS10P
import params as P
from parts import d405_mount, gripper, gripper_mech, shoulder, wrist

OUT_TXT, OUT_BOM = "checks/fastener_check.txt", "exports/bom_fasteners.txt"
TOL = 0.01  # mm3: overlaps below this are none
EPS = 1e-6  # mm, on comparisons of lengths
AXIS_TOL = 0.05  # mm, screw axis to hole axis: the play a 3.1 / 4.1 mm hole gives its screw
TURN_TOL = 0.5  # deg: every screw of a rotor joint must sit on its hole at one common turn of the rotor, within this
AIR_TOL = 0.02  # mm: air in a stack against the declared pull-in
TIP_ROOM = 0.3  # mm, tip to the bottom of a blind insert bore
SHORT_THREAD_ROOM = 0.3  # mm: a thread shorter than min_engage is to be taken whole less this. The plan's figure (docs/changes/2026-12-04-fasteners-plan.md, note under the Task 3 table); not the owner's and not a maker's
BEAR_MIN = 0.90  # share of the ring under a head or a nut that must be in the part it bears on
BEAR_T = 0.1  # mm, thickness of that ring
SLEEVE_MIN = 0.999  # share of the sleeve round an insert that must be one part
SLEEVE_IN, SLEEVE_OUT = 0.6, 1.6  # mm outside the bore's wall: the sleeve
PIN_SLACK = 0.1  # mm: the pin tried in an insert bore is this much narrower than the bore
PIN_OVER = 0.3  # mm: in a blind bore the pin is this much longer than the insert
PROBE_R, PROBE_L, PROBE_PAST = 0.5, 0.6, 0.3  # mm: pin tried past a bore's bottom to tell blind from through
TUBE_GAP, TUBE_WALL = 0.1, 0.3  # mm: tube round a screw (outside its hole) along which plastic and air are measured
HOLE_ARC_MIN = math.pi  # rad: a cylindrical face counts as a hole only if it wraps more than this (fillets do not)
NOT_PRINTED = ("as3552_j1_lower", "axk3552_j1", "as3552_j1_upper", "axk3552_j4", "mgn7_rail", "mgn7c_carriage_a", "mgn7c_carriage_b", "d405_camera_stand_in", "grip_pad_a", "grip_pad_b")  # bought parts drawn as envelopes: their own holes are not ours to account for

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


# --- Motor holes, placed as params.motor_mounts places the motors; thread figures from the lib modules and specs
LIBS = {"rs00": RS00, "rs10p": RS10P, "el05": EL05}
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
}


def _group(hole_id):
    g = re.sub(r"_?\d+$", "", hole_id)
    return "rotor" if g.startswith("rotor") else g


def thread_figures(kind, group, pos, axis, spec_hole, spec):
    """Where the thread of one motor hole starts and how far a screw may go, each with every figure the lib module and
    the spec give for it: dict(start, starts, maker, makers, floor, floors, limit, advice, also)."""
    src, lib = THREAD_SOURCES[(kind, group)], LIBS[kind]
    name = f"lib/robstride_{kind}.py"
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


def match_thread(j, holes):
    """The motor holes the screws of a 'thread' joint go into: dict(motor, turn, pairs=[(hole, seat-to-face mm)]) for
    the motor on which every screw finds its own hole of the declared kind and group, or None. Stator holes: by
    position. Rotor holes: at one common turn of the rotor about the motor's axis."""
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
                off_deg, off_r = abs(wrap(ang - turn - hole_pol[k][1])), abs(r - hole_pol[k][0])
                on_hole = off_r <= AXIS_TOL and (off_deg <= TURN_TOL if turn else math.radians(off_deg) * r <= AXIS_TOL)
                along = (cand[k]["mouth"] - seat.position).dot(d)
                if on_hole and along > -0.5:
                    pairs.append((k, along))
            if len(pairs) == len(j.seats) and len({k for k, _ in pairs}) == len(pairs):  # every screw on a hole of its own
                found = dict(motor=motor, turn=turn, pairs=[(cand[k], along) for k, along in pairs])
                reach = max(abs(along) for _, along in found["pairs"])
                if best is None or reach < best[0]:
                    best = (reach, found)
                break
    return None if best is None else best[1]


def insert_bores(name, mouths, length, parts):
    """(ok, text, blind flags): each bore is there, deep enough for an insert `length` long, and walled all round.
    Blind or through is found per bore: a through bore's pin is the insert's length, and its sleeve may be
    F.INSERT_EXTRA shorter than the insert if the plastic is."""
    r = F.INSERT_M3_BORE_D / 2
    blind, pin_hits, shares, short = [], [], [], 0
    for m in mouths:
        is_blind = bool(hits(m * (Pos(0, 0, -(length + F.INSERT_EXTRA + PROBE_PAST + PROBE_L / 2)) * Cylinder(PROBE_R, PROBE_L)), parts))
        blind.append(is_blind)
        pin_l = length + PIN_OVER if is_blind else length
        pin_hits += hits(m * (Pos(0, 0, -pin_l / 2) * Cylinder(r - PIN_SLACK / 2, pin_l)), parts)

        def walled(over, m=m):
            sleeve = m * (Pos(0, 0, -over / 2) * (Cylinder(r + SLEEVE_OUT, over) - Cylinder(r + SLEEVE_IN, over)))
            return max((v for _, v in hits(sleeve, parts)), default=0.0) / sleeve.volume

        share = walled(length)
        if not is_blind and share < SLEEVE_MIN:
            share, short = walled(length - F.INSERT_EXTRA), short + 1
        shares.append(share)
    ok = not pin_hits and min(shares) >= SLEEVE_MIN
    kinds = ", ".join(f"{n} {word}" for n, word in ((blind.count(True), "blind"), (blind.count(False), "through bore")) if n)
    shorter = f" ({short} of them over {length - F.INSERT_EXTRA:.1f} mm: the plastic is shorter than the insert)" if short else ""
    text = f"{name}: {len(mouths)} bore(s) for a {length} mm insert ({kinds}): pin {2 * r - PIN_SLACK:.1f} wide, {length + PIN_OVER:.1f} long in a blind bore and {length:.1f} in a through bore, overlaps: {listed(pin_hits)} (nothing wanted); sleeve round the bore {100 * min(shares):.2f} % one part (at least {100 * SLEEVE_MIN:.1f}){shorter}"
    return ok, text, blind


def check_joint(j, parts, motors, holes, tag=""):
    """Rules 2 to 7 for one placed joint. Returns a row for the summary table."""
    name = j.name + tag
    row = dict(name=name, grip=None, air=None, tip=None, engage=None, room=None)
    ok = True

    # 2. head
    head_hits, bear = [], []
    for seat in j.seats:
        head_hits += hits(seat * j.head(), parts + motors)
        if not j.head_part.startswith("bought:"):
            bear.append(bearing_share(seat, j.size.clear_d, j.size.head_d, j.head_part, parts))
    ok &= expect(not head_hits, f"{name}: head {j.size.head_d:.1f} x {j.size.head_h:.1f} on its seat ({len(j.seats)} off) overlaps: {listed(head_hits)} (nothing wanted)")
    if j.head_part.startswith("bought:"):
        note(f"{name}: head bears on {j.head_part[7:]}, which is not drawn: not tested")
    else:
        ok &= expect(min(bear) >= BEAR_MIN, f"{name}: ring under the head ({j.size.clear_d:.1f} to {j.size.head_d:.1f} mm) in {j.head_part}: {100 * min(bear):.1f} % (at least {100 * BEAR_MIN:.0f})")

    # 3. shank
    if j.length is not None:
        shank_hits = []
        against = parts if j.kind == "thread" else parts + motors
        for seat in j.seats:
            shank_hits += hits(seat * j.shank(), against)
        ok &= expect(not shank_hits, f"{name}: shank {j.size.d:.1f} x {j.length} overlaps: {listed(shank_hits)} (nothing wanted; tested against parts{'' if j.kind == 'thread' else ' and motors'})")
    else:
        note(f"{name}: length not declared: shank not tested")

    if j.kind == "thread":  # 4
        found = match_thread(j, holes)
        if found is None:
            return dict(row, ok=expect(False, f"{name}: no motor has a '{j.target}' hole on every one of these {len(j.seats)} screws' axes (within {AXIS_TOL} mm, each screw its own hole, a rotor's all at one turn within {TURN_TOL} deg)") and False)
        turned = f", rotor's holes turned {found['turn']:+.1f} deg from the model's" if found["turn"] else ""
        ok &= expect(True, f"{name}: {len(j.seats)} of {len(j.seats)} screws each on its own '{j.target}' hole of {found['motor']}, within {AXIS_TOL} mm{turned}")
        figs = [h["fig"] for h, _ in found["pairs"]]
        same = all(f == figs[0] for f in figs)
        start, limit, floor = max(f["start"] for f in figs), min(f["limit"] for f in figs), min(f["floor"] for f in figs)
        fig = figs[0]
        grips = [along for _, along in found["pairs"]]
        airs = [g - tube_plastic(seat, j.size, g, parts) for seat, g in zip(j.seats, grips, strict=True)]
        thread = floor - start  # T: the thread's length in the STEP
        lo = min(j.size.min_engage, thread - SHORT_THREAD_ROOM)
        tip_drawn, tip_tight = j.length - max(grips), j.length - min(g - a for g, a in zip(grips, airs, strict=True))
        engaged = tip_drawn - start
        row.update(grip=max(grips), air=max(airs), tip=tip_tight, engage=engaged, room=limit - tip_tight)
        quote = lambda items: ", ".join(f"{v} ({k})" for k, v in items)  # noqa: E731
        advice = f"; maker's advice: thickness + {fig['advice'][0]} to {fig['advice'][1]}" if fig["advice"] else ""
        also = f"; {'; '.join(fig['also'])}" if fig["also"] else ""
        differ = "" if same else "; FIGURES DIFFER between this joint's holes: the largest start and the smallest limit are used"
        note(f"{name}: thread starts {start} below the hole's face [{quote(fig['starts']) or 'at the face: tap drill from the face'}]; maker's limit {fig['maker']} [{quote(fig['makers'])}]; floor in the STEP {fig['floor']} [{quote(fig['floors'])}]; limit used {limit}{advice}{also}{differ}")
        ok &= expect(all(abs(a - j.pull_in) <= AIR_TOL for a in airs), f"{name}: stack under the head: seat to hole face {mm(min(grips))} .. {mm(max(grips))} mm, air in it {mm(min(airs))} .. {mm(max(airs))} mm; declared pull-in {mm(j.pull_in)} (air must equal it: the screws close a spacer drawn short, nothing else)")
        short = thread - SHORT_THREAD_ROOM < j.size.min_engage
        shallow = f" (THREAD SHORTER THAN THE {j.size.min_engage:.1f} mm NORMALLY ASKED: it is {mm(thread)} long in the STEP (floor {floor} - start {start}), so the whole thread less {SHORT_THREAD_ROOM} is wanted; maker's limit for the tip {fig['maker']}; margin to that limit {mm(limit - tip_tight, sign=True)}; an ok here is a short engagement, not a comfortable fit)" if short else ""
        low_ok = expect(engaged >= lo - EPS, f"{name}: as drawn, tip {mm(tip_drawn)} mm past the hole's face, {mm(engaged)} mm in thread: at least {mm(lo)} wanted; margin {mm(engaged - lo, sign=True)}{shallow}")
        high_ok = expect(tip_tight <= limit + EPS, f"{name}: tightened, tip {mm(tip_tight)} mm past the hole's face: at most {mm(limit)} allowed; margin {mm(limit - tip_tight, sign=True)}")
        ok &= low_ok and high_ok
        if not (low_ok and high_ok):  # what each allowed length would do here
            tried = []
            for length in F.SCREW_LENGTHS:
                tip = length - min(g - a for g, a in zip(grips, airs, strict=True))
                in_thread = length - max(grips) - start
                verdict = "fits" if in_thread >= lo - EPS and tip <= limit + EPS else (f"{mm(lo - in_thread)} short of the {mm(lo)} wanted" if in_thread < lo - EPS else f"{mm(tip - limit)} past the limit {mm(limit)}" + (f", {mm(tip - floor)} past the hole's floor {mm(floor)}: it would bottom before the head seats" if tip > floor + EPS else f", {mm(floor - tip)} short of the hole's floor {mm(floor)}"))
                tried.append(f"{j.size.name}x{length}: tip {mm(tip)}, {verdict}")
            fit_lo, fit_hi = max(grips) + start + lo, min(g - a for g, a in zip(grips, airs, strict=True)) + limit
            note(f"{name}: a length of {mm(fit_lo)} to {mm(fit_hi)} would fit. " + "; ".join(tried))
    elif j.kind == "insert":  # 5
        length = j.insert_length
        ok &= expect(j.size is F.M3, f"{name}: insert joints are M3 (this one: {j.size.name}): the bore, the pin and the BOM line know no other size")
        mouths = [seat * Pos(0, 0, -j.grip) for seat in j.seats]
        engage = j.length - j.grip
        bores_ok, text, blind = insert_bores(name, mouths, length, parts)
        ok &= expect(bores_ok, text)
        row.update(grip=j.grip, tip=engage, engage=engage)
        ok &= expect(engage >= min(j.size.min_engage, length) - EPS, f"{name}: grip {j.grip:.2f}, engagement {engage:.2f} mm in a {length} mm insert: at least {min(j.size.min_engage, length):.2f} wanted")
        if any(blind):
            bottom = length + F.INSERT_EXTRA
            row.update(room=bottom - TIP_ROOM - engage)
            ok &= expect(engage <= bottom - TIP_ROOM + EPS, f"{name}: {blind.count(True)} blind bore(s), {bottom:.1f} deep: tip stops {bottom - engage:.2f} mm short of the bottom (at least {TIP_ROOM})")
        if not all(blind):
            note(f"{name}: {blind.count(False)} through bore(s): no bottom for the tip to stop short of; the shank line above tests what lies behind (tip {engage:.2f} mm past the mouth)")
    elif j.kind == "nut":  # 6
        ok &= expect(j.size is F.M3, f"{name}: nut joints are M3 (this one: {j.size.name}): the nut's size and the BOM line know no other size")
        nut_hits, shares, plastic = [], [], []
        for seat in j.seats:
            near = seat * Pos(0, 0, -j.grip)  # the nut's face nearer the head
            nut_hits += hits(near * (Pos(0, 0, -F.NUT_M3_H / 2) * Cylinder(F.NUT_M3_AF / 2, F.NUT_M3_H)), parts + motors)
            if not j.nut_part.startswith("bought:"):
                shares.append(bearing_share(near * Pos(0, 0, BEAR_T), j.size.clear_d, F.NUT_M3_AF, j.nut_part, parts))
            plastic.append(tube_plastic(seat, j.size, j.grip, parts))
        past = j.length - j.grip - F.NUT_M3_H
        row.update(grip=j.grip, air=j.grip - min(plastic), tip=j.length - j.grip, engage=F.NUT_M3_H if past >= -EPS else j.length - j.grip, room=past)
        ok &= expect(not nut_hits, f"{name}: nut ({F.NUT_M3_AF} x {F.NUT_M3_H} disc) {j.grip:.2f} mm from the seat overlaps: {listed(nut_hits)} (nothing wanted)")
        if j.nut_part.startswith("bought:"):
            note(f"{name}: nut bears on {j.nut_part[7:]}, which is not drawn: not tested")
        else:
            ok &= expect(min(shares) >= BEAR_MIN, f"{name}: ring under the nut ({j.size.clear_d:.1f} to {F.NUT_M3_AF:.1f} mm) in {j.nut_part}: {100 * min(shares):.1f} % (at least {100 * BEAR_MIN:.0f})")
        bought = [p[7:] for p in (j.head_part, j.nut_part) if p.startswith("bought:")]
        rest = f"; the rest is air or parts not drawn ({'; '.join(bought)})" if bought else ""
        ok &= expect(min(plastic) > BEAR_T or bought, f"{name}: between head and nut ({j.grip:.2f} mm): {min(plastic):.2f} mm of plastic{rest} (some plastic wanted, or a bought part named)")
        ok &= expect(past >= -EPS, f"{name}: grip {j.grip:.2f} to the nut; tip {past:+.2f} mm past the nut's far face (0 or more wanted)")
    elif j.kind == "free":  # 7
        note(f"{name}: free, not tested for engagement: {j.target}")
    else:
        ok &= expect(False, f"{name}: into = {j.into!r}: no rule for this kind")
    row["ok"] = ok
    return row


# --- 8. The grep gate's patterns
LEGACY = (1.55, 1.7, 2.0, 2.025, 2.2, 2.25, 2.3, 2.9, 2.95, 3.0, 3.1, 3.6, 3.8)  # sizes the part files had before the table
SIZE_WORDS = ("SCREW", "HEAD", "INSERT", "NUT", "CLEAR")
ALLOWED_NAMES = {  # (file, name): why it may stay
    ("parts/gripper_mech.py", "FINGER_HEAD_R"): "room round a head on the finger; also a fillet radius, it shapes the finger",
    ("parts/gripper.py", "NUT_R"): "where the nut slots sit, from the axis: a position, not a size",
}
ASSIGN = re.compile(r"^\s*((?:[A-Z][A-Z0-9_]*\s*,\s*)*[A-Z][A-Z0-9_]*)\s*=(?!=)")
NUMBER = r"(\d+(?:\.\d+)?)"
BARE = re.compile(r"(?:\b(?:Cylinder|_hole|_radial)|_cyl(?:_[xyz])?)\(\s*" + NUMBER + r"\s*(?:/\s*2(?:\.0)?\s*)?[,)]|\bradius\s*=\s*" + NUMBER)


def table_literals():
    """Every size in fasteners.py, as a diameter and as a radius, and the sizes the part files used to carry."""
    diameters = {F.INSERT_M3_BORE_D, F.NUT_M3_AF, F.NUT_M3_AC, F.M2_PILOT_D}
    for size in (F.M2, F.M3, F.M4, F.M5):
        diameters |= {v for v in (size.clear_d, size.cbore_d, size.head_d, size.nut_pocket_af) if v is not None}
    return sorted({round(v, 4) for v in diameters} | {round(v / 2, 4) for v in diameters} | set(LEGACY))


def forbidden_name(name):
    return name.endswith(("_R", "_D")) and (any(w in name for w in SIZE_WORDS) or re.fullmatch(r"M\d+_[RD]", name) is not None)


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
    ("SCREW_X, SCREW_END = 12.6, 7.5", False),
    ("ROTOR_HEAD_SINK = 3.5", False),
    ("    part = part - st * F.clearance(F.M3, 6) - st * F.counterbore(F.M3)", False),
    ("    part = part - Pos(x, y, 0) * Cylinder(F.M3.clear_d / 2, 10)", False),
    ("    part = part - _cyl_y(20.0, 0, 1)", False),
    ("    if SCREW_R == 1.7:", False),
    ("CUP_R = BRG_R_OUT + 3.0", False),
)

# --- Build
for path in (OUT_TXT, OUT_BOM):  # an old result must not outlive a run that dies half way
    if os.path.exists(path):
        os.remove(path)
os.makedirs(os.path.dirname(OUT_BOM), exist_ok=True)
parts = boxed(arm.build_links("home"))
motors = boxed(arm.build_motors("home"))
joints = arm.build_joints("home")
holes = motor_holes()
out.append(f"arm at home: {len(parts)} parts, {len(motors)} motors, {len(joints)} joints, {sum(len(j.seats) for j in joints)} screws, {len(holes)} motor holes")
out.append("sizes: " + "; ".join(f"{s.name} hole {s.clear_d} head {s.head_d} x {s.head_h} in a {s.cbore_d} x {s.sink} counterbore" for s in (F.M2, F.M3, F.M4)) + f"; insert bore {F.INSERT_M3_BORE_D}, blind depth L + {F.INSERT_EXTRA}")

# --- 1. declarations
out.append("-- 1. declarations")
names = [j.name for j in joints]
expect(len(set(names)) == len(names), f"joint names unique: {len(names)} names, {len(set(names))} different")
for j in joints:
    length_ok = j.length in F.SCREW_LENGTHS or (j.kind == "free" and j.length is None)
    insert_ok = j.kind != "insert" or j.insert_length in F.INSERT_LENGTHS
    shown = f"x {j.length}" if j.length is not None else "length not declared"
    expect(j.kind in F.JOINT_KINDS and length_ok and insert_ok, f"{j.name}: {len(j.seats)} x {j.size.name} {shown}, into {j.into}; head in {j.head_part} (lengths allowed {F.SCREW_LENGTHS}, inserts {F.INSERT_LENGTHS})")

# --- 2 to 7
out.append("-- 2 to 7. each joint")
rows = [check_joint(j, parts, motors, holes) for j in joints]
out.append("-- gripper's moving screws again, jaws open")
parts_open = boxed(arm.build_links("home", jaws_open=True))
rows_open = [check_joint(j, parts_open, motors, holes, " (open)") for j in arm.build_moving_joints("home", jaws_open=True)]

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
expect(not bad, f"parts/*.py: lines that define a size name (ending _R or _D with one of {', '.join(SIZE_WORDS)}, or M<n>_R / _D) or pass a table size as a bare first argument, '<size> / 2' or radius=: {bad or 'none'}")
note(f"sizes looked for as bare numbers: {literals}")
out.append("allowed names (stay in their part files):")
for (path, const), why in ALLOWED_NAMES.items():
    module = {"parts/gripper_mech.py": gripper_mech, "parts/gripper.py": gripper}[path]
    note(f"{path} {const} = {getattr(module, const)}: {why}")
out.append("not from the table (stay in their part files):")
for mod, const, why in (
    (shoulder, "CAP_ACCESS_R", "scallop in the pocket rim above each J1 stator screw's head"),
    (shoulder, "FLANGE_HOLE_R", "M5 holes to the board; reads F.M5.clear_d"),
    (d405_mount, "CUP_HOLE_R", "camera screws' holes, as in the reference mesh"),
    (d405_mount, "DRIVER_R", "room for a driver over a cap head"),
    (shoulder, "ROTOR_HEAD_SINK", "depth, not F.M3.sink"),
    (wrist, "J5_STATOR_SINK", "depth, not F.M3.sink"),
    (wrist, "SLEEVE_HEAD_H", "depth, not F.M3.sink"),
    (gripper_mech, "CARRIAGE_HEAD_SINK", "depth, not F.M2.sink"),
    (gripper_mech, "NUT_H", "crank nut pocket's depth, not F.M3.nut_pocket_h"),
    (gripper, "M4_UNDER_HEAD", "disc under the J6 rotor screws' heads"),
    (gripper_mech, "M4_UNDER_HEAD", "crank under the rotor screws' heads"),
    (gripper, "NUT_T", "nut slot's thickness"),
    (gripper, "NUT_HALF_H", "nut slot's half height"),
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
hole_radii = lambda size: [size.clear_d / 2] + ([F.M2_PILOT_D / 2] if size is F.M2 else [])  # noqa: E731
all_radii = sorted({r for size in (F.M2, F.M3, F.M4, F.M5) for r in hole_radii(size)})
drawn = [(s.label, hole_faces(s, all_radii)) for s, _ in parts]
seat_axes = [(j, seat.position, z_dir(seat)) for j in joints for seat in j.seats]
unclaimed = []
for label, faces in drawn:
    if label in NOT_PRINTED:
        continue
    for radius, a, e, centre in faces:
        if not any(on_axis(o, d, a, e) and any(abs(radius - r) < 1e-3 for r in hole_radii(j.size)) for j, o, d in seat_axes):
            unclaimed.append(f"{label}: {2 * radius:.1f} mm hole at ({centre.X:.1f}, {centre.Y:.1f}, {centre.Z:.1f})")
expect(not unclaimed, f"printed parts: holes of a screw's size ({', '.join(f'{2 * r:.1f}' for r in all_radii)} mm) that lie on no declared screw's axis: {unclaimed or 'none'}")
holed = {}
for j in joints:
    holed[j.name] = sum(any(on_axis(seat.position, z_dir(seat), a, e) and any(abs(radius - r) < 1e-3 for r in hole_radii(j.size)) for _, faces in drawn for radius, a, e, _ in faces) for seat in j.seats)
    if j.kind == "free" and holed[j.name] < len(j.seats):
        note(f"{j.name}: {holed[j.name]} of {len(j.seats)} screws have a {j.size.clear_d} mm hole on their axis (free: its holes are not the table's size)")
    else:
        expect(holed[j.name] == len(j.seats), f"{j.name}: {holed[j.name]} of {len(j.seats)} screws have a hole of their size ({' or '.join(f'{2 * r:.1f}' for r in hole_radii(j.size))} mm) on their axis in a drawn part")
insert_mouths = [(j.name, j.insert_length, seat * Pos(0, 0, -j.grip)) for j in joints if j.kind == "insert" for seat in j.seats]
on_pad = lambda m: any((m.position - p.position).length < 0.01 for p in pad_mouths)  # noqa: E731
insert_mouths += [("pads", gripper.PAD_INSERT_L, m) for m in pad_mouths if not any((m.position - q.position).length < 0.01 for _, _, q in insert_mouths)]
bores = [(label, face) for label, faces in ((s.label, hole_faces(s, [F.INSERT_M3_BORE_D / 2])) for s, _ in parts) if label not in NOT_PRINTED for face in faces]
stray = [f"{label}: at ({c.X:.1f}, {c.Y:.1f}, {c.Z:.1f})" for label, (_, a, e, c) in bores if not any(on_axis(m.position, z_dir(m), a, e) for _, _, m in insert_mouths)]
expect(not stray, f"printed parts: {F.INSERT_M3_BORE_D} mm bores that lie on no declared insert's axis: {stray or 'none'}")
bored = {}
for name, length, m in insert_mouths:
    has = any(on_axis(m.position, z_dir(m), a, e) and -(length + F.INSERT_EXTRA + 1.0) <= (c - m.position).dot(z_dir(m)) <= 0.0 for _, (_, a, e, c) in bores)
    bored.setdefault((name, length), []).append(has)
for (name, length), has in bored.items():
    expect(all(has), f"{name}: {sum(has)} of {len(has)} declared {length} mm inserts have a {F.INSERT_M3_BORE_D} mm bore under their mouth")

# --- Summary table
out.append("-- joints (mm; air: in the stack under the head; tip: past the hole's face / insert's mouth / nut's near face, tightened; engaged: in thread, insert or nut; room: to the limit, the bore's bottom less 0.3, or past the nut)")
out.append(f"     {'name':20s} {'screw':8s} {'qty':>3s}  {'into':26s} {'grip':>6s} {'air':>5s} {'tip':>6s} {'engaged':>7s} {'room':>6s}  result")
fmt = lambda v, w=6: " " * (w - 1) + "-" if v is None else f"{mm(v):>{w}s}"  # noqa: E731
for j, row in zip(joints, rows, strict=True):
    screw = f"{j.size.name}x{j.length}" if j.length is not None else f"{j.size.name}x?"
    out.append(f"     {j.name:20s} {screw:8s} {len(j.seats):3d}  {j.into.split(' (')[0][:26]:26s} {fmt(row['grip'])} {fmt(row['air'], 5)} {fmt(row['tip'])} {fmt(row['engage'], 7)} {fmt(row['room'])}  {'ok' if row['ok'] else 'FAIL'}")
for row in rows_open:
    out.append(f"     {row['name']:66s} {'ok' if row['ok'] else 'FAIL'}")

# --- BOM, from the same joints (inserts and nuts: M3 only, rule 1)
screws, inserts, nuts, unchecked = {}, {}, [], []
pad_used = []
for j in joints:
    n = len(j.seats)
    if j.kind == "free":
        length = f" x {j.length}" if j.length is not None else ", length not declared"
        unchecked.append(f"  {j.size.name}{length}   qty {n:<3d}  {j.name}: {j.target}")
    if j.length is not None:
        screws.setdefault((j.size.name, j.length), []).append((j.name, n))
    if j.kind == "insert":
        if all(on_pad(seat * Pos(0, 0, -j.grip)) for seat in j.seats):
            pad_used.append((j.name, n))
        else:
            inserts.setdefault(j.insert_length, []).append((j.name, n))
    if j.kind == "nut":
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
# Cross-check against what is cut (rule 9), not against the list the BOM was summed from.
cut = {}
for j in joints:
    if j.length is not None:
        cut[(j.size.name, j.length)] = cut.get((j.size.name, j.length), 0) + holed[j.name]
listed_qty = {key: sum(n for _, n in items) for key, items in screws.items()}
expect(cut == listed_qty, f"BOM cross-check, screws: holes of the screw's size found on declared axes, by size and length: {dict(sorted(cut.items()))}; BOM: {dict(sorted(listed_qty.items()))}")
bores_found = {}
for (name, length), has in bored.items():
    bores_found[length] = bores_found.get(length, 0) + sum(has)
insert_qty = {length: sum(n for _, n in items) for length, items in inserts.items()}
expect(bores_found == insert_qty, f"BOM cross-check, inserts: {F.INSERT_M3_BORE_D} mm bores found under declared mouths, by insert length: {dict(sorted(bores_found.items()))}; BOM: {dict(sorted(insert_qty.items()))}")
note("nuts have no feature of their own to count in every joint (three sit in slots, two under bearings): their BOM line is the sum over 'nut' joints, each tested by rule 6")
bom.append(f"checks/fastener_check.txt: FAILURES: {fails}" + (" (this list is of screws as declared, fitting or not)" if fails else ""))

out.append(f"FAILURES: {fails}")
print("\n".join(out))
with open(OUT_TXT, "w") as fh:
    fh.write("\n".join(out) + "\n")
with open(OUT_BOM, "w") as fh:
    fh.write("\n".join(bom) + "\n")
sys.exit(1 if fails else 0)
