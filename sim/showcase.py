#!/usr/bin/env python3
"""A motion that shows all six joints of the arm in MuJoCo.

    python sim/showcase.py                     no window; prints the result (exit code 1 if it failed)
    python sim/showcase.py --viewer            interactive window, real time (add --loop to repeat)
    python sim/showcase.py --video out.mp4     no window; writes a video with the name of each part on it

Part 1, one joint at a time, each to both ends of its range:
    J3 unfolds from the rest pose, J2 lifts the arm to 'home', J2 and J3 go on to their far ends
    (together, so that the forearm stays off the floor), then J1, J5, J4 and J6 from 'home'.
Part 2, all six together:
    the fingertips stay on one point in space while the tool leans round it in a cone;
    then the tool, pointing straight down, is carried round a level circle (J4 has no part in that one).
Then back to rest.

Checked while it runs: every joint reaches both ends of its range, the arm touches neither itself
(its rest stops aside, where it starts and ends) nor the floor, no motor reaches its torque limit, and in part 2 the fingertips stay where they
should. Control as in pick_place.py (position servos, gravity feed-forward), plus the servos' damping
term fed forward from the wanted joint speeds.
"""

import argparse
import math
import os
import sys
import time

import mujoco
import numpy as np

SIM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM)

from conventions import is_rest_stop  # noqa: E402
from pick_place import DEG, HOME, REST, Arm, Video, along, blend  # noqa: E402

SPEED = 110.0 * DEG  # rad/s: fastest any joint is asked to turn in part 1 (ASSUMED; well under the motors' no-load speeds)
JAW_OPEN = 0.03  # m per jaw: jaws 60 mm apart while J6 turns, so the roll shows
WRIST_BENT = 45.0 * DEG  # J5 while J4 and J6 are shown: with the wrist straight their turning hardly shows

# The point the fingertips hold in part 2 and the half angle of the cone the tool axis runs round,
# about straight down. Found by trying points 0.20 .. 0.42 m out and 0.06 .. 0.24 m up with cones of
# 20 .. 30 deg, upright and tilted forward: J5's +90 deg end and the +/-90 deg of J4 and J6 leave
# little room. This one keeps every joint 10 deg inside its range.
PIVOT = np.array([0.20, 0.0, 0.06])  # m
CONE = 20.0 * DEG
CIRCLE_CENTRE, CIRCLE_R = np.array([0.26, 0.0, 0.10]), 0.08  # m: level circle carried in part 2
TURN_S = 5.0  # s per turn of the cone / of the circle
PIVOT_TOL = 0.003  # m: how far the fingertips may leave the point / the circle


def q_deg(*s):
    return np.array(s, dtype=float) * DEG


def seconds_for(points):
    """Time for a blend through the way points with no joint faster than SPEED (the blend's peak is 1.875 x its mean)."""
    travel = np.abs(np.diff(np.array(points), axis=0)).sum(axis=0).max()
    return max(1.0, 1.875 * travel / SPEED)


def tool_rot(z_tool):
    """Tool axes with the tool axis along z_tool and the rail as near world Y as that allows."""
    z = z_tool / np.linalg.norm(z_tool)
    x = np.array([0.0, 1.0, 0.0]) - z[1] * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def plan(arm):
    """[(text, joint way points, jaw travel at the start, at the end, 'blend' or 'steady')]"""
    lo, hi = arm.lo, arm.hi
    steps = []

    def move(text, *points, jaw=(0.0, 0.0)):
        start = steps[-1][1][-1] if steps else REST
        steps.append((text, [start] + [np.array(p, dtype=float) for p in points], jaw[0], jaw[1], "blend"))

    def joint(k, *values):
        """Way points from the last pose with joint k (1..6) at each of the values in turn."""
        out, q = [], steps[-1][1][-1].copy()
        for v in values:
            q = q.copy()
            q[k - 1] = v
            out.append(q)
        return out

    # --- part 1: one joint at a time
    move("J3 elbow: unfolds from rest (0 -> 90 deg)", q_deg(0, 0, 90, 0, 0, 0))
    move("J2 shoulder: 0 -> 90 deg (home)", HOME)
    move("J2 -> 180 and J3 -> 180 deg: full reach", q_deg(0, 180, 180, 0, 0, 0))
    move("J2 back to 90, J3 on to 270 deg", q_deg(0, 90, 270, 0, 0, 0))
    move("J3 elbow: 270 -> 90 deg", HOME)
    def sweep(text, k, end, jaw=(0.0, 0.0)):
        """Joint k to its upper end, to its lower end, then to `end`; a stop at each."""
        for v in (hi[k - 1], lo[k - 1], end):
            move(text, *joint(k, v), jaw=jaw)

    sweep("J1 base: +210, -210 deg", 1, 0.0)
    sweep("J5 wrist pitch: +90, -90 deg", 5, WRIST_BENT)
    sweep("J4 forearm roll: +90, -90 deg", 4, 0.0)
    sweep("J6 tool roll: +90, -90 deg, jaws open", 6, 0.0, jaw=(JAW_OPEN, JAW_OPEN))

    # --- part 2: all six together
    def cone(phase):
        tilt = np.array([math.sin(CONE) * math.cos(phase), math.sin(CONE) * math.sin(phase), -math.cos(CONE)])
        return tool_rot(tilt)

    seed = q_deg(0, 120, 100, 0, 70, 0)
    n = 90
    ring = []
    for phase in np.linspace(0, 4 * math.pi, 2 * n + 1):  # two turns
        seed = arm.ik(PIVOT, cone(phase), seed)
        ring.append(seed)
    move("all six: to the pivot point", ring[0], jaw=(JAW_OPEN, 0.0))
    steps.append(("all six: fingertips fixed, tool leans round a cone", ring, 0.0, 0.0, "steady"))

    down = tool_rot(np.array([0.0, 0.0, -1.0]))
    seed = ring[-1]
    circle = []
    for phase in np.linspace(0, 4 * math.pi, 2 * n + 1):
        p = CIRCLE_CENTRE + CIRCLE_R * np.array([math.cos(phase), math.sin(phase), 0.0])
        seed = arm.ik(p, down, seed)
        circle.append(seed)
    move("to the circle", circle[0])
    steps.append(("tool straight down, round a level circle", circle, 0.0, 0.0, "steady"))

    move("back home", HOME)
    move("home -> rest", REST)
    steps.append(("rest", [REST], 0.0, 0.0, "blend"))

    for text, points, *_ in steps:  # the IK must not have jumped between neighbouring way points
        jump = np.abs(np.diff(np.array(points), axis=0)).max() if len(points) > 1 else 0.0
        if ("cone" in text or "circle" in text) and "to the" not in text and jump > 8 * DEG:
            raise RuntimeError(f"'{text}': joint values jump {jump / DEG:.1f} deg between way points")
    return steps


def touching(model, data):
    """Body pairs in contact, the base standing on the floor and the rest stops (conventions.REST_STOPS) aside.
    The motion starts and ends in the rest pose, on the stops."""
    out = set()
    for c in data.contact[: data.ncon]:
        if c.dist >= 0 or is_rest_stop(model, data, c):
            continue
        pair = tuple(sorted(model.body(model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)))
        if pair != ("base", "world"):
            out.add(pair)
    return out


def run(model, data, arm, steps, on_step=None, log=print, video=None):
    dt = model.opt.timestep
    limit = model.actuator_forcerange[arm.act, 1]
    rec = dict(lo=np.full(6, np.inf), hi=np.full(6, -np.inf), share=np.zeros(6), lag=np.zeros(6), hits=set(), parts=[])
    for text, points, jaw0, jaw1, kind in steps:
        seconds = 1.0 if len(points) == 1 else (2 * TURN_S if kind == "steady" else seconds_for(points))
        n = int(round(seconds / dt))
        if video is not None:
            video.label = text
            video.markers = [(PIVOT, 0.006, (1.0, 0.1, 0.1, 1.0))] if "pivot" in text or "cone" in text else []
        part = dict(text=text, lo=np.full(6, np.inf), hi=np.full(6, -np.inf), tcp=[])
        last = points[0]
        for k in range(n):
            u = (k + 1) / n
            if kind == "blend":
                u = blend(u)
            else:  # steady round the ring, eased in and out over the first and last tenth
                e = 0.1
                u = (u * u / (2 * e) if u < e else (u - e / 2 if u < 1 - e else 1 - e - (1 - u) ** 2 / (2 * e))) / (1 - e)
            want = along(points, u)
            arm.command(want, jaw0 + (jaw1 - jaw0) * min(1.0, (k + 1) / (0.5 * n)), (want - last) / dt)
            last = want
            mujoco.mj_step(model, data)
            q = data.qpos[arm.qadr]
            part["lo"], part["hi"] = np.minimum(part["lo"], q), np.maximum(part["hi"], q)
            rec["share"] = np.maximum(rec["share"], np.abs(data.actuator_force[arm.act]) / limit)
            rec["lag"] = np.maximum(rec["lag"], np.abs(q - want))
            rec["hits"] |= touching(model, data)
            if kind == "steady" and k % 5 == 0:
                part["tcp"].append(data.site_xpos[arm.site].copy())
            if on_step is not None and on_step() is False:
                return None
        rec["lo"], rec["hi"] = np.minimum(rec["lo"], part["lo"]), np.maximum(rec["hi"], part["hi"])
        rec["parts"].append(part)
        log(f"  {data.time:6.2f} s  {text:52s} joints now " + " ".join(f"{x / DEG:7.1f}" for x in data.qpos[arm.qadr]))
    return rec


def result(model, data, arm, rec, log=print):
    ok_all = True

    def check(ok, text):
        nonlocal ok_all
        ok_all = ok_all and bool(ok)
        log(f"  {'ok  ' if ok else 'FAIL'}  {text}")

    for k in range(6):
        lo, hi = arm.lo[k] / DEG, arm.hi[k] / DEG
        got_lo, got_hi = rec["lo"][k] / DEG, rec["hi"][k] / DEG
        check(abs(got_lo - lo) < 1.0 and abs(got_hi - hi) < 1.0, f"J{k + 1}: went {got_lo:7.2f} .. {got_hi:7.2f} deg of its {lo:g} .. {hi:g}")
    check(not rec["hits"], "arm touched nothing but the floor under its base and its own rest stops" + (f" (touched: {sorted(rec['hits'])})" if rec["hits"] else ""))
    check(rec["share"].max() < 0.9, "motor torque, worst share of peak per joint: " + " ".join(f"{x * 100:.0f}%" for x in rec["share"]))
    check(rec["lag"].max() < 3 * DEG, "joints behind their commanded values, worst per joint, deg: " + " ".join(f"{x / DEG:.2f}" for x in rec["lag"]))
    for part in rec["parts"]:
        if not part["tcp"]:
            continue
        tcp = np.array(part["tcp"])
        swing = (part["hi"] - part["lo"]) / DEG
        if "cone" in part["text"]:
            off = np.linalg.norm(tcp - PIVOT, axis=1).max()
            check(off < PIVOT_TOL, f"cone: fingertips stayed within {off * 1e3:.2f} mm of the point (allowed {PIVOT_TOL * 1e3:g})")
        else:
            off = np.abs(np.hypot(*(tcp[:, :2] - CIRCLE_CENTRE[:2]).T) - CIRCLE_R).max()
            off = max(off, np.abs(tcp[:, 2] - CIRCLE_CENTRE[2]).max())
            check(off < PIVOT_TOL, f"circle: fingertips stayed within {off * 1e3:.2f} mm of the {CIRCLE_R * 2e3:g} mm circle (allowed {PIVOT_TOL * 1e3:g})")
        if "cone" in part["text"]:
            check((swing > 5.0).all(), "cone: all six joints moved; swing per joint, deg: " + " ".join(f"{x:.1f}" for x in swing))
        else:
            log("        circle: swing per joint, deg: " + " ".join(f"{x:.1f}" for x in swing))
    q_end = np.abs(data.qpos[arm.qadr]).max() / DEG
    check(q_end < 1.0, f"arm back in the rest pose: largest joint value {q_end:.2f} deg")
    return ok_all


def setup():
    model = mujoco.MjModel.from_xml_path(os.path.join(SIM, "scene.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("rest").id)
    mujoco.mj_forward(model, data)
    return model, data, Arm(model, data)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--viewer", action="store_true", help="interactive window, real time")
    ap.add_argument("--loop", action="store_true", help="with --viewer: repeat until the window is closed")
    ap.add_argument("--video", metavar="FILE.mp4", help="write a video instead of opening a window")
    ap.add_argument("--result", metavar="FILE.txt", help="also write the printed result to this file")
    args = ap.parse_args()

    lines = []

    def log(text=""):
        lines.append(text)
        print(text, flush=True)

    model, data, arm = setup()
    steps = plan(arm)
    log(f"showcase: {len(steps)} parts; joint values in deg, J1 .. J6")

    if args.viewer:
        from mujoco import viewer as mj_viewer  # here, not at the top: it needs a display

        with mj_viewer.launch_passive(model, data) as viewer:
            viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 135, -18, 1.7
            viewer.cam.lookat[:] = (0.1, 0, 0.25)
            while viewer.is_running():
                start, t0 = time.time(), data.time

                def on_step():
                    if not viewer.is_running():
                        return False
                    if int(round(data.time / model.opt.timestep)) % 8 == 0:  # 60 Hz
                        viewer.sync()
                        wait = (data.time - t0) - (time.time() - start)
                        if wait > 0:
                            time.sleep(wait)
                    return True

                rec = run(model, data, arm, steps, on_step, log)
                if rec is None:
                    return 0
                ok = result(model, data, arm, rec, log)
                log("SHOWCASE: " + ("PASS" if ok else "FAIL"))
                if not args.loop:
                    while viewer.is_running():
                        viewer.sync()
                        time.sleep(0.05)
                    return 0 if ok else 1
                mujoco.mj_resetDataKeyframe(model, data, model.key("rest").id)
                mujoco.mj_forward(model, data)
        return 0

    video = None
    if args.video:
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance = 135, -16, 1.35
        cam.lookat[:] = (0.05, 0, 0.24)
        video = Video(model, args.video, camera=cam)
    rec = run(model, data, arm, steps, (lambda: video.maybe_frame(data)) if video else None, log, video)
    if video:
        video.close()
        log(f"video: {args.video} ({video.frames} frames)")
    ok = result(model, data, arm, rec, log)
    log("SHOWCASE: " + ("PASS" if ok else "FAIL"))
    if args.result:
        open(args.result, "w").write("\n".join(lines) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
