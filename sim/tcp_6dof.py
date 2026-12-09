#!/usr/bin/env python3
"""A 6-DOF TCP motion of just the arm about a neutral pose in MuJoCo.

    python sim/tcp_6dof.py                     no window; prints the result (exit code 1 if it failed)
    python sim/tcp_6dof.py --viewer            interactive window, real time (add --loop to repeat)
    python sim/tcp_6dof.py --video out.mp4     no window; writes a video with each DOF named on screen

Starts and ends at one neutral pose (J2 = 80, J3 = 75, J5 = 50 deg; TCP at x 316, y 0, z 197 mm,
jaws 40 mm apart so roll and yaw show clearly), so the animation loops cleanly:
  1. TCP X translation  (+/-100 mm, orientation fixed)
  2. TCP Y translation  (+/-130 mm, orientation fixed)
  3. TCP Z translation  (+/-90 mm, orientation fixed)
  4. TCP roll           (+/-75 deg about tool Z, position fixed)
  5. TCP pitch          (+/-25 deg about world Y, position fixed)
  6. TCP yaw            (+/-40 deg about world Z, position fixed)
  7. Combined 6-DOF     (position fixed at the neutral TCP while the tool orbits a 20 deg cone and rolls +/-25 deg)

Checked while it runs: zero contacts of the arm with itself or the floor, no motor above 90 % of peak
torque, TCP position/orientation errors stay tight on every DOF, and all six joints move in the finale.
"""

import argparse
import math
import os
import sys
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

SIM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM)

from conventions import MM, pinion_turn  # noqa: E402
from pick_place import DEG, Arm, Video, along, blend  # noqa: E402

# Neutral pose: arm upright and balanced, TCP ~200 mm above the floor, J5 = 50 deg cleanly away
# from both the J5 = 0 wrist singularity and the +90 deg limit.
NEUTRAL = np.array([0.0, 80.0, 75.0, 0.0, 50.0, 0.0]) * DEG
JAW_OPEN = 0.020  # m per jaw (40 mm opening) so gripper roll/yaw is easy to read

# Excursion amplitudes about the neutral TCP pose
TX_AMP, TY_AMP, TZ_AMP = 0.10, 0.13, 0.09  # m
ROLL_AMP, PITCH_AMP, YAW_AMP = 75.0 * DEG, 25.0 * DEG, 40.0 * DEG
CONE_AMP, CONE_ROLL_AMP = 20.0 * DEG, 25.0 * DEG

POS_TOL = 0.003  # m: max allowed TCP position error (translation off-axis or pinned-rotation drift)
ROT_TOL = 2.0 * DEG  # rad: max allowed TCP orientation error during pure translation


def _sym_profile(amp, n=24):
    """0 -> +amp -> -amp -> 0 using smooth cosine steps."""
    # Sinusoidal parameter s in [0, 1] -> sin(2*pi*s) hits +1 at 0.25, -1 at 0.75, 0 at 0 and 1,
    # with zero velocity at the turnarounds and continuous derivatives.
    u = np.linspace(0.0, 1.0, 4 * n + 1)
    return amp * np.sin(2.0 * math.pi * u)


def _solve_path(arm, q0, poses):
    """Solve continuous IK along [(pos, rot), ...] starting from q0."""
    q = q0.copy()
    qs = [q.copy()]
    for pos, rot in poses[1:]:
        q = arm.ik(pos, rot, q)
        qs.append(q.copy())
    jump = np.abs(np.diff(np.array(qs), axis=0)).max()
    if jump > 10.0 * DEG:
        raise RuntimeError(f"IK jumped {jump / DEG:.1f} deg between neighbouring way points")
    return qs


def plan(arm):
    """Return list of (label, seconds, joint_points, kind, target_poses, pin_marker).

    kind:
      'hold'  : stationary at neutral
      'trans' : pure translation (target_poses = [(p, r0), ...], check orientation stays r0 and pos matches)
      'rot'   : pure rotation about p0 (check pos stays at p0 and rot matches)
      'cone'  : combined 6-DOF cone + roll about p0 (check pos stays at p0 and all 6 joints swing)
    """
    p0, r0 = arm.fk(NEUTRAL)
    steps = []

    def add_sym(label, seconds, kind, fn, amp, n=24, pin=False):
        vals = _sym_profile(amp, n)
        poses = [fn(v) for v in vals]
        qs = _solve_path(arm, NEUTRAL, poses)
        steps.append((label, seconds, qs, kind, poses, pin))

    steps.append(("neutral TCP pose", 1.0, [NEUTRAL.copy()], "hold", [(p0, r0)], False))

    add_sym(
        f"1/6  TCP X translation  (+/-{TX_AMP * 1e3:.0f} mm, orientation fixed)",
        3.6, "trans", lambda v: (p0 + np.array([v, 0.0, 0.0]), r0), TX_AMP, pin=False,
    )
    add_sym(
        f"2/6  TCP Y translation  (+/-{TY_AMP * 1e3:.0f} mm, orientation fixed)",
        3.8, "trans", lambda v: (p0 + np.array([0.0, v, 0.0]), r0), TY_AMP, pin=False,
    )
    add_sym(
        f"3/6  TCP Z translation  (+/-{TZ_AMP * 1e3:.0f} mm, orientation fixed)",
        3.6, "trans", lambda v: (p0 + np.array([0.0, 0.0, v]), r0), TZ_AMP, pin=False,
    )
    add_sym(
        f"4/6  TCP roll  (+/-{ROLL_AMP / DEG:.0f} deg, position fixed)",
        3.2, "rot", lambda v: (p0, r0 @ Rotation.from_euler("z", v).as_matrix()), ROLL_AMP, pin=True,
    )
    add_sym(
        f"5/6  TCP pitch  (+/-{PITCH_AMP / DEG:.0f} deg, position fixed)",
        3.6, "rot", lambda v: (p0, Rotation.from_euler("y", v).as_matrix() @ r0), PITCH_AMP, pin=True,
    )
    add_sym(
        f"6/6  TCP yaw  (+/-{YAW_AMP / DEG:.0f} deg, position fixed)",
        3.8, "rot", lambda v: (p0, Rotation.from_euler("z", v).as_matrix() @ r0), YAW_AMP, pin=True,
    )

    # Combined 6-DOF finale: ramp out to cone edge, orbit twice while rolling +/-CONE_ROLL_AMP, ramp back to neutral
    cone_poses = []
    for f in np.linspace(0.0, 1.0, 19):
        ang = blend(f) * CONE_AMP
        cone_poses.append((p0, r0 @ Rotation.from_rotvec(ang * np.array([1.0, 0.0, 0.0])).as_matrix()))
    for ph in np.linspace(0.0, 4.0 * math.pi, 361)[1:]:
        tilt = Rotation.from_rotvec(CONE_AMP * np.array([math.cos(ph), math.sin(ph), 0.0])).as_matrix()
        roll = Rotation.from_euler("z", CONE_ROLL_AMP * math.sin(ph)).as_matrix()
        cone_poses.append((p0, r0 @ tilt @ roll))
    for f in np.linspace(0.0, 1.0, 19)[1:]:
        ang = (1.0 - blend(f)) * CONE_AMP
        cone_poses.append((p0, r0 @ Rotation.from_rotvec(ang * np.array([1.0, 0.0, 0.0])).as_matrix()))
    cone_qs = _solve_path(arm, NEUTRAL, cone_poses)
    steps.append((
        f"all 6 DOF: TCP pinned, {CONE_AMP / DEG:.0f} deg cone + roll",
        8.5, cone_qs, "cone", cone_poses, True,
    ))
    steps.append(("neutral TCP pose", 1.0, [NEUTRAL.copy()], "hold", [(p0, r0)], False))
    return p0, r0, steps


def touching(model, data):
    """Body pairs in contact, the base standing on the floor aside."""
    out = set()
    for c in data.contact[: data.ncon]:
        if c.dist >= 0:
            continue
        pair = tuple(sorted(model.body(model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)))
        if pair != ("base", "world"):
            out.add(pair)
    return out


def rot_error(r_got, r_want):
    tr = np.trace(r_got.T @ r_want)
    return math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0)))


def run(model, data, arm, p0, r0, steps, on_step=None, log=print, video=None, show_marker=True):
    dt = model.opt.timestep
    limit = model.actuator_forcerange[arm.act, 1]
    rec = dict(share=np.zeros(6), lag=np.zeros(6), hits=set(), parts=[])
    for label, seconds, points, kind, poses, pin in steps:
        n = int(round(seconds / dt))
        if video is not None:
            video.label = label
            if show_marker:
                rgba = (0.95, 0.15, 0.15, 0.95) if pin else (0.2, 0.55, 0.95, 0.45)
                video.markers = [(p0, 0.006 if pin else 0.004, rgba)]
            else:
                video.markers = []
        part = dict(label=label, kind=kind, lo=np.full(6, np.inf), hi=np.full(6, -np.inf),
                    max_pos_err=0.0, max_rot_err=0.0)
        last = points[0]
        for k in range(n):
            u = (k + 1) / n
            if kind == "hold":
                want = points[0]
            else:
                # Smoothly ease velocity at the start and end of each segment
                u_s = blend(u) if kind in ("trans", "rot") else u
                want = along(points, u_s)
            arm.command(want, JAW_OPEN, (want - last) / dt)
            last = want
            mujoco.mj_step(model, data)
            q = data.qpos[arm.qadr]
            part["lo"], part["hi"] = np.minimum(part["lo"], q), np.maximum(part["hi"], q)
            rec["share"] = np.maximum(rec["share"], np.abs(data.actuator_force[arm.act]) / limit)
            rec["lag"] = np.maximum(rec["lag"], np.abs(q - want))
            rec["hits"] |= touching(model, data)
            tcp_p = data.site_xpos[arm.site]
            tcp_r = data.site_xmat[arm.site].reshape(3, 3)
            if kind == "trans":
                part["max_rot_err"] = max(part["max_rot_err"], rot_error(tcp_r, r0))
            elif kind in ("rot", "cone"):
                part["max_pos_err"] = max(part["max_pos_err"], float(np.linalg.norm(tcp_p - p0)))
            if on_step is not None and on_step() is False:
                return None
        rec["parts"].append(part)
        swing = (part["hi"] - part["lo"]) / DEG
        log(f"  {data.time:5.2f} s  {label:56s} swing deg " + " ".join(f"{x:5.1f}" for x in swing))
    return rec


def result(model, data, arm, p0, r0, rec, log=print):
    ok_all = True

    def check(ok, text):
        nonlocal ok_all
        ok_all = ok_all and bool(ok)
        log(f"  {'ok  ' if ok else 'FAIL'}  {text}")

    check(not rec["hits"], "arm touched nothing but the floor under its base" + (f" (touched: {sorted(rec['hits'])})" if rec["hits"] else ""))
    check(rec["share"].max() < 0.9, "motor torque, worst share of peak per joint: " + " ".join(f"{x * 100:.0f}%" for x in rec["share"]))
    check(rec["lag"].max() < 3.0 * DEG, "joints behind commanded values, worst per joint, deg: " + " ".join(f"{x / DEG:.2f}" for x in rec["lag"]))

    for part in rec["parts"]:
        k, lbl = part["kind"], part["label"].split("  (")[0]
        swing = (part["hi"] - part["lo"]) / DEG
        if k == "trans":
            check(part["max_rot_err"] < ROT_TOL, f"{lbl}: orientation held within {part['max_rot_err'] / DEG:.2f} deg (allowed {ROT_TOL / DEG:g})")
        elif k == "rot":
            check(part["max_pos_err"] < POS_TOL, f"{lbl}: TCP pinned within {part['max_pos_err'] * 1e3:.2f} mm (allowed {POS_TOL * 1e3:g})")
        elif k == "cone":
            check(part["max_pos_err"] < POS_TOL, f"6-DOF cone+roll: TCP pinned within {part['max_pos_err'] * 1e3:.2f} mm (allowed {POS_TOL * 1e3:g})")
            check((swing > 15.0).all(), "6-DOF cone+roll: all six joints moved; swing deg: " + " ".join(f"{x:.1f}" for x in swing))

    q_end_err = np.abs(data.qpos[arm.qadr] - NEUTRAL).max() / DEG
    check(q_end_err < 0.5, f"arm back at neutral pose: largest joint error {q_end_err:.2f} deg")
    return ok_all


def setup():
    model = mujoco.MjModel.from_xml_path(os.path.join(SIM, "scene.xml"))
    data = mujoco.MjData(model)
    arm = Arm(model, data)
    reset_neutral(model, data, arm)
    return model, data, arm


def reset_neutral(model, data, arm):
    data.qpos[:] = model.qpos0
    data.qvel[:] = 0.0
    data.qpos[arm.qadr] = NEUTRAL
    for name, v in (("jaw_a", JAW_OPEN), ("jaw_b", JAW_OPEN), ("pinion", pinion_turn(JAW_OPEN / MM))):
        data.qpos[model.joint(name).qposadr[0]] = v
    mujoco.mj_forward(model, data)
    arm.command(NEUTRAL, JAW_OPEN)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--viewer", action="store_true", help="interactive window, real time")
    ap.add_argument("--loop", action="store_true", help="with --viewer: repeat until the window is closed")
    ap.add_argument("--video", metavar="FILE.mp4", help="write a video instead of opening a window")
    ap.add_argument("--no-marker", action="store_true", help="omit the reference sphere at the neutral TCP point")
    ap.add_argument("--result", metavar="FILE.txt", help="also write the printed result to this file")
    args = ap.parse_args()

    lines = []

    def log(text=""):
        lines.append(text)
        print(text, flush=True)

    model, data, arm = setup()
    p0, r0, steps = plan(arm)
    log(f"tcp_6dof: neutral pose {np.round(NEUTRAL / DEG, 1).tolist()} deg -> TCP at x {p0[0] * 1e3:.1f}, y {p0[1] * 1e3:.1f}, z {p0[2] * 1e3:.1f} mm; jaws {JAW_OPEN * 2e3:.0f} mm apart")

    if args.viewer:
        from mujoco import viewer as mj_viewer  # here, not at the top: it needs a display

        with mj_viewer.launch_passive(model, data) as viewer:
            viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 132, -16, 1.15
            viewer.cam.lookat[:] = (0.18, 0.0, 0.22)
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

                rec = run(model, data, arm, p0, r0, steps, on_step, log)
                if rec is None:
                    return 0
                ok = result(model, data, arm, p0, r0, rec, log)
                log("TCP 6-DOF: " + ("PASS" if ok else "FAIL"))
                if not args.loop:
                    while viewer.is_running():
                        viewer.sync()
                        time.sleep(0.05)
                    return 0 if ok else 1
                reset_neutral(model, data, arm)
        return 0

    video = None
    if args.video:
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance = 132, -16, 1.15
        cam.lookat[:] = (0.18, 0.0, 0.22)
        video = Video(model, args.video, camera=cam)
    rec = run(model, data, arm, p0, r0, steps, (lambda: video.maybe_frame(data)) if video else None, log, video, not args.no_marker)
    if video:
        video.close()
        log(f"video: {args.video} ({video.frames} frames)")
    ok = result(model, data, arm, p0, r0, rec, log)
    log("TCP 6-DOF: " + ("PASS" if ok else "FAIL"))
    if args.result:
        open(args.result, "w").write("\n".join(lines) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
