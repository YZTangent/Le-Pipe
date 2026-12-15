#!/usr/bin/env python3
"""A 6-DOF TCP motion of just the arm about a neutral pose in MuJoCo, using quintic splines.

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

Every segment is fitted in joint space with a clamped C^4 quintic B-spline (zero velocity and zero
acceleration at both ends) and evaluated analytically for both q(t) and qd(t), so the servos track
without discrete-waypoint kinks or velocity-feedforward spikes.
"""

import argparse
import math
import os
import sys
import time

import mujoco
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation

SIM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM)

from conventions import MM, is_rest_stop, pinion_turn  # noqa: E402
from pick_place import DEG, Arm, Video, blend  # noqa: E402

# Neutral pose: arm upright and balanced, TCP ~200 mm above the floor, J5 = 50 deg cleanly away
# from both the J5 = 0 wrist singularity and the +90 deg limit.
NEUTRAL = np.array([0.0, 80.0, 75.0, 0.0, 50.0, 0.0]) * DEG
JAW_OPEN = 0.020  # m per jaw (40 mm opening) so gripper roll/yaw is easy to read

# Excursion amplitudes about the neutral TCP pose
TX_AMP, TY_AMP, TZ_AMP = 0.10, 0.13, 0.09  # m
ROLL_AMP, PITCH_AMP, YAW_AMP = 75.0 * DEG, 25.0 * DEG, 40.0 * DEG
CONE_AMP, CONE_ROLL_AMP = 20.0 * DEG, 25.0 * DEG

POS_TOL = 0.003  # m: max allowed TCP position error (pinned-rotation drift)
ROT_TOL = 2.0 * DEG  # rad: max allowed TCP orientation error during pure translation


def _quintic_sym(amp, seconds, n=96):
    """Smooth 0 -> +amp -> -amp -> 0 profile over [0, seconds], composed of three minimum-jerk
    quintic segments (zero velocity & acceleration at 0, +amp, -amp, and 0)."""
    # Segment durations: 1/4 out to +amp, 1/2 across to -amp, 1/4 back to 0 (equal peak speed)
    ts = np.linspace(0.0, seconds, n + 1)
    u = ts / seconds
    vals = np.empty_like(u)
    for i, s in enumerate(u):
        if s <= 0.25:
            vals[i] = amp * blend(s / 0.25)
        elif s <= 0.75:
            vals[i] = amp * (1.0 - 2.0 * blend((s - 0.25) / 0.5))
        else:
            vals[i] = amp * (-1.0 + blend((s - 0.75) / 0.25))
    return ts, vals


def _fit_quintic_spline(arm, q0, ts, poses):
    """Solve continuous IK along [(pos, rot), ...] and fit a clamped quintic B-spline (k=5)
    with zero velocity and zero acceleration at both endpoints."""
    q = q0.copy()
    qs = [q.copy()]
    for pos, rot in poses[1:]:
        q = arm.ik(pos, rot, q)
        qs.append(q.copy())
    qs = np.array(qs)
    jump = np.abs(np.diff(qs, axis=0)).max()
    if jump > 10.0 * DEG:
        raise RuntimeError(f"IK jumped {jump / DEG:.1f} deg between neighbouring way points")
    z = np.zeros(6)
    spl = make_interp_spline(ts, qs, k=5, bc_type=([(1, z), (2, z)], [(1, z), (2, z)]))
    return spl, spl.derivative(1)


def plan(arm):
    """Return (p0, r0, steps) where each step is (label, seconds, spl, dspl, kind, pin_marker)."""
    p0, r0 = arm.fk(NEUTRAL)
    steps = []

    def add_hold(label, seconds):
        steps.append((label, seconds, None, None, "hold", False))

    def add_sym(label, seconds, kind, fn, amp, pin=False):
        ts, vals = _quintic_sym(amp, seconds, n=96)
        poses = [fn(v) for v in vals]
        spl, dspl = _fit_quintic_spline(arm, NEUTRAL, ts, poses)
        steps.append((label, seconds, spl, dspl, kind, pin))

    add_hold("neutral TCP pose", 1.0)

    add_sym(
        f"1/6  TCP X translation  (+/-{TX_AMP * 1e3:.0f} mm, orientation fixed)",
        4.4, "trans", lambda v: (p0 + np.array([v, 0.0, 0.0]), r0), TX_AMP, pin=False,
    )
    add_sym(
        f"2/6  TCP Y translation  (+/-{TY_AMP * 1e3:.0f} mm, orientation fixed)",
        4.6, "trans", lambda v: (p0 + np.array([0.0, v, 0.0]), r0), TY_AMP, pin=False,
    )
    add_sym(
        f"3/6  TCP Z translation  (+/-{TZ_AMP * 1e3:.0f} mm, orientation fixed)",
        4.4, "trans", lambda v: (p0 + np.array([0.0, 0.0, v]), r0), TZ_AMP, pin=False,
    )
    add_sym(
        f"4/6  TCP roll  (+/-{ROLL_AMP / DEG:.0f} deg, position fixed)",
        5.0, "rot", lambda v: (p0, r0 @ Rotation.from_euler("z", v).as_matrix()), ROLL_AMP, pin=True,
    )
    add_sym(
        f"5/6  TCP pitch  (+/-{PITCH_AMP / DEG:.0f} deg, position fixed)",
        4.6, "rot", lambda v: (p0, Rotation.from_euler("y", v).as_matrix() @ r0), PITCH_AMP, pin=True,
    )
    add_sym(
        f"6/6  TCP yaw  (+/-{YAW_AMP / DEG:.0f} deg, position fixed)",
        5.4, "rot", lambda v: (p0, Rotation.from_euler("z", v).as_matrix() @ r0), YAW_AMP, pin=True,
    )

    # Combined 6-DOF finale: smooth quintic envelope for cone tilt + steady phase with quintic ease-in/out
    cone_s = 11.0
    ts = np.linspace(0.0, cone_s, 401)
    ramp = 1.8  # s to ramp tilt and phase speed smoothly from/to rest
    # Quintic-eased linear phase: integral of smoothstep(0->1->0) gives C^2 phase with constant cruise speed
    def ease_linear(t, total, edge):
        # Smooth velocity profile v(t) in [0, 1]: blend(t/edge) on [0, edge], 1 on [edge, total-edge], blend((total-t)/edge) on [total-edge, total]
        # Integral of blend(u) = 2.5*u^4 - 3*u^5 + u^6 (equals 0.5 at u=1)
        def iblend(u):
            return u**4 * (2.5 - 3.0 * u + u * u)
        area = total - edge  # total integral: 0.5*edge + (total - 2*edge) + 0.5*edge
        if t < edge:
            return edge * iblend(t / edge) / area
        if t <= total - edge:
            return (0.5 * edge + (t - edge)) / area
        return (area - edge * iblend((total - t) / edge)) / area

    cone_poses = []
    for t in ts:
        if t < ramp:
            env = blend(t / ramp)
        elif t > cone_s - ramp:
            env = blend((cone_s - t) / ramp)
        else:
            env = 1.0
        ph = 4.0 * math.pi * ease_linear(t, cone_s, ramp)
        ang = env * CONE_AMP
        tilt = Rotation.from_rotvec(ang * np.array([math.cos(ph), math.sin(ph), 0.0])).as_matrix()
        roll = Rotation.from_euler("z", env * CONE_ROLL_AMP * math.sin(ph)).as_matrix()
        cone_poses.append((p0, r0 @ tilt @ roll))
    spl, dspl = _fit_quintic_spline(arm, NEUTRAL, ts, cone_poses)
    steps.append((
        f"all 6 DOF: TCP pinned, {CONE_AMP / DEG:.0f} deg cone + roll",
        cone_s, spl, dspl, "cone", True,
    ))
    add_hold("neutral TCP pose", 1.0)
    return p0, r0, steps


def touching(model, data):
    """Body pairs in contact, the base standing on the floor and the rest stops (conventions.REST_STOPS) aside."""
    out = set()
    for c in data.contact[: data.ncon]:
        if c.dist >= 0 or is_rest_stop(model, c):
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
    for label, seconds, spl, dspl, kind, pin in steps:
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
        for k in range(n):
            t = (k + 1) * dt
            if kind == "hold":
                want, want_d = NEUTRAL, np.zeros(6)
            else:
                t_c = min(seconds, t)
                want, want_d = spl(t_c), dspl(t_c)
            arm.command(want, JAW_OPEN, want_d)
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

    check(not rec["hits"], "arm touched nothing but the floor under its base and its own rest stops" + (f" (touched: {sorted(rec['hits'])})" if rec["hits"] else ""))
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
    log(f"tcp_6dof: neutral pose {np.round(NEUTRAL / DEG, 1).tolist()} deg -> TCP at x {p0[0] * 1e3:.1f}, y {p0[1] * 1e3:.1f}, z {p0[2] * 1e3:.1f} mm; jaws {JAW_OPEN * 2e3:.0f} mm apart (quintic splines)")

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
