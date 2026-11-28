#!/usr/bin/env python3
"""Pick and place with the arm in MuJoCo: takes the cube from where it lies to the green mark.

    python sim/pick_place.py                    no window; prints the result (exit code 1 if it failed)
    python sim/pick_place.py --viewer           interactive window, real time (add --loop to repeat)
    python sim/pick_place.py --video out.mp4    no window; writes a video (needs ffmpeg and an OpenGL
                                                context: on a machine without a screen run it under
                                                `MUJOCO_GL=glfw xvfb-run -a`)

How it moves. Way points for the tool centre point (site `tcp`, between the finger pads) are turned
into joint values by a damped least-squares inverse kinematics on the model itself; the arm then
follows joint values blended over time. Each position servo gets the wanted joint value plus
(gravity and Coriolis torque) / kp, so the servos hold the pose without drooping
(`--no-feedforward` shows the droop). The gripper servo is commanded to a jaw travel; closed on the
cube it pushes with its force limit.
"""

import argparse
import math
import os
import subprocess
import sys
import time

import mujoco
import numpy as np

SIM = os.path.dirname(os.path.abspath(__file__))
DEG = math.pi / 180.0

# Joint values, deg (0 = rest pose, see docs/adr/0001)
REST = np.zeros(6)
HOME = np.array([0, 90, 90, 0, 0, 0]) * DEG  # params.POSES['home']
SEED = np.array([0, 120, 100, 0, 70, 0]) * DEG  # arm forward, tool pointing down: start of every IK search

HOVER = 0.11  # m: tool centre point height above the floor when moving across
GRASP_Z = 0.022  # m: tool centre point when gripping; cube centre is at 0.020, fingertips then 16 mm above the floor
PLACE_Z = 0.023  # m: cube let go 1 mm above the floor
OPEN = 0.034  # m per jaw: 68 mm opening for the 40 mm cube
TOL_XY = 0.015  # m: success if the cube's centre ends this close to the mark's


class Arm:
    def __init__(self, model, data, feedforward=True):
        self.m, self.d, self.ff = model, data, feedforward
        self.scratch = mujoco.MjData(model)
        self.site = model.site("tcp").id
        self.qadr = np.array([model.joint(f"joint{k}").qposadr[0] for k in range(1, 7)])
        self.vadr = np.array([model.joint(f"joint{k}").dofadr[0] for k in range(1, 7)])
        self.act = np.array([model.actuator(f"joint{k}").id for k in range(1, 7)])
        self.grip = model.actuator("gripper").id
        self.lo, self.hi = model.jnt_range[[model.joint(f"joint{k}").id for k in range(1, 7)]].T
        self.kp = model.actuator_gainprm[self.act, 0]
        self.kv = -model.actuator_biasprm[self.act, 2]

    # --- kinematics on a scratch copy, so planning never disturbs the running simulation
    def fk(self, q):
        self.scratch.qpos[:] = self.m.qpos0
        self.scratch.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.scratch)
        mujoco.mj_comPos(self.m, self.scratch)
        return self.scratch.site_xpos[self.site].copy(), self.scratch.site_xmat[self.site].reshape(3, 3).copy()

    def ik(self, pos, rot, seed, iters=300):
        """Joint values that put the tcp at pos with axes rot (columns), inside the joint ranges."""
        q = np.clip(np.array(seed, dtype=float), self.lo, self.hi)
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        want_q, got_q, neg, dq, w = np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(3)
        mujoco.mju_mat2Quat(want_q, rot.flatten())
        for _ in range(iters):
            p, r = self.fk(q)
            mujoco.mju_mat2Quat(got_q, r.flatten())
            mujoco.mju_negQuat(neg, got_q)
            mujoco.mju_mulQuat(dq, want_q, neg)
            mujoco.mju_quat2Vel(w, dq, 1.0)
            err = np.concatenate([pos - p, w])
            if np.linalg.norm(err[:3]) < 1e-5 and np.linalg.norm(err[3:]) < 1e-4:
                return q
            mujoco.mj_jacSite(self.m, self.scratch, jp, jr, self.site)
            j = np.vstack([jp[:, self.vadr], jr[:, self.vadr]])
            step = j.T @ np.linalg.solve(j @ j.T + 1e-4 * np.eye(6), err)
            scale = min(1.0, 0.3 / max(1e-9, np.abs(step).max()))
            q = np.clip(q + scale * step, self.lo, self.hi)
        raise RuntimeError(f"no inverse kinematics solution for tcp at {np.round(pos, 3)} (error {np.linalg.norm(err[:3]) * 1e3:.2f} mm, {np.linalg.norm(err[3:]) / DEG:.2f} deg)")

    def down(self, xy, z, seed=None):
        """Tool pointing straight down at (x, y, z), jaws closing along world Y. Of the two ways
        round (rail along +Y or -Y) the one that turns J6 less."""
        best = None
        for sign in (1.0, -1.0):
            x_tool = np.array([0.0, sign, 0.0])
            z_tool = np.array([0.0, 0.0, -1.0])
            rot = np.column_stack([x_tool, np.cross(z_tool, x_tool), z_tool])
            s = SEED.copy() if seed is None else np.array(seed)
            if seed is None:
                s[0] = math.atan2(xy[1], xy[0])
            try:
                q = self.ik(np.array([xy[0], xy[1], z]), rot, s)
            except RuntimeError as e:
                err = e
                continue
            if best is None or abs(q[5]) < abs(best[5]):
                best = q
        if best is None:
            raise err
        return best

    # --- control
    def command(self, q, jaw, qd=None):
        """Wanted joint values and jaw travel. With qd (wanted joint speeds) the servos' own damping
        term is fed forward as well, so the joints do not trail behind while moving."""
        ctrl = np.array(q, dtype=float)
        if self.ff:
            ctrl = ctrl + self.d.qfrc_bias[self.vadr] / self.kp
            if qd is not None:
                ctrl = ctrl + self.kv * np.asarray(qd) / self.kp
        self.d.ctrl[self.act] = np.clip(ctrl, self.lo, self.hi)
        self.d.ctrl[self.grip] = jaw


def blend(t):
    """0 -> 1 with zero speed and acceleration at both ends."""
    t = min(1.0, max(0.0, t))
    return t * t * t * (10 - 15 * t + 6 * t * t)


def plan(arm, cube_xy, target_xy):
    """[(name, seconds, joint way points, jaw travel at start, jaw travel at end)]"""
    above_pick = arm.down(cube_xy, HOVER)
    at_pick = arm.down(cube_xy, GRASP_Z, above_pick)
    above_place = arm.down(target_xy, HOVER)
    at_place = arm.down(target_xy, PLACE_Z, above_place)

    def line(q_from, xy, z0, z1, n=12):
        """Straight vertical move of the tcp: joint way points from IK along the line."""
        out, q = [q_from], q_from
        for z in np.linspace(z0, z1, n + 1)[1:]:
            q = arm.down(xy, z, q)
            out.append(q)
        return out

    return [
        ("rest -> home", 2.5, [REST, HOME], 0.0, 0.0),
        ("home -> above the cube, jaws open", 2.5, [HOME, above_pick], 0.0, OPEN),
        ("down to the cube", 1.5, line(above_pick, cube_xy, HOVER, GRASP_Z), OPEN, OPEN),
        ("close", 0.8, [at_pick], 0.0, 0.0),
        ("lift", 1.5, line(at_pick, cube_xy, GRASP_Z, HOVER), 0.0, 0.0),
        ("across to above the mark", 2.5, [above_pick, above_place], 0.0, 0.0),
        ("down to the mark", 1.5, line(above_place, target_xy, HOVER, PLACE_Z), 0.0, 0.0),
        ("open", 0.8, [at_place], OPEN, OPEN),
        ("up", 1.2, line(at_place, target_xy, PLACE_Z, HOVER), OPEN, OPEN),
        ("back home, jaws closed", 2.5, [above_place, HOME], OPEN, 0.0),
        ("home -> rest", 2.5, [HOME, REST], 0.0, 0.0),
        ("settle", 1.0, [REST], 0.0, 0.0),
    ]


def along(points, u):
    """Point at fraction u of a list of joint way points (equal spacing)."""
    if len(points) == 1:
        return points[0]
    x = u * (len(points) - 1)
    k = min(int(x), len(points) - 2)
    return points[k] + (x - k) * (points[k + 1] - points[k])


def run(model, data, arm, steps_plan, on_step=None, log=print):
    """Plays the plan. Returns a record of what happened."""
    dt = model.opt.timestep
    cube = model.body("cube").id
    lifted = 0.0
    worst_share = np.zeros(6)
    limit = model.actuator_forcerange[arm.act, 1]
    for name, seconds, points, jaw0, jaw1 in steps_plan:
        n = int(round(seconds / dt))
        for k in range(n):
            u = blend((k + 1) / n)
            arm.command(along(points, u), jaw0 + (jaw1 - jaw0) * min(1.0, (k + 1) / (0.6 * n)))
            mujoco.mj_step(model, data)
            lifted = max(lifted, data.xpos[cube][2])
            worst_share = np.maximum(worst_share, np.abs(data.actuator_force[arm.act]) / limit)
            if on_step is not None and on_step() is False:
                return None
        c = data.xpos[cube]
        log(f"  {data.time:6.2f} s  {name:36s} cube at x {c[0] * 1e3:6.1f}  y {c[1] * 1e3:6.1f}  z {c[2] * 1e3:5.1f} mm   jaws {data.sensor('jaw_travel').data[0] * 2e3:5.1f} mm apart")
    return dict(lifted=lifted, worst_share=worst_share)


def result(model, data, record, target_xy, log=print):
    cube = model.body("cube").id
    c = data.xpos[cube]
    off = float(np.linalg.norm(c[:2] - target_xy))
    speed = float(np.linalg.norm(data.cvel[cube]))
    touching = [model.body(model.geom_bodyid[g]).name for con in data.contact[: data.ncon] for g in (con.geom1, con.geom2)
                if cube in (model.geom_bodyid[con.geom1], model.geom_bodyid[con.geom2]) and model.geom_bodyid[g] not in (cube, 0)]
    half = model.geom("cube").size[2]
    up = data.xmat[cube].reshape(3, 3)[2, 2]
    q_end = np.abs(data.qpos[arm_q(model)]).max() / DEG
    checks = [
        (record["lifted"] > 0.08, f"cube was lifted: highest centre {record['lifted'] * 1e3:.1f} mm"),
        (off < TOL_XY, f"cube centre {off * 1e3:.1f} mm from the mark's centre (allowed {TOL_XY * 1e3:g})"),
        (abs(c[2] - half) < 0.002 and up > 0.999, f"cube flat on the floor: centre height {c[2] * 1e3:.2f} mm, tilt {math.degrees(math.acos(min(1.0, up))):.2f} deg"),
        (speed < 1e-3, f"cube at rest: speed {speed:.1e}"),
        (not touching, "arm not touching the cube" + (f" (touching: {sorted(set(touching))})" if touching else "")),
        (q_end < 1.0, f"arm back in the rest pose: largest joint value {q_end:.2f} deg"),
        (record["worst_share"].max() < 0.9, "motor torque, worst share of peak per joint: " + " ".join(f"{x * 100:.0f}%" for x in record["worst_share"])),
    ]
    for ok, text in checks:
        log(f"  {'ok  ' if ok else 'FAIL'}  {text}")
    return all(ok for ok, _ in checks)


def arm_q(model):
    return np.array([model.joint(f"joint{k}").qposadr[0] for k in range(1, 7)])


def setup(feedforward=True):
    model = mujoco.MjModel.from_xml_path(os.path.join(SIM, "pick_place.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("rest").id)
    mujoco.mj_forward(model, data)
    arm = Arm(model, data, feedforward)
    cube_xy = data.xpos[model.body("cube").id][:2].copy()
    target_xy = model.geom("target").pos[:2].copy()
    return model, data, arm, cube_xy, target_xy


class Video:
    """Frames piped to ffmpeg. `camera` is a camera's name or an MjvCamera. Text in `label` is
    drawn on every frame, and a small ball for each (position, radius, rgba) in `markers`."""

    def __init__(self, model, path, width=1280, height=720, fps=30, camera="overview"):
        self.model, self.fps, self.camera = model, fps, camera
        self.renderer = mujoco.Renderer(model, height, width)
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", str(fps),
             "-i", "-", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", path],
            stdin=subprocess.PIPE,
        )
        self.frames = 0
        self.label = ""
        self.markers = []

    def maybe_frame(self, data):
        if data.time * self.fps >= self.frames:
            self.renderer.update_scene(data, camera=self.camera)
            scene = self.renderer.scene
            for pos, radius, rgba in self.markers:
                mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([radius, 0, 0]),
                                    np.array(pos, dtype=float), np.eye(3).flatten(), np.array(rgba, dtype=np.float32))
                scene.ngeom += 1
            frame = self.renderer.render()
            if self.label:
                from PIL import Image, ImageDraw, ImageFont

                img = Image.fromarray(frame)
                ImageDraw.Draw(img).text((24, 20), self.label, fill=(20, 20, 20), font=ImageFont.load_default(size=30))
                frame = np.asarray(img)
            self.proc.stdin.write(frame.tobytes())
            self.frames += 1

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        self.renderer.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--viewer", action="store_true", help="interactive window, real time")
    ap.add_argument("--loop", action="store_true", help="with --viewer: repeat until the window is closed")
    ap.add_argument("--video", metavar="FILE.mp4", help="write a video instead of opening a window")
    ap.add_argument("--camera", default="overview", help="camera for --video (overview, top)")
    ap.add_argument("--no-feedforward", action="store_true", help="plain position commands: the arm droops under its weight")
    ap.add_argument("--result", metavar="FILE.txt", help="also write the printed result to this file")
    args = ap.parse_args()

    lines = []

    def log(text=""):
        lines.append(text)
        print(text, flush=True)

    model, data, arm, cube_xy, target_xy = setup(not args.no_feedforward)
    log(f"pick and place: cube {model.geom('cube').size[0] * 2e3:g} mm, {model.body('cube').mass[0] * 1e3:g} g, from x {cube_xy[0] * 1e3:g} y {cube_xy[1] * 1e3:g} to the mark at x {target_xy[0] * 1e3:g} y {target_xy[1] * 1e3:g} mm"
        + ("" if arm.ff else "   (no feed-forward)"))
    steps_plan = plan(arm, cube_xy, target_xy)

    if args.viewer:
        from mujoco import viewer as mj_viewer  # here, not at the top: it needs a display

        with mj_viewer.launch_passive(model, data) as viewer:
            viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 140, -25, 1.5
            viewer.cam.lookat[:] = (0.2, 0, 0.15)
            while viewer.is_running():
                start, t0 = time.time(), data.time

                def on_step():
                    if not viewer.is_running():
                        return False
                    if int(data.time / model.opt.timestep) % 8 == 0:  # 60 Hz
                        viewer.sync()
                        wait = (data.time - t0) - (time.time() - start)
                        if wait > 0:
                            time.sleep(wait)
                    return True

                record = run(model, data, arm, steps_plan, on_step, log)
                if record is None:
                    return 0
                ok = result(model, data, record, target_xy, log)
                log("PICK AND PLACE: " + ("PASS" if ok else "FAIL"))
                if not args.loop:
                    while viewer.is_running():  # leave the window open on the final state
                        viewer.sync()
                        time.sleep(0.05)
                    return 0 if ok else 1
                mujoco.mj_resetDataKeyframe(model, data, model.key("rest").id)
                mujoco.mj_forward(model, data)
        return 0

    video = Video(model, args.video, camera=args.camera) if args.video else None
    record = run(model, data, arm, steps_plan, (lambda: video.maybe_frame(data)) if video else None, log)
    if video:
        video.close()
        log(f"video: {args.video} ({video.frames} frames)")
    ok = result(model, data, record, target_xy, log)
    log("PICK AND PLACE: " + ("PASS" if ok else "FAIL"))
    if args.result:
        open(args.result, "w").write("\n".join(lines) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
