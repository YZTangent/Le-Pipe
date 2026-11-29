#!/usr/bin/env python3
"""Checks of the simulation model against the CAD (requirement C1..C6). Writes sim/checks.txt.

    python sim/verify.py

Exit code 1 if any check fails.
"""

import math
import os
import sys

import mujoco
import numpy as np

SIM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM)

from conventions import DEG, FRAME, JAW_STROKE, MM, RANGE_DEG, GM, P, cad_angles, grip_fits, grip_state, loads_masses, mat, sim_angles  # noqa: E402

OUT, FAIL = [], []


def say(line=""):
    OUT.append(line)
    print(line)


def check(ok: bool, text: str):
    say(f"  {'ok  ' if ok else 'FAIL'}  {text}")
    if not ok:
        FAIL.append(text)


def load(name):
    return mujoco.MjModel.from_xml_path(os.path.join(SIM, name))


def set_arm(m, d, s_deg, jaw=0.0):
    """Joint values in deg; jaw travel in m, with the crank and rods where the linkage puts them."""
    d.qpos[:] = m.qpos0
    for k, s in enumerate(s_deg, 1):
        d.qpos[m.joint(f"joint{k}").qposadr[0]] = s * DEG
    c, r = grip_state(jaw / MM)
    for name, v in (("jaw_a", jaw), ("jaw_b", jaw), ("crank", c), ("rod_a", r), ("rod_b", r)):
        d.qpos[m.joint(name).qposadr[0]] = v


def pose_error(m, d, s_deg):
    """Worst position (m) and rotation (rad) error of link1..6 against params.frames."""
    f = P.frames(**cad_angles(s_deg))
    e_pos = e_rot = 0.0
    for k in range(1, 7):
        want = mat(f[FRAME[k]])
        b = m.body(f"link{k}").id
        e_pos = max(e_pos, float(np.linalg.norm(d.xpos[b] - want[:3, 3])))
        r = d.xmat[b].reshape(3, 3).T @ want[:3, :3]
        e_rot = max(e_rot, float(math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))))
    return e_pos, e_rot


def arm_contacts(m, d, floor_ok=False):
    """[(geom or body names, depth)] of contacts in penetration, cube excluded."""
    out = []
    for c in d.contact[: d.ncon]:
        if c.dist >= 0:
            continue
        b1, b2 = (m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2))
        if "cube" in (b1, b2):
            continue
        out.append((b1, b2, m.geom(c.geom1).name or m.mesh(m.geom_dataid[c.geom1]).name, m.geom(c.geom2).name or m.mesh(m.geom_dataid[c.geom2]).name, c.dist))
    return out


def main():
    rng = np.random.default_rng(0)
    poses = {name: sim_angles(**q) for name, q in P.POSES.items()}

    say("C1  models load in MuJoCo " + mujoco.__version__)
    models = {}
    for name in ("le_pipe.xml", "scene.xml", "pick_place.xml", "le_pipe.urdf"):
        try:
            models[name] = load(name)
            m = models[name]
            check(True, f"{name}: bodies {m.nbody - 1}, joints {m.njnt}, actuators {m.nu}, geoms {m.ngeom}, meshes {m.nmesh}")
        except Exception as e:  # noqa: BLE001
            check(False, f"{name}: {e}")
    say()

    say("C2  link frames against params.frames (worst over the 8 CAD poses + 300 random joint values inside the ranges)")
    samples = list(poses.values()) + [[rng.uniform(*RANGE_DEG[k]) for k in range(1, 7)] for _ in range(300)]
    for name in ("le_pipe.xml", "le_pipe.urdf"):
        m = models[name]
        d = mujoco.MjData(m)
        worst = (0.0, 0.0)
        for s in samples:
            set_arm(m, d, s)
            mujoco.mj_kinematics(m, d)
            e = pose_error(m, d, s)
            worst = (max(worst[0], e[0]), max(worst[1], e[1]))
        check(worst[0] < 1e-6 and worst[1] < 1e-6, f"{name}: position {worst[0] * 1e3:.2e} mm, rotation {worst[1] / DEG:.2e} deg")
    m = models["le_pipe.xml"]
    d = mujoco.MjData(m)
    set_arm(m, d, [0] * 6)
    mujoco.mj_kinematics(m, d)
    tcp = d.site_xpos[m.site("tcp").id]
    say(f"      all joints 0 = CAD 'rest': tool centre point at x {tcp[0] * 1e3:.1f}, y {tcp[1] * 1e3:.1f}, z {tcp[2] * 1e3:.1f} mm")
    # gripper loop: the rod's far eye against the jaw's pin, with the joints where the linkage relation puts them
    worst = 0.0
    for jaw in np.linspace(0, JAW_STROKE, 22):
        set_arm(m, d, poses["home"], jaw)
        mujoco.mj_kinematics(m, d)
        for side in "ab":
            rod, jw = m.body(f"rod_{side}").id, m.body(f"jaw_{side}").id
            eye = d.xpos[rod] + d.xmat[rod].reshape(3, 3) @ np.array([GM.ROD_L * MM, 0, 0])
            pin = d.xpos[jw] + d.xmat[jw].reshape(3, 3) @ np.array([0, -GM.PIN_Y * MM, 0])
            gap = eye - pin
            gap -= (d.xmat[jw].reshape(3, 3)[:, 2] @ gap) * d.xmat[jw].reshape(3, 3)[:, 2]  # in the linkage's plane
            worst = max(worst, float(np.linalg.norm(gap)))
    check(worst < 1e-6, f"gripper linkage closes: rod eye to jaw pin, worst over the travel {worst * 1e3:.2e} mm")
    fits = grip_fits()
    check(fits["jaw_err_mm"] < 0.1 and fits["rod_err_deg"] < 0.2, f"quartics in the MJCF: jaw travel within {fits['jaw_err_mm']:.4f} mm, rod turn within {fits['rod_err_deg']:.3f} deg of the linkage")
    say(f"      URDF mimic (straight lines): crank within {fits['lin_crank_err_deg']:.1f} deg, rod within {fits['lin_rod_err_deg']:.1f} deg: rough, as noted in the URDF")
    say()

    say("C3  joint ranges read back (deg)")
    for name in ("le_pipe.xml", "le_pipe.urdf"):
        m = models[name]
        got = {k: tuple(float(x) / DEG for x in m.joint(f"joint{k}").range) for k in range(1, 7)}
        ok = all(abs(got[k][0] - RANGE_DEG[k][0]) < 1e-6 and abs(got[k][1] - RANGE_DEG[k][1]) < 1e-6 and m.joint(f"joint{k}").limited[0] for k in range(1, 7))
        check(ok, f"{name}: " + ", ".join(f"J{k} {got[k][0]:g}..{got[k][1]:g}" for k in range(1, 7)))
    m = models["le_pipe.xml"]
    got = [tuple(float(x) / DEG for x in m.actuator(f"joint{k}").ctrlrange) for k in range(1, 7)]
    check(all(abs(g[0] - RANGE_DEG[k][0]) < 1e-6 and abs(g[1] - RANGE_DEG[k][1]) < 1e-6 for k, g in enumerate(got, 1)), "le_pipe.xml: actuator control ranges equal the joint ranges")
    jaw = m.joint("jaw_a").range
    check(abs(jaw[0]) < 1e-9 and abs(jaw[1] - JAW_STROKE) < 1e-9, f"jaw travel 0..{jaw[1] * 1e3:g} mm each ({2 * jaw[1] * 1e3:g} mm opening)")
    say()

    say("C4  mass, against the sum over the CAD's parts with the masses of checks/loads.py (written by build_model.py)")
    import json

    info = json.load(open(os.path.join(SIM, "model_info.json")))
    want_moving, want_base = info["cad_moving_g"], info["cad_base_g"]
    for name in ("le_pipe.xml", "le_pipe.urdf"):
        m = models[name]
        moving = sum(m.body_mass[b] for b in range(1, m.nbody) if m.body(b).name != "base")
        base = m.body("base").mass[0] * 1000
        check(abs(moving * 1000 - want_moving) < 0.1 and abs(base - want_base) < 0.1, f"{name}: moving mass {moving * 1000:.1f} g (CAD {want_moving:.1f}), base {base:.1f} g ({want_base:.1f})")
    txt_moving, txt_base = loads_masses()
    if abs(txt_moving - want_moving) > 1.0 or abs(txt_base - want_base) > 1.0:
        say(f"      NOTE: checks/loads.txt as committed says moving {txt_moving:g} g, base {txt_base:g} g: it is older than the CAD (rerun checks/loads.py)")
    say()

    say("C5  contacts with the arm placed in each CAD pose (jaws closed and open). Arm against arm must be clear, as in the CAD.")
    say("      Arm against the floor is reported only: the CAD has no floor.")
    m = models["scene.xml"]
    d = mujoco.MjData(m)
    on_floor = {}
    for name, s in poses.items():
        found = []
        for jaw in (0.0, JAW_STROKE):
            set_arm(m, d, s, jaw)
            mujoco.mj_forward(m, d)
            found += arm_contacts(m, d)
        floor = [c for c in found if "world" in c[:2]]
        self_hit = [c for c in found if "world" not in c[:2]]
        on_floor[name] = bool(floor)
        text = "arm clear" if not self_hit else "; ".join(f"{a}/{b} ({ga} ~ {gb}) {dist * 1e3:.2f} mm" for a, b, ga, gb, dist in self_hit[:6])
        if floor:
            text += f"; BELOW THE FLOOR: {sorted({c[0] if c[1] == 'world' else c[1] for c in floor})}, deepest {min(c[4] for c in floor) * 1e3:.1f} mm (pose needs the base at a table edge)"
        check(not self_hit, f"{name:10s} {[round(x) for x in s]}: {text}")
    say()

    say("C6  holding each CAD pose under gravity for 3 s, position servos commanded to the pose, no feed-forward")
    say("      (torque as a share of the motor's peak; droop = joint value reached minus commanded; poses below the floor run without it)")
    free = models["le_pipe.xml"]
    for name, s in poses.items():
        m = free if on_floor[name] else models["scene.xml"]
        d = mujoco.MjData(m)
        set_arm(m, d, s)
        d.ctrl[:6] = np.array(s) * DEG
        peak = np.zeros(6)
        hit = False
        for step in range(1500):
            mujoco.mj_step(m, d)
            if step > 250:
                peak = np.maximum(peak, np.abs(d.actuator_force[:6]))
            hit = hit or bool(arm_contacts(m, d))
        limit = np.array([m.actuator(f"joint{k}").forcerange[1] for k in range(1, 7)])
        droop = (np.array([d.qpos[m.joint(f"joint{k}").qposadr[0]] for k in range(1, 7)]) - np.array(s) * DEG) / DEG
        speed = float(np.abs(d.qvel[:6]).max())
        ok = bool((peak < 0.9 * limit).all() and speed < 1e-3 and np.abs(droop).max() < 3.0 and not hit)
        check(ok, f"{name:10s} torque N.m " + " ".join(f"{p:5.2f}" for p in peak) + f"  worst share {float((peak / limit).max()) * 100:3.0f} %  droop deg " + " ".join(f"{x:+.2f}" for x in droop) + f"  speed {speed:.1e} rad/s" + ("  CONTACT" if hit else ""))
    say()

    say("C6b joint stops: each joint driven to both ends of its range in turn, the others at 'home' (command ramped over 2 s, held 1 s; no floor).")
    say("      J2 and J3 move with the other of the two set so that the arm does not fold into itself: J2 with J3 = 180, J3 with J2 = 90.")
    m = free
    d = mujoco.MjData(m)
    for k in range(1, 7):
        got = []
        blocked = False
        for end in (0, 1):
            start = list(poses["home"])
            if k == 2:
                start[2] = 180.0
            set_arm(m, d, start)
            d.qvel[:] = 0
            d.ctrl[:6] = np.array(start) * DEG
            d.ctrl[6] = 0
            for step in range(1500):
                u = min(1.0, step / 1000)
                d.ctrl[k - 1] = (start[k - 1] + u * (RANGE_DEG[k][end] - start[k - 1])) * DEG
                mujoco.mj_step(m, d)
                blocked = blocked or bool(arm_contacts(m, d))
            got.append(d.qpos[m.joint(f"joint{k}").qposadr[0]] / DEG)
        # the servo's droop under gravity is allowed for; the stop itself must not be passed by more than 0.5 deg
        inside = RANGE_DEG[k][0] - 0.5 <= got[0] and got[1] <= RANGE_DEG[k][1] + 0.5
        near = abs(got[0] - RANGE_DEG[k][0]) < 3.0 and abs(got[1] - RANGE_DEG[k][1]) < 3.0
        check(inside and near and not blocked, f"J{k}: commanded {RANGE_DEG[k][0]:g} -> reached {got[0]:.2f}; commanded {RANGE_DEG[k][1]:g} -> reached {got[1]:.2f}" + ("  CONTACT on the way" if blocked else ""))
    say()

    m = models["scene.xml"]
    d = mujoco.MjData(m)
    say("C6c gripper: open and close under the servo (home pose), linkage error while moving")
    set_arm(m, d, poses["home"])
    d.qvel[:] = 0
    d.ctrl[:6] = np.array(poses["home"]) * DEG
    res = []
    for target in (JAW_STROKE, 0.0, JAW_STROKE / 2):
        d.ctrl[6] = target
        worst = 0.0
        for _ in range(750):
            mujoco.mj_step(m, d)
            a, b, c = (d.qpos[m.joint(n).qposadr[0]] for n in ("jaw_a", "jaw_b", "crank"))
            want = float(np.polyval(np.concatenate([fits["jaw"][::-1], [0.0]]), c))
            worst = max(worst, abs(a - want), abs(b - want))
        res.append((target, a, b, worst))
        say(f"      (crank at {c / DEG:.2f} deg, rods at {d.qpos[m.joint('rod_a').qposadr[0]] / DEG:.2f} deg)")
    for target, a, b, worst in res:
        check(abs(a - target) < 5e-4 and abs(b - target) < 5e-4 and worst < 1e-3, f"commanded {target * 1e3:5.2f} mm per jaw -> jaw_a {a * 1e3:6.3f}, jaw_b {b * 1e3:6.3f} mm; worst jaw-to-crank constraint error on the way {worst * 1e3:.3f} mm")
    say()

    say(f"FAILED: {len(FAIL)}" if FAIL else "ALL CHECKS PASS")
    open(os.path.join(SIM, "checks.txt"), "w").write("\n".join(OUT) + "\n")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
