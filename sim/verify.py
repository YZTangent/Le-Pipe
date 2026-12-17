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

from conventions import DEG, FRAME, JAW_STROKE, MM, RANGE_DEG, REST_STOP_GAP, REST_STOPS, GM, P, PINION_M_PER_RAD, cad_angles, is_rest_stop, loads_masses, mat, pinion_turn, sim_angles  # noqa: E402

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
    """Joint values in deg; jaw travel in m, with the pinion where the racks put it."""
    d.qpos[:] = m.qpos0
    for k, s in enumerate(s_deg, 1):
        d.qpos[m.joint(f"joint{k}").qposadr[0]] = s * DEG
    for name, v in (("jaw_a", jaw), ("jaw_b", jaw), ("pinion", pinion_turn(jaw / MM))):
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


def arm_contacts(m, d, floor_ok=False, rest_stops=False):
    """[(geom or body names, depth)] of contacts in penetration, cube excluded. With rest_stops, the contacts of
    conventions.REST_STOPS are left out (the callers ask for that in the rest pose only)."""
    out = []
    for c in d.contact[: d.ncon]:
        if c.dist >= 0 or (rest_stops and is_rest_stop(m, d, c)):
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
    # gripper against the CAD: fingertip pads and pinion placed as gripper_rack.parts() places them
    import json

    info = json.load(open(os.path.join(SIM, "model_info.json")))
    for name in ("le_pipe.xml", "le_pipe.urdf"):
        mm_, dd = models[name], mujoco.MjData(models[name])
        worst = 0.0
        for jaw in np.linspace(0, JAW_STROKE, 8):
            set_arm(mm_, dd, poses["home"], jaw)
            mujoco.mj_kinematics(mm_, dd)
            link6 = mm_.body("link6").id
            grip = np.eye(4)
            grip[:3, :3], grip[:3, 3] = dd.xmat[link6].reshape(3, 3), dd.xpos[link6]
            grip = grip @ np.array(info["gripper_in_link6"])
            for side, turn in (("a", 1.0), ("b", -1.0)):  # jaw B is jaw A turned 180 deg about the motor axis
                want = grip @ np.array([turn * (GM.CAR_X0 * MM + jaw), 0.0, 0.0, 1.0])
                worst = max(worst, float(np.linalg.norm(dd.xpos[mm_.body(f"jaw_{side}").id] - want[:3])))
            pin = mm_.body("pinion").id
            r = grip[:3, :3].T @ dd.xmat[pin].reshape(3, 3)
            worst = max(worst, abs(math.atan2(r[1, 0], r[0, 0]) - (pinion_turn(jaw / MM) + math.pi) % (2 * math.pi) + math.pi) * GM.R_PITCH * MM)
        check(worst < 1e-6, f"{name}: gripper as gripper_rack.parts() places it over the travel (jaws, and the pinion's turn at its pitch radius): worst {worst * 1e3:.2e} mm")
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

    say("C5  contacts with the arm placed in each CAD pose (jaws closed and open). Arm against arm must be clear, as in the CAD;")
    say("      in 'rest' the two rest stops meet by design (conventions.REST_STOPS) and are judged on their own lines.")
    say("      Arm against the floor is reported only: the CAD has no floor.")
    m = models["scene.xml"]
    d = mujoco.MjData(m)
    on_floor = {}
    for name, s in poses.items():
        found = []
        for jaw in (0.0, JAW_STROKE):
            set_arm(m, d, s, jaw)
            mujoco.mj_forward(m, d)
            found += arm_contacts(m, d, rest_stops=name == "rest")
        floor = [c for c in found if "world" in c[:2]]
        self_hit = [c for c in found if "world" not in c[:2]]
        on_floor[name] = bool(floor)
        text = "arm clear" if not self_hit else "; ".join(f"{a}/{b} ({ga} ~ {gb}) {dist * 1e3:.2f} mm" for a, b, ga, gb, dist in self_hit[:6])
        if name == "rest" and not self_hit:
            text += " (rest stops aside)"
        if floor:
            text += f"; BELOW THE FLOOR: {sorted({c[0] if c[1] == 'world' else c[1] for c in floor})}, deepest {min(c[4] for c in floor) * 1e3:.1f} mm (pose needs the base at a table edge)"
        check(not self_hit, f"{name:10s} {[round(x) for x in s]}: {text}")
    # The stops themselves, joints at exactly 0: nearest distance between each stop's pieces and the barrel's (negative = in).
    set_arm(m, d, poses["rest"])
    mujoco.mj_forward(m, d)
    pieces = lambda part: [g for g in range(m.ngeom) if m.geom_contype[g] and m.geom_dataid[g] >= 0 and m.mesh(m.geom_dataid[g]).name.rsplit("_c", 1)[0] == part]  # noqa: E731
    for barrel, stop in REST_STOPS:
        gap = min(mujoco.mj_geomDistance(m, d, g1, g2, 0.01, None) for g1 in pieces(barrel) for g2 in pieces(stop))
        check(abs(gap) <= REST_STOP_GAP, f"rest stop {stop} to {barrel} with the joints at exactly 0: {gap * 1e3:+.3f} mm (within {REST_STOP_GAP * 1e3:g} of touching, in or out)")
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
            hit = hit or bool(arm_contacts(m, d, rest_stops=name == "rest"))
        limit = np.array([m.actuator(f"joint{k}").forcerange[1] for k in range(1, 7)])
        droop = (np.array([d.qpos[m.joint(f"joint{k}").qposadr[0]] for k in range(1, 7)]) - np.array(s) * DEG) / DEG
        speed = float(np.abs(d.qvel[:6]).max())
        ok = bool((peak < 0.9 * limit).all() and speed < 1e-3 and np.abs(droop).max() < 3.0 and not hit)
        check(ok, f"{name:10s} torque N.m " + " ".join(f"{p:5.2f}" for p in peak) + f"  worst share {float((peak / limit).max()) * 100:3.0f} %  droop deg " + " ".join(f"{x:+.2f}" for x in droop) + f"  speed {speed:.1e} rad/s" + ("  CONTACT" if hit else ""))
    say()

    say("C6b joint stops: each joint driven to both ends of its range in turn, the others at 'home' (command ramped over 2 s, held 1 s; no floor).")
    say("      J2 and J3 move with the other of the two set so that the arm does not fold into itself: J2 with J3 = 180;")
    say("      J3 to 270 with J2 = 90, J3 to 0 with J2 = 0 (the rest pose: with J2 = 90 the gripper would be inside the base, the dropped pose 'folded').")
    m = free
    d = mujoco.MjData(m)
    for k in range(1, 7):
        got = []
        blocked = False
        for end in (0, 1):
            start = list(poses["home"])
            if k == 2:
                start[2] = 180.0
            if k == 3 and end == 0:
                start[1] = 0.0
            set_arm(m, d, start)
            d.qvel[:] = 0
            d.ctrl[:6] = np.array(start) * DEG
            d.ctrl[6] = 0
            for step in range(1500):
                u = min(1.0, step / 1000)
                d.ctrl[k - 1] = (start[k - 1] + u * (RANGE_DEG[k][end] - start[k - 1])) * DEG
                mujoco.mj_step(m, d)
                blocked = blocked or bool(arm_contacts(m, d, rest_stops=k == 3 and end == 0))  # J3 to 0 ends on the rest stops
            got.append(d.qpos[m.joint(f"joint{k}").qposadr[0]] / DEG)
        # the servo's droop under gravity is allowed for; the stop itself must not be passed by more than 0.5 deg
        inside = RANGE_DEG[k][0] - 0.5 <= got[0] and got[1] <= RANGE_DEG[k][1] + 0.5
        near = abs(got[0] - RANGE_DEG[k][0]) < 3.0 and abs(got[1] - RANGE_DEG[k][1]) < 3.0
        check(inside and near and not blocked, f"J{k}: commanded {RANGE_DEG[k][0]:g} -> reached {got[0]:.2f}; commanded {RANGE_DEG[k][1]:g} -> reached {got[1]:.2f}" + ("  CONTACT on the way" if blocked else ""))
    say()

    say("C6d rest pose with the six motors off for 3 s (owner, 2026-12-13: at rest, unpowered, the forearm level and the tool straight forward):")
    say("      the rest stops and the joints' own limits hold it. No friction is modelled (the joints' small damping aside), so nothing else resists.")
    m = load("scene.xml")
    d = mujoco.MjData(m)
    set_arm(m, d, [0] * 6)
    m.actuator_gainprm[:6, 0] = 0.0  # position servos: kp ...
    m.actuator_biasprm[:6, 1:3] = 0.0  # ... and their -kp, -kv bias terms: no torque from the six motors
    other = set()
    for _ in range(1500):
        mujoco.mj_step(m, d)
        other |= {(a, b) for a, b, *_ in arm_contacts(m, d, rest_stops=True) if "world" not in (a, b)}
    q = [d.qpos[m.joint(f"joint{k}").qposadr[0]] / DEG for k in range(1, 7)]
    on_stop = [{m.mesh(m.geom_dataid[g]).name.rsplit("_c", 1)[0] for g in (c.geom1, c.geom2)} for c in d.contact[: d.ncon] if is_rest_stop(m, d, c)]
    held = {part: sum(part in pair for pair in on_stop) for _, part in REST_STOPS}
    speed = float(np.abs(d.qvel[:5]).max())
    check(max(abs(x) for x in q[:5]) < 0.5 and speed < 1e-3 and held["wrist_j6_carrier"] > 0 and not other,
          "J1..J5 after 3 s, deg: " + " ".join(f"{x:+.2f}" for x in q[:5]) + f"  (each within 0.5)  speed {speed:.1e} rad/s  contact points on the stops: " + ", ".join(f"{p} {n}" for p, n in held.items()) + " (the tab must bear; J3 is at its own limit, so the bracket's blocks need not)" + (f"  OTHER CONTACT {sorted(other)}" if other else ""))
    say(f"      J6 (tool roll) is NOT held by any stop: {q[5]:+.2f} deg after 3 s and turning at {abs(float(d.qvel[5])):.1e} rad/s. The camera and its mount sit above")
    say("      the roll axis in this pose; in the model only friction, which is not modelled, would keep the roll at 0. Reported, not judged.")
    say()

    m = models["scene.xml"]
    d = mujoco.MjData(m)
    say("C6c gripper: open and close under the servo (home pose), rack-to-pinion error while moving")
    set_arm(m, d, poses["home"])
    d.qvel[:] = 0
    d.ctrl[:6] = np.array(poses["home"]) * DEG
    res = []
    for target in (JAW_STROKE, 0.0, JAW_STROKE / 2):
        d.ctrl[6] = target
        worst = 0.0
        for _ in range(750):
            mujoco.mj_step(m, d)
            a, b, c = (d.qpos[m.joint(n).qposadr[0]] for n in ("jaw_a", "jaw_b", "pinion"))
            want = PINION_M_PER_RAD * c
            worst = max(worst, abs(a - want), abs(b - want))
        res.append((target, a, b, worst))
        say(f"      (pinion at {c / DEG:.2f} deg)")
    for target, a, b, worst in res:
        check(abs(a - target) < 5e-4 and abs(b - target) < 5e-4 and worst < 1e-3, f"commanded {target * 1e3:5.2f} mm per jaw -> jaw_a {a * 1e3:6.3f}, jaw_b {b * 1e3:6.3f} mm; worst jaw-to-pinion constraint error on the way {worst * 1e3:.3f} mm")
    say()

    say(f"FAILED: {len(FAIL)}" if FAIL else "ALL CHECKS PASS")
    open(os.path.join(SIM, "checks.txt"), "w").write("\n".join(OUT) + "\n")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
