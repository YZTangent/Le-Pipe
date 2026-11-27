#!/usr/bin/env python3
"""Stills of the simulation model, written to sim/renders/.

    MUJOCO_GL=glfw xvfb-run -a python sim/render_views.py      (no screen needed)

sim_rest / sim_home / sim_work / sim_reach: the scene as MuJoCo shows it, in four poses.
collision_home, collision_rest: the collision pieces only (the visual meshes hidden).
sim_views.png: the six on one sheet.
"""

import os

import mujoco
import numpy as np
from PIL import Image, ImageDraw

SIM = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(SIM, "renders")
DEG = np.pi / 180
W, H = 1280, 960

POSES = {  # joint values, deg (0 = rest); jaw travel, m
    "rest": ([0, 0, 0, 0, 0, 0], 0.0),
    "home": ([0, 90, 90, 0, 0, 0], 0.0),
    "work": ([30, 120, 100, 0, 40, 0], 0.03),
    "reach": ([0, 180, 180, 0, 0, 0], 0.0525),
}


def place(m, d, s, jaw):
    import sys

    sys.path.insert(0, SIM)
    from conventions import MM, grip_state

    d.qpos[:] = m.qpos0
    d.qpos[:6] = np.array(s) * DEG
    c, r = grip_state(jaw / MM)
    for name, v in (("jaw_a", jaw), ("jaw_b", jaw), ("crank", c), ("rod_a", r), ("rod_b", r)):
        d.qpos[m.joint(name).qposadr[0]] = v
    mujoco.mj_forward(m, d)


def shot(renderer, m, d, collision=False, azimuth=130, elevation=-18, distance=1.0, lookat=(0.12, 0, 0.18)):
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    cam.lookat[:] = lookat
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1  # floor
    opt.geomgroup[3 if collision else 2] = 1
    renderer.update_scene(d, camera=cam, scene_option=opt)
    return Image.fromarray(renderer.render())


def main():
    os.makedirs(OUT, exist_ok=True)
    m = mujoco.MjModel.from_xml_path(os.path.join(SIM, "scene.xml"))
    d = mujoco.MjData(m)
    images = []
    with mujoco.Renderer(m, H, W) as renderer:
        for name, (s, jaw) in POSES.items():
            place(m, d, s, jaw)
            far = name == "reach"
            img = shot(renderer, m, d, distance=1.35 if far else 1.0, lookat=(0.3, 0, 0.12) if far else (0.12, 0, 0.18))
            img.save(os.path.join(OUT, f"sim_{name}.png"))
            images.append((f"{name}: joints {s} deg, jaws {jaw * 2000:g} mm apart", img))
        for name in ("home", "rest"):
            place(m, d, *POSES[name])
            img = shot(renderer, m, d, collision=True)
            img.save(os.path.join(OUT, f"collision_{name}.png"))
            images.append((f"{name}: collision pieces only (pads' boxes green)", img))
    sheet = Image.new("RGB", (3 * W // 2, 2 * H // 2), "white")
    order = [0, 1, 2, 3, 4, 5]
    for k, idx in enumerate(order):
        label, img = images[idx]
        small = img.resize((W // 2, H // 2), Image.LANCZOS)
        ImageDraw.Draw(small).text((10, 8), label, fill=(0, 0, 0))
        sheet.paste(small, ((k % 3) * W // 2, (k // 3) * H // 2))
    sheet.save(os.path.join(OUT, "sim_views.png"))
    print("wrote", sorted(os.listdir(OUT)))


if __name__ == "__main__":
    main()
