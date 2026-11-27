# Simulation: URDF, MJCF and a MuJoCo pick-and-place

![The arm in MuJoCo: four poses, and the collision pieces](renders/sim_views.png)

Everything here except the scripts is written by `build_model.py` from `arm.py` / `params.py`.
Checked against the CAD in `checks.txt`; the pick-and-place result is in `pick_place.txt`,
the video in `renders/pick_place.mp4`.

**Status:** untested against hardware. Masses are CAD estimates, the motors are plain position
servos with a torque limit; friction, backlash and speed limits are not modelled.

## Run it

Needs Python with `mujoco` (3.x) and `numpy`. From the project's top folder:

```bash
python -m mujoco.viewer --mjcf=sim/scene.xml        # open the arm; drag the sliders under "Control"
python sim/pick_place.py --viewer                   # watch the pick and place (add --loop to repeat)
python sim/pick_place.py                            # same, no window; prints PASS / FAIL
python sim/pick_place.py --video out.mp4            # same, to a video (needs ffmpeg)
python sim/verify.py                                # the checks behind checks.txt
```

Without a screen, put `MUJOCO_GL=glfw xvfb-run -a` in front of anything that draws (inside a Wayland session
also `env -u WAYLAND_DISPLAY`, or the window opens on the desktop instead).
In the viewer: the keyframes `rest`, `home`, `work` are under "Simulation > Key"; press 3 to show
the collision pieces (group 3), 2 to hide the visual meshes.

![pick_place.py --viewer, cube in the jaws](renders/viewer.png)

## Files

| File | |
|---|---|
| `le_pipe.xml` | MJCF of the arm alone. Include it in a scene. |
| `scene.xml` | Arm on a floor, three keyframes. |
| `pick_place.xml` | Arm, floor, a 40 mm cube (50 g) and a target mark. |
| `le_pipe.urdf` | URDF of the arm. Mesh paths are relative to this folder. |
| `meshes/visual/` | One STL per CAD part, in its link's frame, metres. |
| `meshes/collision/` | Convex pieces of each part (CoACD where a part's hull is over 20 % bigger than the part). |
| `build_model.py` | Writes all of the above. About 1 minute once `sim/.cache/` holds the convex pieces, 12 the first time. |
| `conventions.py` | Joint ranges, the mapping to the CAD angles, the gripper linkage. |
| `verify.py` -> `checks.txt` | Model against the CAD. |
| `pick_place.py` -> `pick_place.txt` | The demonstration. |
| `render_views.py` -> `renders/` | The stills. |
| `build_model.txt`, `model_info.json` | Part list with masses and piece counts; tool centre point. |

## Joints

Joint value 0 is the folded rest pose (`params.POSES["rest"]`), see `docs/adr/0001`.

| Joint | Motor | Range, deg | 0 is | Positive |
|---|---|---|---|---|
| `joint1` | RS00 | -210 .. 210 | arm over +X | counter-clockwise from above |
| `joint2` | RS10P | 0 .. 180 | upper arm laid back, horizontal | lifts it: 90 upright, 180 horizontal forward |
| `joint3` | RS10P | 0 .. 270 | forearm folded onto the upper arm | unfolds: 180 straight |
| `joint4` | RS00 | -90 .. 90 | | forearm roll |
| `joint5` | RS00 | -90 .. 90 | wrist straight | tool pitches down (with the arm forward) |
| `joint6` | EL05 | -90 .. 90 | rail parallel to the J5 axis | tool roll |
| `jaw_a`, `jaw_b` | EL05 | 0 .. 52.5 mm | closed | opens; 105 mm between the faces at the end |

To the angles of `params.frames`: q2 = joint2 - 90, q3 = 180 - joint3, the rest equal
(`conventions.cad_angles`, `conventions.sim_angles`).

Actuators in the MJCF (`ctrl` order): `joint1` .. `joint6`, position servos, target in rad, limited
to the joint range; `gripper`, target = travel of each jaw from closed, in m (0 .. 0.0525).

| | kp | kv | rotor inertia | torque limit |
|---|---|---|---|---|
| RS00 | 120 | 2 | 0.004 (assumed) | 14 N.m |
| RS10P | 250 | 6 | 0.00625 | 42 N.m |
| EL05 | 60 | 1.5 | 0.0045 | 6 N.m |
| gripper | 4000 N/m | damper 200 N.s/m on each jaw | 0.0045 on the crank | 40 N per jaw (assumed) |

Gains and inertias are the `mujoco` blocks of `lib/*_spec.json`; the limits are the motors' peak torques.

## What is modelled how

- **Bodies:** base, link1 .. link6, jaw_a, jaw_b, crank, rod_a, rod_b. Each motor is one rigid piece
  on the link that carries its body; rotors do not turn.
- **Mass:** as `checks/loads.py` (PETG 1.27 g/cm3 x 0.7; motor masses from the specs). Each part's
  inertia is that of a uniform solid of its mass. No screws, cables or plugs.
- **Gripper:** the jaws slide; the crank and rods are held to them by constraints that carry the
  slider-crank relation (quartics, within 0.08 mm). The servo acts on the jaws, not on the crank.
  In the URDF the jaws, crank and rods are `mimic` joints, which are straight lines: there the crank
  is up to 8 deg and the rods up to 18 deg off. Use the MJCF where the linkage matters.
- **Collision:** convex pieces of every part except the crank, rods and pads. The pads are boxes
  0.5 mm proud of the gripping face (drawn flush), friction 1.5. Pairs that never collide: base/link1
  (the J1 spacer runs through the base's flange), jaw_a/jaw_b (they meet at the closed stop).
- **Floor:** z = 0, the board the base stands on. `params.POSES["folded"]` reaches 120 mm below it.

## Pick and place

`pick_place.py` finds joint values for each way point by inverse kinematics on the model (tool
straight down, jaws closing along Y), moves between them with smooth joint blends, and adds
(gravity torque) / kp to each position command so the servos do not droop
(`--no-feedforward` runs without: the cube then lands 3.5 mm off the mark instead of 0.1 mm).

With the tool pointing straight down, the inverse kinematics finds the tool centre point out to
0.42 m from the J1 axis at cube height and out to 0.36 m at 110 mm (tried from 0.14 m outwards in
20 mm steps, straight ahead). The cube and the mark are inside that.
