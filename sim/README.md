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
python sim/showcase.py --viewer                     # every joint through its range, then all six together
python sim/tcp_6dof.py --viewer                     # all 6 TCP DOFs about a neutral pose (just the arm)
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
| `conventions.py` | Joint ranges, the mapping to the CAD angles, the gripper's rack-and-pinion ratio. |
| `verify.py` -> `checks.txt` | Model against the CAD. |
| `pick_place.py` -> `pick_place.txt` | Pick and place. Video: `renders/pick_place.mp4`. |
| `showcase.py` -> `showcase.txt` | All six joints. Video: `renders/showcase.mp4`. |
| `tcp_6dof.py` -> `tcp_6dof.txt` | All 6 Cartesian TCP DOFs about a neutral pose. Video: `renders/tcp_6dof.mp4`. |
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
| gripper | 4000 N/m | damper 400 N.s/m on each jaw | 0.0045 on the pinion | 40 N per jaw (assumed) |

Gains and inertias are the `mujoco` blocks of `lib/*_spec.json`; the limits are the motors' peak torques.

## What is modelled how

- **Bodies:** base, link1 .. link6, jaw_a, jaw_b, pinion. Each motor is one rigid piece
  on the link that carries its body; rotors do not turn.
- **Mass:** as `checks/loads.py` works it out from the CAD as it is (PETG 1.27 g/cm3 x 0.7; motor masses from the specs). Each part's
  inertia is that of a uniform solid of its mass. No screws, cables or plugs.
- **Gripper:** rack and pinion (`parts/gripper_rack.py`). The jaws slide; the pinion is held to them
  by a constraint, 7.2 mm of jaw travel per radian (418 deg closed to open). The teeth are not in
  contact: the constraint stands for them, so there is no backlash. The servo acts on the jaws, not
  on the pinion. In the URDF the second jaw and the pinion are `mimic` joints of the first, exact.
- **Collision:** convex pieces of every part except the pinion and pads. The pads are boxes
  0.5 mm proud of the gripping face (drawn flush), friction 1.5. Pairs that never collide: base/link1
  (the J1 spacer runs through the base's flange), jaw_a/jaw_b (they meet at the closed stop).
- **Rest stops:** with every joint at 0 the J5 bracket's two rest blocks rest on the J2 plates' round ends and the tab on the J6 carrier rests on the J2 motor's barrel (`conventions.REST_STOPS`). Those contacts, with J3, J4 and J5 within 1 deg of 0 and no deeper than 0.5 mm, are the only arm-on-arm contacts `verify.py` (in the rest pose) and `showcase.py` allow. Their collision pieces are cut back to planes tangent to what they land on (`build_model.trim_to_barrel`), so at exactly 0 they touch or stand just clear. With the motors off in that pose J1 to J5 stay put (0.5 deg is judged); J6 (tool roll) is held by nothing in the model and turns, the camera being above the roll axis (`checks.txt`, C6d).
- **Floor:** z = 0, the board the base stands on. With J3 = 0 (forearm folded on the upper arm) the gripper meets the base from J2 = 90 up; J3 = 0 is clear below that (tried every 2 deg).

## Pick and place

`pick_place.py` finds joint values for each way point by inverse kinematics on the model (tool
straight down, jaws closing along Y), moves between them with smooth joint blends, and adds
(gravity torque) / kp to each position command so the servos do not droop
(`--no-feedforward` runs without: the cube then lands 3.5 mm off the mark instead of 0.1 mm).

With the tool pointing straight down, the inverse kinematics finds the tool centre point out to
0.42 m from the J1 axis at cube height and out to 0.36 m at 110 mm (tried from 0.14 m outwards in
20 mm steps, straight ahead). The cube and the mark are inside that.

## Showcase: all six joints

`showcase.py` (69 s of motion; same options as `pick_place.py`):

1. One joint at a time, each to both ends of its range: J3 unfolds from rest, J2 lifts to home,
   J2 and J3 go on to 180 / 180 (full reach) and 90 / 270, then J1 +/-210, J5 +/-90, and with the
   wrist bent 45 deg J4 +/-90 and J6 +/-90 (jaws open).
2. All six together: the fingertips stay on one point (60 mm above the floor, 200 mm out) while
   the tool leans round a 20 deg cone, twice. Every joint swings 35 .. 73 deg and the fingertips
   stay within 0.2 mm of the point.
3. Tool straight down round a level 160 mm circle, twice (five joints; J4 is not needed for it).

It checks itself as it runs (`showcase.txt`): every joint within 1 deg of both ends of its range,
no contact with itself (the rest stops aside) or the floor, worst torque 26 % of peak (J2), joints at most 0.5 deg behind
their commands. J4 stops at +/-89.76: the gravity feed-forward is clipped at the end of the
control range, so the servo droops a quarter of a degree there.

## TCP 6-DOF demo

`tcp_6dof.py` (41 s, clamped quintic B-splines with analytical `q(t)`/`qd(t)`, starts and ends at one neutral pose so it loops; same options as `showcase.py`, plus `--no-marker`):

- Neutral pose: `[0, 80, 75, 0, 50, 0]` deg (TCP at x 316, y 0, z 197 mm, jaws 40 mm apart).
- Translations with orientation fixed: X +/-100 mm, Y +/-130 mm, Z +/-90 mm (orientation held within 0.10 deg).
- Rotations with TCP pinned: Roll +/-75 deg (tool Z), Pitch +/-25 deg (world Y), Yaw +/-40 deg (world Z) (TCP held within 0.32 mm).
- Combined 6-DOF finale: TCP pinned while the tool orbits a 20 deg cone twice and rolls +/-25 deg (all six joints swing 38 .. 91 deg; TCP held within 0.40 mm).

Results in `tcp_6dof.txt`: zero contacts, worst torque 12 % of peak (J2).
