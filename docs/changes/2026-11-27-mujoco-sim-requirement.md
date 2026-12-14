# URDF / MJCF of the arm and a MuJoCo pick-and-place: requirement

Branch `mujoco-sim` (worktree `.worktree/mujoco-sim`), base `main` 9220f85.
Owner request 2026-11-27, run unattended (`/goal`): no design review with the owner took place.
Every choice below that the owner did not state is marked ASSUMED.

## Purpose

Owner: "with these joint ranges J1 -210..210, J2 0..180, J3 0..270, J4 -90..90, J5 -90..90,
J6 -90..90 where 0 is the rest position, generate the urdf/mjcf and get this arm running in mujoco.
the acceptance criteria is being able to open, and run a simple simulation in mujoco such as pick
and place using this arm."

## Owner decisions

| # | Decision |
|---|---|
| D1 | Joint ranges (deg): J1 -210..210, J2 0..180, J3 0..270, J4 -90..90, J5 -90..90, J6 -90..90. |
| D2 | Joint value 0 is the rest position. |
| D3 | Deliver a URDF and an MJCF. |
| D4 | Accepted when the model opens in MuJoCo and a simple simulation (pick and place) runs with it. |

## Assumptions (not owner decisions)

| # | Assumption |
|---|---|
| A1 | "Rest position" is the pose `rest` in `params.POSES` (q2 = -90, q3 = 180: upper arm laid back, forearm folded on top of it). Sim angles s map to the CAD angles q of `params.frames` as: q1 = s1, q2 = s2 - 90, q3 = 180 - s3, q4 = s4, q5 = s5, q6 = s6. J3 is reversed because it can only open from the fold. |
| A2 | Positive J2 lifts the upper arm from laid-back, through vertical (90), to horizontal forward (180). Positive J3 unfolds the forearm: 180 is in line with the upper arm, 270 is 90 deg past that. |
| A3 | Gripper: each jaw is a slide (0 .. 52.5 mm, 105 mm opening); the crank and the two rods follow the jaws by constraint. The MJCF holds the exact slider-crank relation as a quartic fit; the URDF holds `mimic` joints, which are linear, so its crank and rods are only approximately placed. |
| A4 | Masses as `checks/loads.py` (PETG 1.27 g/cm3 x 0.7, motor masses from `lib/*_spec.json`); inertia of each part as a uniform solid of that mass. Screws, cables and plugs not counted. |
| A5 | Actuators: position servos. Torque limit = peak torque of the motor (RS00 14, RS10P 42, EL05 6 N.m). Gains and rotor inertia from the `mujoco` block of `lib/*_spec.json` where present. Friction, backlash and the torque-speed curve are not modelled. |
| A6 | The base stands on the floor plane z = 0 (the board). |

## Requirements

| # | Requirement |
|---|---|
| R1 | One script, `sim/build_model.py`, writes every generated file from `arm.py` / `params.py`: meshes, MJCF, URDF. No hand-edited model files. |
| R2 | Bodies: base, link1 .. link6, jaw_a, jaw_b, crank, rod_a, rod_b. Every part and motor of `arm.py` is on one of them, on the same link as in `checks/loads.py`. |
| R3 | Joint ranges are D1 exactly; at all-zero joints the model is the CAD `rest` pose. |
| R4 | Visual meshes are the CAD parts. Collision geometry is separate: convex pieces per part, and plain boxes for the finger pads. |
| R5 | `sim/` is self-contained: relative mesh paths only. |
| R6 | A scene with the arm, a floor, a cube and a target; a script that picks the cube up and puts it on the target, with the viewer or headless (video). |

## Checks and records

| # | Check |
|---|---|
| C1 | MJCF and URDF both load in MuJoCo. |
| C2 | For the eight poses of `params.POSES` and random joint values: the world pose of L1 .. L6 in MuJoCo equals `params.frames` (MJCF and URDF), to 1e-6 m. |
| C3 | Joint ranges read back from the compiled models equal D1. |
| C4 | Total moving mass equals `checks/loads.txt` to 1 g (2984 g when written). |
| C5 | No contact between arm bodies in any pose of `params.POSES` (the CAD check finds them clear). |
| C6 | Arm holds each pose of `params.POSES` under gravity without hitting a torque limit. |
| C7 | Pick and place: cube ends within 15 mm of the target centre, resting, released; run repeated from the script with a fixed result. |
| C8 | The interactive viewer opens on the scene. |
| C9 | Results in `sim/checks.txt`; renders in `sim/renders/`. |

## Changed since (2026-12-07)

A3 and R2 describe the crank-slider gripper. `main` now builds the rack-and-pinion gripper
(`parts/gripper_rack.py`): the bodies are jaw_a, jaw_b and pinion, and each jaw's travel is tied to the
pinion's turn (7.2 mm per rad), exact in both the MJCF and the URDF. The CAD pose `folded` was dropped
on `main`, so C2, C5 and C6 run on seven poses. See `DESIGN_NOTES.md`, 2026-12-07.

## Out of scope

Motor friction and backlash, cable models, ROS packaging, controllers for the real motors, RL.
