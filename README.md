# Le-Pipe

A 3D-printed 6-axis robot arm with RobStride actuators, a spherical wrist and a rack-and-pinion parallel gripper.

![Le-Pipe in its home pose](renders/arm_home_iso_front.png)

**Status:** design in progress. This is CAD and a simulation model only so far; fits and strength are untested.

## Specs

| | |
|---|---|
| Layout | 6 joints plus gripper: base yaw, shoulder pitch, elbow pitch, then a spherical wrist (roll-pitch-roll) |
| Actuators | RobStride RS00 at J1, J4, J5; RS10P at J2, J3; EL05 at J6 and the gripper |
| Upper arm | 220 mm (J2 axis to J3 axis) |
| Forearm | 220 mm (J3 axis to J5 axis), with a 66.5 mm elbow offset |
| Wrist to fingertips | 239.9 mm (J5 axis to fingertips) |
| Reach | about 680 mm from the shoulder axis to the fingertips, fully extended |
| Payload | about 0.77 kg at full reach on the shoulder motor's rated torque, with the camera fitted (static estimate from the CAD; screws and cables not counted) |
| Moving mass | about 3.2 kg (same estimate) |
| Bearings | Needle thrust bearings (AXK3552) under the base and forearm roll joints; 608 ball bearings on the off side of the shoulder, elbow and wrist pitch joints |
| Gripper | Parallel-jaw, rack and pinion on an MGN7 linear rail; 105 mm opening, 70 mm fingers |
| Accessories | Two bolt pads on the wrist, each with six M3 heat-set inserts (24 x 10 mm pattern); a mount for an Intel RealSense D405 on the upper one |
| Material | PETG |

## Gallery

| Working pose | Full reach |
|---|---|
| ![Working pose](renders/arm_work_iso.png) | ![Full reach](renders/arm_reach_iso.png) |

| Folded flat | Gripper open |
|---|---|
| ![Folded flat](renders/arm_rest_iso.png) | ![Gripper open](renders/arm_home_gripper_open_iso.png) |

| Side | Top |
|---|---|
| ![Side view](renders/arm_home_front.png) | ![Top view](renders/arm_home_top.png) |

| Forearm and roll motor | Wrist camera mount |
|---|---|
| ![Forearm with the roll motor at the elbow](renders/j4elbow_forearm_iso.png) | ![Gripper joint with the D405 mount](renders/joint_d405_iso.png) |

| Gripper mechanism | Pulled apart |
|---|---|
| ![Gripper mechanism with the jaws open](renders/grip_rack_open_iso.png) | ![Gripper pulled apart: carrier, pinion, rail and carriages, rack blocks, fingers](renders/grip_rack_exploded_iso.png) |

## Simulation

| The arm in MuJoCo | Collision pieces |
|---|---|
| ![The arm in MuJoCo, working pose](sim/renders/sim_work.png) | ![Collision pieces of the arm, home pose](sim/renders/collision_home.png) |

`sim/` has a URDF and a MuJoCo model of the arm, generated from the CAD, a script that picks up a cube and sets it down on a mark ([video](sim/renders/pick_place.mp4)), one that runs every joint through its range and then moves all six together ([video](sim/renders/showcase.mp4)), and one of just the arm demonstrating all 6 TCP DOFs about a neutral pose ([video](sim/renders/tcp_6dof.mp4)). Joint value 0 is the folded pose; ranges: J1 +/-210, J2 0..180, J3 0..270, J4, J5, J6 +/-90 degrees. Details and how to run it: [sim/README.md](sim/README.md).

## Design highlights

- **Folds flat.** The forearm is offset 66.5 mm from the elbow axis, in the plane of motion, so it lies flat on the upper arm when folded.
- **Tray-and-plate links.** Each link body is a hollow, ribbed tray with a screw-on lid and cable openings at both ends. Printed side plates carry the motors and bearings; the bodies never touch the actuators.
- **Sliding dovetails.** The side plates, the wrist pitch motor's two included, slide onto the link bodies along dovetails, and the elbow plates slide onto the roll motor's cup the same way. Four screws into nuts pocketed inside lock each one, so the screws only hold the joint shut.
- **Printed end stops.** Every joint runs into a hard stop, meant for finding the ends of travel gently, not for taking the motors' full torque: J1 ±210°, J2 0–180°, J3 0–180°, J4 ±90°, J5 ±120°, J6 ±180°. Pads on the shoulder fork and in the elbow housing; a dog on the spacer under each thrust bearing (at J1 with a loose shuttle, for more than one turn); tabs under the wrist carrier's bridge; and at J6 a small loose shuttle between a set screw in the motor's face and a pocket in the disc. Untested.
- **Roll motor at the elbow.** The forearm roll motor (J4) sits in a cup between the elbow plates, and the whole forearm turns on it. A needle thrust bearing on a printed cap on the motor's face takes the forearm's bending load. The base joint uses the same bearing.
- **Plates and a bracket at the wrist.** Two side plates hold the pitch motor, each cupping one end of it, as the plates at the shoulder and elbow do; a U-shaped bracket on its output holds the roll motor, so all three wrist axes meet at one point. The two plates and the motor go together first and then slide onto the forearm body on dovetails; the pitch motor's plug hangs into the body's open end.
- **Bolt-on accessories.** The ring that joins the gripper to the wrist carries two flat pads that turn with the gripper. A wrist camera mount bolts to the upper one.
- **One motor, two jaws.** A small pinion on the gripper motor drives a rack on each jaw; the jaws ride on a single linear rail. Each rack is one printed part with the block that sits on the rail carriage, and the same print serves both jaws.
- **Fingers.** Each finger is 32 mm wide and bolts straight through the rack block into the rail carriage with four M2 screws, reached in an open pocket in its back. A 45 degree chamfer runs from its underside to the gripping face, and a 2 mm rubber pad sits flush in the tip.

## Build it

The arm is written in Python with [build123d](https://github.com/gumyr/build123d).

- `arm.py` builds the whole arm. Run on its own, it also checks every pose in `params.py` for parts cutting into each other and writes the result to `checks/skeleton_check.txt`.
- `params.py` holds every dimension and the joint frames.
- `parts/` draws the printed parts: links, shoulder, wrist, gripper joint (with its accessory pads), D405 camera mount, gripper mechanism.
- `checks/` holds the fit and clearance checks, each with the `.txt` it writes. `checks/loads.py` estimates the holding torque at every joint and the payload.
- `views/` holds the scripts behind the renders: single parts, exploded views, whole-arm poses.
- `export/` writes the whole arm as a STEP file into `exports/step/` and one STL per printed part into `exports/stl/`; `exports/export_arm.txt` lists the parts and how many of each to print.
- `lib/` models the bought parts: motors, bearings, linear rails.
- `sim/` holds the simulation model: a URDF and a MuJoCo MJCF written from the CAD by `sim/build_model.py`, the checks of that model against the CAD, and a pick-and-place in MuJoCo. See [sim/README.md](sim/README.md).
- [`BOM.md`](BOM.md) lists all non-3D-printed parts to buy (actuators, bearings, linear rail, fasteners, inserts, nuts, base mount, optional D405 camera).
- Run every script from the project's top folder.
- `DESIGN_NOTES.md` records each design decision in order.
