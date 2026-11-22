# Accessory mount pads on `grip_ring` and a D405 mount: requirement

Branch `explore/grip-mount-pads`, worktree `.worktree/grip-mount-pads`, base `main` c759a6d.
Owner decisions 2026-11-21 / 22. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Built; results are in `checks/` and in the `DESIGN_NOTES.md` entry "Accessory pads and D405 mount".

## Purpose

A place on the gripper side of the J6 joint to bolt cameras and other accessories, so they turn with the gripper, and a mount for an Intel RealSense D405 on it.

## Owner decisions

| # | Decision |
|---|---|
| D1 | Interface: flat bolt pad with an M3 hole pattern. |
| D2 | Two pads, top and bottom (+/-X in the J6 output frame, across the gripper rail). |
| D3 | Shape: variant A of the prototypes, tongues running forward along the gripper motor. |
| D4 | Threads: M3 heat-set inserts. This is an exception to the no-inserts rule used on the plates and the joint's clamp screws. |
| D5 | A D405 mount that couples with the pad. |
| D6 | The wrap round the camera is the one in the owner's mesh `research/d405_mount/rebotD405_camera.001.stl`, copied exactly. |

## Scope

`grip_ring` in `parts/gripper.py`, its sizes in `params.py`, and a new part `d405_mount` in `parts/d405_mount.py`, drawn in `arm.py` on the -X pad. Kinematics, motor positions, `grip_j6_disc` and every other part do not change.

## R1. Pads

Frame: J6 output frame (z = 0 at the J6 rotor face, +Z along the tool axis).

| # | Requirement |
|---|---|
| R1.1 | `grip_ring` stays one printed part: the ring as it is plus one tongue on +X and one on -X. |
| R1.2 | Each tongue is 34 mm wide (y = +/-17) and 30 mm long (z = 1.5 .. 31.5), starting at the ring's lower edge. |
| R1.3 | Mounting face flat, at x = +/-29 mm (6 mm outside the motors' 46 mm barrel). The prototype had 28; 29 leaves a floor under the insert bores (R2.3). |
| R1.4 | Past the ring (z > 11.5) the tongue's inner side follows the gripper motor's barrel with 0.3 mm of air. |
| R1.5 | Each tongue's two outer edges that run along Z are rounded 1 mm. Agent default. 3 mm was drawn first; it cut into the lead-in of the insert bores next to it and left less than 1.9 mm round them. |
| R1.6 | The ring's four rear-cap screws, three clamp screws and its fit on the disc do not change. |

## R2. Inserts

| # | Requirement |
|---|---|
| R2.1 | 6 M3 heat-set inserts per pad, pressed in from the mounting face: y = +/-12, z = 6.5, 16.5, 26.5 (24 mm x 10 mm pattern). |
| R2.2 | Bore 4.05 mm x 6.2 mm deep with a 0.5 mm x 45 deg lead-in (insert 5.7 mm long; FluentCAD seat schedule). |
| R2.3 | At least 1.5 mm of plastic between every bore and the space round the motor's barrel, and at least 1.9 mm round every bore to the pad's edges and to the ring's own holes. |

## R3. Clamp screw under the +X pad

| # | Requirement |
|---|---|
| R3.1 | The clamp screw at 0 deg lies under the +X pad. Its head bore (6 mm) runs out through the pad's face so a driver reaches it. Screw length and seat do not change. |
| R3.2 | That bore lies on y = 0, between the two columns of inserts, and does not cut any insert bore. |

## R4. D405 mount

| # | Requirement |
|---|---|
| R4.1 | One printed part, `d405_mount`: a plate on the -X pad (the upper side of the wrist in the home pose) and a cup round the camera. |
| R4.2 | The cup is a copy of the owner's mesh: 45.5 x 45.5 x 25 mm outside, 1.5 mm walls and floor, corner radii 8.43 mm outside and 7.0 mm inside, the floor's edge rounded 3.43 mm outside and 2.0 mm inside, two 3.2 mm holes 20 mm apart on the floor's centre line. No point of the mesh lies more than 0.05 mm from the model's surface. |
| R4.3 | The cup opens towards the fingertips. The two floor holes lie along Y, parallel to the gripper rail. |
| R4.4 | Owner, second round (the first drawing had the cup upright, flat on a plate, wholly past the end of the pad: "it shouldn't overhang so much and it should be slightly elevated and slightly angled downwards"). The cup is tipped 15 deg so the camera looks down towards the tool axis; its lowest corner is 4 mm above the plate; it stands as far back as the plate's screws allow. 15 deg and 4 mm are the agent's reading of "slightly". |
| R4.5 | Plate: 34 mm wide, 6 mm thick (owner, third round: "we can make this face thicker"; 4 mm before, 6 is the agent's number), z = 1.5 .. 43.0 on its underside (11.5 mm past the pad's end; the first drawing went 25 mm past). A wedge between the plate and the cup's tipped wall carries the cup. |
| R4.5a | Owner, third round, on the side view: the plate's front lower corner and the corner where the wedge rises from the plate are rounded. 3 mm each (agent's number). The second one ends 1 mm clear of a driver over the nearest screw heads. |
| R4.5b | Owner, fourth round, on the side view: the mount's front face is parallel to the camera's back. It lies in the plane of the cup's rim and leans forward by the 15 deg tilt, as the wedge's rear face does. |
| R4.6 | 4 x M3 through the plate into the pad's two rear rows of inserts, both rows open behind the cup with a straight driver path. The pad's forward row lies under the plate, unused. |
| R4.7 | The camera goes in from the front; 2 x M3 from behind through the floor into the camera's rear threads, with a straight driver path behind the floor. |
| R4.8 | The camera is drawn as a 42 x 42 x 23 mm stand-in block and is in the clash checks. |

## R5. Checks and records

| # | Requirement |
|---|---|
| R5.1 | `arm.py` clash list over all 8 poses re-run with the ring, mount and camera stand-in; `checks/skeleton_check.txt` regenerated. No overlaps. |
| R5.2 | New `checks/j6_sweep_check.py`: everything that turns with J6 against everything that does not, J6 through a full turn in 15 deg steps, in `home`, `wrist_up`, `wrist_down`, `work` and `rest`. |
| R5.3 | `checks/joint_check.py` extended: number of insert bores, the walls of R2.3, and R3.2. |
| R5.4 | New `checks/d405_check.py`: the cup against the mesh (R4.2), overlaps of the mount with its neighbours, a pin down every screw axis, the driver paths. |
| R5.5 | Renders: joint close-ups, exploded view and inspection sheets of the ring and the mount; every whole-arm render in `renders/` re-rendered in the same commit (project rule). |
| R5.6 | `DESIGN_NOTES.md`: dated entry, including D4 as an exception. `README.md` and the `parts/gripper.py` docstring updated. |
| R5.7 | Prototype files for variants B, C, D are removed; nothing of them is committed. |

## Out of scope

- Strength sizing of the tongues and the mount (nothing on this arm is load-checked yet).
- Print orientation and print tests; STL export.
- A model of the D405 itself (`lib/`): the camera's thread positions, thread depth and plug were not measured.
- Cable routing.

## Open

- The cup has no opening for the camera's cable, as in the owner's mesh. Where the D405's plug sits was not confirmed; if it is on the camera's back, the cup's floor covers it.
- Whether the D405's two rear threads are 20 mm apart, as the mesh's holes are, was not checked against the camera or its drawing.

## Risks

- The tongues are cantilevers 20 mm past the ring, 5.7 mm thick at their centre line; the mount reaches a further 26.0 mm forward of the pad at its top. Untested.
- 1.6 mm of plastic at the thinnest between the forward inserts and the space round the motor barrel: molten plastic pushed ahead of an insert could bulge towards the barrel (0.3 mm of air).
- The camera axis passes 33.5 mm above the fingertips and meets the tool axis 125 mm beyond them; the fingertips are below the centre of the picture.
- The cup's top still reaches 26.0 mm past the pad's end (it leans forward with the tilt), and the mount now stands 88.6 mm off the tool axis (77 in the first drawing).
- Four screws, all behind the cup: a pull on the camera pries on the rear of the plate.
- The sweep covers five poses, not every pose the arm can reach.
