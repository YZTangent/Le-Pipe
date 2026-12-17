# Hard stops at J1, J3 and J4: requirement and plan

Branch `joint-stops-j1-j3-j4`, base `main` a15ddbc. Owner decisions 2026-12-15 .. 17. Decision log: `DESIGN_NOTES.md`.
Prototyped on `explore/joint-hard-stops` (`parts/hard_stops.py`, not committed); this change moves J1, J3 and J4 from
there into the real parts. J5 and J6 are left out (owner, 2026-12-17: "skip J5 and J6, and land the other ones first").

## Purpose

Owner, 2026-12-15: "hardware blocks so that each joint can't go beyond its range of motion and this guarantee is
achieved with hardware. We already have that for J2 ... J1 and J4 should be done with the spacer."

## Owner decisions

| # | Decision |
|---|---|
| D1 | J1 +/-210 and J4 +/-90, stopped by a dog on the thrust spacer. One spacer print for both joints, as since 2026-12-09, with the same dog. |
| D2 | The dog tapers inwards: its long side is on the spacer. |
| D3 | J1: a loose shuttle between the dog and a fixed block in the base sleeve gives the 420 deg. The block is on +Y of the sleeve. |
| D4 | J3 0 .. 180 (q3 = 180 .. 0): "no need to go beyond that". Was 0 .. 270. |
| D5 | J3 stopped as J2 is: pads that are part of the printed part, PETG on PETG. |
| D6 | J5 and J6: not in this change. |

## Figures (mine, shown on renders 2026-12-15 / 16; none sized for load)

| # | Figure | Why |
|---|---|---|
| A1 | Dog: r 17.0 .. 20.0, 8.8 mm across at the spacer (+/-15 deg), 7.2 mm at its tip, z 1.6 .. 3.6 above the rotor face, middle at 90 deg on the spacer. | Upper half of the 5 mm plate, 0.4 mm under the lower washer. 90 deg puts J1's block on +Y. |
| A2 | Ring / pocket through the plate: r 18.5 .. 20.5. | 1.6 mm of plate left to the stator screws' counterbores. |
| A3 | J4 pocket in the elbow housing: what the dog sweeps over +/-90, its two ends cut to the dog's flanks. About +Y of the housing. | The ends land flat on the dog. |
| A4 | J1: ring all round the base sleeve's bore; fixed block 70 deg about +Y, z -1.0 .. 1.2 (lower half of the plate); shuttle 100 deg, full height, r 18.8 .. 20.2 with a lip in to r 17.3. Block and shuttle ends cut to the dog's flanks. | 720 - 30 - 70 - 2 x 100 = 420. The dog passes 0.4 mm over the block. |
| A5 | J3: four pads on the elbow housing's block face, one beside each cheek at each end, \|y\| 28.5 .. 37.5, reaching 11 mm off the face, cut to what the upper arm's two J3 plates sweep; nothing within 34.0 mm of the J3 axis, 2 mm off the plates' outside faces. | As J2's pads. Inside the cheeks' outline. |
| A6 | New printed part `j1_shuttle`, placed with the base (it does not turn with q1 in the drawn poses: drawn opposite the block). | It is loose; any place in the ring is as true as another. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `rs00_thrust_spacer()` with the dog, `base_sleeve()`, `_elbow_housing()`, `j1_shuttle()`: one valid solid each. |
| R2 | J4: at q4 = -90 and +90 the spacer touches the housing, 0.000 mm / 0 overlap; at +/-89 clear; at +/-91 overlap. No overlap with `rs00_j4` or the thrust bearing over the range. |
| R3 | J1: at q1 = -210 and +210 dog on shuttle and shuttle on block, 0.000 mm / 0 overlap; at +/-209 the shuttle is clear of the block; at +/-211 overlap. No overlap of spacer or shuttle with the sleeve, `rs00_j1` or the lower washer over the range. |
| R4 | J3: at q3 = 180 and 0 both J3 plates touch the housing, 0.000 mm / 0 overlap; one degree inside clear; one degree outside overlap. The pads overlap no upper-arm part and not the J3 motor over q3 = 180 .. 0. |
| R5 | New check `checks/joint_stop_check.py` writes `joint_stop_check.txt` with R1 .. R4. |
| R6 | `arm.py`: 0 clashes over `params.POSES`. Every existing `checks/*.py` exits as on main; each changed record explained. |
| R7 | Reported, not fixed: hand-sum holding torque of each stop against the motor's peak (J1 about 3 N.m and J4 about 6 N.m of 14); the lower washer's seat lost from r 18.5 to 20.5 (needle track starts at 19.5) over 210 deg at J4 and all round at J1; the tapered flank pushes the mating face outward at about 0.55 of the stopping force; print orientation and overhangs of the dog and of the housing's lower pads; `rest_contact.txt` after the fold stop exists. |
| R8 | `exports/stl/` for the spacer, base sleeve, elbow housing and `j1_shuttle.stl`; `exports/step/arm_home.step`; `export_arm.txt`; renders that show the changed parts, and one per stop; `README.md` where it gives joint ranges; `DESIGN_NOTES.md` entry. |

## Out of scope

- J5 and J6 stops.
- `sim/`: meshes, MJCF, URDF and videos are stale after this change. `sim/conventions.RANGE_DEG` still says J3 0 .. 270
  and is not edited here, so the model stays consistent with itself; `docs/adr/0001` quotes that range and is left as is.
- Strength of any stop.
- No ADR: a `DESIGN_NOTES.md` entry, as the project does.

## Files

| File | Change |
|---|---|
| `parts/links.py` | Dog on `rs00_thrust_spacer()`; J4 pocket and J3 pads in `_elbow_housing()`; their constants. |
| `parts/shoulder.py` | Ring and block in `base_sleeve()`; `j1_shuttle()`; `base_parts()` gains the shuttle. |
| `checks/joint_stop_check.py`, `.txt` | New. |
| `views/joint_stop_*.py` | New: J1, J3, J4. |
| `export/export_arm.py` | `j1_shuttle`. |
| `checks/*.txt`, `exports/*`, `renders/`, `README.md`, `DESIGN_NOTES.md` | Regenerated / updated. |

## Tasks

### Task 1: spacer and J4
- [ ] Record before: spacer and housing valid, solids, volume.
- [ ] Dog and pocket into `links.py` (A1 .. A3). `spacer_fit_check.py` still exits 0.
- [ ] `joint_stop_check.py`, J4 part: R2.

### Task 2: J1
- [ ] Record before: base sleeve valid, solids, volume.
- [ ] Ring, block, shuttle into `shoulder.py` (A4, A6); shuttle in `base_parts()` and `export_arm.py`.
- [ ] `joint_stop_check.py`, J1 part: R3.

### Task 3: J3
- [ ] Pads into `_elbow_housing()` (A5).
- [ ] `joint_stop_check.py`, J3 part: R4.

### Task 4: whole arm
- [ ] `arm.py`; every `checks/*.py`; compare each `.txt` with main's and explain each difference. If a pose in `params.POSES` clashes because of a stop, stop and report; do not move the pose or trim the stop without the owner.
- [ ] `export/export_arm.py`.

### Task 5: records and merge
- [ ] Renders, looked at; `README.md`; `DESIGN_NOTES.md` entry with results and R7's list.
- [ ] Commit; merge into `main` only if R1 .. R6 hold. Otherwise leave the branch and report.
