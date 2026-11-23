# Open stop for the gripper crank on `grip_carrier`: requirement

Branch `explore/finger-face-chamfer` (same worktree as the finger change), base `main` 456e8b5.
Owner decisions 2026-11-22. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Built; results are in the `DESIGN_NOTES.md` entry "2026-11-22, open stop for the gripper crank".

## Purpose

Owner: "design the rail mount to physically ensure the center disk cannot spin more than the open width of the jaw."

## Before

- At 105 mm the jaw blocks land on the TPU end covers: the only stop at the open end, soft, acting through the rods and carriages.
- The carrier would stop the crank about 8.5 deg later (crank about 22 deg from the rail; 30.6 at full open), when the round eye at each crank pin meets the side of a rail arm: about 1.8 mm more travel per jaw. Hand sum from the constants.

## Owner decisions

| # | Decision |
|---|---|
| D1 | Open end only, at 105 mm. The closed end stays limited by the fingers meeting. |
| D2 | A gusset on each rail arm that the crank lands on (approach 1 of three; the others were a wider riser for the round eye to hit, and a tab on the crank disc in a notch in the ring's bore). |

## Requirements

| # | Requirement |
|---|---|
| R1 | `grip_carrier` gets one gusset on the -Y side of the +X arm and one on the +Y side of the -X arm (the second is the first turned 180 deg about the motor axis). No other part changes. |
| R2 | The gusset's face is the crank's own outline at the full-open crank angle (`PHI_OPEN`, 30.6 deg): the bar's flat flank from the riser's inner face (x = 24) outwards, then round the eye at the crank pin. The crank touches it at 105 mm with no gap. |
| R3 | The gusset stands from the motor face to the crank's top (z = 0 .. 10.6), 1 mm under the rods. |
| R4 | Its outer edge is at y = 11.5: 1.3 mm short of the M3 nut under the jaw's rod pin (not modelled; 6.4 mm across corners, passing at y = 16, z about 9 .. 11.6). Past the end of the face it runs flat for 1.5 mm, then slopes back to the arm over 3.5 mm. |
| R5 | The carrier's eight motor screws and the rail screws stay open from above. |

## Changed from the design shown to the owner

The design the owner approved had a flat face only, about 8 mm long at 20 .. 28 mm radius. One of the carrier's eight countersunk motor screws (at x = 20.1, y = -5.2; head 6.2 mm) lies under the inner part of that face, so a gusset there would cover it. The gusset therefore starts at the riser's inner face, which leaves 3.3 mm of flat flank; to get the length back the face goes on round the eye. Face length by hand sum: 3.3 mm flat + 3.5 mm of arc = 6.8 mm, 5 mm high, about 34 mm2 per side, at 25 .. 33 mm radius.

## Checks and records

| # | Requirement |
|---|---|
| C1 | `views/gripper_mech_view.py` `check()` prints, for the crank against the carrier: gap and overlap at full open, 1 mm short of full open, and 1 deg past full open. Expected: 0 gap and no overlap; an open gap; an overlap. |
| C2 | The five-opening overlap list shows nothing new. `arm.py` clash list re-run. |
| C3 | New `views/gripper_stop_view.py` (carrier and crank alone, full open); renders from above and at an angle looked at. Whole-arm renders redone. |
| C4 | `DESIGN_NOTES.md` entry. |

## Out of scope

- A stop at the closed end.
- Strength sizing. Hand sum only: at the EL05's 5.5 N.m peak (figure from `research/crank_slider_100mm_gripper_review.md`), about 95 N per side at 29 mm mean radius, about 3 MPa on the face.
- Changing the TPU end covers. They and the gussets both act at 105 mm nominal; which touches first in printed parts is not known.

## Risks

- A hard stop: driving the motor into it at speed loads the crank bar, the gussets and the rotor screws. Nothing here limits the speed or torque at contact.
- The nut the gusset is kept clear of is not modelled; its position is from the docstring's assembly order, not from a part.
