# J2 / J3 pivot sleeve with collar: requirement

Branch `sleeve-collar`, base `main` 4da116b. Owner decisions 2026-12-08.
Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/` on main). Not built yet.

## Purpose

Owner: the stand-off ring under the 608 at J2 and J3 becomes one part with the pivot sleeve. One loose part
less per joint (two in the arm).

## Owner decisions

| # | Decision |
|---|---|
| D1 | Ring and sleeve are one stepped part: an 8 mm pin with a 12 mm x 1.5 mm collar at one end. |
| D2 | Installation: the part goes into the 608 from inside (collar against the inner ring) before the arm drops in; the M3 clamp screw goes in from outside afterwards. |

## Assumptions (not owner decisions)

| # | Assumption | Why |
|---|---|---|
| A1 | Collar stays 12 mm OD, 1.5 mm long (`PIVOT_BOSS_R`, `P.RUN_CLEAR`); pin stays 7.9 mm OD, ending 6.7 mm past `PIVOT_IN` (`PIVOT_SLEEVE_R`, `PIVOT_SLEEVE_OUT`). Part is 8.2 mm long. | D1 gives the collar; the pin's fit and the screw's seat are unchanged. |
| A2 | The collar fills the whole 1.5 mm between the pivot plate and the fork wall / elbow cheek: the arm slides in with 0 mm to spare there. | Same as J5's boss. Owner was told on 2026-12-08 and chose 1.5 over a thinner collar. |
| A3 | J3 is assembled the same way as J2 (sleeve into the elbow housing's 608 from inside first). | Same parts both ends (owner, 2026-11-21). |
| A4 | Clamp screw stays M3x12 into the plate's M3x5 insert, head on the pin's outer end, no washer. `PIVOT_SLEEVE_GAP` (0.2, sleeve drawn off the ring) and the joint's `pull_in` go: there is no joint left for the screw to close. | Grip (head seat to insert mouth) does not change. |
| A5 | Part keeps the name `upper_arm_sleeve_j2` / `_j3`, STL `upper_arm_sleeve.stl`. `upper_arm_ring_j2` / `_j3` and `upper_arm_ring.stl` are removed. | Fewest renames in checks, views and exports. |
| A6 | Printed collar down. | Flat face on the bed, no overhang. |

## Scope

In:

- `parts/links.py`: `pivot_sleeve()` gains the collar; `pivot_ring()`, the two ring parts, `PIVOT_SLEEVE_GAP` and
  `pull_in` at `ua_pivot_*` removed; comments at L110-L131 and L521-L524 brought up to date.
- `parts/shoulder.py`: assembly order steps 5 to 7 in the docstring (D2).
- Names of the ring parts removed from `export/export_arm.py`, `views/shoulder_exploded.py`,
  `checks/j2_range_check.py`, `checks/rest_contact.py`. In the exploded view the sleeve sits between the arm and
  the fork's +Y wall.
- All checks and `arm.py` re-run, their `.txt` records regenerated; STLs and `exports/step/arm_home.step`
  re-exported; `exports/stl/upper_arm_ring.stl` deleted; BOM / README part counts if they list the ring.
- `DESIGN_NOTES.md` entry.

Out:

- J5 (boss is already part of `wrist_j5_bracket`; its sleeve is unchanged).
- Pivot plates, fork, elbow housing, 608 pockets: no geometry change.

## Done when

- `upper_arm_sleeve_j2` / `_j3`: valid, one solid, 12.0 x 8.2 x 12.0.
- No part named `upper_arm_ring_*` in `arm.py`'s part list or in `exports/`.
- `arm.py`: 0 clashes in all poses; all checks exit 0, `fastener_check` 0 failures with `ua_pivot_*` still M3x12.
