# One fastener table, declared screws, a BOM checked in code: requirement

Branch `fasteners`, base `main` c70de15.
Owner decisions 2026-12-04. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).

## Purpose

Owner: "we need to unify the bore sizes, and this will help us coordinate our bom too"; "i want the screw lengths to
be checkable/verifiable that they fit/are what they are declared to be. basically make the bom verifiable in code,
together with the shared fastener table".

## Before (main c70de15, from a grep of `params.py` and `parts/*.py`; not every call site traced)

- No shared table. `links.SCREW_R` (1.7) is imported by `wrist.py`, `shoulder.py`, `gripper.py`; `gripper_mech.py`
  and `d405_mount.py` define the same value again.
- M3 cap-head counterbore radius: 2.9 (`links.PLATE_HEAD_R`, `wrist.SLEEVE_HEAD_R`), 2.95
  (`gripper_mech.CARRIER_HEAD_R`), 3.0 (`links.CAP_HEAD_R`, `gripper.M3_HEAD_R`, `shoulder.M3_HEAD_R`, bare literals
  in `wrist.py` and `links.py`), 3.1 (`gripper_mech.M3_HEAD_R`). Sink 3.2 under five names; 3.0 and 3.5 in places.
- M4 clearance radius 2.2 (`links.py`, `shoulder.py`) and 2.25 (`gripper.py`, `gripper_mech.py`); head radius 3.8
  and 3.6 in the same split.
- M3 heat-set insert bore radius: 2.025 (`gripper.INSERT_R`, accessory pads), 2.3 (`links.PIVOT_INSERT_R` and a bare
  literal in `wrist.py`), 2.0 (bare literal in `links._body`, lid screws).
- M3 nut pocket: hex 5.7 across flats (`links.py`), a 5.7 slot (`gripper.py`), a round 3.3 radius
  (`gripper_mech.py`, marked "prototype: not yet a hex").
- Screw lengths exist only in comments and in `DESIGN_NOTES.md` (M3x6, x8, x10, x16, x18; M4x8, x10). Nothing checks
  them. There is no BOM.

## Owner decisions

| # | Decision |
|---|---|
| D1 | One change: the table, a declared screw at every site, a check of those declarations against the geometry, and the BOM. |
| D2 | M3 heat-set inserts are 4.0 mm outside diameter; the bore is 3.8 mm. |
| D3 | Insert lengths to use: 3, 5 or 8 mm. The owner has M3x5 and "a ton of" M3x8. |
| D4 | Screw lengths to use: 6, 8, 10, 12 or 18 mm. |
| D5 | Hole sizes, one each, no tight or loose variants: M3 clearance 3.1 mm, M4 clearance 4.1 mm, M3 cap-head counterbore 5.8 mm, M4 cap-head counterbore 7.2 mm. (Proposed to the owner: 3.4, 4.5, 6.0 with 5.8 where tight, 7.6.) |
| D6 | Work on a worktree of its own from main; `explore/plate-inserts` is rebased onto it afterwards. |

## Assumptions (not owner figures; shown to the owner 2026-12-04, neither confirmed nor rejected except where D2 to D4 replace them)

| # | Assumption | Why |
|---|---|---|
| A1 | Approach: a new `fasteners.py`; each screw site calls a helper that cuts the holes and records the screw. Check and BOM read the records. | The BOM then cannot drift from the geometry. Alternatives shown: a separate list of screws in the check (positions kept twice), or one joint list that parts are generated from (a rewrite). |
| A2 | M2 clearance stays 2.4 mm (the rail screws in `gripper_mech.py`). | D5 names M3 and M4 only. |
| A3 | Head counterbores are sunk 3.2 mm (M3) and 4.2 mm (M4), as most are today. | D5 gives diameters only. Sites sunk 3.0 or 3.5 today are looked at one by one: the depth sets how far the screw reaches. |
| A6 | Insert bore depth = insert length + 0.5 mm; lead-in 0.5 mm x 45 deg. | The pads' bore today is 6.2 for a 5.7 mm insert. |
| A7 | At each insert site: the longest of 8 / 5 / 3 mm whose bore fits the plastic that is there; a bore is deepened or a part changed only with the owner's say. | D3 says prioritise, not which goes where. |
| A8 | M3 nut pocket: hex, 5.7 across flats, everywhere. The gripper mechanism's round pocket becomes a hex if there is room; otherwise it stays, named. | Its own comment calls it a stand-in. |
| A9 | D4's lengths apply to M3 and M4 alike. Any other length fails the check. | D4 names no size. `DESIGN_NOTES.md` mentions M3x16; whether a site still uses it is not known. |
| A10 | Thread engagement needed: 3 mm for M3, 4 mm for M4, or the whole thread where it is shallower than that (EL05 rear cap 1.7 mm, EL05 rotor 2.8 mm; 3 mm inserts). | Not the owner's figures, not calculated. |
| A11 | Motor thread depths are read from `lib/*_spec.json` (`mounting_holes[].depth_mm`). | Already measured there from the makers' STEP files. |

## Known consequence of D5 (told to the owner)

Every M3 hole today is 3.4 mm and every M4 hole 4.4 or 4.5 mm; they become 3.1 and 4.1, 0.05 mm clear of the screw
each side. M3 heads go from 6.0 (most sites) to 5.8, M4 heads from 7.6 (links, shoulder) to 7.2. So every part with a
screw hole changes. The ISO fine series is 3.2 and 4.3 (from memory, not looked up). The figures are one line each in
`fasteners.py`.

## Requirements

| # | Requirement |
|---|---|
| R1 | `fasteners.py` holds, per screw size: clearance, head counterbore and sink, nut pocket; per insert: bore, depth rule, lead-in; the allowed screw and insert lengths. |
| R2 | No part file defines a screw, head, insert or nut dimension of its own, and none uses a bare number for one. If a site cannot take the standard size, the exception is named in `fasteners.py` with its reason and shown to the owner. |
| R3 | Every screw in the arm is declared where its holes are cut: size, length, head type, what it threads into (insert of a given length, nut, or a named motor thread). |
| R4 | `checks/fastener_check.py` places a model of each declared screw (head and shank of the declared length) in the assembled arm and fails unless: the head sits in its counterbore and overlaps nothing; the shank overlaps nothing but its thread; engagement meets A10; the tip stops short of a blind hole's bottom, or passes right through its nut; the length is one of D4's; an insert's length is one of D3's and its bore fits (A6). Writes `checks/fastener_check.txt`. |
| R5 | The BOM is written from the same records: screws by size and length, inserts by length, nuts, each with a count and where it goes. |
| R6 | Every existing check is rerun after the sizes change; any part whose outside changes is rendered for the owner. |
| R7 | A list of every insert site with the insert length chosen (A7) goes to the owner before anything is merged. |

## Checks and records

- All of `checks/*.py` and `arm.py` rerun; `checks/fastener_check.py` new.
- `DESIGN_NOTES.md` entry.

## Out of scope

- Branch `explore/plate-inserts` (unmerged prototype): rebased onto this afterwards (D6); its bores then become 3.8 mm.
- `parts/gripper_rack.py`: an untracked file in the main working tree on 2026-12-04, not part of `main` (owner: another worktree's work; ignore).
- Washers, dowels, bearings, motors: not in this BOM.
- Strength of any joint; torque figures.
- `renders/`, `README.md`, `exports/` on main.
