# Locating features on the J1 to J4 rotor spacers: plan

Requirement: `docs/changes/2026-12-08-spacer-locating-requirement.md`. Branch `spacer-locating`, base `main` 4da116b.

**Goal:** the J1, J4 spacers get the J5 spacer's three lugs; the J2, J3 spacers get a centre boss and three nubs.

**Approach:** each feature set is drawn once in `parts/links.py`, in the motor's own axes with the origin at the centre
of the rotor's face, and placed on each spacer by one `Location`. A fit check holds every spacer against its own
motor as the library draws it. In the whole-arm clash check the motors lose the ring those features sweep.

**Tools:** build123d 0.12 through `fluentcad-py` (Python 3.13 in `~/.fluentcad/venv`). Every script runs from the
project's top folder with `PYTHONPATH=.`.

---

## Files

| File | Change |
|---|---|
| `checks/spacer_fit_check.py` | Was `j5_fit_check.py`. All five spacers; exits 1 on any failure. Keeps the J5 sleeve lines. |
| `parts/links.py` | `LUG_*`, `BOSS_*`, `NUB_*`; `rs00_rotor_lugs(part, face_at)`, `rs10p_rotor_boss(part, face_at)`; used by `_j3_spacer` and `forearm_roll_parts`. |
| `parts/shoulder.py` | `j1_spacer`, `j2_spacer` use the two helpers. |
| `parts/wrist.py` | `j5_spacer` uses `rs00_rotor_lugs`; its own lug code and constants go. |
| `lib/robstride_rs10p.py` | Cut the three rotor dowel holes the constants already describe (the solid had none). |
| `arm.py` | `_rs10p_dowel_ring()`; every motor kind is drawn through `_TURNING_STOCK`. |
| `export/export_arm.py` | The four spacers are written rotor side up. |
| `checks/j4_elbow_check.py` | Its J3 sweep takes the motor from `arm._rs10p_dowel_ring()`. |
| `views/spacers_view.py` | New: the five spacers in a row, rotor side up. |
| `DESIGN_NOTES.md`, `checks/*.txt`, `exports/` | Records. |

## Tasks

- [x] 1. Write `checks/spacer_fit_check.py` first (R1 to R5 as `expect` lines). Not run against the plain discs: its
      first run was after tasks 2 to 4.
- [x] 2. Move the lug code to `links.rs00_rotor_lugs`; `j5_spacer` uses it. Check: J5 volume 6978.61 mm3 as on `main`.
- [x] 3. Lugs on `j1_spacer` and `forearm_roll_spacer`.
- [x] 4. `links.rs10p_rotor_boss`; boss and nubs on `j2_spacer` and `forearm_j3_spacer`.
- [x] 5. First run: J1, J4, J5 ok; J2, J3 fail (nubs wholly inside the rotor: the RS10P solid has no dowel holes). Read the vendor's `RS10P-20261030.stp` (three 3.0 mm bores
      on R 13.65, midway between the M4 holes, 3.3 mm deep); cut them in `lib/robstride_rs10p.py`. Check: all ok.
- [x] 6. `arm.py`: rings cut from the J1, J4, J2, J3 motors as from J5's.
- [x] 7. `export/export_arm.py`: spacers rotor side up.
- [x] 8. Run `arm.py` and every `checks/*.py`; compare each `.txt` with `main`'s. Found: `checks/j4_elbow_check.py`
      sweeps J3 with its own uncut RS10P (nubs read as a 38.8 mm3 overlap); it now takes `arm._rs10p_dowel_ring()`.
- [x] 9. Run `export/export_arm.py` and `export/export_wrist.py`; `views/spacers_view.py` (new) for a look at the five.
- [x] 10. `DESIGN_NOTES.md` entry; commit.

## Added 2026-12-09 (requirement D5 to D7)

- [x] 11. `links.rs10p_spacer(x)`: J2 and J3 place it; 6.0 mm; `j2_rotor` loses its pull-in.
- [x] 12. `links.rs00_thrust_spacer()`: J1 and J4 place it; 7.9 mm; `j1_rotor` and `roll_end_rotor` declare 0.1 pull-in.
- [x] 13. `wrist.j5_spacer` 8.0 mm; `j5_rotor` loses its pull-in; `SPACER_SHORT` goes.
- [x] 14. `checks/spacer_fit_check.py`: each pair is one solid. `export/export_arm.py`: one STL per pair.
- [x] 15. Run `spacer_fit_check`, `fastener_check`, `j4_elbow_check`; exports; render. `arm.py` and the other twelve checks
      were not run on this change (owner).
