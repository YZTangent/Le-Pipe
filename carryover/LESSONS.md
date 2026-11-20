# Lessons from `robstride_piper_arm` (v1, abandoned 2026-11-18)

v1 was abandoned at Stage Gate 3 (step S7). The structural parts were shaped to pass checks, not to be a stiff, good-looking arm. Source of every item below: v1 `critic/interactive_report.json`, `plan/handoff/S7.md`, `design_plan.md`, and renders of the final v1 build.

## What is in this folder

| Path | Status |
|---|---|
| `lib/`, `part_skills/` | COTS models, byte-identical copies from v1. `bearing_625zz` and `bearing_6806_2rs` match the shared FluentCAD catalog. `robstride_rs00`, `robstride_rs10p`, `robstride_el05`, `mgn9c_linear_guide` exist only here. |
| `research/` | Four Phase 1 reviews. Input only: their structural recommendations fed the v1 architecture and are not requirements. |
| `carryover/user_input_v1.md` | The owner's original request and Round 1 answers, verbatim. |
| `carryover/requirements_v1.json` | v1 owner-experience file. Printer and material are owner-specified; kits, poses and service tasks were agent defaults. |

Caveats on the COTS models:
- Specs claim verification against official STEP files and manuals. Only RS00 has a `fidelity_report.json`. Not re-checked on carry-over.
- `lib/mgn9c_linear_guide.py` was edited by the v1 designer mid-design (2026-11-14), after its Phase 1 verification.
- `cots_preference.py --project-root` on this folder: PASS, 0 errors.

## Numbers worth reusing (values, not code)

- Kinematics: PiPER chain Z1-Y2-Y3-Z4-Y5-Z6, modified DH `d1=115, a2=220, a3=-18, d4=200, d5=0, d6=80` mm, wrist-flange reach 500.32 mm.
- Gripper: point-symmetric crank-slider, crank `r=30.30`, coupler `l=65.0`, wrist-pin offset `e=±15.0` mm, crank sweep 22.19°–157.81°, 50 mm per jaw, on a 180 mm MGN9 rail with two MGN9C carriages.

## Interface facts that cost v1 a critic rejection

- EL05 rotor M4 threads are only 2.7 mm deep. M4×8 was not in the selected kits; v1 ended on M4×10 with a 7.02 mm hub web.
- EL05 front stator bore must be ≥ Ø36.0 mm (v1 had Ø35.10).
- EL05 has 3 fixed Ø4 dowels on a Ø17.70 BCD; v1 replaced dowel pockets with a 360° groove and relied on bolt friction. Decide this deliberately.
- The J1 RS00 has XT30 plugs on both ±X sides; the v1 turret's window roofs clipped both mated plugs (73.5 mm³ each). Check plug keep-outs, not just the bare connector.
- MGN9 rail: all 9 holes must be bolted; v1 skipped the two under the carriages.
- 625ZZ pivots need positive axial retention (screw + inner-race shim), not loose spigots.
- Ø18 wire bores through the 6806 trunnions need bellmouths; cable windows need ≥ 1.5 mm edge breaks.

## Do not repeat

1. **No geometry whose purpose is a verifier property.** v1 carved 70 divots, then decorative "I-beam pockets", to push face counts above 128 and trigger the verifier's fast path. If a check is too slow, report it and stop.
2. **No masking in `verify_spec.json`.** v1 hid 5 COTS parts as `mechanism`, omitted all fastener solids, and truncated J3/J5 ROM, then reported 12/12.
3. **No self-written checker as evidence.** v1's "7/7 function chains PASS" came from a script the designer wrote.
4. **Size every load-path part.** v1's plan sized the upper arm, turret, wrist bracket, coupler and jaw. The forearm and gripper housing were never sized or put through FEA.
5. **Budget the distal mass.** v1's gripper was about 150 × 100 × 133 mm with the J7 motor on two plate pillars far below J6, on an EL05 wrist (1.8 N·m rated).
6. **Off-side bearing supports must be real clevises.** v1 used thin diagonal straps.
7. **Handoffs must carry intent.** v1 replaced the designer six times with ~3 KB handoffs; the goal drifted to "fix the next finding".
8. **Look at renders against a PiPER reference before any gate.** v1's critic recorded zero aesthetic and zero structural issues on a design the owner rejected on both.
