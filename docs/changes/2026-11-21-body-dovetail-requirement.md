# Body outline + sliding dovetail: requirement

> Superseded in part the same day: after seeing the first renders the owner changed R1.1-R1.3 (25 mm curves with a
> straight waist), R2.1-R2.8 (tail flush with the body, channels beside it, no recess, body 57.6 mm wide at the ends,
> screws at x = +/-14) and added the motor screws, body insert holes and a smaller round end on the elbow drive plate.
> What stands is the "Body outline and sliding dovetails" entry in `DESIGN_NOTES.md`.

Branch `body-dovetail`, worktree `.worktree/body-dovetail`, base `main` a7f6417.
Owner decisions 2026-11-21. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).

## Scope

Two changes to the link bodies in `links.py` (`_body`, `_side_plate`, `_elbow_plate`, `_j4_joint`).
Kinematics, motor positions, plate outlines, lobe sizes and screw positions do not change.

## R1. Body outline

| # | Requirement |
|---|---|
| R1.1 | S-curves between end width and waist run full length; no straight waist remains. |
| R1.2 | Upper arm (body z 30..190, seats 45 mm each end): two 35 mm S-curves meeting at mid-body (z = 110). |
| R1.3 | Forearm (body z 0..124.4, elbow seat 0..45, J4 seat 88.4..124.4 at waist width): one 43.4 mm S-curve, z 45..88.4. |
| R1.4 | S-curve stays half a cosine wave, tangent to the wide part and to the waist (existing `_blend`). |
| R1.5 | The 6 mm 45 deg bevels on the body's 4 long edges become R6 fillets, full body length including the S-curves. |
| R1.6 | Flat side face stays 34 mm wide (`HW` = 17). Lid outline, plate widths, screw positions unchanged. |
| R1.7 | Lid and the mid-body lid screws follow the curved outline (local width at their own z). The cavity keeps the waist's width between the seats, as before, so the floor ribs do not change. |
| R1.8 | Cavity keeps its chamfered inside corners. Wall at the corners is never thinner than today. |
| R1.9 | Body end faces stay flat. Plates and the J4 joint get no fillets (owner 2026-11-21: bevels along the body only; same rule applied to the fillets). |

## R2. Sliding dovetail

Applies to all 7 body joints: upper arm motor plate and pivot plate at J2 and J3 (4), forearm elbow
drive and bearing plates (2), forearm J4 joint (1 part, 2 legs).

| # | Requirement |
|---|---|
| R2.1 | Body carries the male rail (tail). Plate carries the undercut groove (pin side). |
| R2.2 | Rail runs along the link's Z, centred on the flat side face (x = 0), on both +/-Y seats. |
| R2.3 | Rail profile: 3 mm tall, 8 mm wide at the root (seat face), 14 mm at its outer face, 45 deg flanks. |
| R2.4 | Rail length: from the body's end face to the inner end of the seat (45 / 45 / 36 mm). |
| R2.5 | Groove: open at the tongue tip, closed at the body-end side (upper arm plates: closed 0.15 mm past the body's end; J4 joint: closed by its disc). Elbow plates: the pad starts at the body's end, so their groove runs right through and the 4 screws set their position along Z. |
| R2.6 | Fit: 0.15 mm clearance on every groove face (same as `P.GRIP_FIT`). Untested in print. |
| R2.7 | The rail replaces the 16 x 3 mm key and its pocket in the body. The seat recess (1.2 mm on the upper arm) stays. |
| R2.8 | 4 screws per plate stay at x = +/-11 (`SCREW_X`), same z. At least 1.9 mm of plate between groove and screw hole (1.94 with the 0.15 mm fit; 2.15 quoted before the fit was counted). |
| R2.9 | Plate slides on along Z from the body's end with zero overlap along the whole path and when seated. |
| R2.10 | Seated plate cannot move along +/-Y or +/-X (overlap appears when displaced more than the clearance). |

Assembly consequence: each upper arm end goes on as one unit (RS10P + motor plate + pivot plate);
the J4 joint slides on from the wrist end; elbow plates slide on from the elbow end.

## R3. Checks and records

| # | Requirement |
|---|---|
| R3.0 | New `body_check.py` -> `body_check.txt`: body width at stations along both S-curves; a point between the old bevel and the R6 arc is inside the body. |
| R3.1 | New `dovetail_check.py` -> `dovetail_check.txt`: for each of the 7 joints, overlap volume at 5 mm steps along the slide path, seated, and displaced 1 mm in +/-Y and +/-X; plus rail/groove sizes and the groove-to-screw wall. |
| R3.2 | `arm.py` clash list over all 8 poses re-run; `skeleton_check.txt` regenerated. No new overlaps. |
| R3.3 | `rest_contact.py` re-run; `rest_contact.txt` regenerated. |
| R3.4 | New renders (existing renders kept, per DESIGN_NOTES): upper arm body, forearm body, seat close-up with rail, plate underside with groove, exploded slide-on, whole arm home pose. |
| R3.5 | `DESIGN_NOTES.md`: dated entry; "Link bodies" and S-curve entries marked superseded. |

## Out of scope

- Strength sizing of the rail (nothing on this arm is load-checked yet; see DESIGN_NOTES "Open").
- J2/J3 pivot sleeve sizes, rest-contact gap, plug clearance (open items on other branches).
- The staged render moves to `renders/archive/` and `clean_*.py` in the main checkout.
- STL export of the bodies and plates.

## Risks

- 3 mm of plate left over the rail on the 6 mm upper arm plates.
- Motor plate and pivot plate have to slide on together with the motor between them (the motor's rear cap sits 2.5 mm into the pivot plate).
- 0.15 mm fit and the 45 deg flanks are print-and-try.
