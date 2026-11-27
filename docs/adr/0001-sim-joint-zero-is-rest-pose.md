---
status: accepted (assumed from the owner's one-line request, 2026-11-27; not reviewed)
---

# Simulation joint zero is the folded rest pose, not the CAD zero

The owner gave joint ranges "where 0 is the rest position" (J2 0..180, J3 0..270). `params.frames`
measures q2 from vertical and q3 from the straight arm, so the URDF / MJCF use their own joint
values s: q2 = s2 - 90, q3 = 180 - s3, the others equal. All-zero s is `params.POSES["rest"]`.
J3's sense is reversed, because from the fold the forearm can only open and the range given is positive.

Consequence: anything that moves joint values between the CAD scripts and the simulation (or,
later, the real motors' zero) must go through this mapping; `sim/build_model.py` holds it in
`cad_angles()` / `sim_angles()`. `params.py` and the CAD checks are unchanged.

Considered: keeping the CAD zero in the model and shifting the ranges (J2 -90..90, J3 -90..180).
Rejected: the owner's numbers would then not appear in the files, and the motors would be zeroed
in a pose the arm cannot be left in unpowered.
