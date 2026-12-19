# Design notes: `robstride_piper_arm_v2`

Decisions made with the owner, in order. Numbers live in `params.py`.

## Folders
Since 2026-11-21 (owner, branch reorg-dirs) the scripts are sorted by kind: `parts/` (links, shoulder, wrist,
gripper, gripper_mech, and since 2026-12-06 gripper_rack, the gripper the arm builds), `checks/` (the `*_check.py` scripts, rest_contact.py and every `.txt` they and arm.py
write), `views/` (render scripts), `export/` (export_wrist.py). `arm.py` and `params.py` stay at the top. Entries
below written before that date name the files without their folder. Scripts are run from the top folder; the
checks write to `checks/<name>.txt` relative to it.

## Renders
`renders/` holds only renders of the current design (owner, 2026-11-21; replaces "keep every
render" and the `renders/archive/` folder, both from earlier the same day). When a change makes
a render out of date, delete it or re-render it in the same commit. For an older look, check out
the commit and render it again; renders committed before this rule are in git history up to
commit 60eb749.

## Settled
- Motors: RS00 at J1, J4, J5. RS10P at J2, J3. EL05 at J6 and the gripper.
- Joint order: PiPER (J4 roll, J5 pitch, J6 roll). J4 motor position: at the elbow, see "J4 at the elbow", 2026-11-21 / 22 (the 2026-11-20 entry below is superseded).
- Upper arm 220 mm. Forearm J3 to J5 also 220 mm, so J5 sits directly over J2 at rest.
- Elbow: in-plane offset of 66.5 mm, sized so the forearm folds flat onto the upper arm.
- Wrist: J5 motor centred across the forearm, J6 and gripper motors in line after it.
  The side-mounted J5 motor (Maker Arm style) was tried and rejected.
- Gripper: rack and pinion on a 160 mm MGN7 rail, 105 mm opening (2026-12-06, see "Rack-and-pinion gripper";
  replaces the copy of the Maker Arm's crank-and-rods gripper, which is kept in parts/gripper_mech.py and at tag
  gripper/slider-crank).
- Link bodies (edges, key and S-curve length superseded 2026-11-21, see "Body outline and sliding dovetails"): bevelled boxes, 46 mm thick (thinned from 58 so the J4 bearing clears the
  upper arm when folded, elbow offset stays 66.5 mm); ends 60 mm wide (upper arm) and
  55 mm (forearm), waisted to 46 / 41 mm in the middle.
  Bodies do not touch the actuators. Printed side plates carry the motors and bearings:
  they lie on the body's side faces, sit in a shallow recess with a key, and overlap the
  body by 40-45 mm. At the shoulder the plates are stepped outward to straddle the turret.
- Bodies are hollow trays with ribs inside, cable openings in both end walls, and a
  separate lid (screws into heat-set inserts) on the face that stays exposed when folded.
- Material: PETG (PLA dropped: it softens near motor temperatures).
- J1: a 6812 bearing (60 x 78 x 10) around the motor body, on a thin printed sleeve, carries
  the turret (owner decision). Not used at J4 any more.
- Lids: flat panel inside the bevels on the tucked-in face, 6 screws, cable slots at the
  ends of the lid and of the opposite face, plus the end-wall openings.
- No shoulder offset. J4 stays where it is along the forearm.

- 2026-11-20 (superseded 2026-11-22, see "J4 at the elbow"): J4 moved to the wrist end of the forearm. The forearm body is fixed to the
  elbow; the wrist bolts to J4's output with no second support and no bearing. Same
  kinematics (J4 still rolls about the forearm axis). Reason: the bearing cup at the elbow
  (84 mm) created too many stress raisers and fought the fold. The cup, sleeve and 6812
  work is dropped; the forearm code in links.py is stale until it is rebuilt.

- Rest contact: when folded, the J5 bracket lands on the upper arm's shoulder plate on
  purpose (zero gap, flat or padded landing on both parts). That contact is also the
  elbow's fold stop.
- Forearm (draft): two teardrop dog-leg plates from the J3 output and off-side bearing
  across the offset to the body; plain body with lid.
- J4 mount: nothing wraps the motor. A small U-shaped joint piece bolts to the motor's
  rear cap (4 x M3) and its two legs sit on the body's side faces. Not the body's end wall,
  because that face is weak in the body's print direction.

- Wrist (owner decision 2026-11-20, "go with the spacer"): J5 bracket is an L with one wall
  on J5's front face (motor bolts flat, nothing flexes) plus a pivot cap on J5's rear.
  J6 carrier is a U that slides on over them and bolts through a loose spacer disc to
  J5's output; far side on a 625ZZ with a shoulder screw into the cap. Assembly order is
  written at the top of wrist.py. Earlier one-piece U bracket was rejected: the motor could
  not go in without springing the legs.
- Wrist (owner decision 2026-11-20, supersedes the L + pivot cap entry above): both wrist
  parts are U-shaped. J5 bracket = base on J4's output + a wall on each end of the J5 motor
  (6 x M3 into the stator front, 4 x M3 into the rear cap). Owner: no entry channel
  for the proud rotor, output face fully flush with all 6 screws; the walls get sprung
  ~1 mm to seat the motor. Shape: one clean U, walls flush with the base ends (no foot or
  outside fillet), base as wide as the J4 motor; the underside is 57 x 57 with the four corners rounded by a
  45 deg cone (owner: aesthetics; a full 57 mm circle left thin wedges on the 5 mm floor or
  needed supports). Underside is flat (prints without
  supports); a separate 1 mm spacer disc (wrist_j4_spacer) sits between it and the J4
  rotor. The J6 carrier's bridge has a round 46 mm seat flush with the EL05 body. J6 carrier = U over the
  bracket: -Y leg bolts through a loose pass-through spacer disc to J5's output with 6 long
  M3 screws, heads sunk 3.2 mm in the leg's outside face (owner: no screws for the spacer); +Y leg runs on a 608 bearing (8 x 22 x 7) clamped to
  a 12 mm boss on the bracket's +Y wall by an M3 screw, 9-10 mm washer and a printed 8 mm
  sleeve (sleeve and spacer changed 2026-11-21, washer dropped: see "J5 spacer and pivot sleeve" below). Owner is not yet convinced; this is a print-and-try prototype.
  assembly_check.py lowers the motor and the carrier along Z and reports any overlap.
- J4 mount (owner decision 2026-11-20, replaces "nothing wraps the motor"): two C-shaped
  parts. Rear: forearm_j4_joint as before (4 x M3 into J4's rear cap, legs on the body's side
  faces), legs level with the barrel, outside corners square. Front: forearm_j4_front:
  a 5 mm ring on J4's stator face, radius 34.7 mm on the leg sides and cut flat to 60 mm
  across the open sides (owner: match the bracket), (6 x M3, heads sunk flush; 34.7 is
  the circle the wrist bracket's floor corners sweep) and two 40 mm wide legs on the +/-Y
  sides. Beside the motor the legs are a curved shell on that same cylinder, hugging the
  barrel; over the last 16 mm of the motor they loft to a flat 6 mm plate that lies on the
  rear joint's legs; the same 4 body screws per side go through both. (Wrist bracket: 60 mm wide throughout, walls and floor,
  straight sides, owner decision; 1 mm bevel round each wall's outer outline; all six floor screws are sunk 1 mm (the two under
  the J5 barrel's lowest line need it for 3 mm cap heads to clear).) The +/-X sides
  stay open (connectors). To fit the ring under the wrist bracket, wrist_j4_spacer is 5.5 mm
  (was 1) and the J4 motor sits 4.5 mm further back; J3-to-J5 stays 220. wrist_j5_bracket
  is unchanged.
- J6 to gripper motor (owner decision 2026-11-20): copy the reBot-DevArm gripper connector
  (github.com/Seeed-Projects/reBot-DevArm, hardware/reBot_B601_RS, "Gripper Connector A/B";
  pictures and STEP in research/rebot_devarm). grip_j6_disc: 33 mm disc on the J6 rotor, 11 mm
  tall (3 x M4 with heads sunk, owner: 3 is enough; three holes for the rotor's fixed 4 mm
  pins; 1 mm boss so it clears J6's fixed front face; three slots near its centre, each
  holding an M3 hex nut - owner: no heat-set inserts, and nuts deep in near the centre).
  grip_ring: a plain 46 mm donut the same height as the disc (owner: no covered face) on the
  gripper motor's rear cap, 4 x M3 up through its wall from underneath with heads sunk; it
  slips over the disc; 3 x M3 (M3x16) driven in from the side at mid height, through the ring
  and 9.8 mm of disc into the nuts. The gripper motor is clocked 8 deg so its rear screws sit
  45 deg / 15 deg away from the side screws. Both parts stay inside the motors' 46 mm. Gripper
  motor's rear cap is 11.5 mm past the J6 output face. Rejected on the way: two stacked plates with corner screws
  (joint parallel to the faces), and a square block with a two-wall saddle.
  Rail: MGN7, 160 mm. Jaws: 70 mm long, opening at
  least 105 mm. arm.py checks the J6 motor without its rotor pins (the motor models do not
  turn their rotors; roll_check.py shows the pins are the only overlap when J6 is rolled).
- Gripper joint (2026-11-20, owner): hex nuts 1.8 mm from the axis (three M3 nuts would touch
  at 1.6), side screws M3x18. The disc has four scallops in its rim so the ring's four
  rear-cap screw heads clear it by 0.65 mm (before: zero room). joint_check.py models those
  heads and counts the disc's M4 and pin holes.
- 2026-11-21 (owner; supersedes the two-C J4 mount and the 60 mm bracket above):
  - forearm_j4_front (ring and legs round J4) is removed; J4 is held by its rear cap only.
    wrist_j4_spacer is back to 1 mm; J4 output to J5 axis is 37.5 mm.
  - Wrist bracket: same shape, 57 mm wide instead of 60 (0.5 mm rim outside the stator
    screw recesses).
  - forearm_j4_joint: a 57 mm disc on J4's rear cap; two flat panels (34 wide, 6.7 thick) on
    the body's side faces; under the disc each panel starts as a slice of the disc's cylinder
    and blends to flat over 7 mm.
    The body's end at J4 is a plain flat face: the 45 deg cut on its two end corners and
    the matching fill inside the joint are removed (owner: bevels along the body only).
  - Both bodies (length superseded the same day, see "Body outline and sliding dovetails"): the straight 8 mm slopes between the wide ends and the waist are now 16 mm
    S-curves, tangent to the wide part and to the waist (owner; a square step and a one-sided
    7 mm fillet were tried and rejected the same day). Lids follow the same outline.
  - Cable slots in the lids and floors have 3 mm corner radii; the cable opening in each
    end wall has 5 mm corner radii.
  - Elbow plates: the round end at J3 is 42 mm (drive side, output is 35) and 50 mm (bearing
    side, 6806 is 42) instead of 65 mm.
- 2026-11-21, J1/J2 (owner; supersedes the 6812 bearing at J1, the stepped shoulder plates
  and the 6806 at the elbow). Code: shoulder.py, links.upper_arm_parts. Shape draft, shown to
  the owner as renders (renders/j1j2_*.png) before any checking beyond arm.py's clash list.
  - No bearing round J1. base_cup: cup round the J1 motor (57 mm bore, rim level with J1's
    front face, which stays open, windows on +/-X for the plugs), motor held by 4 x M3 up
    through the floor. Small flange bolted to a board the owner supplies: a rectangle with
    rounded corners, as deep (along X) as the cup's diameter, 65.3 mm (owner). Its length
    (100 mm along Y), 8 mm corners, 4 x M5, four ribs and two spare insert holes for a later
    bearing collar are the agent's defaults, not owner numbers.
  - j1_spacer: 1 mm disc on the J1 rotor, as at J4.
  - The J2 motor's body rides on the upper arm; its rotor is bolted to the turret. Reason
    (owner): both arm plates then share the J2 torque into the body, and the upper arm is
    symmetric end to end: the same motor plate and pivot plate at both ends, body 160 mm.
  - turret_fork: one piece (owner: a bolt-on wall would not line its hole up with the rotor),
    coupled to the arm exactly like J5: -Y wall through a loose disc (j2_spacer) with 6 long
    M4; +Y wall with a 608 on a boss of the arm's pivot plate, sleeve and M3 from outside.
  - The elbow's off side uses the same 608 arrangement (was a 6806 on a 30 mm stub).
  - J2 axis height 99.1 mm (was 95.6).
  - L-shaped plugs (owner). L_PLUG_H = 10 mm is an estimate until the owner measures one; it
    sizes the trough in the fork floor for J2's outward-facing plug.
- All plate outline corners are rounded (6 mm).
- 2026-11-21, gripper mechanism (owner, PROTOTYPE, print-and-try; gripper_mech.py, check and
  views in gripper_mech_view.py): best-effort copy of the Maker Arm gripper as measured from its
  meshes. v1's gripper research is not used.
  - Layout as on the Maker Arm: grip_carrier = ring on the gripper motor's front face (8 x M3
    countersunk) + one arm each side carrying the rail; the rail bridges the crank; the two rods
    lie beside the rail at rail height. (A plate under the rail was discussed and dropped once
    the Maker Arm's carrier was measured.) Rail seat is 12.6 mm past the motor face
    (params.GRIP_RAIL_SEAT; replaces the 14 mm CRANK_GAP_EST).
  - Rail: MGN7, 160 mm, one MGN7C carriage per jaw, as on the Maker Arm (owner: go to MGN9 only if
    it fails). HIWIN static pitch rating 2.84 N.m per carriage = about 35 N of grip at the
    fingertips; the linkage gives 29 N (mid stroke) to 57-59 N (ends) at 1.8 N.m, so the gripper
    torque needs a firmware cap (about 1.1 N.m for fingertip grips near closed). lib model of the
    rail is from memory of the catalogue, not checked.
  - Crank and rods are not in the Maker Arm meshes; worked out: crank pin radius 30.5, rods 42.5,
    rod pin 16 mm beside the rail, 119 deg of crank for 0..105 mm. Crank swings 72 mm across.
    Two 683ZZ per rod eye, M3 pins: my picks.
  - Jaws: block on the carriage + finger, 70 mm (Maker Arm 80). Finger (owner, several rounds):
    gripping face as wide as the block (40 mm) narrowing to a 20 mm tip, 4 mm thick at the tip;
    full-width foot with rounded corners (nothing else on the finger is rounded); 25 mm spine with
    an 11 mm slot down its back; back slope straight from tip to foot; four M3 through the foot in
    the open corners beside the spine (no access bores); 2 mm rubber pad across the full width of
    the tip, 12 mm tall, flush with the face.
  - grip_end_cover (owner): TPU, pushed onto each arm end, two 1.9 mm ribs snap into grooves in the
    arm; outside edges rounded 3 mm, the faces towards the mechanism square; the jaw block lands
    flat on it at full open. Fits (0.1 mm, rib height) untested.
  - In the arm (arm.py): the gripper sits on the gripper motor's face. Owner: at q6 = 0 the rail
    lies along L6's Y, parallel to the J5 axis (params.GRIP_RAIL_CLOCK = 90; first drawn along X),
    and the jaws are drawn closed (params.GRIP_DEFAULT_OPEN = 0). The every-pose clash check
    covers the jaws closed and, for the moving gripper parts, fully open: all 8 poses clear
    (skeleton_check.txt). The gripper motor keeps its 8 deg clock in L6; the carrier's eight holes
    follow it (same carrier: the hole pattern repeats every 45 deg). J5 axis to rail seat 150.1 mm, to the fingertips 236.1 mm. The clash check
    does not include the table: in 'folded' (q5 = 0) the wrist already pointed below the table
    before the gripper existed, and the fingertips now reach about 137 mm below it.
  - Not done: printability, strength, hex nut pockets (round placeholders), hardware list.
- J5 spacer and pivot sleeve (owner, 2026-11-21), branch j5-spacer-sleeve-fix:
  - wrist_j5_spacer: three 2 mm lugs on its rotor side sit in the RS00 rotor's three relief
    pockets, 0.2 mm clear all round, so the disc is centred and clocked before the screws go
    in. It fits in 3 of the 6 screw positions. Print with the lugs up.
  - The pockets were not in the RS00 model: lib/robstride_rs00.py had a function for them
    (7 mm wide, parallel sides, 1.5 mm deep) that was never called, and those numbers were
    wrong. Measured on the official RS00-20261117.stp (the lib's other numbers come from
    RS00-20261030.stp, not re-checked): r 6.5 to 16, sides opening outward at 15 deg (about
    4.5 mm wide inside, 9.6 mm outside), R 2 corners, 3.3 mm deep, at 60/180/300 deg. The model
    now cuts them, on every RS00 (J1, J4, J5). Not measured on a real motor.
  - wrist_j5_pivot_sleeve: 8.2 mm OD (was 7.9) for a press fit in the 608's 8.0 bore; 3.1 mm
    hole (was 3.4); 5.8 x 3.0 mm recess in the outer end so the M3 cap head sits flush; 6.7 mm
    long, seated on the boss, 0.4 mm lead-in at the boss end. No washer: the press fit alone
    holds the inner race (owner's choice; carryover/LESSONS.md asks for positive axial
    retention at pivots). Wall round the head recess is 1.2 mm. Fits untested.
  - The J2/J3 pivot sleeves (links.py) still have the old 7.9 mm OD, 3.4 mm hole and washer.
  - j5_fit_check.py / .txt: spacer against the motor (0 overlap seated, overlaps if turned
    60 deg, lugs 0.2 mm from the pocket walls), sleeve sizes and overlaps.
  - arm.py's clash check: the motor models do not turn their rotors, so with J5 away from 0
    the lugs cut into the rotor between the pockets (4 poses, 274 to 336 mm3). As for the EL05
    pins, the J5 motor in that check has the ring the pockets sweep cut away; the lugs' fit is
    checked by j5_fit_check.py at q5 = 0 only.
  - assembly_check.txt was stale (it showed no overlap while lowering the J5 motor into the
    bracket). Regenerated: the 1 mm proud rotor overlaps the -Y wall on the way down, as
    intended (walls sprung, no entry channel); 0 when seated. Same on main before this change.

- Body outline and sliding dovetails (owner, 2026-11-21), branch body-dovetail. Code: links.py.
  Three rounds the same day, the first two rejected or corrected by the owner on the renders: (1) commit
  8abb9f7, full-length S-curves, rail standing proud of a 1.2 mm recess, groove in the plate;
  (2) commit 36533bd, tail flush on the body between two channels, two hooked ribs on the
  plate, elbow drive plate with a 37 mm round end:
  owner meant it the other way round, "the body is the 2 wings/tails on the side and the block
  is one pin". What stands (renders/dovetail4_*.png; the renders of the rejected rounds are in those commits):
  - S-curves are 25 mm long (16 was too short; full length left no straight waist, owner: "a
    straight part in the centre is still important"). Upper arm: 25 curve, 20 straight, 25 curve.
    Forearm: 25 curve, 27.4 straight to the J4 seat. Same half-cosine shape.
  - The 6 mm 45 deg bevels along the bodies' four long edges are R6 fillets, and they run to the
    bodies' ends.
  - Inside (owner: "the internals should be a rectangle, so the extra thickness on the sides can
    all be load bearing / part of the dovetail"): the cavity is one plain 38 mm wide prism end to
    end; only the outside follows the S-curve. Side wall 4 mm at the waist, 9.8 mm at the plate
    seats. Exception: the forearm's J4 seat sits on the waist's own 46 mm, so there the cavity
    steps in to 27 mm (9.5 mm wall for the 4.15 mm socket and the 3 mm nut pockets). The lid is
    a plain 32 mm wide rectangle (it followed the outline before, which showed as a curved edge
    inside), its screws on one line each side. Each lid screw has a boss under the lid, 9 mm deep
    with a 45 deg underside down to the side wall, instead of a full-height column: a column on
    the new screw line would have narrowed the cable opening in the end wall to 16 mm. The end
    bosses still stand in front of that opening's two lid-side corners (a triangle about 7 mm
    wide and up to 10 mm tall each); the rest of the 30 x 26 opening is clear. The end lid screws
    are 20 mm from the body's ends (were 12), between the two rows of plate-screw nuts.
  - No recess under the plates (owner: seen from the end the body is a plain rounded rectangle,
    nothing proud; the plates meet the body along the line where the rounded edge ends). The body
    is therefore 57.6 mm wide at its ends, not 60: the plates' seat plane is fixed by the RS10P's
    length (28.8 mm each side), so the body's own face now sits there. The plates' tongues are
    34 mm wide, the flat part of the face. At the J4 end the legs lie on the 46 mm waist-width
    faces and are 5.5 mm thick (were 6.7 over a 1.2 mm recess).
  - Sliding dovetail along the link, all 7 joints (4 upper arm plates, 2 elbow plates, J4 joint),
    replacing the 16 x 3 key. The plate carries one dovetail pin: 4 mm tall, 10 mm wide where it
    leaves the plate, 18 mm at its tip, 45 deg flanks (owner: "bigger if possible"; 3 / 8 / 14
    before; this is what fits beside the screws), the length of the seat (45 mm upper arm, 36 mm
    both ends of the forearm) less 0.15. The body has the matching undercut socket cut into its side face, 0.15 mm clear on
    every face (untested in print), open at the body's end and blind at the other. The body's
    two overhanging edges are the tails; nothing stands proud of the body.
  - Plate screws: still 4 per plate (owner), at x = +/-13.5 (were 11; 12.6 since 2026-11-24) beside the socket, 7.5 mm
    from the seat's ends (were 6); rows 30 mm apart on the upper arm, 21 mm on the elbow, 17 mm on
    the J4 legs. Owner: no heat-set inserts; each M3 goes through the body's side wall into a hex
    nut pushed into a pocket from inside the body. Pocket: 5.7 mm across flats, 3 mm deep; wall
    left under the nut 6.8 mm (upper arm, elbow), 6.5 mm (J4). 2.44 mm of body between the socket
    and each screw hole, 1.8 mm of plate outside each screw hole. The 7.5 mm keeps the end nuts
    clear of the body's end wall; the pockets are cut last and from 3 mm in front of the wall, so
    the floor spine at the J4 seat is notched where it stood in two nuts' way. Nuts are loose
    until the screw catches them.
  - Motor screws (were not modelled): motor plates, 6 x M4 into the RS10P stator (51 mm circle),
    countersunk flat heads, because only 1.5 mm separates the plate from the fork wall / elbow
    plate that swings past it; 4.0 mm of plate under the cone. Pivot plates, 4 x M3 countersunk
    into the rear cap (38 mm circle); for that the pocket is 1.5 mm deep instead of 2.5, so the
    rear cap seats on its floor (before: 1 mm of air). The motor is now held between two plates
    whose spacing the dovetails fix: no slack for print error, untested. The RS10P model has no
    rear holes cut in it; positions are the ones lib/robstride_rs10p.py lists.
    Elbow drive plate: 6 x M4 through plate and hub into the J3 rotor, cap heads sunk flush.
  - Elbow plates, both sides (owner: still a teardrop; the end with the 4 screws looked far too
    big, the round end may stay big): the foot on the body is 34 x 36 mm with 6 mm corners (was
    42 x 51.5 with a 45 deg skirt down to the pad), as wide as every plate's tongue and as long
    as the J4 joint's legs; the pad under it has that same outline. Its screw rows are 24 mm
    apart (were 33, against 20 on the J4 legs next to them; the upper arm plates keep 45 mm and
    33). The elbow seat on the forearm body is 36 mm too, so the forearm's straight waist is
    27.4 mm. This shortens the joint that carries the J3 torque; not load-checked. Round ends (owner:
    "just a little bit bigger"): 46 mm on the drive plate (was 42), 38 mm on the bearing plate
    (was 34). Read as the round ends, not the screw recesses; owner to confirm.
    Later the same day, branch elbow-plate-edge (owner, on the rest-pose side view): the long
    edge that used to end at the foot's corner nearest the round end now runs straight on to the
    foot's far side, where it meets that side in one rounded corner. The plate so reaches 5.0 mm (drive) and 6.5 mm
    (bearing) past the end of the foot, off the body; the pad underneath stays 34 x 36. The two
    long edges are not parallel: 4.3 deg apart on the drive plate, 2.5 deg on the bearing plate.
  - forearm_j4_joint: each leg is a flat panel throughout; over the last 7 mm a cone trims its
    outer corners to the disc's circle (was a loft, which cannot be built on the wider seat).
  - Assembly: plates go on along the link from the body's end. At each end of the upper arm the
    motor plate, the motor and the pivot plate go on together. links.upper_arm_parts(explode) and
    forearm_parts(explode) draw the plates off along the link; exploded.py moves the motors too.
  - Checks: body_check.py / .txt (plain section in the seats, widths along the S-curves, R6
    corner), dovetail_check.py / .txt (each plate: 0 overlap seated and every 5 mm while drawn
    off, overlap when pushed 1 mm along +/-X or +/-Y; a pin down every screw passes through the
    plate's hole and into the body's or the motor's hole). Both are scripts written for this
    change.   - Not done: nothing here is sized for load (pin, socket edges, 3 mm under the M3 countersinks); print
    fit and print orientation not tried; screws and nuts are holes and pockets only, no hardware list; no
    STL export of the bodies or plates.

- J1 thrust bearing (owner, 2026-11-21 / 22). Drawn on branch explore/j1-thrust-bearing; merged into main on
  2026-11-22 on the owner's word, as a print-and-try design. "main" below means main before this merge (954d60b).
  Code: params.py (J1 block), parts/shoulder.py. Requirement: docs/changes/2026-11-21-j1-thrust-bearing-requirement.md.
  Supersedes "No bearing round J1" and the base cup above.
  - Why: with no bearing the J1 motor's own output bearing takes the arm's tipping moment, about
    12 N.m at full reach with 500 g (hand sum; printed-part mass guessed). A thrust race beside the
    rotor turns most of that into a push on the race and a pull on the rotor of about 530 N.
    RobStride's allowable axial and moment loads for the RS00 have not been looked up.
  - Bearing (owner): AXK3552 needle cage (35 x 52 x 2) between two AS3552 washers (1 mm), 4 mm
    stack; the same bearing as the J4 experiment. 40 x 60 was the agent's first pick and is dropped.
  - base_sleeve replaces base_cup (owner: a cup that holds the bearing properly, bolted to the
    actuator's face; the actuator goes in from under the sleeve). The sleeve is open underneath
    and has an inward flange on top, 3.5 mm thick under the bearing. The motor's front face seats
    under the flange: 6 x M3x8 countersunk on the 50 mm circle, heads 0.2 mm below the pocket
    floor and under the lower washer, 4.3 mm into the stator. The motor's rear cap is 3 mm above
    the board and touches nothing, so its length (51 +/- 1) does not reach the bearing. Plug
    windows are notches open to the bottom edge. The four rear-cap screws and the two spare
    collar holes are gone.
  - Sleeve outside (owner, 2026-11-22): a square, 65.3 mm a side, with rounded vertical edges,
    instead of a circle; the bore stays round (wall 4 mm at the middle of each side). The foot is
    the same 65.3 x 100 mm rectangle: flush with the square on +/-X, standing out on +/-Y. The
    ribs (owner: so they can be oriented nicely) stand square on the flat +/-Y faces: one per
    side, 24 mm wide, between the foot's two screws, its toe flush with the foot's edge (owner;
    it stopped 2 mm short, as main's ribs do) (owner: "one big one"; first two 4 mm ribs
    at x = +/-10; on main four radial ones at 78 / 102 / 258 / 282 deg).
    Corner radius 11 mm is the agent's: the corners then reach 41.6 mm from the J1 axis, 1.9 mm
    clear of a folded wrist (EL05s, 23 mm radius, 66.5 mm out) at any J1 angle. 6 mm, as on the
    link bodies, would put the corners 0.2 mm into the wrist's path. Hand sum, not in the clash
    check: the pose list only has the folded arm at q1 = 0.
  - Pocket in the flange's top: 52.1 mm (owner: 52.0 or 52.1, a printed pocket comes out tight;
    52.2 would slide), 2.5 mm deep: holds the lower washer and 1.5 mm of the cage, 1.5 mm of air
    to the fork. The stator screws sit 1 mm inside the pocket's wall, so the rim has a scallop
    above each head.
  - j1_spacer: 6.5 mm (was 1), stepped: 34 mm through the flange and the lower washer, 34.9 mm in
    the cage and the upper washer, which it centres. Intended: print 6.4 / 6.5 / 6.6 and pick.
  - turret_fork: floor 9 mm (was 6). The upper washer bears on the fork's flat underside. Rotor
    screws M3x16, heads sunk 4 mm, 4.5 mm into the rotor.
  - No trough for J2's plug (owner, on the render: "this groove isnt gna do much"; on main it
    cuts 0.8 mm through the 6 mm floor). Instead J2 is raised until the bent XT30 (2+2) plug
    swings clear of the floor: owner's assumption, 15 mm off the motor barrel (params.L_PLUG_H,
    not measured; was a 10 mm estimate) plus 1.5 mm. Fork floor to J2 axis 45.7 mm (was 34.0).
    The 9 mm floor was chosen while the trough still cut into it; 3 mm could come back out.
  - Both fork walls have the same outline (owner: the four sloping edges at one slope, so rest
    blocks sit squarely): 21 mm round end on both (the +Y wall's was 17), edges 9.0 deg from
    vertical, each pair in one plane. Rest blocks themselves are not drawn.
  - turret_fork walls (owner, on the render: "fix this weird geometry"): each wall is now the floor's full
    57 mm wide up to the floor's top and tapers to its round end from there, and the inside fillet is cut
    to the wall's outline. Before, the taper started at the fork's underside, so the wall met the floor
    1.5 mm inside the floor's edge (1 mm on main, with the 6 mm floor): a ledge at each of the four wall
    ends, with the fillet's square end sticking out on it. main still has it.
  - J2 axis height 116.3 mm (99.1 on main): +5.5 for the bearing and floor, +11.7 for the plug.
  - Checked: arm.py, all 8 poses clear with the three bearing rings in the list (checks/skeleton_check.txt);
    checks/rest_contact.txt regenerated (the wrist's gap to the base in 'folded' is still 10.85 mm).
    The whole-arm renders (renders/arm_*.png, dovetail4_arm_home_iso.png) were redone at the new J2 height
    (arm_*: views/clean_*.py, 2400 x 1600, --distance 1150, white background).
    Looked at renders/j1thrust_*.png (section through the stack, exploded, sleeve from above).
  - Not done / open:
    - Print orientation of the sleeve. Foot down: the flange's underside, where the motor seats,
      is an overhang inside the bore and needs supports. Flange down: the pocket floor, where the
      bearing seats, is the overhang, and so is the foot. Either way one seat prints on supports,
      and the two seats' parallelism sets how evenly the race closes. A separate bearing cup
      (flat ring, both seats good, screwed to the sleeve's rim) would avoid it; not drawn.
    - The lower washer lies over six countersunk heads and the scallops' inner edges.
    - Only 2 mm of straight hole under each countersink carries the motor and the arm's moment.
    - Sleeve wall is two C-halves below 21 mm (window notches); foot lobes join only through it.
    - Nothing sized for load; no screws modelled; bearing sizes are catalogue values.
- Accessory pads and D405 mount (owner, 2026-11-21 / 22), branch explore/grip-mount-pads. Code: gripper.py (ring),
  d405_mount.py, sizes in params.py. Requirement: docs/changes/2026-11-22-grip-mount-pads-requirement.md.
  - Owner: the gripper side of the J6 joint gets a place to bolt cameras and other accessories. Flat bolt pads, two of
    them, on +X and -X of grip_ring (across the rail; -X is up in the home pose). Four shapes were drawn and shown as
    renders (tongues forward over the gripper motor; ears sticking out sideways; the two motors moved 20 mm apart with a
    tall ring; short pads on the 10 mm ring). Owner chose the tongues. The other three are not kept; the ears hit the
    J1 motor and base cup in 'folded', the tall ring made the arm 20 mm longer.
  - grip_ring, still one part: a tongue each side, 34 mm wide, 30 mm long (z 1.5 .. 31.5 past the J6 face), flat face
    29 mm from the tool axis, 0.3 mm of air to the gripper motor's barrel past the ring. The two outer long edges of
    each tongue are rounded 1 mm (my number; 3 mm cut into the insert lead-ins beside it). Ring: 58 x 46 x 30 mm, 22.3 cm3.
  - Threads (owner): M3 HEAT-SET INSERTS, six per pad, y = +/-12, z = 6.5 / 16.5 / 26.5 (24 x 10 mm pattern, my
    numbers). This is an exception to the owner's no-inserts rule; the plates and the joint's clamp screws keep their
    hex nuts. Bore 4.05 x 6.2 mm with a 0.5 mm lead-in (FluentCAD seat schedule, insert 5.7 mm long). The face is at
    29 mm, not the prototype's 28, for the plastic under the forward bores: 1.7 mm straight under, 1.59 mm at the
    thinnest to the space round the motor barrel, 1.9 mm or more round every bore (joint_check.txt).
  - The clamp screw at 0 deg is under the +X pad: its 6 mm head bore runs out through the pad's face, 6.5 mm from the
    nearest insert bore. Same screw, same seat.
  - d405_mount (owner: a mount for an Intel RealSense D405 that couples with the pad, the wrap round the camera exactly
    as in the owner's mesh research/d405_mount/rebotD405_camera.001.stl). The cup's sizes are measured from the mesh:
    45.5 x 45.5 x 25 outside, 1.5 mm walls and floor, corner radii 8.43 / 7.0, floor edge rounded 3.43 / 2.0, two
    3.2 mm holes 20 mm apart; no point of the mesh is more than 0.041 mm from the model (d405_check.txt). The two holes
    lie along Y (parallel to the rail).
    First drawing (commit 8c6a581): cup upright on a flat plate, wholly past the pad's end (25 mm), six screws. Owner
    on the renders: "it shouldn't overhang so much and it should be slightly elevated and slightly angled downwards".
    Third round, owner's marks on the side view: round the plate's front lower corner and the corner where the wedge
    rises from the plate (3 mm each, my number), and "we can make this face thicker" for the plate (6 mm, was 4; my number).
    Fourth round, owner's mark on the side view: the mount's front face parallel to the camera's back. It now lies in
    the plane of the cup's rim, leaning forward 15 deg like the wedge's rear face (it was upright).
    What stands: one part on the -X pad: a 34 mm wide, 6 mm plate (underside z 1.5 .. 43.0), a wedge, and the cup on the wedge,
    tipped 15 deg so the camera looks down towards the tool axis, its lowest corner 4 mm above the plate (15 deg and
    4 mm are my reading of "slightly"). The cup stands as far back as the screws allow: 4 x M3x10 into the pad's two rear
    rows of inserts, both open behind the cup for a straight driver; the forward row is under the plate, unused. The
    fillet at the wedge's foot ends 1 mm clear of a driver over the nearest heads, which set the cup 1.0 mm further
    forward than in the second round. The
    plate's underside ends 11.5 mm past the pad; the cup's top, leaning forward, 26.0 mm past it. Using the rear row alone (two
    screws) would bring both back a further 10 mm: not done. A cup right over the pad was not possible with the
    wrap left whole: the screws under it could only be reached through holes in two of its walls.
    Centre of the rim 61.0 mm from the tool axis; the camera axis passes 33.5 mm above the fingertips and meets the
    tool axis 125 mm beyond them. Mount 59.6 x 45.5 x 56.0 mm, 21.9 cm3, 88.6 mm from the tool axis at its top.
    Which pad, the plate and wedge, and which way the camera's long axis lies are my choices, not owner numbers.
  - The camera in arm.py is a 42 x 42 x 23 mm stand-in block (datasheet outside sizes), not a model of the D405.
  - Checks: skeleton_check.txt, all 8 poses clear with ring, mount and stand-in. j6_sweep_check.py (new): everything
    that turns with J6 against everything that does not, J6 through a full turn in 15 deg steps, in home, wrist_up,
    wrist_down, work and rest: clear. d405_check.py (new): cup against the mesh; mount against ring, gripper motor and
    stand-in (0 overlap); a pin down each of the 6 screw axes touches no plastic; a 6 mm driver path to each is open.
  - Rebased onto main 456e8b5 (J1 thrust bearing, J2 axis at 116.3 mm) before merging: joint_check, d405_check,
    skeleton_check and j6_sweep_check re-run there, all clear; the whole-arm renders redone as main's (views/clean_*.py,
    2400 x 1600, --distance 1150); joint renders renders/joint_d405_*.png, sheets renders/grip_ring_sheet.png and
    d405_mount_sheet.png.
  - OPEN: the cup has no opening for the camera's cable, as in the mesh. Where the D405's plug is was not confirmed
    (web summaries say the back, between the two threads; not checked on a camera or the datasheet drawing). If so the
    floor covers it. Not checked either: that the camera's rear threads are 20 mm apart, and their depth.
  - Not done: nothing sized for load (tongues are 5.7 mm thick cantilevers; the four plate screws are all behind the
    cup); print orientation and fits untried; no STL export; no cable route.
- 2026-11-21 / 22, J4 at the elbow (owner; branch explore/j4-elbow-thrust-bearing, merged to main 2026-11-22 on the
  owner's word; replaces "J4 moved to the wrist end", 2026-11-20). J4 back at the elbow end of the forearm, the forearm turning on J4's rotor and leaning
  on a thrust bearing on J4's front face. Shape draft only: nothing sized for load, no print fits, no hardware list.
  - Owner decisions: AXK3552 needle thrust bearing (35 x 52 x 2) with two AS3552 washers; it sits on a printed PETG
    cap screwed to J4's stator face with the six front M3 cap screws, heads flush under the bearing (nothing runs on
    the motor itself); J4 held by its rear cap; the elbow plates keep their dovetail + 4 screws; and (2026-11-22, on
    the render of the first draft) the dovetailed part wraps the actuator instead of sitting behind it.
  - First draft (commit 1682691, rejected by the owner on its render): a 36 mm block of body section behind the
    motor, the plates on the block, J4's rotor face 94.1 mm from the J3 axis.
  - Fixed side now (parts/links.py, forearm_parts): forearm_j4_mount, a cup round the J4 motor: 3 mm round wall
    36 mm up the barrel, 0.15 mm air, 6 mm floor under the rear cap (4 x M3 up through the floor, heads sunk
    underneath), a flat seat 34 mm wide on each Y side at 36.3 mm from the axis with the dovetail socket (open
    underneath) and four M3 holes; the nuts sit in pockets in the bore wall and are trapped by the motor; 3.5 mm of
    wall between socket and bore; a 20 mm slot in the wall on +/-X for each plug, open from the floor to the rim (owner, 2026-11-22: nothing above
    the plug, so the XT30 cable runs straight up; first drawn as a 20 x 18 window); R3 fillets where each seat's
    side face meets the round wall (owner: soften that edge; read from a small crop, to be confirmed); a 2 mm 45 deg
    chamfer all round the cup's underside (owner: "the edge around the face facing the floor"; size is the agent's). The elbow plates lie flat on
    the seats: their 7.5 mm pads are gone, nothing else about them changed. forearm_j4_cap: 5 mm, 37 mm bore,
    3.2 mm counterbores, 2.5 mm rim round the lower washer.
  - Turning side (forearm_roll_parts): forearm_roll_spacer (8 mm, 34.8 mm, on the rotor; the bearing's bore runs on
    it); forearm_body, a plain 46 x 46 body with lid, 111.4 mm long; one end piece used twice: a 6 mm plate and two
    36 mm legs on the body's Y faces, one dovetail pin and four M3 each. Three rounds on 2026-11-22 (owner):
    (1) commit 6da7cbd, 57 mm disc with the legs trimmed to its circle: each leg joined the disc through a
    lens-shaped sliver of about 126 mm2, "since it's 3d printed that will be very fragile"; (2) commit be51a47, a
    sleeve round all four sides of the body's end: owner "like this more but still not a fan", 17 g heavier each;
    (3) what stands: print orientation first. Owner: the piece prints with the plane the screws' axes lie in
    horizontal, i.e. on its side, lid face up, like the bodies, so every layer is a U of plate and two legs and the
    forearm's bending is pull along the layers. Each leg therefore keeps its full 34 x 5.5 mm section up to the
    plate. Plate (owner: the body's corners stood 1.5 mm proud of a round 57 mm plate; fix without touching the
    body or adding sharp edges): a 57 mm square with 11.5 mm corners struck from the same centres as the body's R6
    corners, so it covers the body's end face, the 57 mm circle over the bearing and the legs, whose outer faces
    are flush with it (an interim version, commit d983871, had a round plate with two ears). Its corners reach
    35.5 mm from the axis: about 7 mm past the round bearing cap, about 2 mm past the wrist bracket's floor
    corners. R3 fillet at the foot of each leg's two side faces (owner). The inside corner between leg and plate is
    square (owner: so the body's end face stays plain and sits flush; an R3 fillet there with a 45 deg cut on the
    body, commit d983871, is removed). The pockets are hex on purpose (owner asked; kept): one piece serves both
    ends. Six hex pockets on the rotor's
    27 mm circle take an M3 cap head at the J4 end and an M3 nut at the wrist end. The wrist bracket bolts to the
    upper end piece; the 1 mm wrist_j4_spacer is no longer drawn. Wrist, J5, J6, gripper and the J3-to-J5 220 mm
    are unchanged. Not tried: the one-piece tray (plate, floor, side walls and wrist plate in one print), offered
    as the alternative; owner: "try c first".
  - Stations from the J3 axis along the forearm: J4 rear cap 0.0, rotor face 52.1 (was 182.5), bearing seat 56.1,
    turning end piece from 60.1, wrist frame 182.5. Agent's numbers, not owner's: cup wall, floor and height, seat
    at 36.3, windows, cap 5 mm, rim, spacer 34.8, body 46 x 46, preload by steel shims between rotor and spacer
    (not drawn), light preload 50-100 N.
  - Checks: checks/j4_elbow_check.txt (every part one valid solid, 0 overlapping pairs, gaps round the bearing;
    the cap's seat under the lower washer is 930 mm2 of the washer's 1162 mm2, the rest is the six counterbores);
    arm.py's clash check, all 8 poses clear; checks/loads.py (new: static holding torques, also run on the old
    layout in commit c3773e0). Result against the old layout, 70 % solid PETG guess, no screws or cables:
    J2 at full reach 8.18 -> 8.06 N.m, J3 forearm level 3.54 -> 3.25 N.m, payload that brings J2 to rated torque
    0.88 -> 0.90 kg; moving mass 2781 -> 2860 g (the longer turning body, its two end pieces and the bearing eat
    most of the gain from moving the motor 130 mm). Bending at J4's face 1.07 -> 2.53 N.m unloaded, 6.49 N.m with
    1 kg: 112 N and 288 N on the bearing's 22.5 mm track. Hand estimate, nominal, at 6.5 N.m in the legs' weak
    direction: about 3 MPa along the layers at the full-section neck (about 8 MPa at the trimmed slivers).
  - 2026-11-22, rebased on main (456e8b5, which brought the J1 thrust bearing and J2 at 116.3 mm). J4 uses the same
    bearing numbers as J1 (params AXK3552_*, THRUST_STACK; the cap's rim bore is THRUST_POCKET_D, 52.1). The
    bearing at J4 is drawn as one ring, axk3552_j4. All checks rerun on the rebased arm: arm.py 0 clashes in 8
    poses; body_check and dovetail_check 0 failures (both rewritten for the new forearm: the turning body is 46 mm
    all along; 8 dovetail joints, the two elbow plates now on the cup, plus the turning body's two end pieces);
    j4_elbow_check 0 overlapping pairs; assembly, J5 fit, gripper joint and roll checks as before; rest contact
    unchanged, 5.5 mm (still open). loads: J2 at full reach 8.06 N.m, payload at J2's rated torque 0.90 kg, moving
    mass 2900 g (main's J1 parts added 40 g); loads.py was not rerun on main after the J1 change.
  - Removed: views/forearm_view.py, forearm_whole_view.py, j4_view.py, bracket_j4_view.py (old forearm; use
    views/j4_elbow_view.py), wrist.j4_spacer and its STL, renders dovetail4_forearm_*.png and
    dovetail4_arm_home_iso.png. renders/arm_*.png redone as on main (clean_*.py, 2400 x 1600, --distance 1150,
    white); renders/j4elbow_forearm_*.png: j4_elbow_view.py, --distance 620, white.
  - Export (export/export_arm.py, new): exports/step/arm_home.step (whole arm, home pose, motors included, 9 MB)
    and one STL per different printed part in exports/stl/ (26, plus the wrist's 4 from export_wrist.py);
    exports/export_arm.txt lists them with the number of each. Bodies, lids and the forearm end piece are turned
    lid face up (owner); the other 21 are written as drawn, print orientation not chosen.
  - 2026-11-22 (owner), wrist end: the J5 bracket and the turning body's upper end piece are one part,
    wrist_j5_bracket (parts/wrist.py; legs from links.add_roll_legs). Supersedes, for the wrist end only, the
    "one end piece used twice" above and its hex pockets; the six floor screws and nuts are gone.
    - Owner: fold the two into one; a hole in the middle for the cable; J4 end piece's pockets round. Owner: turn J5
      a quarter turn (params.J5_CLOCK = 90) so one plug points down, and use the floor as a slot for a bent XT30
      head whose cable goes into that hole; slot centred, as long as needed. Owner agreed: outline as the bracket
      had (57 mm, straight sides), legs as they were, printed on its side, lid face up; coned floor corners kept
      (they are the owner's styling, not a printing leftover as the agent first said).
    - Floor: 13 mm (WRIST_FLOOR_T = L_PLUG_H 15, the owner's assumed plug height off the barrel, less the 3 mm
      gap under the barrel, plus 1). The owner had agreed 6 mm, proposed by the agent from the older 10 mm plug
      estimate; 13 is what keeps a 15 mm plug's head inside the floor, since the plug sits over the body's side
      wall and cannot go down into it. Body upper end at 175.5 (was 177.5); J3 to J5 still 220.
    - Slot: through the floor, centred, 20 x 49.8 mm, R3 corners: 2 mm past the plug's far edge (plug shroud at
      y = 16.6 .. 22.9 along J5's axis) and as far the other way, which is almost wall to wall; the floor is two
      rails 18.5 mm wide. The body's wrist-end wall has its cable opening again.
    - J5's six stator holes in the bracket wall turned with the motor (30 + 60k deg); the four rear holes fall on
      themselves; J5's zero is a software offset. The 45 deg cuts on the U's outside lower corners now end on the
      legs' outer faces (4.55 / 3.55 mm). The cone on the floor's corners runs from 33.2 mm (the legs' outer
      corners) at the underside to the floor's top outer corners, steeper than 45 deg.
    - forearm_roll_end_j4: its own part again, six round counterbores for the M3 cap heads.
    - Checks, all rerun: arm.py 0 clashes in 8 poses; body_check and dovetail_check 0 failures (the bracket is now
      the 8th dovetail joint); j4_elbow_check 0 overlapping pairs, and a 16 x 6.3 x 15 mm box for the down plug
      clears the bracket and the body by 1.0 mm; assembly_check: J5 seated 0 overlap, the proud rotor still cuts
      the -Y wall on the way down (walls sprung, as before); j5_fit_check unchanged (it draws J5 without its
      quarter turn: rotor against spacer); rest contact unchanged, 5.5 mm. loads: wrist_j5_bracket 72 g (was
      43 g + 31 g end piece), J2 at full reach 8.04 N.m, payload at J2's rated torque 0.90 kg, moving mass 2894 g.
    - Open (existed before this change, owner): J5's other plug now points up at the J6 carrier's bridge, 3.5 mm
      above the barrel, so nothing can be plugged there; with the plugs sideways, as before, the bridge swept over
      them beyond about +/-45 deg of pitch (hand geometry, plugs are not in the clash check). How J6 and the
      gripper motor are fed is not decided. Plug size is assumed, not measured; no plug or cable is modelled.
    - Export redone: 26 + 4 STLs; wrist_j5_bracket.stl is now turned lid face up; forearm_roll_end.stl is
      replaced by forearm_roll_end_j4.stl.
    - Later the same day (owner, on renders/arm_work_iso.png): "10 mm plug pls" and clean up the bracket's lower
      corner. Plug under J5: params.J5_PLUG_H = 10 (J2's swing clearance keeps L_PLUG_H = 15, the agent's reading;
      owner to confirm), so the floor is 8 mm, the body's upper end 180.5, and the numbers above for the 13 mm
      floor are superseded: bracket 60 g, J2 at full reach 8.00 N.m, payload at J2's rated torque 0.90 kg, moving
      mass 2884 g; the 10 mm plug box clears bracket and body by 1.0 mm. Corner: the cone on the floor's four
      corners is removed (it met the 45 deg end cuts and the walls' bevel in small facets); the outline seen along
      J5's axis has its two lower corners rounded with 11.5 mm, from the 57 mm sides in to the 34 mm legs, the same
      radius as the J4 end piece's plate, and the R3 fillets at the legs' feet run tangent into it. This drops the
      coned corners the agent had said it would keep. All checks rerun on this version: arm.py 0 clashes in 8
      poses, body_check and dovetail_check 0 failures, j4_elbow_check 0 overlapping pairs, the rest as before.
      A first build of this change put the foot fillets on the wrong side of the legs (four fins past the walls;
      a polygon's winding flipped a one-sided extrude); found on the inspection sheet, not by any check, and fixed
      before commit (links.add_roll_legs now extrudes them both ways from the leg's mid-plane).
  - 2026-11-22, rebased again on main (0081895: accessory pads on grip_ring, D405 mount) and merged. arm.py keeps
    main's camera mount in the J6 group. loads.py counts the camera stand-in as a 60 g camera (figure from memory
    of the D405's datasheet, not checked) instead of printed plastic; export_arm.py writes no STL for it;
    rest_contact.py counts d405_* as a far part. All checks rerun on the merged arm, including main's
    d405_check and j6_sweep_check; README updated for the new forearm.
    Results: arm.py 0 clashes in 8 poses (592 s, just under the sandbox's 600 s default); j6_sweep_check 0 clashes
    (1459 s: run it with `fluentcad_inspect.py run --timeout 3600`, it times out at the default); body, dovetail,
    forearm, d405 checks clear. loads with the camera on: J2 at full reach 8.51 N.m, payload at J2's rated torque
    0.83 kg, moving mass 2978 g. Rest contact: 5.5 mm as before; folded, grip_ring is 4.85 mm from base_sleeve
    (main's pads; a gap, not a clash). Export: 27 + 4 STLs.
  - 2026-11-23 (owner: regenerate the renders and update the README after the merge; no checks rerun). All 34
    renders redone from main 75e9ef5 with the settings they were first made with; 33 came out byte for byte as
    committed, i.e. they were already current. joint_d405_iso.png is re-framed (--distance 290: the camera mount
    was cut off at the top). README: payload (about 0.8 kg at full reach, from checks/loads.txt), moving mass and
    bearings in the specs, a gallery row (forearm, camera mount), a "Sliding dovetails" highlight.

- 2026-11-22, finger face plate (owner: "the big face is directly connected to the mount via a chamfer";
  branch explore/finger-face-chamfer, docs/changes/2026-11-22-finger-face-chamfer-requirement.md):
  - The 40 mm face plate now stands on the finger's foot. Before, it started 16 mm above the block and
    only the 25 mm spine joined it to the foot, with a gap 9.6 mm high under each wing.
  - One 45 deg chamfer across the full 40 mm joins the foot's front face to the gripping face: 5 mm out
    over 5 mm of height. Second round (owner, on the render: "can the chamfer start from midway of the
    foot instead? so theres more connection with the foot"): it starts halfway up the foot, 3.2 .. 8.2 mm
    above the block (gripper_mech.FINGER_CHAMFER_Z0, FINGER_FACE_Z); the first round started at the
    foot's top, 6.4 .. 11.4 mm (commit e7056f8). The old slope at 16 .. 21.4 mm is gone; the gripping
    face is flat and full width from 8.2 mm up.
  - Unchanged: foot, screw positions, spine, back slope, slot, tip, pad, jaw block, linkage, opening.
    The wings' back face is still at x = -9, the edge of the room round the screw heads.
  - Foot corners (owner, third round: "stop the fillet halfway so the part that touch the face is
    unfilleted"): the rounding of the foot's two front corners stops where the chamfer starts. Lower half
    (0 .. 3.2 mm) rounded 3.5 mm, upper half square; the rear corners stay rounded over the full height.
    A ledge is left at each front corner at 3.2 mm, 1.45 mm wide at the corner (3.5 x (sqrt 2 - 1); first
    written here as "up to 1.0 mm", wrong). (Second round, commit bd002fd: the wings filled those corners
    only as far back as x = -9, leaving 0.2 mm of the rounding behind them.)
    Commit 2ba4b1b faded the rounding out to remove the ledge; that was the agent misreading a comment
    of the owner's about another corner, and it is reverted (owner).
  - Root fillet (owner, on the sheet: the sharp inside corner between the face plate's back and the foot's
    top, "big ol fillet", "purely aesthetic"): 15 mm (gripper_mech.FINGER_ROOT_R; 6 mm was shown first),
    in the two wing regions beside the spine, with a 3 mm radius pocket straight up through it at each of
    the four screw heads. The front heads stand 0.25 mm from that wall, so near them the fillet is mostly
    pocket; an outer rib and a cusp by the spine remain. Not sized for anything.
    For this step only the gripper check (five openings) was run and renders/grip_finger_sheet.png and
    grip_mech_open_iso.png redone (owner: the whole suite takes too long). arm.py's clash list was not
    re-run and the whole-arm renders (renders/arm_*.png, dovetail4_arm_home_iso.png) show the finger
    without this fillet.
    Merged into main 2026-11-23 (owner). main had moved (accessory pads, D405 mount, J4 at the elbow); the
    whole-arm renders conflicted and main's were kept, so they show the current arm with the OLD finger and
    carrier (none of this branch's changes). arm.py's clash list was not re-run on the merge; only the
    gripper check was.
    Same day (owner: only the README's renders): arm_home_iso_front, arm_work_iso, arm_reach_iso, arm_rest_iso,
    arm_home_gripper_open_iso, arm_home_front and arm_home_top were redone on main and show the new finger
    and carrier. arm_home_iso_back, arm_home_right and arm_rest_side were not and still show the old ones.
    README: a gripper row in the gallery and the open stop and fingers in the highlights.
    2026-11-24: remaining whole-arm renders (arm_home_iso_back, arm_home_right, arm_rest_side), whole-arm STEP +
    printed-part STLs (export_arm.py, export_wrist.py: grip_carrier.stl and grip_finger.stl updated, other 29 STLs
    unchanged) and loads.txt (moving mass 2984 g, payload at J2 rated torque 0.82 kg) redone on main.
  - Checked: views/gripper_mech_view.py at five openings, no overlap involving the fingers (it reports
    grip_crank / el05_grip, 12 .. 113 mm3; the same on main before this change, not looked into here).
    arm.py: all 8 poses clear, checks/skeleton_check.txt unchanged.
    Looked at renders/grip_finger_sheet.png and renders/grip_mech_open_iso.png. The whole-arm renders
    (renders/arm_*.png, dovetail4_arm_home_iso.png) were redone.

- 2026-11-22, open stop for the gripper crank (owner: "design the rail mount to physically ensure the center
  disk cannot spin more than the open width of the jaw"; open end only; same branch,
  docs/changes/2026-11-22-crank-open-stop-requirement.md):
  - Before: the only stop at 105 mm was the jaw blocks landing on the TPU end covers. The carrier would have
    stopped the crank about 8.5 deg later, the round eye at the crank pin against a rail arm (hand sum).
  - grip_carrier: a gusset on the -Y side of the +X arm and on the +Y side of the -X arm
    (gripper_mech._open_stop). Its face is the crank's outline at PHI_OPEN: the bar's flat flank from the
    riser's inner face outwards, then round the eye. z = 0 .. 10.6, 1 mm under the rods. The two contacts
    are point-symmetric about the motor axis.
  - Not the flat face first shown to the owner (8 mm long, 20 .. 28 mm radius): a countersunk motor screw
    lies under its inner part. Flat 3.3 mm + arc 3.5 mm instead, 5 mm high (hand sum).
  - Outer edge at y = 11.5, 1.3 mm short of the M3 nut under the jaw's rod pin (nut not modelled).
  - Checked (views/gripper_mech_view.py): crank against carrier at full open, gap 0.000 mm and no overlap;
    1 mm short of full open, gap 0.781 mm; 1 deg past full open, overlap 35.91 mm3. Nothing new in the
    five-opening overlap list. arm.py: all 8 poses clear.
    Looked at renders/grip_open_stop_top.png and grip_open_stop_iso.png (views/gripper_stop_view.py).
  - Not done / open: no stop at the closed end; nothing sized for load (hand sum: about 95 N per side and
    3 MPa at 5.5 N.m); the TPU covers and the gussets both act at 105 mm nominal, which touches first is
    not known; it is a hard stop, and nothing limits the speed or torque the motor meets it with.
- 2026-11-27, simulation model (branch mujoco-sim; requirement docs/changes/2026-11-27-mujoco-sim-requirement.md,
  docs/adr/0001). Owner: joint ranges J1 -210..210, J2 0..180, J3 0..270, J4, J5, J6 -90..90 deg, "where 0 is the
  rest position"; a URDF / MJCF; accepted when it opens in MuJoCo and runs a simple simulation such as pick and place.
  Done unattended: everything else here was ASSUMED, not decided by the owner.
  - `sim/build_model.py` writes sim/le_pipe.xml, scene.xml, pick_place.xml, le_pipe.urdf and the meshes from arm.py.
    The CAD (params.py, parts, checks) is unchanged.
  - Joint value 0 = pose 'rest': q2 = s2 - 90, q3 = 180 - s3, others equal (ASSUMED reading of "rest position").
  - Masses as checks/loads.py; position servos with the gains of lib/*_spec.json and the motors' peak torque as
    the limit; RS00 rotor inertia 0.004 kg.m2 ASSUMED (not in its spec); gripper 40 N per jaw and 0.2 m/s ASSUMED.
  - Gripper: slides for the jaws, crank and rods held to them by constraints (quartic fit of the slider-crank,
    0.08 mm). URDF: mimic joints, crank up to 8 deg and rods up to 18 deg off.
  - Collision: 340 convex pieces; pads as boxes 0.5 mm proud of the face (drawn flush), friction 1.5 ASSUMED.
  - sim/checks.txt (sim/verify.py): link frames equal params.frames in the 8 poses and 300 random joint sets,
    MJCF and URDF; ranges read back as given; moving mass 2983.8 g (loads.txt 2984); no contact between arm parts
    in any of the 8 poses; each pose held under gravity, worst torque 14 % of peak (J2 in 'work', 6.0 N.m), droop
    without feed-forward up to 1.4 deg (J2 in 'work'); each joint reaches both ends of its range; gripper opens
    and closes with the linkage within 0.8 mm while moving.
  - sim/pick_place.txt (sim/pick_place.py): 40 mm, 50 g cube carried 321 mm, set down 0.1 mm from the mark, arm
    back at rest; worst torque 13 % of peak. Video sim/renders/pick_place.mp4.
  - Found on the way: pose 'folded' puts the gripper 120 mm below the board the base stands on (the CAD clash
    check has no floor). Top-down grasps only reach to about 0.36 m from the J1 axis at 110 mm height.
  - Not done / open: nothing compared with hardware; no friction, backlash, speed limit or torque-speed curve
    (a step command drove J3 into the fold fast enough to overshoot its stop by 4 deg and wedge the wrist
    against the upper arm; commands must be ramped); cables and plugs not modelled; rotors do not turn.
- 2026-11-28, showcase motion (branch mujoco-sim; docs/changes/2026-11-28-showcase-motion-requirement.md). Owner:
  "a motion that can show off all 6 dof". `sim/showcase.py`: each joint to both ends of its range in turn, then the
  fingertips held on one point while the tool runs round a 20 deg cone (all six joints, 35 .. 73 deg of swing each),
  then a level 160 mm circle with the tool straight down. sim/showcase.txt: all checks pass; no contact; worst
  torque 26 % of peak (J2); fingertips within 0.2 mm of the point. Video sim/renders/showcase.mp4. Model unchanged.
  The order, speeds (110 deg/s at most), the point and the cone were ASSUMED, not the owner's.
  - Found on the way: with the tool near straight down, J5's +90 deg end and the +/-90 deg of J4 and J6 leave
    little room for the cone. Closest joint to an end of its range, by the IK over one turn: 60 mm up and 200 mm
    out, 10 deg to spare at a 20 deg cone, 5.6 at 25, 1.1 at 30; 240 mm out, 6.8 at 20 and 1.3 at 25; at 100 mm
    up only 20 deg at 200 mm out (0.4 to spare); nothing at 140 mm up. Cones about an axis tilted 30 .. 60 deg
    forward: three cases solved, each with the joint values jumping 20 deg or more between neighbouring points.
  - Straight arm laid back (J2 = 0, J3 = 180) is not used: by hand sum from params.py the forearm axis is then
    about 50 mm above the board with the camera mount on its underside. Not run.
  - `pick_place.Arm.command` can also feed forward the servos' damping term (used by the showcase only).

- 2026-11-24, cap screws only (owner: "i notice we have several counter sunk screwheads. i want hex head only";
  branch explore/hex-head-screws, docs/changes/2026-11-24-hex-head-screws-requirement.md):
  - Owner: ISO 4762 socket head cap screws in round counterbores (as forearm_j4_cap); heads stay flush, the parts
    get thicker and their neighbours follow; the motors' own factory countersinks stay. No countersunk cutter is
    left in parts/.
  - base_sleeve flange 3.5 -> 5.0 mm (J1_SEAT_T, as J4_CAP_T): 6 x M3x6 (was M3x8 countersunk), 3.2 mm
    counterbores, 1.8 mm under the heads, 4.2 mm into the stator; rim scallops kept. j1_spacer 6.5 -> 8.0; fork
    floor head sink 4.0 -> 3.5 and J1 rotor screws M3x16 -> M3x18 (still 4.5 mm into the rotor). J2 axis
    116.3 -> 117.8 mm.
  - Upper-arm side plates 6 -> 8 mm (links.UA_PLATE_T; every other PLATE_T stays 6). Motor plates: 6 x M4 cap
    screws, 4.2 mm counterbores, 3.8 mm under the heads (countersunk had 4.0 under the cone). Pivot plates: 4 x M3,
    3.2 mm counterbores, 3.3 mm under the heads behind the 1.5 mm rear-cap pocket; plate at the clamp screw's
    insert 5 -> 7 mm. PIVOT_IN 36.3 -> 38.3: turret fork 88.6 -> 92.6 mm across, j2_spacer 5.7 -> 7.7, elbow
    plates and the J4 cup's seats 2 mm further out each side, elbow hub 2 mm longer. The long M4s through the
    fork into J2 and the M4s through the elbow drive plate into J3 are 2 mm longer (lengths not listed before).
  - grip_carrier ring 4.6 -> 6.1 mm (gripper_mech.GRIP_LIFT = 1.5): 8 x M3x8 cap screws, 3.2 mm counterbores,
    2.9 mm under the heads (same as the countersink's straight part). Everything above the ring is 1.5 mm higher
    (GRIP_RAIL_SEAT 12.6 -> 14.1): crank, rods, rail, carriages, blocks, fingers, end covers. The ring is 25 mm
    radius (was 23, flush with the motor) and its bore 16.5 (was 17.5) so each counterbore keeps about 1.3 mm of
    wall both sides. J5 axis -> fingertips 236.1 -> 237.6 mm.
  - Checked: arm.py all 8 poses clear (0 clashes); body, dovetail, d405, j4_elbow, j5_fit, joint, roll,
    rest_contact, assembly, j6_sweep checks rerun, no failures (j6 sweep: 0 clashes); a 5.5 x 3 head at each of the four sites cuts nothing
    (scratch check). views/gripper_mech_view.py: overlap list and open stop numbers as before (grip_crank /
    el05_grip 12 .. 113 mm3, pre-existing). loads.txt: moving mass 2984 -> 3029 g, payload at J2 0.82 -> 0.81 kg.
  - Second round (owner: "for all the dovetails, the screw caps on the plates should be flushed in also"): the
    four M3 lock screws of every dovetailed part now sit in 5.8 x 3.2 mm counterbores flush with its outer face:
    upper-arm side plates (4.8 mm under the heads), elbow plates (2.8), roll legs of forearm_roll_end_j4 and
    wrist_j5_bracket (2.3; owner: no thickening). The screws move in to x = +/-12.6 (were 13.5; owner chose 12.5, 12.6 so dovetail_check's 1.5 mm hole-to-socket minimum holds) so each
    counterbore keeps 1.5 mm of wall at the 34 mm foot's edge; body holes, nut pockets and the J4 cup's holes
    follow, 1.54 mm of body between hole and socket. Each screw is 3.2 mm shorter than before.
    Checked: arm.py 0 clashes; body, dovetail, j4_elbow, j5_fit, assembly checks no failures; a 5.5 x 3 head
    at the plate screws of each part type cuts nothing (scratch check).
  - Third round (owner, 2026-11-26): upper-arm motor plates get a 2 mm x 45 deg chamfer (1 -> 3 -> 2 mm on render), and an R15 fillet where the tongue meets the taper to the motor lobe (links.PLATE_NECK_R, both motor and pivot plates) round the outside
    face's outline (links.MOTOR_PLATE_CHAMFER; holes not chamfered). Upper-arm pivot plates: the 1.5 mm boss
    to the 608's inner ring is off the plate, so its outside face is flat and prints face down. The stand-off is
    a separate 12 mm ring at the bottom of the sleeve (links.pivot_ring, upper_arm_ring_j2 / _j3, one print
    twice), 2.1 mm long, pressed into a 0.6 mm recess (0.05 mm larger radius) in the plate before the arm drops
    into the fork; the clamp screw passes through it. On the sleeve itself it could not pass the 608's 8 mm bore.
    Checked: arm.py 0 clashes; dovetail and rest_contact checks no failures; loads payload 0.81 kg.
  - Fourth round (owner, 2026-11-26): upper-arm body is now a straight 55 x 55 mm box (UA_BODY_T = UA_BODY_W = 55,
    no waist; was 46 x 57.6 at the seats narrowing to 46 x 46 in the middle). Each RS10P's 59.1 mm barrel is
    centred on Y = 0 (RS10P_STATOR_Y = -29.55, was -28.8) and cups 2.05 mm into each 8 mm side plate (58 mm bore:
    1.75 mm left under the M4 heads on the motor plate, 2.75 mm under the M3 heads on the pivot plate, 3.5 mm radial
    rim round the 57 mm barrel). Upper-arm plate tongues widen from 34 to 43 mm (UA_HW = 21.5) to stay edge-to-edge
    with the R6 body corners; lid widens from 32 to 41 mm. PIVOT_IN moves in from 38.3 to 37.0 (turret fork 90.0 mm
    wide, forearm_j4_mount 74.0 mm, j2_spacer back to 5.7 mm). Forearm stays 46 x 46.
    Checked: arm.py 0 clashes; body, dovetail, j4_elbow, rest_contact, j6_sweep checks 0 failures/clashes;
    moving mass 3030 g, payload 0.81 kg.
  - Not done at the merge into main (2026-11-29, owner): renders/ and exports/ still show the arm before this
    whole entry and the next one; README numbers other than wrist-to-fingertips not revisited.

- 2026-11-29, forearm turning body 55 x 55 (owner; branch explore/forearm-55 on top of explore/hex-head-screws;
  PROTOTYPE, judged on renders):
  - forearm_body: 55 x 55, straight, the upper arm's section (was 46 x 46). FA_BODY_T / FA_BODY_W.
  - End pieces' legs stand outside the body now (were inside the 57 mm circle): 5.55 mm thick (5.5 before; owner:
    not to be compromised; 6.0 drawn first), 43 mm wide (34), 2.35 mm under the M3 heads. forearm_roll_end_j4's
    plate is 55 x 66.1.
  - wrist_j5_bracket: the floor's underside starts on the body's own section (R6 corners included) and opens out
    at 45 deg all round to the walls (BR_BLEND_H); before, it rounded in to the legs' width. Legs level with both
    walls (owner): +Y wall 6 -> 7 mm (WALL_POS_T), so the J6 carrier's bearing leg is 1 mm further out and J5's
    four rear-cap screws 1 mm longer; the walls' edge bevel is filled across the top of each leg. R3 fillet each
    side of a leg where it meets the blend, built as a prism along Y (a kernel edge fillet fails there). No R3
    foot fillets on this part's legs any more (the J4 end piece keeps them).
  - Checked: arm.py 0 clashes, j6 sweep 0 clashes, j5_fit, assembly, dovetail, body checks no failures, all before
    the bevel fill and the R3 fillets went in. loads, rest_contact, j4_elbow, d405, joint, roll checks not rerun
    on this branch: their .txt files are from before the forearm change.
  - Open: the J4 end piece still has a ledge beside its legs (plate wider than the body); the inside of both
    bodies (ribs, three cable openings per end, lid short of the ends) is as before, owner wants it redone.

- 2026-11-29, finger with a solid core (owner: "still not very satisfied" with the gripper, "just the looks on
  the finger and maybe the mounting block", then "i dont like how thin the connection between the face and the
  base is"; branch explore/finger-looks, docs/changes/2026-11-29-finger-solid-core-requirement.md):
  - Six looks were drawn on the mechanism and shown as renders (not kept). A blade + fin, B one-piece jaw with
    a curved fin, C open frame: rejected, all thinner. Then, after the Maker Arm, YAM and SO-101 jaws (owner's
    references; all join the face to the base with a full-depth body): D solid core, E A-frame, F one-piece
    solid wedge. Owner: D ("still the cleanest"). E needs four bores through its back member, F four bores for
    the carriage screws and a rod pin from below.
  - grip_finger now: the 11 mm slot down the back is gone, so the core is solid, 25 mm wide and as deep as the
    block at the foot. The 15 mm root fillet and its four screw-head pockets are gone. Each side has one 3 mm
    fillet between the face plate's back and the core's side, centred on the front screw (owner: "just one
    nice fillet instead of this fillet + hole cutout"; 3 mm is the head's room and the largest that clears the
    head with the face plate 7.25 mm thick and the core 25 mm wide). The 45 deg chamfer starts at the finger's
    underside and reaches the gripping face 5 mm up (owner: "start from the bottom"; 3.2 .. 8.2 mm before).
    The two rear corners are rounded 3.5 mm over the whole height.
  - Unchanged: block, screw positions, pad, tip, taper, length, gripping face plane, linkage, opening.
  - Accepted: the finger's front corners are square down to the block, whose corners are rounded, so each
    overhangs it by 1.45 mm (the ledge was halfway up the foot before). Squaring the block's front corners was
    offered and not taken up.
  - Checked: views/gripper_mech_view.py at five openings, on the branch (base 9220f85) and again on main after
    the merge (with the 1.5 mm lift and the counterbored carrier): nothing involving the fingers; only
    grip_crank / el05_grip, 12 .. 113 mm3, as before.
  - Not done (owner: skip the renders and the clash checks, merge): arm.py's clash list, j6_sweep_check,
    d405_check; checks/loads.py (loads.txt and the README's payload and moving mass are for the old, lighter
    finger); export_arm.py (exports/stl/grip_finger.stl and the STEP hold the old finger).
  - Renders: grip_finger_sheet.png, grip_mech_open_iso.png and the ten arm_*.png were redone on the branch's
    base, 9220f85. They show the new finger on the arm as it was before the cap-screw and 55 x 55 changes;
    of the ten only arm_home_gripper_open_iso.png was looked at. renders/ was already behind main in the same
    way before this merge.
- 2026-11-29, simulation rebuilt on the new body (owner: "rebase on top of new main, and rerender all of these").
  mujoco-sim rebased onto main d0fd7de (55 x 55 bodies, cap screws, solid-core finger); no conflicts. `sim/` rebuilt
  with build_model.py: 56 parts (the two pivot stand-off rings are new), 342 collision pieces. All of sim/checks.txt,
  pick_place.txt and showcase.txt pass again; stills, both videos and the viewer screenshot redone. No script
  changed but for the mass check below.
  - Moving mass 3083.0 g (2983.8 on the old body). Of that, 3030 is what loads.txt already has (upper arm and
    screws); the parts that differ from loads.txt, in whole grams: forearm_body 104 (80), wrist_j5_bracket 69 (59),
    forearm_roll_end_j4 37 (31), fingers 32 each (27), forearm_lid 12 (8).
  - checks/loads.txt on main is OLDER THAN THE CAD: it says 3030 g moving; last written at fa137aa (2026-11-26),
    before the 55 x 55 forearm and the finger. loads.main() run on this CAD (file not rewritten) gives 3083 g and
    J2 in 'reach' 8.83 N.m unloaded -> 0.78 kg payload (file: 8.62, 0.81). Left for the owner: rerun checks/loads.py.
    sim/verify.py now checks the model's mass against the sum over the CAD's parts (build_model.py writes it to
    model_info.json) and prints a note when loads.txt disagrees; before, it compared with a number typed in from loads.txt.
  - With the heavier forearm: holding 'work' takes 6.22 N.m at J2 (was 6.01), 15 % of peak; showcase worst 27 % (26).

- 2026-11-30, arm bodies: inside redone (owner, from the inside renders: too many cable openings, lid short of
  the ends, ribs to be redone; branch explore/body-inside, docs/changes/2026-11-30-body-inside-requirement.md):
  - Owner: both bodies; "the upper and forearm should be the same thing, but just with a different lenght
    variable"; no special case for the J4 end ("the J4 joint part already handles that"); seats 40 mm on both;
    lid full length; all three openings kept at every end, "all the same shape and size"; three lengthwise
    ribs, 15 mm asked for, then "lets try 7mm for all 3 first" (15 mm stood in front of the lower nuts); then
    "ever so slightly enlarge the dovetail and move the screws to the sides". On the renders: "lgtm".
  - links._body(z0, z1) builds both: upper arm 160 mm, forearm 114.4 mm. Waist, S-curves, end_open and the
    per-seat screw rows are gone. Seats 40 mm (upper arm 45, forearm 36 before), screw rows 7.5 and 32.5 mm
    from the end on both (the forearm's near row was at 11.5). The four upper-arm plates' tongues are 40 mm;
    the J4 end piece's and J5 bracket's legs are 40 mm.
  - Openings: 20 x 24 mm, R3, in end wall, floor and lid at all four ends (end wall 30 x 26 and slots 14 x 24
    before; the forearm's J4 end wall was closed). 20 x 24 is not the owner's figure: the lid's end screw
    bosses limit the lid opening to about 20 wide. No plug or cable is modelled.
  - Lid: end face to end face, its panel on the end walls. The ledge it lies on was cut 1 mm too deep on main
    (the lid sat on its screw bosses only); now level with the panel's underside. Lid screws 20 mm from each
    end and at mid length.
  - Ribs: three lengthwise on the floor, 2 x 7 mm, at y = 0 and +/-12; the centre one stops at the floor
    openings (they lie on the centreline), the side ones run end wall to end wall. Cross ribs 2 x 4 mm on
    floor and side walls at 13.3, 26.7 and 40 mm from each end, evenly spaced between the seats.
  - Dovetail on the two bodies: 4.3 deep, 12 at the root, 20.6 at the tip (4 / 10 / 18 before); plate screws
    at x = +/-16 (12.6 before). Figures not the owner's. The renders the owner saw had 4.5 deep; that left
    1.85 mm between socket floor and nut pocket floor (dovetail_check wants 2.0), 4.3 leaves 2.05. The J4 cup
    and the elbow plates keep 4 / 10 / 18 and 12.6: on their 34 mm feet the heads already keep only 1.5 mm
    of wall. So the arm has two dovetail sizes.
  - Known: with the screws at +/-16 the lower nut pockets are 4.2 to 10.8 mm above the floor (7.6 to 14.2
    before), their lower half level with the 7 mm side ribs 5 mm in front of that wall. Shown to the owner
    with three ways out; not taken up.
  - Checked: checks/body_check.py (rewritten) 82 ok, 0 failures; checks/dovetail_check.py (updated) 79 ok,
    0 failures. Not run: arm.py's clash list and every other check; their .txt files are for the old bodies.
    renders/ and exports/ not redone (they were already behind main).
- 2026-12-01, simulation rebuilt on the elbow housing (owner: "rebase onto main and rerender the animations").
  mujoco-sim rebased onto main 2a8b9b3 (body insides redone, one-piece elbow housing, J4 22.6 mm further back); no
  conflicts, no script changed. `sim/` rebuilt: 54 parts, 320 collision pieces, moving mass 3160.6 g (loads.txt
  3161: it is current again). sim/checks.txt, pick_place.txt and showcase.txt all pass; holding 'work' takes
  6.26 N.m at J2 (15 % of peak), showcase worst 27 %. Both videos, the stills and the viewer screenshot redone.

- 2026-12-02, arm bodies: 48 mm section, plug room at J2 / J3, lid tabs, sunk lid screws (owner, with the printed
  bodies in hand; branch body-48 on main 754de74, docs/changes/2026-12-02-body-48-requirement.md):
  - Owner's question: does a 10 mm bent XT30 (2+2) fit between J2 / J3 and the body. No: the body's end was 1.5 mm
    from the barrel and the socket that faces the body points at the solid seat wall beside the end opening
    (measured on main: the lib's plug keep-out overlaps upper_arm_body by 339 mm3 at each end).
  - Owner: body as thick as the tongue (43 asked; the plate-screw nuts at x = +/-16 do not fit inside a 43 mm body;
    "meet in the middle"; 48 chosen of 47 / 48 / 49). Corners square under the tongue, R6 only between the seats,
    fading out at the tongue's end and "blend into the tongue's corner fillet". Both bodies; J4 end piece's plate
    and the J5 bracket's legs 48 too. Plug: body ends move back, links stay 220, end opening stays centred. Lid
    reaches down each end wall to the opening ("not a hole but a u shape" with the lid off). Lid screws moved in,
    heads sunk flush, gentler slopes under the bosses.
  - Section 48 (X) x 55 (Y), cavity 40 deep. Tongues and legs 48 wide (were 43). Screws and dovetail unchanged;
    nut pocket 0.71 mm from the floor and from the lid's plug; head counterbore 5.1 mm from the tongue's edge.
  - Fade: over the last 6 mm of each seat the edge radius is 6 - sqrt(36 - t^2), so the fillet's edge on the side
    face is the arc of the tongue's R6 end corner. Built as lofted cutters (links._edge_cutters); it starts at
    R0.015, 0.42 mm into that stretch. A crease runs across each fillet at the tongue's end.
  - Upper-arm body ends 41 mm from the J2 / J3 axes (28.5 + 10 plug + 1.5 + 1; the last 1 is not the owner's):
    body 138 mm (was 160), plates 11 mm longer in the neck. Forearm body 140.5 mm, unchanged in length.
  - End walls: opening is a U, 20 wide; the lid has a 19.7 x 4 mm tab 10 mm down each end wall. The tab hangs from
    the 4 mm strip of lid panel between the body's end and the lid's own opening.
  - Lid screws at y = +/-14.5 (were 16.5), counterbore 5.8 x 3.2, a 1 mm pad under the lid at each (1.8 mm under the
    head), bosses 1 mm lower, undersides 30 deg off the side wall (were 45; 30 is not the owner's figure).
  - Side ribs: an 8 mm gap beside each lower nut. The end gaps start inside the end wall, so the side ribs now
    start 11.5 mm from each end.
  - J4 end piece: plate 48 x 66.1 with square corners, no fillets at the legs' feet (legs as wide as the plate).
    It covers 1108 mm2 of the thrust bearing's upper washer (1162 before): the 52 mm washer stands 2 mm past the
    plate on the floor and lid sides. J5 bracket: lower edges chamfer 4.5 mm in to the body (1.0 before); the blend
    under its floor is mitred, not rounded, at the corners.
  - Checked: body_check (rewritten) 138 ok, 0 failures, including a plug box on J2's and J3's body-facing sockets:
    2.50 mm to the body, 1.05 mm to the pivot plate. dovetail_check 64 ok, 0 failures. arm.py 0 clashes.
    j4_elbow_check 0 overlapping pairs. roll_check, rest_contact, assembly_check, joint_check run (exit 0; their
    .txt unchanged). loads: moving mass 3157 g (3173), payload at reach 0.77 kg. Plug footprint (16.5 x 6.5) is
    the spec's, unverified; the cable's path from the plug to the centred U (about 13 mm sideways) is not modelled.
  - Later the same day (owner, on the renders: the end-wall U has only two rounded corners, "looks neater"; the lid
    and floor openings to match): their two corners nearer the body's end are square, the other two keep R3.
    body_check 146 ok, 0 failures; nothing else rerun (material only removed).
  - Later again (owner: more plate under the J4 end piece's six rotor screws, without a second body shape): the end
    piece's plate is 8 mm (links.J4_JOINT_T, was 6): 4.8 mm under the heads' counterbores (was 2.8). Forearm body
    138.5 mm (was 140.5), J3 to J5 unchanged. The six M3 rotor screws need to be 2 mm longer. Four of the six heads
    are still covered by the body's end wall: the end piece goes on the rotor before the body. Rerun: body_check
    146 ok, dovetail_check 0 failures, j4_elbow_check 0 overlapping pairs, roll_check, elbow_housing_mass. Not
    rerun: arm.py's clash list, loads (loads.txt is for the 6 mm plate), the others.
  - Not done: j5_fit, j6_sweep, d405 checks; renders/, README, exports/.
- 2026-12-04, one fastener table, every screw declared, BOM checked in code (owner; branch fasteners on main c70de15,
  docs/changes/2026-12-04-fasteners-requirement.md and -plan.md):
  - Owner: "unify the bore sizes"; screw lengths "checkable/verifiable that they fit". Owner's sizes: M3 hole 3.1,
    M4 hole 4.1, M3 cap-head counterbore 5.8, M4 7.2 (one each, no tight or loose variants); M3 heat-set inserts 4.0
    outside, bore 3.8; inserts 3 / 5 / 8 mm long; screws 6 / 8 / 10 / 12 / 18 mm long. Not the owner's: counterbore
    depths 3.2 / 4.2, nut pocket 5.7 x 3.0, insert bore = length + 0.5 with a 0.5 mm lead-in, engagement wanted 3 mm
    (M3) / 4 mm (M4), 0.3 mm from tip to the bottom of a blind insert bore, the M2 and M5 figures.
  - `fasteners.py` (top level): the size table, the cutters (clearance, counterbore, insert_bore, nut_pocket), seat()
    and the Joint record. No part file defines a screw, head, insert or nut size now.
  - Every screw hole changed: M3 3.4 -> 3.1 (the two pivot sleeves were 3.1 already), M4 4.4 (links, shoulder) and
    4.5 (gripper, gripper_mech) -> 4.1; M3 head counterbores 6.0 / 5.9 / 6.2 -> 5.8 where they were not 5.8; M4 7.6
    -> 7.2 in links and shoulder. Pad insert bores 4.05 x 6.2 -> 3.8 x 5.5; pivot clamp bores 4.6 -> 3.8; lid boss
    bores 4.0 -> 3.8. The crank's two nut pockets are hexes, 5.7 across flats, corners along the bar (were round,
    6.6 mm), same 2.6 mm depth. The disc's scallops for the ring's screw heads 6.8 -> 6.6 (heads 0.55 mm from the
    disc, 0.65 before). Positions, depths and sinks as they were. Volumes: every part valid, one solid, +0.04 to
    +3.8 % (most on the small sleeves and spacers).
  - Insert sites, plastic along the bore probed from the mouth (at the bore's edge / on its axis). Blind bores: the
    longest of 8 / 5 / 3 whose bore (length + 0.5) does not break through. The two pivot sites were through bores on
    c70de15 and stay through bores (closing them is the owner's to decide): the longest insert no longer than the
    plastic it sits in:
    - lid bosses, 6 per body: 12.6 / 15.9 mm -> 8 mm insert, bore 8.5 (was a plain 8.0 bore: 0.5 deeper, lead-in added).
    - upper-arm pivot plates (J2, J3), 1 each, from the floor of the ring's recess: 5.35 mm of plate to the motor
      cup (probed at 8 points round the bore) -> 5 mm insert in a through bore, 3.8 mm (was 4.6), with a 0.5 mm
      lead-in at the mouth. An 8 mm insert needs 2.65 mm more plate there.
    - J5 bracket's pivot boss, 1: 8.5 mm of boss and wall (probed likewise) -> 8 mm insert in a through bore, 3.8 mm
      (was 4.6), with the lead-in.
    - accessory pads, 12: the 8 over the gripper motor's barrel have 8.0 / 9.0 mm -> 5 mm, bore 5.5 (2.5 left at the
      edge); the 4 in the ring's own row have 12.95 mm and could take 8 mm, left at 5 like the rest. For 8 mm in all
      twelve the pad face would move out by 0.5 mm plus the floor wanted.
  - Declared screws (`*_joints()` beside each `*_parts()`, placed by arm.build_joints; holes are cut at the same seats,
    the bodies' wall holes and nut pockets too): 42 groups, 182 screws. A length is the shortest of the owner's five
    that meets the rule for what the screw goes into; where none does, the neighbour that can still be assembled is
    declared and checks/fastener_check.py fails on it. Nothing was resized.
  - Rule for a screw into a motor's thread, as corrected after review. (The first version of this entry took "0.3 mm
    short of the smallest depth figure" as the limit. That was wrong: it is not the makers' limit, and at the EL05
    rear cap the smallest figure is not a thread depth at all.)
    - Per motor and hole group the lib module and the spec give: where the thread starts below the hole's face, the
      maker's limit on how far a screw may go in, and the hole's floor in the STEP. Limit used: the smaller of maker's
      limit and floor. RS00 stator front 5.0, rear 3.9 (maker 4.0, floor 3.9), rotor 5.0 (floor 5.8). RS10P rotor 4.8
      (maker 5.0, floor 4.8 in the spec), stator front 4.5 (floor 5.2), rear 4.0 (floor 6.8). EL05 rotor 2.7 (floor
      2.8), stator front 4.7 (floor 4.8), rear 7.5 from the rear face (floor 10.0).
    - EL05 rear cap: the 1.7 mm in the spec's mounting_holes is the unthreaded 3.2 mm entry bore (1.8 in the lib;
      the 2.5 mm tap bore begins 2.0 below the face in the spec's non_mounting_bores). The thread is that tap bore,
      "Depth8" in the manual, screw tip at most 7.5 from the face (lib STATOR_REAR_MAX_SCREW_PROTRUSION). Engagement
      there counts from 2.0, the largest of the three figures. Everywhere else the thread starts at the face.
    - Lower limit, on the joint as drawn: thread engaged >= 3 mm (M3) / 4 mm (M4). Where the thread itself is too
      short for that (its length in the STEP, floor - start, less 0.3 mm, is under the 3 or 4), the whole thread
      less 0.3 is wanted instead. The 0.3 is the plan's figure, not the owner's and not a maker's; only the EL05
      rotor (thread 2.8, so 2.5 wanted) is that short. Upper limit, on the joint tightened: tip <= limit.
    - Tightened: the J2 and J5 spacers are drawn 0.3 mm short (SPACER_SHORT) and the screws close that gap. Those two
      joints declare it (pull_in); the check measures the air in every stack between head and hole and fails on any
      air that is not a declared pull-in. Found: 0.30 at j2_rotor and j5_rotor, 0.00 everywhere else.
    - Every screw within 0.05 mm of its own hole; a rotor's screws all at one turn of the rotor, the 0.05 mm then
      counted along the arc at the hole's radius. A seat inside the motor fails.
    - The rear-cap holes (RS00, RS10P, EL05) are not drawn in the motor models: the check finds that by probing the
      model on each hole's axis and says so on the line. For ua_rear_j2 / _j3, j5_rear, j6_rear and ring_rear the
      hole's place and depth rest on the lib's figures alone. 14 of 21 hole groups are drawn.
  - Rule for the stack under every tested screw (thread, insert, nut), added after the second review: the air along
    the screw between its seat and the thread, insert mouth or nut must equal what the joint declares, as pull_in
    (the screw closes it), gap (a fit that stays) or undrawn (bought parts not drawn); any other air fails. Lower
    limits are tested on the joint as drawn, tips and what lies behind with pull_in closed. Declared: 0.3 at
    j2_rotor and j5_rotor (SPACER_SHORT); 0.2 at the upper-arm pivot screws (the sleeve is drawn 0.2 off the
    stand-off ring, links.PIVOT_SLEEVE_GAP); 0.15 fit at ring_side (params.GRIP_FIT); at each crank pin 6.0 of
    bearings not drawn and 0.2 the nut closes (gripper_mech.PIN_LIP_GAP); at each rod pin 6.0 of bearings and the
    0.5 mm drawn between the jaw block's underside and the rod eye, with nothing in it, which the nut must close.
  - Washers: a Joint declares what sits under its head (washer); the head then stands that much above the seat and
    the shank below it is shorter by as much. Screws the part files' comments give a washer: the two upper-arm
    pivot screws (links.py: "one M3 screw with a washer clamps it"; shoulder.py step 7) and the base's four M5
    board screws (shoulder.py: "a 10 mm washer under each screw head"). Thicknesses 0.5 (M3) and 1.0 (M5) are
    from memory, not the owner's figures and not measured (F.WASHER_M3_T, F.WASHER_M5_T); the washers are not
    drawn and are tested as wide as the head. The J5 pivot screw has none ("head flush in the sleeve, no washer").
  - Results that changed with the corrected rule (lengths are in the part files; old -> new):
    - J6 rear cap (4 x M3, grip 2.8): M3x6 failing -> M3x8: tip 5.2 past the face, 3.2 in thread, passes.
    - gripper motor's rear cap (4 x M3 through the ring, grip 6.8): M3x8 failing -> M3x12: 5.2 / 3.2, passes.
    - RS10P stators at J2 and J3 (6 x M4 each, grip 1.75: the cup leaves 1.75 mm of plate under the heads): M4x6
      failing by 0.05 -> M4x6 passes: tip 4.25, limit 4.5.
    - EL05 rotors at J6 and the gripper (3 x M4 each, grip 5.5): M4x8 still passes, on the short-thread branch:
      thread 2.8 in the STEP, 2.5 wanted, 2.5 engaged (margin 0.00); tip limit 2.7 (margin 0.20). A short
      engagement, not a comfortable fit: 2.5 mm of M4 thread where 4 is normally asked.
    - J5 rotor (6 x M3, grip 13.3 with the 0.3 gap): M3x18 passes at the limit: 4.7 in thread as drawn, tip 5.0
      tightened, limit 5.0.
    - Upper-arm pivot screws (1 x M3 at J2 and at J3), with their washer counted: M3x12 passing -> M3x12 FAILS.
  - Sites where none of the five lengths fits (the check fails on each and prints what every allowed length would do):
    - J2 rotor (6 x M4 through the fork wall and spacer; grip 9.75, 9.45 tightened) and J3 rotor (6 x M4 through the
      housing's cheek and spacer; grip 9.75): limit 4.8, 4 wanted: needs 13.75 to 14.25 (J3: to 14.55) long. Declared
      M4x12: 2.25 engaged. M4x18 would go 8.55 at J2 (tightened) and 8.25 at J3, past the hole's floor.
    - J4 rotor (6 x M3 through the 8 mm end plate and spacer; grip 12.8): limit 5.0 (floor 5.8): needs 15.8 to 17.8.
      Declared M3x18: tip 5.2, 0.2 past the maker's limit, 0.6 short of the floor.
    - J5 rear cap (4 x M3; grip 3.8): limit 3.9: needs 6.8 to 7.7. Declared M3x6: 2.2 engaged, 3.0 wanted. M3x8,
      nearer in length, would go 4.2 into a hole 3.9 deep and bottom before its head seats, so M3x6 is declared.
    - Upper-arm pivot screws (1 x M3 at J2, 1 at J3; through the washer, the sleeve, the 0.2 gap and the stand-off
      ring into the 5 mm insert in the pivot plate; grip 8.8 from the sleeve's end to the insert's mouth, washer 0.5):
      needs at least 12.3 long and short enough to miss the motor behind the through bore (5.35 mm of plate).
      Declared M3x12: 2.7 mm in the insert as drawn (2.9 tightened), 3.0 wanted. M3x18 would go 8.7 and into the
      motor. Without the washer M3x12 gave 3.2.
  - Lengths against the comments: J1 stator M3x6, J1 rotor M3x18, D405 plate M3x10, EL05 rotors M4x8: the rule gives
    the same. Gripper carrier: the comment said M3x8 (5.1 past the face, limit 4.7), the
    rule gives M3x6 (3.1), which passes; comment corrected. J5 pivot screw: M3x8 (4.3 mm in the 8 mm insert;
    M3x18 would reach the motor).
  - Not declared with a length ('free:': only the head is tested; the check and the BOM show them as not tested, never
    as ok): base to board (4 x M5), camera (2 x M3), rail (8 x M2), carriages (4 x M2 each), fingers (4 x M3 each).
    Not drawn: the washers, the 683ZZ bearings the crank-pin heads and the rod-pin nuts bear on.
  - Open design gap, older than this branch (the same on c70de15): the fingers' screws have nothing to thread into.
    Each jaw block has four plain 3.1 mm holes right through it and nothing drawn to take a thread; under the block
    the two rod-side screws have 0.5 mm before the rod (no room for a nut), the two thin-side screws 4.4 mm. Not
    fixed here.
  - What the check does not prove: that a 'free:' screw fits or holds; anything about the rear-cap threads beyond
    the lib's figures; a washer's width; the strength of any joint; that no size hides in a part file under a name
    or a call its grep does not know (the count of holes cut against screws declared is the net under that); that
    the motors' real threads are where the STEP and the manuals say.
  - Not taken from the table, still in their part files: shoulder.CAP_ACCESS_R 3.4, d405_mount.CUP_HOLE_R 1.6
    (reference mesh), d405_mount.DRIVER_R 3.0, gripper_mech.FINGER_HEAD_R 3.0, gripper.NUT_R 1.8 (a position); depths
    kept by name: shoulder.ROTOR_HEAD_SINK 3.5, wrist.J5_STATOR_SINK 3.5, wrist.SLEEVE_HEAD_H 3.0,
    gripper_mech.CARRIAGE_HEAD_SINK 2.5, gripper_mech.NUT_H 2.6, both M4_UNDER_HEAD 5.5, gripper.NUT_W / NUT_T /
    NUT_HALF_H (the slot; NUT_W reads the table).
    Now read from the table: shoulder.FLANGE_HOLE_R (M5 hole 5.5), the rail screws' 2.0 mm pilot holes
    (F.M2_PILOT_D), the nut's 6.4 across corners in gripper_mech.OPEN_STOP_Y (11.5, unchanged).
  - Found on the way: checks/skeleton_check.txt and checks/loads.txt as committed on c70de15 did not match what its
    own code writes (forearm body 140.5 against 138.5; payload at reach 0.77 against 0.76 kg): both were older than
    the 8 mm J4 end plate. Regenerated here.
  - Review, 2026-12-05 (three reviewers and a verifier; the cut geometry was probed at all 205 seats against
    c70de15: only intended differences). Corrected in the check and the table: the thread rule above; rotor holes
    at one common turn, each screw its own hole; axis tolerance 0.05 (was 0.2); a Joint validates what it is into
    when made; nut joints name the part the nut bears on and are tested for it; blind or through found per bore;
    inserts and nuts guarded as M3-only; the grep gate built from the table, with sample lines it must catch and
    must pass, run every time; the BOM cross-checked against holes and bores actually cut (every screw-sized hole
    and 3.8 mm bore in the printed parts lies on a declared axis; every declared screw has a hole of its size);
    ELBOW_HOUSING = False raises instead of declaring nothing.
  - Second review, 2026-12-05: washers and the stack rule above; rotor holes on one tolerance along the arc; rear-cap
    holes reported as not drawn; thread shanks tested against the other motors; free joints shown as not tested; a
    Joint rejects fields that do not belong to its kind; the grep also covers Circle and RegularPolygon and names
    ending _AF, _W, _H, _T, _BORE, _DIA (30 sample lines), and fasteners.py says what it misses.
  - Checked, on the final code: checks/fastener_check.py: 400 ok, FAILURES: 6 (J2 rotor, J3 rotor, J4 rotor, J5
    rear cap, the two upper-arm pivot screws; under each the check lists what every allowed length would do). No
    head, shank, stack, nut, gate or cross-check line fails. After the second review only fastener_check and
    joint_check were run again (no geometry changed: all 47 part volumes identical); wrong declarations tried
    then: the sixth J4 rotor screw 0.3 deg off the pattern (fails: 0.07 mm of arc), ring_side without its fit gap
    declared (fails: 0.15 mm of air against 0.00 declared). (With the short-thread limit first written as "all of the usable thread" the
    two EL05 rotors failed too, 7 lines; that wording left no length that could pass and was replaced by the
    plan's.) Wrong declarations tried and removed: J1 stator as M3x12
    (fails: tip 10.2, limit 5.0), J5 stator as M3x6 (fails: 1.5 in thread), J1 rotor counterbore cut 5.0 mm (fails:
    head overlaps turret_fork 12.4 mm3), one of the six J4 rotor screws 10 deg off the pattern (fails: no common
    turn), into = "inserts:5" (raises when the Joint is made), a bare 3.1 mm hole added to the carrier (fails the
    gate and the holes-against-screws count).
    arm.py 0 clashes in 8 poses. body_check 146 ok, 0 failures. dovetail_check 64 ok, 0 failures (wall beside the
    J4 cup's socket 1.69, was 1.54). j4_elbow_check 0 overlapping pairs. j6_sweep_check 0 clashes. assembly_check,
    d405_check, elbow_housing_mass, j5_fit_check, joint_check, loads, rest_contact, roll_check run, exit 0.
    loads: moving mass 3163 g (3160 on c70de15's code), payload at reach 0.76 kg. roll_check at q6 = 90: the
    rotor pins' overlap with the disc 99.0 mm3 (93.8). BOM: 152 screws by size and length (M3x6 44, x8 11, x10 4,
    x12 24, x18 39; M4x6 12, x8 6, x12 12), 30 of undeclared length, 27 inserts (5 mm 14, 8 mm 13), 39 M3 nuts.
  - Not done: renders/, README, exports/ (only exports/bom_fasteners.txt is new); the owner's decision on the sites
    above; strength of any joint. Comments whose figures were not re-derived: links.BODY_SCREW_X ("head 2.6 mm from
    the edge of the 43 mm flat face"), gripper.PAD_EDGE_R ("1.9 mm of plastic stays round the insert bores").

- 2026-12-04 .. 06, rack-and-pinion gripper (owner: "prototype an alternative rack and pinion based gripper ... as low
  profile as we can, make the rack and the current slider block a unified piece, and the gripper finger itself bolt
  onto the slider on top of that block"; branches gripper-rack, gripper-rack-arm; main before it is tagged
  gripper/slider-crank):
  - parts/gripper_rack.py; the arm builds it since 2026-12-06 (owner: "use this rack block and the new head, and wire
    it to the arm"). parts/gripper_mech.py stays as the crank-slider gripper with its own rail seat height (14.1);
    params.GRIP_RAIL_SEAT is now the rack gripper's 12.4.
  - Pinion: 12 teeth, module 1.2, 20 deg, 16.8 mm over the tips (owner: not the size of the motor's face; the first
    draft was 26 teeth, module 1.5, 42 mm), 5.6 mm wide, on a 3.5 mm flange on the EL05 rotor. 3 x M4 through the
    flange outside the teeth; the screws are meant to be M4x6 low or button heads (2.5 mm into the rotor), not
    modelled. The three rotor pins' bores go through the flange (owner).
  - grip_rack_block, one print for both jaws: the block on the MGN7C carriage and the rack are one part. Top face
    22.5 x 32 mm, 3 mm over the carriage, with only the four M2 through holes. On the rack's side the body goes
    straight down to the rack's underside; on the other side it stops at a 2 mm lip beside the carriage, so the other
    jaw's rack passes under it with 6.8 mm of air (owner; a full-depth leg with a tunnel was tried and dropped). The
    rack's spine is 7.05 mm, its back flush with the block's side; the corner the rack leaves from is square over the
    full height (owner), the other three R3.5. 18 teeth. The two racks span 32 mm.
  - Finger: 32 mm wide at its foot (owner: halfway between the 24 mm rack span of that draft and the old 40 mm
    finger; block and finger the same width), 70 mm long, bolted through the block into the carriage with 4 x M2x10
    (4.8 mm of finger, 3.0 of block, 2.2 into the carriage's 2.5 mm threads). The screws sit on a flat floor in an
    open pocket 19 mm wide in the finger's back (owner). Gripping face, chamfer and flush pad as before.
  - Carrier: ring 5.0 mm (8 x M3 cap screws, 3.2 mm counterbores, 1.8 under the heads), arms 10 mm wide, rail seat
    12.4 mm above the motor's face. No walls behind the racks (owner: "dont need the blocker"; the second draft had
    them, 0.25 mm behind each rack).
  - Heights above the motor's face: finger base 23.4 mm (crank-slider 30.1). J5 axis -> fingertips 230.9 mm (237.6).
  - Checked: views/gripper_rack_view.py, 0 overlaps at 0 / 26.25 / 52.5 / 78.75 / 105 mm, pinion on the rotor with
    its pins 0 mm3, tooth flanks 0.083 .. 0.086 mm apart. arm.py: all 8 poses clear, 0 clashes, jaws closed and
    open. j6_sweep_check: 0 clashes. d405_check rerun: mount and screw numbers unchanged; camera axis 34.9 mm from
    the tool axis at the fingertips (33.1). loads: moving mass 3128 g, payload at reach 0.80 kg; loads.txt before
    this (3157 g, 0.77 kg) was for the 6 mm J4 end plate, so the difference is not the gripper's alone.
    rest_contact rerun: gaps unchanged (5.50 mm J5 bracket to the J2 plates; folded, grip_ring 4.85 mm from the base).
    export_arm rerun: 25 STLs (grip_pinion and grip_rack_block new; grip_crank, grip_rod, grip_jaw_block removed)
    and arm_home.step. Whole-arm renders (views/clean_*.py, 2400 x 1600, --distance 1150, white) and
    renders/grip_rack_*.png (1600 x 1200, white) redone; the crank gripper's renders removed. README updated.
  - Not rerun: body, dovetail, j4_elbow, j5_fit, joint, roll, assembly checks, elbow_housing_mass, export_wrist
    (none of them builds the gripper mechanism).
  - Not checked, not sized: tooth and rack strength (the 125 N / 417 N the check prints is rotor torque over the
    pitch radius, 1.8 / 6 N.m, with no losses); how far the racks are pushed off the pinion under load now that
    nothing backs them; the block's 3 mm top plate under the finger's bending load; print orientation of any part.
- 2026-12-06, fewer screw lengths; rack gripper on the fastener table (owner; branch fasteners rebased onto main
  62a41b5, which builds the rack-and-pinion gripper):
  - Owner: "squash bugs of this kind" (one kind of joint with different or non-fitting screws because of the plastic's
    thickness); "dont need to force everything into the same length and diameter"; "minimize the number of different
    lengths"; "with these changes we should only need x6 x8 x12 and x16 screws"; that set is "not hard and fast rule,
    but bringing it down with smart material accounting is nice"; M4 needing three lengths "cant quite be helped".
    "fuck the d405 mount (we dont count them)". "make the upper arm pivot screws m3x12" (they are, since the ring's
    recess went). "make the J6/gripper screws M3x16". "remove the 2 slider crank screws (newly merged rack n pinion
    design on main supercedes these)". Upper-arm plates: "lets not [sink the heads deeper]. lets make them x16
    instead".
  - Allowed lengths for M3 and M4 in fasteners.py: 6 / 8 / 12 / 16 (were 6 / 8 / 10 / 12 / 16 / 18). M2 has its own
    set, 10 only (not the owner's: it is what gripper_rack.py states for the fingers).
  - Screws only, no plastic changed: upper-arm plates M3x18 -> M3x16 (16 screws; tip 2.3 mm past the nut, 1.7 mm
    into the body's cavity, touching nothing); J4 rotor M3x18 -> M3x16 (3.2 mm in thread; M3x18 was 0.2 past the
    maker's limit).
  - With a change to plastic (none of these three figures is the owner's):
    - J1 rotor M3x18 -> M3x16: heads sunk 4.4 mm into the fork floor (shoulder.ROTOR_HEAD_SINK, was 3.5): 4.6 mm of
      floor under them (5.5), 3.4 mm in thread (limit 5.0). 4.0 would have given exactly the 3.0 wanted.
    - J2 and J3 rotors M4x12 (no fit, 2.25 mm in thread) -> M4x16: heads sunk 2.2 mm (links.RS10P_ROTOR_HEAD_SINK,
      was 4.2) in the fork's -Y wall and the elbow housing's drive cheek: 5.8 mm of wall under them, stack 11.75,
      4.25 mm in thread, tip 4.55 (J2, tightened) and 4.25 (J3) against a limit of 4.8. The 4 mm heads stand 1.8 mm
      proud of the outside faces. Proud heads placed in 90 poses (params.POSES, q2 -90..90 at q3 0 / 90 / 180, q3
      0..180, folded and rest with q4 and q5 turned): nearest part that is not in the screw's own stack is
      wrist_j6_carrier at 12.2 mm (rest, q4 270, q5 90). This item is the agent's reading of the owner's list (M4x16),
      not his word.
    - ring_side (3, ring to disc) M3x18 -> M3x16: the disc's nut slots 2.0 mm further out (gripper.NUT_R 3.8, was
      1.8: "as close to the centre as they go", owner, 2026-11); the ring is untouched (sinking the heads 1.7 mm
      deeper instead would have left 1.45 mm of ring under them). Grip 13.3, tip 0.3 past the nut. Walls in the disc
      round a slot: 1.39 mm to an M4 head recess, 2.65 to a pin hole, 2.94 to an M4 hole, 3.73 to the next slot.
  - D405 mount: its joints stay declared and tested (counted=False), outside the allowed lengths and the BOM's totals,
    under "accessories, not counted": 4 x M3x10, 2 x M3 to the camera. The 12 pad inserts stay counted (in the ring).
  - Rack gripper (parts/gripper_rack.py) on the table: M3 holes 3.4 -> 3.1 and counterbores 5.9 -> 5.8 in the carrier,
    M4 holes 4.5 -> 4.1 in the pinion, M2 unchanged; holes cut at seats. grip_carrier +52.1 mm3, grip_pinion +28.4,
    nothing else. Walls: 1.35 mm each side of the carrier's counterbores (1.30); M4 hole to the flange's edge 0.95
    (0.75); rack over the button heads 0.3, unchanged. Declared: carrier_stator 8 x M3x6 (4.2 mm in thread, limit
    4.7); pinion_rotor 3 x M4x6 button head (2.5 mm of a 2.8 mm thread: the short-thread case, as the J6 disc's);
    finger_a / _b 4 x M2x10 each through finger (4.8) and block (3.0) into the carriage (2.2 mm in thread, 2.0
    wanted, 0.3 from the hole's floor; the carriage's 2.5 mm depth is the lib's figure "as I remember", not checked
    against the catalogue); rail 8 x M2, no length in the file, free. Button head: 2.2 tall is the file's figure,
    7.6 across is ISO 7380's from memory (F.M4_BUTTON); at 7.6 it reaches 0.8 mm past the flange's edge (91 % of the
    ring under it is on the flange) and stays 0.7 mm inside the carrier's bore.
  - The crank-slider gripper (parts/gripper_mech.py) is not part of the arm: its screws left the check and the BOM. The
    file still builds and takes its sizes from the table.
  - Lengths in use after this: M3 6 / 8 / 12 / 16; M4 6 / 8 / 16 (and M4x6 button head); M2 10. Outside 6 / 8 / 12 /
    16: only the D405 mount's M3x10 (not counted) and the screws of undeclared length (board M5, rail M2, camera M3).
    M4x8 remains at the J6 disc (3, EL05 rotor): no plastic was changed to remove it.
  - Checked, on the final code: checks/fastener_check.py 353 ok, FAILURES: 0 (the first time; the J6 disc's and the
    pinion's M4 screws pass on the short-thread rule, 2.5 mm engaged, margin 0.00). arm.py 0 clashes in 8 poses.
    body_check 146 ok, 0 failures. dovetail_check 64 ok, 0 failures. j4_elbow_check 0 overlapping pairs.
    j6_sweep_check 0 clashes. assembly_check, d405_check, elbow_housing_mass, j5_fit_check, joint_check, loads,
    rest_contact, roll_check run, exit 0. loads: moving mass 3132 g, payload at reach 0.80 kg (with the rack
    gripper). joint_check: ring screw heads 0.55 mm from the disc, as before. Proud heads: above.
  - Volumes, against the rebased branch before these changes: turret_fork +228.2 mm3 (six M4 counterbores 2 mm
    shallower, six M3 ones 0.9 deeper), forearm_elbow_housing +330.2 (six M4 counterbores 2 mm shallower),
    grip_j6_disc +45.3 (three radial holes 2 mm shorter), grip_carrier +52.1, grip_pinion +28.4; the other 55 parts
    unchanged; all valid, one solid each.
  - Not done: exports/stl, exports/step, renders/, README; nothing in the rack gripper's design beyond its hole
    sizes; the owner has not seen the proud heads, the 4.4 mm sink or the moved nut slots.
- 2026-12-06 / 07, J2 end stops on the turret fork, fork outline, 80 mm base (owner: "add the blocking tiles on the
  upper arms to ensure that the J2 limits is 0..180 physically. this holds the arm in place when it is unpowered";
  branch explore/j2-stops; PROTOTYPE, judged on renders; docs/changes/2026-12-06-j2-stops-requirement.md):
  - Angles: the owner's, 0 = rest pose (J2 0 .. 180 = q2 -90 .. +90 in params.frames). That mapping is on the
    mujoco-sim branch, not on main.
  - Where (owner, in turn): tiles bolted on the J2 plate tongues; then "what if we put it on the shoulder Y socket
    instead"; then, on the agent's "integral stops need overhangs on the fork print": "can be designed with no
    overhangs". Built: four pads on turret_fork, one piece with it, one per corner. Direct PETG contact, 0.0 mm at
    0 and at 180 deg (owner). The upper arm's parts are unchanged; J2 and J3 plates stay one print.
  - Pads: blocks standing on the fork's floor inside each wall, x = 22 .. 39 mm from the J2 axis, |y| = 27.5 .. 37,
    every side vertical (fork assumed printed floor down; not recorded before). Their tops are a plane at 12.82 deg:
    at either limit the sloping flank of each J2 plate, between its round end and its tongue, lies on it. Not the
    tongue's edge, as first proposed: since the 48 mm bodies that edge starts 42.7 mm from the axis.
  - Fork (owner, on the renders, several rounds): floor 78 x 90 (was 57 x 90), corners R3; walls stand on the floor's
    full length and cover the pads from the side; outer edge of each wall rounded R3 from the floor up and over the
    top (R6 first: "quite something"). Wall outline: "bell" (owner, picked from four drawn side by side: tangent,
    tombstone, ellipse, bell; shoulder.FORK_ARCH, views/fork_arch_view.py; the other three are still in
    shoulder._stop_wall): the R21 round end, a hollow R18.5 arc out to each end, R6 corners. The pads are cut to
    that outline (owner: a pad's corner showed past the wall), which takes 2.3 mm off each pad's 17 mm top.
    Floor thickness 9 mm and the six rotor screws are unchanged.
  - Known: on the drive wall the six M4 head recesses (to 17.3 mm from the axis) break into the R3 edge of the
    R21 round end. Owner saw it on the renders; left.
  - Base (owner): sleeve 80 x 80 outside (was 65.3), corners R3 (were 11), "to align the screw holes with 8020
    profiles" (20 mm slot pitch). Foot 80 x 160 x 8 (was 65.3 x 100 x 6). 12 x M4 cap screws, heads sunk 3.2:
    each side the two beside the rib, 60 apart and 10 from the foot's long edges, and a row of four 20 apart
    further out. Not the owner's figures: rows at y = 50 and 70, foot length 160, rib stopping at y = 60 (it ran
    to the foot's end; the outer row's inner screws are in line with it). An M4 cap head is 4 mm tall: it stands
    0.8 mm above the foot. The plug windows now pass through an 11.35 mm wall (was 4); no plug is modelled.
  - 'folded' pose removed from params.POSES (owner): the gripper there is inside the 80 mm sleeve.
    checks/rest_contact.py lists 'rest' only.
  - Checked (branch, before the merge): checks/j2_stop_check.py: both plates on the pads at q2 = -90 and +90,
    0.000 mm, 0.00 mm3; 0.26 mm clear one degree short; 38 and 49 mm3 cut one degree past; fork one valid solid,
    78.0 x 90.0 x 75.7, 124.3 cm3. rest_contact: 5.50 mm as before. loads: base_sleeve 263 g (114), turret_fork
    110 g (78), moving mass 3192 g, payload at J2 0.76 kg.
    arm.py (7 poses, 0 clashes) and checks/j2_range_check.py were run on the bell fork just before the pads were
    cut to the wall's outline, which only removed material (j2_range_check.txt says 37.9 cm3 added; the fork is
    slightly less).
  - Range of motion (checks/j2_range_check.py; owner's ranges J1 -210..210, J2 0..180, J3 0..270, J4 / J5 / J6
    -90..90; J2 x J3 in 10 deg steps, wrist at the ends of J4 and J5 and J6 at 0 / 90: 9576 positions; the new fork
    against the old one, so pads, wider floor and wider walls together): 381 positions come within 1.5 mm of the
    added material, all with the forearm within 50 deg of fully folded; in 373 a moving part also cuts into the
    base, the old fork or the upper arm. Left: sim J2 100 .. 120, J3 0, J5 -90 (J5 bracket, then the J5 motor,
    on the fork; at 120 and with J6 = 90 a part is also below z = 0, which means nothing on a profile), and
    J2 60, J3 40, J5 90 (a fingertip touches, 0.0 / 0.1 mm3). Shown to the owner, who then asked for the merge; whether to trim the fork for it was asked and not answered.
  - After merging main (rack-and-pinion gripper in the arm, 62a41b5) into the branch, all rerun on the merged tree
    with the final fork: arm.py 7 poses, 0 clashes; j2_stop_check as above; rest_contact 5.50 mm; loads: moving mass
    3161 g, payload at J2 0.80 kg; j2_range_check: 368 positions within 1.5 mm of the added material (37.8 cm3), 362
    of them blocked by something else as well; left: sim J2 110 .. 120, J3 0, J5 -90 (J5 bracket cuts 363 mm3 at 110;
    J2 100 is now more than 1.5 mm clear) and J2 70, J3 40, J5 90 (a finger cuts 84 mm3, with J6 = 90 its pad 109 mm3;
    J2 60 with the crank gripper). The figures in the two items above are for the branch, with the crank gripper.
  - Not done: nothing sized for load (hand sum: about 370 N on the pair of pads at the 180 deg end, no payload;
    contact about 212 mm2 per limit, not measured); nothing between the 10 deg steps, jaws closed only; body,
    dovetail, j4_elbow, d405, j6_sweep, joint, roll, assembly checks not rerun; J2's mated plug and cable between
    the +Y pads; README, renders/ and exports/ not updated.
- 2026-12-07, simulation rebuilt on the rack-and-pinion gripper and the J2 stops (owner: "rebase onto main and
  rerender both animations"). mujoco-sim rebased onto main a6f2579; no conflicts. This time the model generator had
  to change, not only be rerun; ASSUMED, not reviewed by the owner:
  - Gripper bodies: jaw_a, jaw_b, pinion (crank, rod_a, rod_b gone). Each jaw's travel is tied to the pinion's turn,
    7.2 mm per rad (gripper_rack.R_PITCH), in the MJCF by a constraint and in the URDF by mimic, both exact. The
    teeth do not collide; no backlash. conventions.py reads gripper_rack; grip_body() now fails on a part it does
    not know instead of putting it on link6.
  - Jaw damping 400 N.s/m (was 200): the EL05's rotor inertia through the 7.2 mm pinion is 87 kg at each jaw
    (5 kg on the 30.5 mm crank); with 200 the jaws overshot and were 0.7 mm off after 1.5 s. Force limit kept at
    40 N per jaw; the pinion would give 125 N at the motor's rated torque.
  - verify.py: the gripper is checked against where gripper_rack.parts() puts the jaws and the pinion; J3 is driven
    to 0 with J2 = 0, not 90: with J2 = 90 the grip ring is 2.5 mm inside the 80 mm base sleeve (the dropped pose
    'folded'). At J3 = 0 the model finds contact from J2 = 90 to 180 and none below (every 2 deg); at J3 = 10
    from J2 = 120.
  - `sim/` rebuilt: 52 parts, 318 collision pieces, moving mass 3161.1 g (loads.txt 3161), base 590.2 g.
    sim/checks.txt, pick_place.txt, showcase.txt all pass; the J2 stop pads cause no contact at J2 = 0 or 180.
    Both videos, the stills and the viewer screenshot redone.
- 2026-12-09, TCP 6-DOF animation (branch mujoco-sim; docs/changes/2026-12-09-tcp-6dof-requirement.md). Owner:
  "an animtion of JUST the arm showing off its 6 dof using the tcp at a fairly neutral pose". `sim/tcp_6dof.py` on
  `sim/scene.xml` (41.4 s, clamped C^4 quintic B-splines with analytical q/qd, loops at neutral `[0, 80, 75, 0, 50, 0]`
  deg, TCP x 316 y 0 z 197 mm, jaws 40 mm apart): Tx +/-100, Ty +/-130, Tz +/-90 mm (orientation held <= 0.10 deg),
  Roll +/-75, Pitch +/-25, Yaw +/-40 deg (TCP pinned <= 0.32 mm), then 20 deg cone + +/-25 deg roll with TCP pinned
  (all six joints swing 38 .. 91 deg, TCP within 0.40 mm). sim/tcp_6dof.txt: all checks pass, zero contacts, worst
  torque 12 % of peak. Video
  sim/renders/tcp_6dof.mp4. Model unchanged; J5 = 50 deg chosen to stay clear of the J5 = 0 wrist singularity and
  leave room for symmetric pitch/cone.

- 2026-12-07, all heat-set inserts 5 mm (owner: "we can make them all 5mm"; branch fasteners): the lid bosses' twelve
  (links.LID_INSERT_L 8 -> 5, bores 5.5 deep, were 8.5) and the J5 bracket's pivot boss (wrist.J5_PIVOT_INSERT_L 8 -> 5,
  bore still right through). Screws unchanged: lids M3x6, 4.20 mm in the insert, 1.30 short of the bore's bottom;
  J5 pivot M3x8, 4.30 in. BOM: 27 x M3 x 5, no other insert. fastener_check 0 failures, body_check 0 failures,
  joint_check and j5_fit_check run. arm.py and the other checks not rerun (material only added inside the bosses).

- 2026-12-07, J6-to-gripper joint thinned, its M4x8 folded into M4x6 (owner: "fold the x8 into x6 ... thin the joint to
  maybe about 8.5mm thick down from the current 11"; branch fasteners):
  - Disc 8.5 mm tall (11), params.GRIP_GAP_TO_J6 9.0 (11.5): the gripper motor and everything on it sit 2.5 mm nearer
    the wrist; GRIP_FACE_Z 53.0. Ring's body 7.5 tall (10). The pads are where they were from the J6 face, so they
    reach 2.5 mm further along the gripper motor; the D405 mount now ends 4.5 mm past the motor's face (2.0).
  - j6_disc_rotor: M4x6 (M4x8), 3.5 mm of disc under the heads (5.5): 2.5 mm in the 2.8 mm thread, as before, margin 0.
  - ring_rear: M3x8 (M3x12), heads sunk 5.0 mm into the ring's underside (gripper.RING_REAR_SINK; 3.2 before), 2.5 mm
    of ring under them: 3.5 mm in thread, 2.0 to the limit. With 3.2 no allowed length fits the 7.5 mm ring (M3x12
    goes 7.7 past the face, limit 7.5). 5.0 is not the owner's figure.
  - ring_side: unchanged, M3x16.
  - Lengths in use: M3 6 / 8 / 12 / 16, M4 6 / 16, M2 10.
  - Thin places, by arithmetic, not judged by any check: 0.85 mm of ring above and below each side screw's 5.8 mm
    head bore (2.1 before); 1.95 mm of disc under the nut slots; 3.5 mm of disc under the M4 heads that carry the
    gripper.
  - Checked on this code: fastener_check 0 failures; joint_check; d405_check; roll_check (q6 = 90 overlap 99.0 mm3,
    the known pin artefact); loads (moving mass 3128 g, payload at reach 0.81 kg); rest_contact; assembly_check;
    arm.py 0 clashes; j6_sweep_check 0 clashes. Not rerun: body, dovetail, j4_elbow, j5_fit, elbow_housing_mass
    (they do not build the gripper joint). No review pass. exports/stl, renders/, README not regenerated.

- 2026-12-07, upper-arm pivot screws: no washer (owner: the outer ring's press fit holds the bearing; the part between
  the bearing and the plate is the printed stand-off ring, not a bought washer). The 0.5 mm washer taken from the older
  comments ("one M3 screw with a washer clamps it") is removed from ua_pivot_j2 / _j3 and from the comments. Nothing
  clamps the 608's inner ring from outside: outer ring against the lip, inner ring against the stand-off ring; the arm's
  sideways position is set on the drive side. M3x12 now 3.80 mm in the 5 mm insert (3.30 with the washer).
  fastener_check 0 failures; no geometry changed. Not changed: the sleeve is 7.9 mm, a slip fit in the 8 mm bore
  (J5's is 8.2, a press fit).

- 2026-12-08, rebased branch `fasteners` onto `main` (`a6f2579`: J2 end stops, bell-outline fork walls, 80 mm base
  for 20 mm slot profiles; backup branch `backup/fasteners-pre-rebase-2` at pre-rebase head `a2616c1`):
  - `parts/shoulder.py`: kept `main`'s fork (J2 stops, bell walls) and 80 mm base as drawn; re-applied `fasteners.py`
    sizes, holes cut at seats, `base_joints()` / `turret_joints()`, `ROTOR_HEAD_SINK = 4.4` (J1 rotor M3x16), and
    `links.RS10P_ROTOR_HEAD_SINK = 2.2` (J2 rotor M4x16, 1.8 mm proud). The foot's twelve M4 profile screws use
    `F.M4` hole/counterbore (4.1 / 7.2, were 4.4 / 7.6; sink 3.2 unchanged) and are declared as `base_to_profile`
    (free: profile and T-nuts not drawn), replacing `base_to_board`; M5 and its washer leave `fasteners.py`.
  - All 60 parts built: `is_valid=True`, 1 solid each. Against `main`: `base_sleeve` +346.0 mm3, `turret_fork`
    +480.5 mm3 (holes and counterbores only). Against pre-rebase `a2616c1`: only `base_sleeve` and `turret_fork`
    differ (`main`'s shapes).
  - Checked on the final tree: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exited 0 — `fastener_check` 353 ok,
    0 failures (R2 grep gate 0 violations, 30/30 self-test); `body_check` 146 ok, 0 failures; `dovetail_check` 64 ok,
    0 failures; `j4_elbow_check` 0 overlapping pairs; `j6_sweep_check` 0 clashes; `j2_stop_check` both plates 0.000 mm
    / 0.00 mm3 at q2 = ±90, 0.260 mm at ±89, 38.25 / 49.30 mm3 at ±91; `j2_range_check` 360 positions < 1.5 mm to the
    ears (354 blocked by base/old fork/upper arm, 3 table only, 3 ears alone; was 368 on `main`, shift from the
    2.5 mm shorter J6-to-gripper joint); `loads` moving mass 3161 g, payload at reach 0.81 kg; `rest_contact` 5.50 mm;
    `assembly_check`, `d405_check`, `elbow_housing_mass`, `j5_fit_check`, `joint_check`, `roll_check` exit 0.
  - Fork/base head-clearance probe (9622 positions: J2 0..180 x J3 0..270 in 10 deg steps x 18 wrists, `params.POSES`,
    J1 0..180 in 15 deg steps): every approach < 1.5 mm to `j2_rotor`, `j1_rotor`, `ua_pivot_j2`, or `base_to_profile`
    heads occurs only in positions already stopped by another part/motor or z < 0. Nearest unobstructed approaches:
    `j2_rotor` 1.54 mm to `grip_rack_block_a` (6.10 mm `j2_spacer`, 7.89 mm `upper_arm_plate_j2_motor`, 12.20 mm
    `wrist_j6_carrier`); `ua_pivot_j2` 4.71 mm `grip_carrier` (6.25 mm `turret_fork`); `j1_rotor` 4.60 mm `j1_spacer`
    (8.89 mm `base_sleeve`, 18.45 mm J2 plates); `base_to_profile` 2.08 mm `grip_ring`.
  - BOM regenerated (`exports/bom_fasteners.txt`): lengths in use M2: 10; M3: 6, 8, 12, 16; M4: 6, 16; 27 x M3x5
    inserts; 35 x M3 hex nuts; plus 12 x M4 `base_to_profile` (free, length undeclared) and 8 x M2 `rail` (free).
  - Not done: `exports/stl/`, `exports/step/`, `renders/`, and `README.md` not regenerated.
- 2026-12-08, J2 / J3 pivot sleeve with collar (branch `sleeve-collar`, base `main` 4da116b; owner: the stand-off
  ring and the sleeve are one stepped part, an 8 mm pin with a 12 mm x 1.5 mm collar at one end; it goes into the
  608 from inside, then the arm drops in past it).
  - `links.pivot_sleeve` draws collar and pin as one solid, from the pivot plate's outside face to the clamp
    screw's seat: 12.0 x 8.2 x 12.0 (`upper_arm_sleeve_j2` / `_j3`, one print twice). Removed: `links.pivot_ring`,
    `upper_arm_ring_j2` / `_j3`, `exports/stl/upper_arm_ring.stl`, `links.PIVOT_SLEEVE_GAP`, `pull_in` at
    `ua_pivot_*`. Assembly order in `parts/shoulder.py` steps 5 to 7. J5 not touched.
  - Not the owner's figures: collar 12 x 1.5 and pin 7.9, ending 6.7 past `PIVOT_IN`, as ring and sleeve were; the
    collar fills the whole 1.5 mm between the plate and the fork wall / elbow cheek, so the arm slides in with 0 mm
    to spare there (as at J5's boss; owner told, chose 1.5 over a thinner collar); J3 assembled as J2; printed
    collar down (the STL is still written as drawn).
  - Clamp screw still M3x12, no washer. The part is 8.2 mm under the head where ring + sleeve tightened were 8.0
    (the 0.2 mm gap the screw closed is now solid): 3.80 mm in the 5 mm insert (4.00 before; at least 3.00 wanted).
  - Checked: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exited 0: `fastener_check` 353 ok, 0 failures
    (`ua_pivot_j2` / `_j3` air 0.00 = declared 0.00); `body_check` 0 failures; `dovetail_check` 0 failures;
    `rest_contact` 5.50 mm. Records that changed: `fastener_check.txt`, `loads.txt`, `rest_contact.txt`,
    `skeleton_check.txt` (part list only; link 2 still 1189.8 g); the other checks wrote the same text as before.
  - Exports rerun (`export_arm.py`, `export_wrist.py`, both exit 0): 28 STLs (24 + the wrist's 4; 29 before), only
    `upper_arm_sleeve.stl` differs; `exports/step/arm_home.step` 50 solids (52 before).
  - `views/shoulder_exploded.py`: sleeve and the reference 608 drawn inside the fork, in the order they go in
    (sleeve y 15.5 .. 23.7, bearing 29.0 .. 36.0, wall from 37); the script builds, no render made.
  - Not done: `renders/` not regenerated.
- 2026-12-09, one pivot sleeve for J2, J3 and J5 (branch `sleeve-collar`; owner: the collared sleeve at all three 608s,
  with the J5 sleeve's measurements, "more accurate since I've printed and tested that"; M3x8 with enough recess that
  the screw has 3 mm in the heat-set insert). Supersedes the sleeve's sizes and screw in the 2026-12-08 entry above.
  - `links.pivot_sleeve(y0)` draws the one part from the flat face it sits on: collar 12 x 1.5, pin 8.2 mm OD (press
    fit; 7.9 at J2 / J3 before) ending 6.7 past the collar, 0.4 mm lead-in on the free end (the end that enters the
    bearing; J5's was on its boss end), 12.0 x 8.2 x 12.0, 399.2 mm3. `links.pivot_sleeve_seat(y0)` is the head's
    seat. `wrist.j5_pivot_sleeve` returns the same solid; `parts/wrist.py` keeps no sleeve sizes (SLEEVE_R, SLEEVE_L,
    SLEEVE_LEAD_IN, SLEEVE_HEAD_H gone, with the last one's allowance in fastener_check's grep gate).
  - `wrist_j5_bracket`: the 12 mm boss on the +Y wall is gone (nothing stands proud of that face; 83.0 cm3, was 83.2);
    the insert's mouth is in the wall's outside face, bore through the 7.5 mm wall. J5 goes together as J2 / J3 do:
    608 into the carrier's leg, sleeve into the 608 from inside, carrier down past the wall, M3x8 from outside.
  - Head recess `F.M3.sink` (3.2; J5's was 3.0, J2 / J3 had none): 5.0 mm of sleeve under the head, M3x8, 3.00 mm in
    the 5 mm insert at all three, which is fastener_check's minimum: margin +0.00 (3.80 at J2 / J3 and 4.30 at J5
    before). Not the owner's figure: the owner gave the 3 mm. The head lies 0.2 below the sleeve's end. Owner
    considered M3x10 (not an allowed length) and M3x12 with a 1.5 mm recess first.
  - Screws: M3x8 19 -> 21, M3x12 18 -> 16 (the leg screws); lengths in use unchanged, M3: 6, 8, 12, 16.
    Looked at and not done (owner asked whether M3x8 or M3x12 could move to M3x10): M3x10 bottoms in the RS00's
    threads at `j5_stator` (0.5 past the limit) and `j5_rear` (1.6), and stops 1.25 short of the nut's far face at
    `roll_end_legs` / `j5_bracket_legs`. Those 16 leg screws do fit as M3x16 (fastener_check on a scratch copy: 0
    failures, tip 4.75 past the nut), which would take M3x12 out of the arm; not built.
  - One STL, `exports/stl/pivot_sleeve.stl`, x3, written collar down (not the owner's: axis vertical, head recess up);
    `upper_arm_sleeve.stl` and `wrist_j5_pivot_sleeve.stl` removed; 27 STLs (24 by `export_arm.py`, 3 by
    `export_wrist.py`; 28 before). `wrist_j5_bracket.stl` and `exports/step/arm_home.step` (50 solids) rewritten.
  - Checked on c8beb76: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exited 0: `fastener_check` 353 ok, 0
    failures; `body_check` 0 failures; `dovetail_check` 0 failures; `j5_fit_check` sleeve to bracket 0.000 mm, 0
    overlap, to carrier 4.965 mm; `j2_stop_check` sleeve to fork 4.96 mm (5.07); `rest_contact` 5.50 mm; `loads`
    moving mass 3161 g. Both exports exited 0.
  - After that run (review): the sleeve's face is taken from the insert's mouth in both files (same solids: 399.1954
    mm3 each, bracket 83028.792 mm3, before and after); `checks/assembly_check.py` also lowers the sleeve with the
    carrier past bracket and motor (0.00 at every step); `views/wrist_exploded.py` draws sleeve and reference 608
    with the lifted carrier, inside its leg. Rerun on that tree: `fastener_check` (353 ok, 0 failures, exit 0),
    `j5_fit_check`, `assembly_check` (exit 0). `arm.py` and the other twelve checks were not rerun.
  - Not done: `renders/` not regenerated.

- 2026-12-08, upper-arm pivot plates chamfered like the motor plates (owner: "chamfer the J2/J3 pivot plate just like
  the J2/J3 motor plate"; branch `pivot-plate-chamfer` on `main` `4da116b`):
  - `parts/links.py`: the pivot plate (one print, at J2 and J3) gets the motor plate's 2 mm x 45 deg chamfer round the
    outline of its outside face (`links.MOTOR_PLATE_CHAMFER`, both plates through `links._ua_plate_chamfer`; holes not
    chamfered). The face inside the chamfer stays flat (2026-11-26: prints face down); the stand-off ring, insert bore
    and rear-cap counterbores are untouched. Motor plate unchanged.
  - Measured on the built parts: pivot plate 43687.09 -> 43077.93 mm3 (-609.16), valid, 1 solid, 65.0 x 12.3 x 113.5;
    the outline of its flat outside face is now the motor plate's (x -30.5 .. 30.5, z -30.5 .. 79.0, length 296.206 mm;
    was 2 mm larger all round, 308.772). Motor plate 34926.60 mm3 as before. Inspection sheet of the pivot plate
    looked at (6 views; not kept in `renders/`).
  - Checked on the final tree: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exit 0. Changed: `j2_stop_check`
    both plates 0.000 mm / 0.00 mm3 at q2 = ±90 and 0.260 mm at ±89 as before, pivot plate at ±91 now 38.25 mm3 (was
    49.30; same as the motor plate); `loads` pivot plates 38 g each (39), moving mass 3160 g (3161);
    `rest_contact` `wrist_j6_carrier` to the J2 pivot plate 12.10 mm (12.00), nearest pair still 5.50 mm. Output
    unchanged: `fastener_check` 353 ok / 0 failures, `body_check` 146 / 0, `dovetail_check` 64 / 0, `j4_elbow_check`,
    `j6_sweep_check` 0 clashes, `j2_range_check`, `assembly_check`, `d405_check`, `elbow_housing_mass`, `j5_fit_check`,
    `joint_check`, `roll_check`, `skeleton_check.txt`.
  - `export/export_arm.py` rerun: of the 25 STLs only `upper_arm_plate_pivot.stl` differs; `exports/step/arm_home.step`
    and `exports/export_arm.txt` rewritten.
  - Not done: `renders/` and `README.md` (the whole-arm renders already predate the fastener and J2-stop work);
    `export/export_wrist.py` not rerun (no wrist part changed). Not checked: the chamfer's first layers when the plate
    is printed outside face down (45 deg, as the motor plate's).

- 2026-12-08, branch `spacer-locating` (base `main` `4da116b`): locating features on the J1 to J4 rotor spacers
  (owner: as the J5 spacer; requirement `docs/changes/2026-12-08-spacer-locating-requirement.md`).
  - J1 (`j1_spacer`) and J4 (`forearm_roll_spacer`), RS00: the J5 spacer's three lugs (pocket outline 0.2 mm smaller
    all round, 2.0 mm tall, pockets 3.3 deep). The lug code moved from `parts/wrist.py` to `links.rs00_rotor_lugs`;
    `wrist_j5_spacer` is the same solid (6978.61 mm3 before and after).
  - J2 (`j2_spacer`) and J3 (`forearm_j3_spacer`), RS10P (owner: printed, centre and three nubs):
    `links.rs10p_rotor_boss`. Centre boss 17.6 dia x 3.0 in the 18.0 x 5.0 pilot bore, 0.4 chamfer; three nubs
    2.6 dia x 2.5 in the 3.0 dowel holes on the 27.3 circle, 0.3 chamfer. Sizes are the agent's, approved by the owner
    as a set; 0.2 mm per side as the lugs, so the nubs have 0.4 mm of play and only clock roughly.
  - Every one of the five fits in 3 of the 6 screw positions. Screw holes, lengths and the BOM are unchanged.
  - `lib/robstride_rs10p.py`: the solid had no rotor dowel holes (only the constants); they are now cut. Read again
    on the vendor's `RS10P-20261030.stp`: three 3.0 bores on R 13.65, midway between the M4 holes, 3.3 mm deep from
    the rotor's face (the 2D drawing and `ROTOR_DOWEL_HOLE_DEPTH` say 3.5; the nubs reach 2.5); pilot bore 18.0 x 5.0.
  - `arm.py`: the motor models do not turn their rotors, so the J1 and J4 motors now have the ring their pockets
    sweep cut away (as J5's), and the J2 and J3 motors the ring their dowel holes sweep (`_rs10p_dowel_ring`). This
    is also what `exports/step/arm_home.step` shows. `checks/j4_elbow_check.py` swept J3 with its own uncut RS10P
    and reported the nubs as a 38.8 mm3 overlap at q3 = 50; it now takes `arm._rs10p_dowel_ring()`.
  - `checks/spacer_fit_check.py` replaces `j5_fit_check.py` (its J5 sleeve lines kept): each spacer against its motor
    as the library draws it. All five: one valid solid; 0.000 mm3 overlap as designed; overlap when turned 60 deg
    (336.33 mm3 lugs, 38.80 mm3 nubs); smallest gap of the features to the motor 0.200 mm; disc on the rotor's face
    0.000 mm; pins down the six tapped holes touch neither spacer nor motor. Exit 0.
  - Volumes (mm3, before -> after): `j1_spacer` 7047.2 -> 7383.5, `j2_spacer` 4682.2 -> 5446.5, `forearm_j3_spacer`
    4930.8 -> 5695.1, `forearm_roll_spacer` 7246.9 -> 7583.2.
  - Checked on the final tree: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exit 0: `fastener_check`,
    `body_check`, `dovetail_check` 0 failures; `j4_elbow_check` 0 overlapping pairs, J3 spacer 0.00 mm to its motor
    over the sweep; `j6_sweep_check` 0 clashes; `j2_stop_check`, `rest_contact`, `roll_check`, `joint_check`,
    `d405_check`, `assembly_check` records unchanged; `loads` moving mass 3163 g (was 3161), payload 0.81 kg.
    `j2_range_check`: counts unchanged; the volumes other parts cut into `rs00_j1` are smaller (its ring is gone), and
    section 4 (ears against the base) reads 1.50 mm `base_sleeve` at every J1 angle (on `main` three angles read
    0.00 `rs00_j1`; the ears were not changed).
  - `export/export_arm.py` writes the four spacers rotor side up, flat face on the bed (as `wrist_j5_spacer`; the
    agent's choice, for `j1_spacer` the 34.9 mm end is down). STLs, `exports/step/arm_home.step` and
    `exports/export_arm.txt` written again; `exports/stl/wrist_j5_spacer.stl` too (same solid, the file's bytes
    differ). `views/spacers_view.py` (new) shows the five in a row, rotor side up.
  - Run with `PYTHONPATH=. fluentcad-py <script>` (Python 3.13, build123d 0.12, `~/.fluentcad/venv`).
  - Not done: nothing printed, so no clearance is tested; lugs, boss and nubs are not sized for load (the screws carry
    the torque); `renders/` and `README.md` not regenerated.

- 2026-12-09, branch `spacer-locating`: three rotor spacers instead of five (owner).
  - Found: `j2_spacer` was 5.7 mm (drawn 0.3 short, as J5's, so the screws pulled the wall in) and
    `forearm_j3_spacer` 6.0 mm, in the same 6.0 mm gap (fork walls and elbow cheeks are both at `links.PIVOT_IN`).
    No reason on record: the J3 one was cut loose from a hub on the old drive plate (`95d70a5`) and kept its size.
  - J2 = J3: `links.rs10p_spacer(x)`, 34 dia x 6.0, centre boss and three nubs; no pull-in (owner). STL
    `rs10p_spacer.stl`, two off. `j2_rotor` no longer declares a pull-in.
  - J1 = J4: `links.rs00_thrust_spacer()`, J1's stepped shape (34 mm through the seat and the still lower washer,
    34.9 mm in the cage and upper washer), three lugs. J4's was 34.8 straight through. 7.9 mm in the 8.0 mm stack
    (owner: 0.1 short, `links.THRUST_SPACER_SHORT`), so the fork floor / the roll end piece lands on the thrust
    bearing first and the six screws close the 0.1: the drawing errs to preload, not play. `j1_rotor` and
    `roll_end_rotor` declare that 0.1. STL `rs00_thrust_spacer.stl`, two off. The steel shims once meant for J4
    (between rotor and spacer) no longer fit as plain rings: the lugs are there.
  - J5: its own spacer, plain 34 dia with lugs, 8.0 mm (was 7.7): no pull-in (owner). `wrist.SPACER_SHORT` is gone.
  - Told apart by shape: stepped with lugs (J1, J4), boss and nubs (J2, J3), plain with lugs (J5).
  - `checks/spacer_fit_check.py`: 32 ok, 0 fail; J1 and J4 share all their volume (0.000 mm3 apart), J2 and J3 too;
    the lines of 2026-12-08 hold for all five. `checks/fastener_check.py`: 353 ok, 0 failures; in the rotor's thread
    as drawn / tightened: `j1_rotor` 3.40 / 3.50 (limit 5.0), `roll_end_rotor` 3.20 / 3.30, `j5_rotor` 3.20 / 3.20
    (was 3.20 / 3.50), `j2_rotor` and `elbow_j3_rotor` 4.25 / 4.25 (limit 4.8; J2 was 4.25 / 4.55).
    `checks/j4_elbow_check.py`: 0 overlapping pairs; spacer to the J4 bearing's bore 0.05 mm (was 0.10), to the
    housing 1.45 mm (was 1.10).
  - Exports written again: 23 STLs from `export_arm.py` (was 25), `exports/step/arm_home.step`, `export_arm.txt`,
    the wrist's four.
  - Not run on this change (owner did not want the full set again): `arm.py`'s clash check and the other twelve
    checks. `loads.txt`, `skeleton_check.txt` and the other records are those of 2026-12-08.
  - Open: the preload at J1 and J4 pulls on the RS00's rotor along its axis; what its bearing allows was not looked
    up, and no stiffness is sized. Only the 7.9 mm spacer is exported.
  - Same day, rebased onto `main` `8d755db` (upper-arm pivot plates chamfered; backup branch
    `backup/spacer-locating-pre-rebase`). Conflicts: this file (both entries kept) and three written files, which
    were written again on the rebased tree: `checks/loads.txt` (moving mass 3162 g; J2 in 'reach' 8.71 N.m
    unloaded, payload 0.81 kg), `exports/export_arm.txt`, `exports/step/arm_home.step`. `arm.py` on
    the rebased tree: 0 clashes (7 poses), `checks/skeleton_check.txt` written again. The other checks were not run
    on the rebased tree; `spacer_fit_check`, `fastener_check` and `j4_elbow_check` were last run before the rebase.
- 2026-12-09, branch `sleeve-collar` rebased onto `main` 4bd6150 (pivot plates chamfered; rotor spacers locating on
  the rotor's face, three prints instead of five). Conflicts: comments in `parts/links.py` and `parts/shoulder.py`;
  the sleeve block in `parts/wrist.py`; the print-orientation code in `export/export_arm.py` (main's rotor-spacer
  turns kept, the sleeve's collar-down case added to them). `checks/j5_fit_check.py` is `main`'s
  `checks/spacer_fit_check.py` now: the sleeve lines the two entries above quote from j5_fit_check are written by it.
  - Rerun on the rebased tree: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exited 0: `fastener_check` 353 ok,
    0 failures (`ua_pivot_j2`, `ua_pivot_j3`, `j5_pivot` M3x8, 3.00 mm in the insert); `body_check` 0 failures;
    `dovetail_check` 0 failures; `spacer_fit_check` sleeve to bracket 0.000 mm, 0 overlap, to carrier 4.965 mm;
    `j2_stop_check` sleeve to fork 4.96 mm; `rest_contact` 5.50 mm; `loads` moving mass 3162 g. Both exports exited
    0: 25 STLs (22 by `export_arm.py`, 3 by `export_wrist.py`), `pivot_sleeve.stl` x3 collar down; `arm_home.step`
    50 solids. M3x8 21, M3x12 16; lengths in use M3: 6, 8, 12, 16.
  - Not done: `renders/` not regenerated.
- 2026-12-11, branch `link-body-same` (base `main` 111e32e): one link body for the upper arm and the forearm; J5
  bracket walls level with its legs (owner, 2026-12-09 and 2026-12-11; requirement
  `docs/changes/2026-12-09-link-body-same-requirement.md`).
  - Owner: (D1) the forearm body and lid are the upper arm's, drawn 41 .. 179 along the link from J3 as the upper
    arm's are from J2 (were 42.0 .. 180.5, 138.5 mm long); (D2) J5's 51.1 mm body is centred on Y = 0 (before, its
    length with the rotor was), so both bracket walls' outer faces are at 33.05, the legs' outer faces; (D3) the
    pocket at each leg's top corner on `wrist_j5_bracket` is filled.
  - Parameters: `links.J4_JOINT_T` 8.0 -> 7.0; `params.WRIST_FLOOR_T` 8.0 -> 9.5 (`J4_TO_J5` 39.5 -> 41.0,
    `WRIST_BASE_Z` 180.5 -> 179.0; J3 to J5 stays 220); `params.J5_STATOR_Y` -25.05 -> -25.55. In
    `wrist.j5_bracket()` the fill of the walls' lower bevel over the legs' width is the unbevelled outline up to 2 mm
    (was a 1 x 1 mm bar), and a chamfer length under 1e-6 is taken as 0.
  - Built volumes, mm3, before -> after: `forearm_body` 127225.18 -> 126904.26 and `forearm_lid` 18576.11 -> 18498.11
    (the upper arm's figures); `forearm_roll_end_j4` 50566.14 -> 47438.63; `wrist_j5_bracket` 83028.79 -> 87395.25;
    `wrist_j6_carrier` 50862.42 -> 50862.42 (its legs are 0.5 mm further toward -Y against the bridge's holes; the
    volume is the same). The other 38 labels of `arm.build_links("home")` keep their volume to 0.01 mm3.
  - `checks/body_check.py` (new lines): body against body and lid against lid, volume not shared 0.000 mm3 each;
    0 failures. On the unchanged tree these two lines failed (not shared 20671.448 and 2052.227 mm3).
  - `checks/assembly_check.py` (new lines, and it now exits 1 on a failure): 16 probes of the bracket's outer skin
    0.02 mm either side of |y| = 33.05 over the legs' width, 0 failures; 14 failed on the unchanged tree. With J5
    centred and the old 1 x 1 mm fill the four corner probes (x = +/-23.9, z = 1.15) failed (scratch run, no record).
    J5 motor Y -26.55 .. 25.55; bracket valid, 1 solid, 171 faces (188), 57.0 x 66.1 x 109.5.
  - `roll_end_rotor` stays M3x16: seat to the rotor's face 11.80 mm (12.80), as drawn 4.20 mm in thread (3.20),
    tightened 4.30 mm past the face (3.30), limit 5.0, margin 0.70 (1.70); ring under the head 100 %. Plate under
    the heads 3.8 mm by arithmetic (7.0 less the 3.2 sink), not a line of the record. No other line of
    `fastener_check.txt` moved: 353 ok, 0 failures, BOM unchanged.
  - J5's plug: shroud y 16.1 .. 22.4 (16.6 .. 22.9), slot in the floor 48.79 mm long (49.79); in
    `j4_elbow_check.txt` plug to `forearm_body` 2.50 mm (1.00), to the bracket 1.59 (1.05), to the lid 7.82 (7.90);
    0 overlapping pairs.
  - `arm.py`: 0 clashes (7 poses); skeleton lengths unchanged but `Wrist frame -> J5 axis` 41.0 (39.5). All 15
    `checks/*.py` exited 0: `body_check`, `assembly_check`, `dovetail_check`, `fastener_check` FAILURES: 0;
    `j6_sweep_check` CLASHES: 0. `loads`: link 4 565.6 g (564.9), moving mass 3163 g (3162), J2 in 'reach' 8.71 N.m
    unloaded, payload 0.81 kg; J3's worst pose is printed as 'home' (was 'reach'): both are 3.45 N.m.
    `rest_contact`: bracket to the J2 plates 5.50 mm as before; `rs00_j5` 5.84 / 5.84 (5.69 / 6.02), carrier
    12.05 / 12.05 (12.01 / 12.10). `spacer_fit_check`: sleeve Y 33.05 .. 41.25 (33.55 .. 41.75), to bracket 0.000,
    to carrier 4.965 mm. `j2_range_check`: positions under 1.5 mm from the ears 362 (360), both new ones at J2 130,
    J3 10, J4 90 with the carrier 1.01 mm from an ear, where `el05_j6` also cuts 1 mm3 into `rs00_j1`; "the ears
    alone" 3 as before; overlap volumes of the wrist parts moved in its list, and in some rows another part of the
    same overlap is named.
  - Exports: `export_arm.py` 20 STLs (22): `link_body.stl` and `link_lid.stl`, x2 each, replace
    `upper_arm_body.stl`, `upper_arm_lid.stl`, `forearm_body.stl`, `forearm_lid.stl` (deleted; the two new files are
    byte for byte the old upper-arm ones); `forearm_roll_end_j4.stl` 47.0 x 66.1 x 48.0; `arm_home.step` 50 solids.
    `export_wrist.py`: `wrist_j5_bracket.stl`, `wrist_j6_carrier.stl`, `wrist_j5_spacer.stl` (the spacer's vertices
    are where they were to 0.0001 mm; the file's bytes differ). 23 STLs in all (25).
  - Not done: `renders/` and README not regenerated; nothing printed. The cost of the 7 mm plate (3.8 mm under six
    M3 heads on J4's rotor) is not load-checked.
  - Review fixes, same day (comments and one label; no geometry): `parts/links.py` and `checks/body_check.py` no longer
    say the bodies are two lengths; `J4_JOINT_X`'s comment says 24.0 (said 21.5); `wrist.j5_bracket`'s docstring no
    longer describes end cuts; `assembly_check`'s total reads `FAILURES (outer skin probe only; the overlap rows above
    are not judged)`. Rerun on these files: `assembly_check` 0 failures, `body_check` 0 failures. `arm.py` and the
    other thirteen checks were not rerun after these edits.
- 2026-12-08 / 09, gripper rail on M2 heat-set inserts (owner: the rail's screws "need to be using heat sets"; branch
  `rail-inserts`, begun on `main` `4da116b`, rebased onto `main` `4bd6150`; requirement and plan in `docs/changes/`).
  - Owner's figures: insert M2, 3.0 mm outside, 5 mm long ("if it fits the current rail carrier, else 3mm long": it
    fits), bore 2.9 mm (2.8 was proposed, by the M3 rule of outside less 0.2); screw M2x10, kept as the only M2
    length, with a relief hole below the insert for its tip. Not the owner's: the bore is `INSERT_EXTRA` 0.5 deeper
    than the insert and has the 0.5 mm lead-in, both the M3 inserts' figures; the inserts go in from the rail seat.
  - `grip_carrier`: under each of the rail's 8 screws (x = +/-30, 45, 60, 75) the 2.0 mm pilot hole is now a
    2.9 x 5.5 mm insert bore from the rail seat (z = 12.4) over a 2.4 mm (`F.M2.clear_d`) relief hole through to the
    underside. Outside unchanged; valid, one solid; volume 22167.032 -> 21928.172 mm3 (-238.86). Walls from the
    constants, not measured on the part by a check: 3.55 mm to the arm's sides, about 3.6 mm to the snap grooves and
    to the end stops (3.05 / 3.1 at the lead-in's mouth). The rail (2.4 mm holes) covers the inserts (3.0).
  - `fasteners.py`: inserts per screw size (`INSERT_SIZES` = M3, M2; `insert_od`, `insert_bore_d`,
    `insert_lengths`; `insert_bore(size=)`, M3 by default, so every M3 bore is cut as before). `M2_PILOT_D` stays
    for `parts/gripper_mech.py` (not in the arm, still on pilots); no joint of the arm can claim a 2.0 mm hole now.
  - Joint `rail`: M2x10 into `insert:5`, grip 2.5 (rail 4.8 less its 2.3 counterbore); it was `free:`, untested.
    `checks/fastener_check.py` (355 ok, 0 failures; 353 on `main`): head and shank overlap nothing; air in the stack
    0.00; 8 bores "blind with a relief hole below", pin 2.8 x 5.3 overlaps nothing, sleeve round the bore 100.00 %
    one part; 5.00 mm in the insert (all of it; 2.00 wanted), tip 7.50 past the mouth = 2.50 past the insert = 2.00
    past the bore's bottom; a 2.3 mm pin from the bore's bottom to 0.3 past the tip overlaps nothing.
  - The check, new: insert widths from the joint's size; a third kind of bore, 'relieved' (blind, with a narrower
    hole below: the tip may pass the bottom, the relief hole is tried with a pin); engagement is counted up to the
    insert's length; rule 9 looks for stray bores of each insert size; BOM inserts by size. The M3 inserts' lines
    read as before but for the size's name (the three through bores are still 'through').
  - Short of the requirement's R4 ("a hole of at least the size's clearance"): the relief hole is shown to be at
    least 2.3 mm wide (clearance less `PIN_SLACK` 0.1, as the bore's own pin), not 2.4. It is cut with
    `F.clearance(F.M2, ...)`. Rule 9's "8 of 8 screws have a hole of their size" is met by the bought rail's own
    2.4 mm holes and says nothing about the carrier (as before this change).
  - BOM: M2 x 10 qty 16 (rail 8, fingers 8; was 8), inserts M2 x 5 qty 8 (new), M3 x 5 qty 27 (unchanged); `rail`
    gone from "not checked".
  - On the rebased tree (`4bd6150` + this branch): `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exit 0.
    Changed records besides the fastener files: `loads.txt` (`grip_carrier` 20 -> 19 g, link 6 490.6 -> 490.3 g,
    moving mass still 3162 g, torques in the last digit) and `j2_range_check.txt` (overlap volumes in positions
    already blocked; one position names `grip_rack_block_a` instead of `grip_carrier`; no count changed).
    `export_arm.py`: `grip_carrier.stl`, `arm_home.step`, `export_arm.txt` written again; no other STL changed.
  - Reviews (regression, sanitation, security) on the three source files; fixed from them: the hint on a failing
    relieved bore, the relief line's wording, one list of insert sizes, stale comments. Left: a through bore that
    another part closes right behind it, but for a narrower hole, would be judged 'relieved' (none in the arm).
  - Not done: `renders/`, `README.md`; the wrist's STLs (untouched); M2 insert pull-out strength, torque; the M2
    bore's depth allowance and lead-in were not asked of the owner. Not merged into `main`.
- 2026-12-09 / 12, carrier screws levelled, a side screw moved, pinion on countersunk M4x8 (owner; branch
  `gripper-clock`, stacked on `rail-inserts` `7eb414e`; requirement and plan in `docs/changes/`).
  - Owner: turn things "so that the 8 screws are aligned (top 2 screws are parallel to the floor basically)", to
    leave room between the pairs for a side stopper for the racks (not in this change); the motor turns, not the
    rail; "we can move the side screw if needed"; the J6 disc keeps its M4x6 cap heads and "is so freely
    editable, since its rotating on the J6 face"; pinion: teeth "all the way to the plate", screws DIN 7991
    countersunk M4x8 on a 5.5 mm flange; flange radius 16.0 (option A of three shown).
  - `params.GRIP_MOTOR_CLOCK` 8 -> 0. `grip_carrier`: its eight stator screws at 22.5 + 45k deg from the rail
    (were 30.5 + 45k). Their head recesses no longer notch the rail arms (267 mm3 before): they pass 0.04 mm
    beside the arms' side faces, a 5.5 mm head 0.19 mm from an arm. Volume 21928.17 -> 22106.93 mm3 (88.7 mm3 of
    that not traced).
  - `grip_ring`: rear screws derived from the motor's angles, at 37 / 127 / 217 / 307 (were written out as 45 +
    90k); side screws 0 / 105 / 240 (105 was 120, which met the rear screw at 127). Measured on the built part:
    the 105 screw's cutters to the nearest rear screw's 1.83 mm, the 240 one's 2.17, the 0 one's 6.85.
  - `grip_j6_disc`: scallops follow the rear screws; its rotor pattern (3 x M4, 3 pins) is turned
    `DISC_CLOCK` = -15 deg against the ring, not the owner's figure: SO WITH J6 AT ITS ZERO THE GRIPPER SITS 15 DEG
    FROM WHERE IT DID; J6's zero is to be set to suit. Walls measured: scallop to M4 recess 0.69 mm (the thinnest
    this change makes), side hole to M4 recess 0.77 (as before), nut slot to pin hole 1.33, nut slot to nut slot
    2.56, M4 recess to the rim 0.90 (as before), pin hole to M4 recess 0.47 over 0.1 mm of height (as before).
    Other clocks and freeing all three side screws were probed: none better than 0.78.
  - `grip_pinion`: flange 0 .. 5.5 (was 3.5), radius 16.0 (was the rotor's 15.0; 0.50 mm inside the carrier's
    bore at every angle tried; past R 15 it is over the motor's recessed gap); teeth from the flange up (z 5.5 ..
    11.6; no stem, no overhang; the racks still start at 6.0, 0.5 over the flange); hole pattern turned 14.56 deg
    against the teeth so a tooth gap is centred on each screw; pin pockets blind, 3.6 deep (through holes would
    cut the teeth); 3 x M4x8 countersunk, flush. Volume 3313.64 -> 4905.45 mm3. The head's edge lies on the
    flange's rim at the top face.
  - Countersink 8.0 mm, the head's width (DIN 7991 M4: 8.0 across, 7.64 least, 2.3 tall, 90 deg; supplier tables
    by web search, not the standard). First cut at 8.4: both reviews found that an 8.0 head sat 0.2 mm deep in it
    and its tip reached the rotor's 2.7 mm limit. Now: countersink to teeth 0.21 mm; tip 2.50 mm into the rotor
    (limit 2.7, floor in the STEP 2.8); with the smallest head 0.18 deeper, 2.68: MARGIN 0.02 mm. A cone printed
    oversize sinks the head further; nothing here allows for that.
  - `fasteners.py`: `M4_CSK`, `countersink()`, cone head; `M4_BUTTON` gone. `checks/fastener_check.py`: a
    countersunk head tested as a cone, the plastic round it (99.4 % in the pinion; 85.5 % with the 15.0 flange and
    8.4 countersink, which failed), the stack counted from the countersink's foot, the smallest head's tip.
    357 ok, 0 failures; lines changed only for `pinion_rotor`, `j6_disc_rotor` (turned -15.00), `ring_rear`,
    `ring_side`, the sizes and the BOM (3 x M4 x 8 countersunk for 3 x M4 x 6 button; M4 lengths 6, 8, 16).
  - Run on the final code: `arm.py` 0 clashes (7 poses); all 15 `checks/*.py` exit 0; `roll_check` "q6=0: no
    overlap" with the disc turned back by its clock; `joint_check.txt` and `d405_check.txt` unchanged;
    `views/gripper_rack_view.py` 0 overlaps over the stroke (pinion to carrier 0.50, to rail 0.80). Changed
    records: `skeleton_check.txt` (pinion 32 x 32), `loads.txt` (link 6 490.3 -> 491.9 g, moving 3163 g),
    `j2_range_check.txt` (overlap volumes in blocked positions; two positions name another part). Exports written
    again: `grip_carrier`, `grip_ring`, `grip_j6_disc`, `grip_pinion` STLs, `arm_home.step`, `export_arm.txt`.
  - Three views now turn the motor model by the disc's / pinion's clock (its pins stood in solid plastic).
  - Left from the reviews: the countersink is keyed to M4 alone; rule 8 now looks for bare 4.0 and 8.0 in part
    files (round numbers); a countersunk seat less than the countersink's depth above the hole's face is not
    caught (none exists). The fixes after the reviews were not reviewed again.
  - Not done: whether a 2.5 mm key reaches the pinion's screws through the tooth gap under the rail; strength of
    the disc's thin walls; `renders/`, `README.md`; `parts/gripper_mech.py` (follows the clock, not checked);
    rebase of this branch and `rail-inserts` onto `main` (`f45ce5a` on 2026-12-12). Not merged.
- 2026-12-12 / 13, rack guide blocks, curved fairing, screwed end blocks (owner; branch `gripper-clock`, on top of
  the entry above; `docs/changes/2026-12-13-rack-guides-end-blocks-requirement-plan.md`). Supersedes "No walls
  behind the racks" and "nothing backs them" (2026-12-05 / 06) and the snap-on covers.
  - Owner: "top and bottom alignment blocks for the rack", 0.2 mm behind the rack; the taper from ring to arms
    "a nice curve" in the outline seen from above; end blocks "cover the whole end of the finger", TPU, joined by
    "a screw parallel to the rail screws" (M2x10 into an M2x5 insert), the carrier carrying the nub.
  - `grip_carrier` (valid, one solid; 22106.93 -> 23807.24 mm3; 176 mm long, was 166):
    guide blocks x +/-4.5, |y| 16.2 to the ring's outline, z 5.0 .. 11.6: rack to block 0.200 mm at every opening
    tried, overlap 0; 0.54 mm of plate between a block's side and the motor screw recesses; all eight motor screws
    free straight up; a 0.3 mm notch at each block's foot (z 5 .. 6, from the pinion's bore) keeps the pinion's
    flange 0.5 clear. Outline one wire: four arcs R 35.625 tangent to the ring and to the arms at x = +/-45 (not
    the owner's figure; shown to the owner as a render, answer open); 239 mm2 of plate less; 3.13 mm of plate
    outside the recesses nearest the arms (the four on the ring's own circle keep their 1.35). Nubs x 80 .. 88,
    as wide as the arm, top at 17.4, in place of the end stops; snap grooves gone; M2 insert bore and relief hole
    in each nub, walls 3.55 to the sides and 2.55 to the end.
  - `grip_end_block` (was `grip_end_cover`; TPU; x 80.0 .. 90.5, y +/-16, z 0 .. 29.8; 8102.9 mm3): socket over the
    nub (0.1 fit), open towards the carrier and underneath; end wall 2.4; screw seat at z 20.9 with 3.4 mm of TPU
    under the head, in a 4.4 mm access hole from the top. Jaw, finger and carriage to the block: 0.5 mm at 104 mm
    opening, 0.000 at 105; no overlap with any gripper part over the stroke. The height stops where the finger's
    back begins to slope (answer open with the owner). The gripper is 181 mm long (was 174.2).
  - Joints `end_block_a` / `_b`: M2x10, `insert:5`, grip 3.5 of which the 0.1 fit is closed by the screw: 5.00 mm in
    the insert, tip 1.60 past it in the relief hole; head ring 100 % in the block (0.7 mm wide, on TPU). BOM:
    M2 x 10 qty 18 (was 16), inserts M2 x 5 qty 10 (was 8).
  - Run on the code before the review's comment edits (geometry identical, carrier volume the same): `arm.py`
    0 clashes (7 poses); all 15 checks exit 0; `rest_contact` and `j6_sweep_check` unchanged; `j2_range_check` 360
    positions (355 blocked by another part, was 354; ears alone 2, was 3); `loads` link 6 500.0 g (491.9), moving
    3171 g (3163), the TPU blocks weighed as PETG x 0.7 (about 7 g each; nearer 10 solid). `fastener_check` run
    again after the joint's record changed: 377 ok, 0 failures. Exports: `grip_carrier.stl`,
    `grip_end_block.stl` (new), `grip_end_cover.stl` deleted, `arm_home.step`, `export_arm.txt`.
  - Reviews (regression: no issue, parts rebuilt and the stroke tried at 14 openings; sanitation; security): fixed
    comments, the joint's record, a label in `views/gripper_rack_view.py`. Left: the nub's and the rail's insert
    cuts are two like loops.
  - Same day, end block redrawn (owner: "The same design principles for the old stopper applies here still.
    You forgor them."). The old cover's, from its entry above and its code: "outside edges rounded 3 mm, the
    faces towards the mechanism square; the jaw block lands flat on it" (owner's words), and, read off its shape
    and not confirmed by the owner, TPU round the arm's end underneath too (3.5) and 4.0 beyond the end. Now:
    x 80.0 .. 92.1, y +/-16, z -3.6 .. 29.8; every edge rounded 3.0 but the four of the face at x = 80; socket
    open towards the carrier only; 10999.6 mm3 (8102.9). The first block had its four vertical edges rounded
    3.5, the jaw's side included, was open underneath and had a 2.4 mm end wall. Gripper 184.2 mm long.
    On this block: no overlap at openings 0 / 52.5 / 104 / 105, jaw to block 0.5 at 104 and 0.000 at 105;
    `views/gripper_rack_view.py` 0 overlaps; `arm.py` 0 clashes (7 poses); all 15 checks exit 0;
    `fastener_check.txt`, `rest_contact.txt`, `j6_sweep_check.txt` unchanged; `loads` link 6 505.1 g, moving
    3177 g; `j2_range_check` overlap volumes only. `grip_end_block.stl`, `arm_home.step` exported again. Not
    reviewed again. The figures for the first block earlier in this entry (10.5 long, 2.4 end wall, open
    underneath, 181 mm, 500.0 g, 3171 g) are superseded by these.
  - Guide blocks' far face (owner: "align their far edge to the curve of the circle"): it is the ring's own
    R 25 cylinder since they were drawn (measured on the part); over 9 mm it bulges 0.41 mm. Whether the owner
    meant another edge is open.
  - Not done: no mutation test of the new joint; print matters (the notch, the M2 head on TPU, the block's
    unsupported wings); `renders/`, `README.md` (their gripper pictures show the old carrier and covers).
- 2026-12-13, end cups part of the carrier; branch rebased and merged (owner: the end caps, "take reference from
  .../rebot_gripper_rail_cap.stl except for the screw orientation"; "do not take up more space on the side than
  necessary"; then "lets just make the cap part of the carrier block"; of a flat end wall drawn first: "extend
  AROUND the ends not just a flat face"; of the cups: "wonderful"). Supersedes the TPU end blocks, nubs and
  `end_block_a/_b` joints of the entry above.
  - `grip_carrier`: at each end a cup round the jaw where it stands at full opening: floor 5.0 (the ring plate's
    thickness), end wall 5.0 (x 80 .. 85), cheeks 2.0 thick at 0.5 mm from the jaw's sides (37 mm wide; jaw 32),
    22.5 long (the jaw's length), to z 29.8; open on top and towards the mechanism; upright corners rounded round
    the jaw's, rims square. Sizes not the owner's. 170 x 50 x 29.8 mm, valid, one solid. No overlap with any
    gripper part at ten openings 0 .. 105; jaw, finger and carriage 0.5 mm from the end wall at 104, 0.000 at 105;
    finger to cheek 0.5. No cap, no screw: `grip_end_block.stl` deleted. The rail goes in from above, carriages on.
  - Rebased onto `main` `ddde2d0` (backup `backup/gripper-clock-pre-rebase`). `main` had made the fingers' screws
    M2x8 and M2 one length of 8, so the rail's screws are M2x8 too (owner, 2026-12-08: M2 stays one length; M2x10
    then): 5.00 mm in the insert, tip 0.50 past it, at the bore's bottom. Source conflicts settled by hand
    (`fasteners.py`, `parts/gripper_rack.py`, `export/export_arm.py`); both sides' entries kept in this file.
  - On the rebased tree: `arm.py` 0 clashes; all 15 checks exit 0 (the last six run again after a server restart
    stopped the run; same code); `fastener_check` 357 ok, 0 failures; `views/gripper_rack_view.py` 0 overlaps;
    `j6_sweep_check` clear; `loads` link 6 500.7 g, moving 3173 g. BOM: M2 x 8 qty 16 (rail 8, fingers 8), M2 x 5
    inserts 8, M4 x 8 countersunk 3. `export_arm.py` run: `grip_carrier.stl`, `arm_home.step` (48 solids),
    `export_arm.txt`. `BOM.md` brought up to date (rail, pinion screws, M2 inserts, no TPU covers).
  - Not done: the cups were not reviewed (the owner passed the shape from a render); `export_wrist.py` not run;
    `renders/` and `README.md` pictures show the old gripper; the stop at full opening is rigid plastic.
- 2026-12-14, simulation rebuilt on main cb6883b and merged into main (owner: "lets rebase on top of latest
  main, export the assets and merge into main"). mujoco-sim rebased onto cb6883b (fastener table, chamfered
  pivot plates, rotor spacers, collared sleeves, thinner J6 disc, integral carrier end cups, gripper motor at
  clock 0); one trivial README conflict resolved. `sim/` rebuilt: 48 parts, 333 collision pieces, moving mass
  3172.9 g (loads.txt 3173), base 590.5 g.
  - `forearm_roll_spacer` added to `NO_COLLISION`: it sits enclosed inside the J4 rotor/cap/bearing stack on
    link3; at J3 = 270 deg its rotor lugs sit at 0.00 mm from `upper_arm_body` (link2), so CoACD's 0.76 mm hull
    bulge clipped it (note: in the CAD at J3 = 270 deg, `forearm_elbow_housing` and `rs00_j4` on link3 also
    overlap `upper_arm_body`, hidden in MuJoCo only because link2/link3 are parent-child).
  - sim/checks.txt, pick_place.txt, showcase.txt and tcp_6dof.txt all pass; stills, viewer screenshot and all
    three videos re-rendered.
- 2026-12-15 / 16, fork floor 65, quarter-ellipse bell, base on a 60 x 20 profile (owner; branch
  `fork-65-base-2060`, base `main` d61e863; `docs/changes/2026-12-16-fork-65-base-2060-requirement-plan.md`).
  Replaces, in the 2026-12-06 / 07 J2-stops entry: the 78 mm floor, the 80 x 80 sleeve, the foot's screw layout and
  the bell's arc. Each was picked by the owner from renders of several options.
  - `turret_fork`: `STOP_X_OUT` 39.0 -> 32.5 (owner: "go down from 78 to 65"), floor 65 x 90. `STOP_X_IN` stays 22:
    the pads only shorten. Each pad's top is 9.0 mm long, 87.8 mm2 (was 14.7 mm, 143.2 mm2): 10.5 mm less the
    1.5 mm the wall's R6 end corner takes, as before. Volume 104.6 cm3 (124.7), 93 g (111).
  - Bell (owner: "don't taper the bell shape in"; "The tangent line should be vertical, not create an actual
    vertical line"; "green" of five): each flare is a quarter ellipse, centre level with the J2 axis over the
    floor's end, semi-axes 11.5 (`STOP_X_OUT - FORK_LOBE`) and 25.93 (down to the pad's top there). Measured on
    the outline: tangent 90.000 deg at (+/-21, 0), no line between the round end and the R6 corner, which takes
    over from the ellipse at x = 29.57. The old arc was level at the end and met the round end wherever it
    touched it: at 65 that was 7.4 mm under its side, so the outline necked in.
  - `base_sleeve` (owner: "smaller and not to be so fat"; "D" of five): an octagon 60 (X) x 70 (Y), 12 mm corner
    chamfers (`SLEEVE_HX`, `SLEEVE_HY`, `SLEEVE_CHAMFER`; `CUP_R_OUT`, `CUP_WALL`, `SLEEVE_CORNER_R` are gone). Wall
    at mid-side 1.35 mm on +/-X, 6.35 on +/-Y, 8.8 at the chamfers (11.35 all round before). Foot 60 x 150.
    Bore, pocket, stator seats, windows, height, rib width and top unchanged; rib toe at y = 55. Volume 141.7 cm3
    (296.2), 126 g (263).
  - Foot screws (owner: "three holes on the outer side, the strength rib, and then two holes on the inside ...
    each side should take a 2040 side by side or take a 2060 underneath the entire block"): per side two at
    x = +/-20, y = 45 and three at x = 0, +/-20, y = 65. 10 x M4 (12). The rows are 20 mm apart, so a 40 x 20
    lying across under each end also fits; read from the owner's sentence, not confirmed.
  - Results on the branch: `arm.py` 0 clashes; all 15 checks exit 0. `j2_stop_check`: plates on the fork
    0.000 mm / 0 mm3 at q2 = -90 and +90, 0.260 clear at +/-89, 20.34 mm3 in at +/-91 (38.25: shorter pads);
    fork against the rest of the upper arm 4.96 mm over the whole sweep (3.83 at +/-90 before, upper_arm_body);
    folded forearm at q2 = 0: 4.96 (4.50, el05_j6); fork to base_sleeve 1.50 at every q1. `j2_range_check`:
    ears 17.4 cm3 (37.8); positions under 1.5 mm from the ears 328 (362), the ears alone in the way 0 (2).
    `fastener_check` FAILURES: 0, base_to_profile 10 of 10. `loads`: link 0 453.1 g (590.5), link 1 113.6 g
    (131.6), moving 3155 g (3173). No other check's record changed.
  - Written: `exports/stl/turret_fork.stl`, `base_sleeve.stl`, `exports/step/arm_home.step`, `export_arm.txt`,
    `bom_fasteners.txt`; `BOM.md` (10 M4, 10 T-nuts, 60 x 20 profile). Renders redone: the ten `arm_*.png`
    (clean_*.py, 2400 x 1600, --distance 1150, white) and the six `j1thrust_*.png` (j1_stack_view.py,
    j1_stack_exploded.py, base_view.py; presets guessed from the names, the commands were not on record).
  - Not done, not checked: nothing sized for load (the 1.35 mm walls, the shorter pads, the foot on ten
    screws); the J1 plugs now stand past the sleeve's outline (30 mm; the mated plug is taken as 8 mm past
    the 28.5 barrel in lib/robstride_rs00.py, marked UNVERIFIED there; mated plugs are not in the clash list);
    `sim/` not rebuilt: its meshes, MJCF, URDF, masses and videos are main's; `export_wrist.py` not run (nothing
    of the wrist changed); no review pass.
- 2026-12-15 .. 17, hard stops at J1, J3 and J4 (branch `joint-stops-j1-j3-j4`, base main a15ddbc; requirement and plan
  docs/changes/2026-12-17-joint-stops-j1-j3-j4-requirement-plan.md). Owner: "hardware blocks so that each joint can't go
  beyond its range of motion ... J1 and J4 should be done with the spacer"; the dog tapers inwards; J1 keeps +/-210 with a
  loose shuttle, its fixed block on +Y; one spacer print for J1 and J4; J3 0 .. 180 ("no need to go beyond that"; 0 .. 270
  before); J5 and J6 left for later. Every figure is the agent's; nothing is sized for load.
  - links.rs00_thrust_spacer: one dog at 90 deg, r 17 .. 20, 8.8 mm across at the spacer and 7.2 at its tip, z 1.6 .. 3.6
    above the rotor face (7292.4 -> 7340.7 mm3).
  - J4 (+/-90): pocket through the elbow housing's plate, r 18.5 .. 20.5, what the dog sweeps, ends cut to the dog's flanks.
  - J1 (+/-210): base sleeve's bore opened to r 20.5 all round; fixed block 70 deg about +Y in the plate's lower half; the
    dog passes 0.4 mm over it; new loose part j1_shuttle (100 deg), 720 - 30 - 70 - 200 = 420 (141685 -> 140550 mm3).
  - J3 (q3 180 and 0): four pads on the elbow housing's block face beside the cheeks, cut to the sweep of the upper arm's two
    J3 plates (housing 170.1 -> 172.7 cm3, 151 -> 154 g). The fold end had no contact before.
  - checks/joint_stop_check.py (new): FAILURES: 0. At every limit 0.000 mm / 0 overlap; one degree inside clear (J4 0.288,
    J1 shuttle to block 0.291, J3 0.169 mm); one degree past overlap (1.01, 1.09, 26.4 and 12.0 mm3).
  - arm.py: 7 poses, 0 clashes. The 15 older checks exit 0. Records changed: elbow_housing_mass, loads (moving mass 3155 ->
    3157 g), spacer_fit_check (volume), fastener_check (42 parts), skeleton_check (sizes, j1_shuttle), j4_elbow_check
    (seat under the lower washer 937 -> 799 mm2; housing to J3 plate 0.00 at q3 = 0, the stop), j2_stop_check and
    j2_range_check (j1_shuttle listed with the base; j2_range_check's grid now J3 0 .. 180, the ears alone in the way: 0).
  - Looked at renders/jointstop_j1_top.png, jointstop_j4_top.png, jointstop_j3_cut_side.png (views/joint_stop_*.py).
  - Not done / known: hand sums only, not checked: the stops hold about 3 N.m at J1 and 6 N.m at J4 before PETG crushes
    (RS00 peak 14 N.m); nothing limits the speed or torque a motor meets a stop with. The lower washer has no seat from r 18.5
    to 20.5 (needle track from 19.5) over 210 deg at J4 and all round at J1. The dog's flank is 29 deg off radial, so a stop
    load pushes the mating face outward at about 0.55 of it; at J1 that is the loose shuttle against the ring's wall. Print
    orientation and overhangs of the dog (3 mm) and of the housing's lower pads not looked at. sim/ is stale (meshes, and
    conventions.RANGE_DEG still has J3 0 .. 270); docs/adr/0001 quotes that range. BOM.md untouched (no bought part).

- 2026-12-13, branch `rest-stops` (base `main` ddde2d0): carrier bridge raised, rest tabs on the J6 carrier, TPU ring
  on J5 (owner). Requirement and plan: `docs/changes/2026-12-13-rest-stops-*.md`.
  - Owner: at rest, unpowered, the tool points straight forward ("a simple tab at each end of J6 that rests on J2
    plates") and the forearm is level ("a ring (to be printed in tpu) that goes around J5"); the ring slides onto the
    J5 motor before it goes into the bracket; "raise it to 18 to give it 12mm clearance off the barrel" so the
    XT30 (2+2) plug on J5's upper port passes under the bridge.
  - Bridge: `params.J6_GAP_TO_J5` 18.0 (9.5), `J6_FACE_Z` 90.5 (82.0). Everything on J6's output is 8.5 mm further out:
    J5 axis to rail seat 155.9 (147.4), to fingertips 236.9 (228.4).
  - Tabs (`wrist._rest_tabs`, part of `wrist_j6_carrier`): a strut off each leg toward the upper arm, |y| 34.55 .. 42.55,
    and a foot stepped in to |y| 28.0 that hooks the front of the J2 plate's round end (R 32.5 about the J2 axis, which
    is 66.5 from the J5 axis at rest). The foot is 25.5 mm or more along the tool axis (`TAB_Z0`), 43 .. 57 toward the
    upper arm: nearer than 25.5 it swings into the bracket and the forearm body before q5 = 90. First expected 15 to
    20 mm forward, on top of the round end; that cost `wrist_down`. Level with the bridge's top face, so they print on
    the bed with it. q5 > 0 is tool-down.
  - Ring (`wrist.j5_rest_ring`, new part `wrist_j5_rest_ring`, in `j5_bracket_parts`, TPU): band 2 mm on the 57 mm
    barrel, y -13 .. 13 (plug shrouds start at 16.1), one pad on +X out to 39.0 from the J5 axis (1.5 under the bridge),
    16 mm long, cut to the J2 motor's barrel: 9.5 mm on the centreline. It lands on the J2 motor's casing, not on the
    plates (the J5 barrel ends at |y| 25.55, the plates start at 27.5). Nothing keys it round the barrel.
  - Built, `checks/rest_stop_check.py` (new): exit 0, FAILURES: 0. Tabs on both J2 plates at q5 = 0: 0.000 mm, 0.00 mm3;
    q5 -1: 0.912 mm clear; q5 +1: 79.49 mm3 cut. Ring on `rs10p_j2` at q3 = 180: 0.000 mm, 0.00 mm3; 179: 3.765 mm clear;
    181: 1542.68 mm3 cut. Ring seated: 0 overlap with `rs00_j5`, 2.549 mm from the bracket.
  - Built, `checks/j5_sweep_check.py` (new; 5 deg steps, q5 -110 .. 110, angles shared over spawned processes):
    **exit 1, FAILURES: 2**, both the same line: the plug box on J5's upper port (16 x 6.3 x 10 mm, the owner's assumed
    plug, no cable) comes within 1.20 mm of the carrier at q5 = 10; the check wants `RUN_CLEAR` 1.5. On main it was
    0.00 (nothing could be plugged). Not fixed: 18.0 is the owner's figure; about 18.3 would give 1.5. q5 clear range:
    home -110 .. 90 (main: -95 .. 95; the tabs meet the bracket from 95, 142 mm3), rest -110 .. 0 (main: -95 .. 35; the
    tabs stop it at 0).
  - **Lost range, found by `j2_stop_check` and `j2_range_check` (neither fails on it): the struts are in the fork
    walls' width (|y| 37 .. 45).** Forearm fully folded (q3 = 180) and the shoulder lifted: the carrier cuts into the
    fork at q2 = -30, -15, -5, 0 (2464, 6188, 7238, 7882 mm3); clear at -90 (3.83 mm) and -60 (4.96). On main those
    were clear (4.96, 4.96, 4.96, 4.50 mm). `j2_range_check`'s grid (sim angles, J2 = q2 + 90, J3 = 180 - q3): carrier
    against the ears from J2 50 at J3 0 (main: nothing below J2 100 at J3 0); at J3 10 the first carrier rows are J2 110
    and beyond, where other parts already cut into the base. So the arm has to open the elbow about 10 deg before the
    shoulder passes about 40 deg from rest. Positions under 1.5 mm to the ears: 427 (362). Not shown to the owner
    before the build; reported with it.
  - `arm.py`: 7 poses, 0 clashes. The other checks (assembly, body, d405, dovetail, elbow_housing_mass, fastener,
    j2_range, j2_stop, j4_elbow, j6_sweep, joint, loads, rest_contact, roll, spacer_fit) exit 0; fastener_check
    FAILURES: 0, 178 screws as before; j6_sweep CLASHES: 0. `rest_contact`: 0.00 mm carrier to both J2 plates and ring to
    `rs10p_j2`; bracket to the plates 5.50 as before. Volumes: `wrist_j6_carrier` 50862.42 to 71790.07 mm3,
    `wrist_j5_rest_ring` 13008.47 (new); no other printed part changed. `loads`: moving mass 3196 g (3163); J2 in
    'reach' 8.92 N.m (8.71), J3 in 'home' 3.59 (3.45), J5 in 'home' 0.83 (0.76); payload at reach 0.76 kg (0.81).
    The ring is counted as solid TPU, 1.21 g/cm3 (16 g).
  - Exports: `wrist_j6_carrier.stl`, `wrist_j5_rest_ring.stl` (new, axis upright, TPU), `arm_home.step` (51 solids),
    `export_arm.txt`. `views/wrist_exploded.py` knows the ring; no view was run.
  - Rebased onto `main` cb6883b (gripper clock, rail inserts, carrier end cups; old tip kept as
    `backup/rest-stops-pre-rebase`). The figures above are from the old base ddde2d0. Rerun on the rebased tree,
    2026-12-14: `arm.py` 7 poses, 0 clashes; 16 checks exit 0 (rest_stop_check FAILURES: 0 with the same figures;
    fastener_check FAILURES: 0, 178 screws; j6_sweep CLASHES: 0; assembly, body, dovetail FAILURES: 0);
    `j5_sweep_check` exit 1, FAILURES: 2, the same line (plug box 1.20 mm at q5 = 10), clear ranges as above.
    `j2_stop_check`: the same four folded rows cut (2464 .. 7882 mm3). `j2_range_check`: under 1.5 mm to the ears 429
    (main: 362), carrier rows from J2 50 at J3 0. Volumes against main: only `wrist_j6_carrier` (50862.42 to 71790.07)
    and the new ring. `loads` against main: moving mass 3207 g (3173); J2 in 'reach' 8.99 N.m (8.77), J3 3.63 (3.49),
    J5 in 'home' 0.85 (0.78); payload at reach 0.75 kg (0.80). Exports written again: `arm_home.step` 49 solids,
    `wrist_j6_carrier.stl`, `wrist_j5_rest_ring.stl`, `export_arm.txt` (19 STLs).
  - Review fixes, 2026-12-14 (no geometry change: carrier 71790.07, ring 13008.47 mm3 as before): `j5_sweep_check`
    judges the plug box once, over q5 = -90 .. 90 (plug and carrier are both on the wrist), so it now reads
    FAILURES: 1 for the same 1.20 mm; its range lines say whether the clear range is unbroken (both are);
    `params.py`'s comment states the 1.2 mm; `loads.py`'s header and "Assumed" line name the TPU ring; the TPU note is
    in `export_wrist.py`'s output, not `export_arm.txt`; `TAB_Z0` is written from the forearm body (same 25.5).
    Rerun after these: `j5_sweep_check` (exit 1, FAILURES: 1), `loads`, both exports. Then `arm.py` (7 poses, 0 clashes)
    and the other 16 checks were rerun on 46c19da: all exit 0, every record came out byte for byte as committed.
  - Owner, 2026-12-15: "12mm is fine". The 12 mm of air stays; the plug box's far corners pass 1.18 mm under the bridge
    (40.5 - sqrt(38.5^2 + 8^2); 1.20 at the nearest 5 deg step), under RUN_CLEAR. `j5_sweep_check` holds the plug to
    `PLUG_CLEAR` = 1.15 and was rerun: exit 0, FAILURES: 0. Nothing else rerun (a check's limit and a comment only).
  - Owner, 2026-12-15, from renders of four cases (no tab; the two tabs above; two tabs off the bridge onto the J2 plates;
    one centre tongue onto the J2 motor): **the centre tongue**. It replaces the two tabs and everything said of them
    above. Why: with the forearm folded and the shoulder lifted, both plate-landing shapes met the fork 50 deg up from
    rest (the fork's stop ears are in the plates' own width; moving the tabs inside the fork's walls only halved the
    overlap), the tongue at 90, no tab at 100.
    `wrist._rest_tab`: profile from the bridge's underside (x 19 .. 30) down to a foot at x 43 .. 57, z from 25.5, over
    y -13 .. 10, cut to the J2 motor's barrel (R 28.5 about x = 66.5): contact on about 3.5 mm of arc (x 53.8 .. 57,
    arithmetic) by 23 mm. Nothing lands on the J2 plates; both rest stops bear on the J2 motor's casing.
    Rerun on this, all of it: `arm.py` 7 poses, 0 clashes; all 17 checks exit 0. `rest_stop_check` FAILURES: 0: tab on
    `rs10p_j2` at q5 = 0: 0.000 mm, 0.00 mm3; q5 -1: 1.039 clear; q5 +1: 115.70 mm3; ring as before. `j5_sweep_check`
    FAILURES: 0: home clear -110 .. 90 (from 95 the tongue cuts `forearm_lid`, 161 mm3), rest -110 .. 0, plug 1.20.
    `j2_stop_check`, forearm folded: q2 -30 as main (4.96), -15: 3.27 mm, -5: 0.23 mm, 0: 484.90 mm3 cut (main: 4.96,
    4.96, 4.50). `j2_range_check`: under 1.5 mm to the ears 397 (main 362). `rest_contact`: 0.00 mm carrier and ring
    to `rs10p_j2`. Volumes against main: `wrist_j6_carrier` 50862.42 to 68674.45, ring 13008.47 new, nothing else.
    `loads`: moving mass 3204 g (3173), J2 in 'reach' 8.98 N.m (8.77), payload at reach 0.76 kg (0.80). fastener_check
    FAILURES: 0, 178 screws. Exports written again. A plug on J2's port that faces away from the arm (y 20.6 .. 25.8,
    15 mm off the barrel) is 10.75 mm from the tongue (measured on the prototype, same shape). Renders of the four
    cases were shown to the owner; they are not in the repository.
  - Simulation (owner, 2026-12-15: in this branch): `sim/` written again on this arm. The model's checks wanted the
    rest pose free of contact; the rest stops touch there. `sim/conventions.py` names the two contacts
    (`REST_STOPS`: ring and carrier on `rs10p_j2`); `verify.py` leaves them out of the arm-on-arm test in 'rest' (C5, C6,
    and C6b's J3 to 0) and judges them on their own line (at most 0.1 mm in with the joints at exactly 0);
    `showcase.py` and `tcp_6dof.py` leave them out of "touched nothing". First regenerated without more, the convex
    pieces sat 0.58 mm inside the barrel (they fill the hollows cut to it) and J3 stopped at 0.11 deg (that run's record is
    not in the repository);
    `build_model.trim_to_barrel` now cuts those pieces back to planes tangent to the barrel: 0 contact points, 0.000 mm
    at exactly 0. New C6d: rest pose, six motors off, 3 s: J1..J5 -0.02 -0.00 -0.00 +0.01 +0.10 deg, 6 contact points
    on the stops. **J6 is not held: -3.32 deg after 3 s and still turning** (camera and mount above the roll axis; no
    friction in the model; no stop for J6 is drawn): reported in `checks.txt`, not judged. Under the servo the tab
    takes about three quarters of the tool's weight: J5 droop in 'rest' 0.09 deg, 0.19 N.m (0.37, 0.78 before).
    Run: `build_model.py` (49 parts, 343 collision pieces, moving mass 3204.4 g = part list), `verify.py` ALL CHECKS
    PASS, `pick_place.py` PASS, `showcase.py` PASS, `tcp_6dof.py` PASS, each with its video; `render_views.py` stills.
    README.md's four figures corrected (236.9 mm, about 680 mm, 0.75 kg, 3.2 kg); its pictures and `renders/` are
    not regenerated and show the arm without the ring, the tab and the longer wrist.
  - Review fixes to the simulation, 2026-12-15 (no change to the CAD): a contact counts as a rest stop only with J3, J4 and
    J5 within 1 deg of 0 and no deeper than 0.5 mm (`conventions.is_rest_stop`); before, any contact of the carrier or
    the ring with the J2 motor was let through, which a reviewer's scan showed hid the tab driven 27.8 mm into the motor
    by J5 and the carrier's leg on the motor with J4 rolled. `tcp_6dof.py` is main's again (it never visits rest).
    `verify.py` C5 measures each stop's distance to the barrel with the joints at exactly 0 (ring +0.000, tab +0.011 mm;
    0.1 allowed either way; the line before passed with no contact at all); C6d wants the tab bearing (ring 2, tab 4
    contact points). `build_model.txt` lists the pieces cut (`wrist_j5_rest_ring_c6` 3779.8 -> 3562.3 mm3,
    `wrist_j6_carrier_c0` 11846.6 -> 11842.3), and the trim raises if a piece is still inside after 12 cuts. Rerun
    on these: `build_model.py`, `verify.py` ALL CHECKS PASS, `pick_place.py`, `showcase.py`, `tcp_6dof.py` PASS with
    their videos, `checks/rest_stop_check.py` FAILURES: 0. `render_views.py`, `arm.py` and the other CAD checks not
    rerun (no geometry or model change since they ran).
  - Not done: nothing sized or load-checked (the tab; the 35 mm struts were the two-tab design's, the J2 plates' round ends, the longer legs); the
    TPU's squash under the forearm is not modelled, so "level" is nominal; no cable beyond the plug box; renders and
    README not regenerated (README: wrist to fingertips 237.6 and reach "about 670" were already stale: 228.4 on main,
    236.9 now; payload 0.8, moving mass 3.1 kg); `BOM.md` untouched; nothing printed.

- 2026-12-16, branch `rest-stops` (rebased onto `main` a15ddbc, the 65 mm fork): the rest stops redone (owner). This
  replaces the TPU ring and the centre tongue of the 2026-12-13 entry above; the bridge's 12 mm of air stays.
  - Owner: "i dont like the rubber feet. the fact that we have to align it is bad"; the J5 joint is to rest on the J2
    plates. Looked at and not taken: elbow offset 61.0 (bracket lands on the plates, 0 clashes, but a 10 mm plug on
    J4's J3-side port then cuts the J3 motor; scratch branch, deleted); a uniform 9.5 mm TPU ring (the bracket's floor
    is 3.0 under the barrel).
  - `wrist_j5_bracket`: walls' round end 32.5 (28.5), "by that size" the J2 / J3 plates stand outside their motors (4);
    from where the round end stops, one arc each side (R 70.6, tangent at both ends) down to the legs' top corners, so
    the floor is the body's 48 wide (57); the 1 mm edge bevel runs round walls and legs as one outline; a rest block on
    each wall, 1.5 proud of the round end, 16 long, flat face, lands on the J2 plate's round end at q3 = 180.
    `checks/assembly_check.py`'s three corner probes per side moved from |x| 23.9 to 22.9: 23 .. 24 is now bevel.
  - `wrist_j6_carrier`, rest tab (`wrist._rest_tab`): a strap 24 wide off the bridge's end, level and 6 thick, then a
    45 deg run to the J2 motor's barrel, which cuts its end; the bend is two arcs about one centre (R 6 / 12); 6 mm
    fillets, seen from above, from its sides into the bridge's end face, and for those the bridge's top edge on that
    side is no longer rounded (the far edge is). On the way: a 45 deg block straight from the bridge's end (owner liked
    it; it landed higher on the motor) met the bracket's floor at q5 = 80 in every pose, and with J5 limited to 75 the
    three motions in `sim/` had no solution (the top-down pick 26 mm short), so the bend sits as far out as q5 = 90
    needs (every point 25.5 or more along the tool axis). The first root fillets, drawn against the then rounded edge,
    left the part a valid solid that meshed open; `sim/` fell back to the carrier's hull and four of its checks
    failed. `checks/rest_stop_check.py` now tests that carrier and bracket mesh closed.
  - Built on these shapes: `arm.py` 7 poses, 0 clashes; all 17 checks exit 0. `rest_stop_check` FAILURES: 0 (tab on
    `rs10p_j2` at q5 = 0: 0.000 mm, 0.00 mm3, 1.039 clear at -1; blocks on both J2 plates at q3 = 180: 0.000, 0.00,
    3.840 clear at 179; both parts mesh closed). `j5_sweep_check` FAILURES: 0: home clear -110 .. 90 (1.50 mm to
    `forearm_lid` at 90), rest -110 .. 0, plug 1.20. `j2_stop_check`, forearm folded: q2 -5: 2.01 mm, q2 0: 94.78 mm3
    cut (main: 4.96 clear at both): the tab costs the last 10 deg of the folded lift. Volumes against main:
    `wrist_j5_bracket` 87395.25 to 89741.67, `wrist_j6_carrier` 50862.42 to 63273.40, nothing else; no TPU part.
    `loads`: moving mass 3168 g (3155), J2 in 'reach' 8.90 N.m (8.77), payload at reach 0.77 kg (0.80).
    `assembly_check` (not judged): the J5 rotor cuts up to 321 mm3 of the taller walls on the way down (219 on main);
    walls sprung, as before. Exports written; `wrist_j5_rest_ring.stl` deleted.
  - `sim/`: rest stops are the bracket's blocks on the two J2 plates and the tab on `rs10p_j2`
    (`conventions.REST_STOPS`, `REST_STOP_RADIUS`). Model written again (48 parts, 333 collision pieces, 3167.7 g),
    `verify.py` ALL CHECKS PASS (stops +0.089 / +0.089 / +0.011 mm at exactly 0; motors off: J1..J5 within 0.07 deg, the
    tab bearing; J6 still not held), `pick_place`, `showcase`, `tcp_6dof` PASS with their videos, stills rendered.
  - Not done: nothing sized or load-checked (the strap is a 6 mm cantilever about 40 mm long; its contact on the motor
    about 8 mm of arc, arithmetic); nothing holds J6; no cable beyond the plug box; top-level `renders/` and the
    README's pictures not regenerated; `BOM.md` untouched; nothing printed. Not reviewed.

- 2026-12-17, branch `rest-stops`: the J6 rest tab parked, the J5 stopper filleted and bevelled (owner).
  - Owner: "park J6 for now, im super unsatisfied with the change. lets land J5 first"; "Park only the rest tab for J6".
    The strap of the 2026-12-16 entry is off `wrist_j6_carrier`, which is the plain U again with the bridge 12 mm off the
    J5 barrel (both top edges rounded). The tab, its checks and its sim handling are kept on branch `park/j6-rest-tab`
    (1883ba9). Nothing now holds the tool's pitch (J5) at rest, as on main.
  - `wrist_j5_bracket`, the rest blocks: "round out the stopper so the connection between the plate and the small
    extrusion is filleted", then "The outer chamfer breaks at the rest tabs on J5. Fix." The block is drawn into the
    bracket's outline: a flat face 16 long at 34.0 from the J5 axis and from each of its ends an arc R 3
    (`BLOCK_FILLET_R`) back onto the round end, tangent to it; the 1 mm bevel follows it. The arc meets the flat face at a
    corner (an outside one): the block is 1.5 proud, too little for R 3 tangent at both ends. First drawn as a polygon
    added beside the block, with a 0.25 mm step: lofting the bevel from that outline gave an empty part.
  - Built: `arm.py` 7 poses, 0 clashes; all 17 checks exit 0. `rest_stop_check` FAILURES: 0 (blocks on both J2 plates at
    q3 = 180: 0.000 mm, 0.00 mm3; 3.840 clear at 179; 307.17 mm3 at 181; both parts mesh closed). `j5_sweep_check`
    FAILURES: 0: home clear -110 .. 110, rest -110 .. 35, plug 1.20. `rest_contact`: 0.00 bracket to both J2 plates.
    Volumes against main a15ddbc: `wrist_j5_bracket` 87395.25 to 89749.67, `wrist_j6_carrier` 50862.42 to 56846.42,
    nothing else. `loads`: moving mass 3162 g, payload at reach 0.77 kg. Exports written.
    `sim/`: rest stops are the bracket's blocks on the two J2 plates only; model written again, `verify.py` ALL CHECKS
    PASS (stops +0.089 mm at exactly 0; motors off 3 s: J1..J4 -0.02 -0.00 +0.31 -0.03 deg; J5 droops to +36 deg, J6
    -3 deg, reported), `pick_place`, `showcase`, `tcp_6dof` PASS with videos, stills rendered.
  - Not done: the blocks and the J2 plates' round ends not sized; top-level `renders/` and README pictures not
    regenerated; nothing printed; not reviewed. The figures above are from base a15ddbc. Rebased onto main f2b10c6 (hard stops at J1, J3, J4) and
    rerun in full there: `arm.py` 7 poses, 0 clashes; all 18 checks exit 0 (`joint_stop_check` FAILURES: 0 too);
    exports; `sim/` build, `verify.py` ALL CHECKS PASS, the three motions PASS, stills. Same figures; moving mass 3165 g
    (main 3157). Volumes against f2b10c6: the same two parts only.
    Merged to main on the owner's word ("just rebase and merge, run after") as 7454aa1, on 993d587 (trough gripper
    carrier), and rerun in full after: `arm.py` 0 clashes; all 18 checks exit 0; exports; `sim/` build, `verify.py` ALL
    CHECKS PASS, the three motions PASS, stills. Moving mass 3172 g, payload at reach 0.77 kg.
- 2026-12-17, branch `elbow-lobe-55`: elbow housing's round ends 55 mm, J4 5 mm nearer J3, J4 end piece's plate 12 (owner).
  - Owner: "make the J4 carrier's plate to J3 smaller ... cut the dia by 10mm (while keeping all others (tangent line to
    J4 face etc) unchanged), and compensated by adding the 5mm to the J4 to body connector"; from the elbow renders: "yes, J3
    standing proud is the intended effect". Requirement and plan: `docs/changes/2026-12-17-elbow-lobe-55-requirement-plan.md`.
  - `params.ELBOW_LOBE_R = 27.5` (new) is both `links.HOUSING_LOBE_R` and `params.J4_CUP_H`: the housing's top stays flat
    and level with its own round ends (the 2026-12-02 rule), now 27.5 from the J3 axis (32.5). The upper arm's J3 plates
    keep `R_LOBE` 32.5 and stand 5 mm proud. J4 stator / rotor / end piece from J3: 20 / 21 / 29 (25 / 26 / 34).
    `links.J4_JOINT_T` 12 (7): forearm body still 41 .. 179, the same solid as on main; J3 to J5 220.
  - Rotor screws still 6 x M3x16 (owner, from five splits of the 8.1 mm the screw has past the spacer): 4.5 mm of plate under
    the heads (3.8), wells 7.5 deep (3.2), thread 3.50 drawn / 3.60 tightened (4.20 / 4.30). `links.ROLL_END_UNDER_HEAD`.
    The 3.0 minimum in `fasteners.py` is still not calculated.
  - J3's stops (owner: "the most important check is that the 180 degree limit on J3 is still enforced"):
    `joint_stop_check` FAILURES: 0; at q3 = 180 both plates 0.000 mm / 0 overlap, 0.169 mm clear at 179, cut in at 181, as
    on main. The pads are smaller, being cut to the housing's outline: fold pad 873 mm3 each (1243), z 6 .. 27.5 (32.5);
    open pad 473 mm3 (704). Overlap one degree past: 15.40 mm3 at 181 (26.39), 5.42 at -1 (12.01). Contact faces not
    measured. Not enlarged (not asked). J4's dog and pocket moved together; their rows are unchanged.
  - `arm.py` 7 poses 0 clashes; all 18 checks exit 0. Records changed: skeleton_check, j4_elbow_check, elbow_housing_mass
    (housing 128 g, 154 before; J4's plug shroud 15.6 mm below the housing's underside, 10.6 before), loads (moving 3161 g,
    3172 before; end piece 56 g, 42 before; bending at J4's face up about 2 %, the turning forearm being 5 mm longer),
    fastener_check, joint_stop_check. j4_elbow_check: the 15 mm plug box on J4's J3 side is 3.08 mm off the J3 motor
    (0.00 on main).
  - Exports: `forearm_elbow_housing.stl`, `forearm_roll_end_j4.stl`, `arm_home.step`, `export_arm.txt`. `sim/` rebuilt:
    verify ALL CHECKS PASS (moving 3160.6 g), pick and place, showcase, TCP 6-DOF PASS; videos and stills redone.
  - Renders: `views/elbow_view.py` (new: the elbow alone at q3 = 90) -> `elbow_side`, `elbow_iso`; the ten `arm_*`, four
    `j4elbow_forearm_*`, `jointstop_j3_cut_*`, `jointstop_j4_top` redone on white at their old sizes, the camera distance set
    so the subject fills the frame as before. The old cameras were not recorded: presets taken from the names
    (`j4elbow_forearm_under` at azimuth 35, elevation -35). `fluentcad_inspect.py render` uses --azimuth / --elevation only
    with a --preset that is not one of its own. The `j4elbow_forearm_*` renders on main still showed the two elbow plates
    of before the housing.
  - Not done: nothing sized for load (stop pads, the 4.5 mm under the heads); nothing printed; BOM unchanged (same screws);
    no review pass.
- 2026-12-17, hard stops at J5 and J6 (branch `wrist-stops-j5-j6`, base main 1a4b833; requirement and plan
  docs/changes/2026-12-17-wrist-stops-j5-j6-requirement-plan.md). Owner: the stops are for end seeking ("the arm can very
  gently sweep across the range of motion and stop when there's strong resistance"), not fully load bearing; J5 "a very clean
  120 degrees on both ends", tabs "inside the U-shape of the J6 bracket"; J6 "i kinda want 180", by a small printed shuttle,
  as little bought hardware as possible, 2.8 mm tall as drawn. Every figure is the agent's; nothing sized for load.
  - Why J6 +/-180: with the wrist doing a yaw (J4 90, J5 the yaw, J6 -90) a +/-90 J6 sits on its stop at roll 0 and rolls one
    way only (worked through params.frames, 2026-12-16).
  - J5: on main the bare carrier glanced on the bracket at 119.5 (1.49 mm3 in at 120). wrist.j6_carrier: two tabs under the
    bridge, one over each bracket wall and on to the leg, cut to the bracket's sweep to +/-120, nothing within 36.4 mm of the
    J5 axis; the bracket at +/-120 also cut out of the carrier (3 mm3 off the bridge's lower edges). 56846 -> 59551 mm3.
    The bracket is unchanged.
  - J6: params GRIP_BOSS_H 1 -> 4, GRIP_GAP_TO_J6 9 -> 12, PAD_INSERT_Z + 3: everything on the J6 rotor 3 mm further out
    (J5 axis to fingertips 236.9 -> 239.9). gripper.j6_disc: flange to r 23 (flush with the barrel) at z 0.5 .. 4, open
    step under it from r 17.85, pocket +/-24.145 deg at 247.5. New printed j6_shuttle (4.7 x 7.8 x 2.8 mm, loose, in the
    pocket) and bought j6_stop_screw (M3 x 6 set screw at 67.5 deg, 1.5 proud; drawn as its proud part, placed with the
    J6 carrier). Travel (360 - 20 - 8.29) + (48.29 - 20) = 360.
  - checks/joint_stop_check.py (J5 and J6 added): FAILURES: 0. J5: 0.000 mm / 0 at +/-120, 0.339 clear at +/-119, 126.87
    mm3 at +/-121, 1.5 mm from -112 to 112; home pose at +/-120, everything on J5's output against everything else: no
    overlap. J6: shuttle on screw and on the pocket's end 0.000 / 0 at +/-180, 0.361 clear at +/-179, 0.65 mm3 at +/-181;
    disc 0.2 over the screw, shuttle 0.15 off the motor's face.
  - arm.py: 7 poses, 0 clashes. The 18 checks exit 0. fastener_check first failed its naming lint (a constant named
    STOP_SCREW_R; now fasteners.M3.d, same size) and passes. Records changed: skeleton_check (lengths, sizes, two parts),
    loads (moving mass 3161 -> 3167 g, J2 middle case 5.83 -> 5.87 N.m), d405_check (all z + 3), rest_stop_check (carrier
    volume, triangles), fastener_check (44 parts), j2_range_check (the tool is 3 mm longer: positions within 1.5 mm of the
    J2 stop ears 352 -> 356; the ears alone in the way 1 -> 2: new at sim J2 60, J3 40, wrist (0, 90, 0), grip_finger_b
    0.2 mm3 into an ear; the other, J2 110 J3 0 wrist (0, -90, 0), was there on main).
  - Looked at renders/jointstop_j5_cut_side.png and jointstop_j6.png (views/joint_stop_j5_view.py, joint_stop_j6_view.py).
  - Not done / known: at q5 = +/-120 the carrier is 0.507 mm from the forearm's body / lid (under RUN_CLEAR; shown to the
    owner). Folded in the rest pose J5 reaches +35 only (j5_sweep_check), so end seeking is done unfolded. Shuttle faces
    about 4 mm2: hand sum 72 MPa at the EL05's 6 N.m peak, 22 at 1.8 rated. J6 sweep with the shuttle against the screw is
    in joint_stop_check only (j6_sweep_check turns the shuttle with the disc and does not pair it with the screw). Cables
    and a plug on J5's upper port beyond +/-90, and cable twist at J6 +/-180: not looked at. Print orientation of the disc
    (step and pocket are overhangs flange down) and of the shuttle not chosen. sim/ stale (meshes, lengths; its ranges
    still J3 0 .. 270, J5 and J6 +/-90). The other J6 drafts (plate and tooth, two pins, ball) stay on explore/wrist-stops,
    uncommitted.

- 2026-12-17, branch `explore/s-curve-proto` (base main a15ddbc): S-flanked dovetail and one-arc plate outline (owner).
  - Owner: "make the dovetail wedge itself more of an s curve instead of a straight edge"; the J2/J3 plates' edge
    from the round end to the tongue "a curve where the tangents match". Chosen from side-by-side renders
    (`renders/scurve_*.png`): flank n = 2.2, outline "arc". Fit 0.1 mm after two test prints (0.15 "fits nicely",
    0.1 "fits wonderfully"); the S flank's overhang accepted as print-and-try.
  - Dovetail (`links._dt_pin`, `DT_FLANK = 2.2`): each flank is t^n / (t^n + (1-t)^n) with n = 2.2 in place of the
    45 deg line; it leaves the seat face square and meets the tip face square; 65.6 deg from the pin's axis at
    mid-depth. Depth, root and tip widths unchanged (4.3 / 12 / 20.6 on the two bodies). `DT_FIT` 0.1 (was 0.15) on
    every face. Every dovetail goes through `_dt_pin`: both bodies' sockets, the four upper-arm plates, the forearm
    roll end's legs, the J5 bracket's legs (and the dormant J4 cup and elbow plates). `DT_FLANK = None` gives the
    straight flank back.
  - Plate outline (`links._plate_sketch`, `PLATE_NECK = "arc"`): one arc each side, tangent to the 32.5 round end and
    to the tongue's side, ending at the body's end; R70.6 (leaves the round end at 23.4 deg). It replaces the straight
    taper and the R15 neck fillet. The same arc as the J5 bracket walls on branch `rest-stops` (a9956ba). The turret
    fork's walls (`shoulder.py`) keep the straight taper.
  - `checks/dovetail_check.py`: the socket's width is measured on the socket as cut (it assumed 45 deg flanks):
    20.80 mm at its widest, 4.40 deep; 4.05 mm of body to each screw hole; 2.10 mm socket floor to nut pocket floor.
  - Checked: all 15 `checks/*.py` exit 0; `arm.py` 0 clashes in 7 poses.
  - Written: `exports/stl/link_body.stl`, `upper_arm_plate_motor.stl`, `upper_arm_plate_pivot.stl`,
    `forearm_roll_end_j4.stl`, `wrist_j5_bracket.stl`, `exports/step/arm_home.step`, `export_arm.txt`.
    Test prints (pin and socket cut from the pivot plate and the body's side wall, a 40 mm pair and a 12 mm pair)
    were written by `export/export_dovetail_coupons.py`; script, its view, renders and STLs removed 2026-12-18 (owner:
    "we dont need them checked in"); they are in the history up to 7241ac3.
  - Not done: `README.md` and the arm renders not regenerated; `sim/` not rebuilt; nothing sized for load; only the
    upper-arm seat was test printed; no review pass.

- 2026-12-18, branch `explore/s-curve-proto`, rebased on main f0a9817: link body prints without supports inside (owner).
  - Owner: "a few slopes with an angle thats pretty steep that the slicers will autodraw supports on, lets make all
    the inner overhangs angled more nicely so they dont need supports". The body prints lid side up.
  - Measured on the body before (angle from level, 0 = flat ceiling): the cavity's two lid-side corners 45 deg with a
    1.34 mm level strip above them between the seats (the lid ledge's underside); the 16 nut pockets' roofs 30 deg;
    a 0.5 mm pocket with a level roof in each end wall, left by the side ribs' notches. Lid bosses' undersides 60.
  - Now (`links._cavity_solid`, `_nut_roof`; `CAVITY_ROOF = 60`, `NUT_ROOF = 45`, both the agent's figures): between
    the seats the side walls lean in at 60 deg from the wall to the edge of the lid plug's opening, no level strip;
    behind the seats the lid-side corners are square (the cavity there is narrower than the opening); a 45 deg gable
    over each nut pocket, the upper row's ridge cut level 1 mm wide at the lid plug's floor (a full peak would cut
    0.5 mm into the ledge); rib notches stop at the end walls. Lid bosses unchanged.
  - Left as it is: the dovetail socket's upper flank, on the outside (about 44 deg at mid-depth, near level where it
    meets the seat face and the socket floor); it is the shape the owner test printed.
  - Found on the rebased tree: the elbow housing's four J3 stop pads follow the upper-arm plates' outline, so the
    one-arc outline changed them: 3.02 cm3 (2.69), x 32.0 .. 43.2 (41.5); housing 144.45 cm3 (144.13).
    `joint_stop_check` FAILURES: 0. (Commit 9776a41's message says the housing's solid is unchanged: wrong. It was
    compared after the pads had been built and cached.)
  - Checked on the rebased tree: all 18 `checks/*.py` exit 0; `arm.py` 0 clashes in 7 poses. Body one valid solid,
    127.9 cm3 (126.9), 0 overlap with the lid.
  - Written: `export_arm.py`, `export_wrist.py` (21 + 3 STLs, `arm_home.step`).
    Renders: `renders/body_overhangs_section.png`, `renders/scurve_parts_*.png`.
  - Not done: `README.md` and the arm renders not regenerated; `sim/` not rebuilt; nothing sized for load; the body
    with the new inside has not been printed; the turret fork's walls keep the straight taper; no review pass.

- 2026-12-18, branch `explore/s-curve-proto`: J2 stop pads on the turret fork follow the plates' one-arc flank (owner).
  - Found after the merge (main ed051fc): the fork's four J2 stop pads were drawn for the plates' straight flank
    (`shoulder._stop_flank`). The one-arc outline of 2026-12-17 lies up to 1.5 mm inside it, so the plates no longer
    met the pads: `j2_stop_check.txt` read 1.500 mm of air at q2 = +/-90 and 1.072 at +/-91 (0.000 and a cut before).
    The check only wrote those rows and exited 0, so "all checks exit 0" on fe3ba54 .. ed051fc did not cover it. Fork
    and plates exported in that state (f6c0a54 .. ed051fc) have no working J2 hard stop.
  - Owner: "update the turret fork so that it still stops at 90". The plates keep the arc.
  - Now (`shoulder._stop_arc`, `_stop_span`, `_stop_top`, `_stop_profile`): each pad's top is the plates' own arc
    (R70.63 about (41.00, -94.63) in the fork's x, z with the arm level), so a plate lands on it face to face. Pad top
    z -26.60 at its inner face, -24.51 at the floor's end (flat pads: -28.33, -25.94). Pads still x 22.0 .. 32.5,
    vertical sides, standing on the bed. Fork one valid solid, 105.7 cm3 (104.6), 94 g (93). `PLATE_NECK = "taper"`
    still gives the flat pads; "spline" raises (not drawn).
  - `checks/j2_stop_check.py` now judges the limit rows and exits 1 on a failure: at +/-90 both plates touch (gap
    <= 0.005 mm) without cutting in (<= 0.05 mm3); at +/-88, +/-89 clear; at +/-91 cut in. First run on the new pads:
    FAILURES 2 (the two -X pads were extruded to the wrong side, a mirrored wire; fixed, with an assert on the
    profile's facing). Then: +/-88 0.462 mm, +/-89 0.238 mm, +/-90 0.000 mm / 0.00 mm3, +/-91 20.93 mm3. FAILURES: 0.
  - Checked: `j2_stop_check`, `j2_range_check` (ears 18.4 cm3, were 17.4; positions under 1.5 mm from the ears 358,
    were 356; the ears alone in the way 2, as before), `assembly_check`, `fastener_check`, `loads`, `joint_stop_check`,
    `rest_stop_check`, `rest_contact`, `j5_sweep_check` exit 0; `arm.py` 0 clashes in 7 poses. Not rerun: the other
    nine checks (nothing of theirs touches the fork).
  - Kept by hand (owner, 2026-12-18: some J2/J3 plates with the straight flank are already printed; a one-off, no
    script writes it): `exports/stl/old/turret_fork_for_straight_flank_plates.stl`, the fork STL of main f0a9817.
  - Written: `exports/stl/turret_fork.stl`, `exports/step/arm_home.step`, `export_arm.txt`. Renders:
    `renders/j2_stop_arc_*.png` (`views/j2_stop_arc_view.py`).
  - Not done: `README.md` and the arm renders not regenerated; `sim/` not rebuilt; nothing sized for load; the other
    checks that only write rows (no FAILURES line) have not been read through for the same kind of miss.
- 2026-12-18, branch `housing-corner`: elbow housing's far end corners chamfered 8 mm (owner).
  - Owner: "chamfer the top of the j4 joint ... at rest position the face is pointing straight up"; the housing's far end face, its
    two long edges; "lets do a chamfer 8", after renders of 4 / 8 / 12 and of an arc about the J4 axis (R 40.84, the J4 end piece's
    corners' circle: 0.4 mm off the chamfer) and an R 8 fillet. The cable channel and printed clip of 2026-12-17 (branch
    `cable-channel`, never merged) are dropped: "the chamfer is enough"; branch deleted.
  - `links.HOUSING_END_CHAMFER = 8.0` in `_housing_plan()`. Housing 142.5 cm3 (144.4), one valid solid; the cut ends 0.5 mm short
    of the J4 end piece's corners; 11.7 mm of wall to the motor's bore. Requirement: `docs/changes/2026-12-18-housing-end-chamfer-requirement-plan.md`.
  - Run on main ed051fc: `arm.py` 7 poses 0 clashes; all 18 checks exit 0. Merged on 8f51178 at the owner's word before the
    records were redone ("rebase on top of main, merge this in now"): on that tree only the forearm parts were built (same housing).
  - Records on the merged tree (main c3a61af; reduced run, owner: small changes get `arm.py`, the checks that touch the part, no
    sim videos): `arm.py` 7 poses 0 clashes; elbow_housing_mass, j4_elbow_check, joint_stop_check (FAILURES: 0), loads exit 0 and
    their records redone (housing 142.5 cm3, 127 g; moving 3166 g; they also pick up the RS10P spacer's smaller boss, 5.6 cm3, which
    elbow_housing_mass and j4_elbow_check had not been rerun for). Export: housing STL, STEP, `export_arm.txt`. 19 renders redone.
  - Not done: the other 14 checks not rerun on the merged tree (all 18 exit 0 on ed051fc with the chamfer); `sim/` still has the
    square corners (on ed051fc the rebuilt sim's verify and three motions PASS; those files were not kept); no review pass.
- 2026-12-19, branch `split_j5_fork_plates` (base 7d8be38; requirement docs/changes/2026-12-19-split-j5-fork-plates-requirement.md):
  the J5 bracket split into two plates (owner).
  - Owner: "split the J5 fork into 2 plates just like the J2J3 plates"; no floor; the outer faces stay where they are ("no need
    to expand the outer face"); a cup round each end of the motor, its rim "flush with the top of the dovetail" (first asked:
    2 mm); `sim/` not rebuilt now ("ill rebuild later together with other changes"); no plan document ("skip the plan").
  - Asked first and dropped: 8 mm flat plates with the cup cut in, as at J2 / J3. The RS00 is 51.1 mm long, so its ends stop
    1.95 mm short of the 55 mm body's seats (the RS10P, 59.1, stands 2.05 mm past them): a flat plate never reaches it.
  - `wrist_j5_bracket` is gone. `wrist_j5_plate_motor` (-Y: the spacer's 38 mm hole, 6 x M3 into the stator) and
    `wrist_j5_plate_pivot` (+Y: 4 x M3 into the rear cap, the pivot sleeve's insert): `wrist.j5_plate_motor()`,
    `j5_plate_pivot()`, drawn together and parted at the mid-plane. Leg as before (5.55 mm, dovetail pin, 4 x M3;
    `link_body` unchanged). Wall above the body's end: |y| 23.2 .. 33.05 (9.85 mm); it stands 4.3 mm inward of the leg's seat
    and sits there on the body's end face. Cup r 29.0 (`wrist.CUP_R`, the 0.5 mm of J2 / J3: the agent's), 2.35 mm deep
    (`CUP_DEPTH`), rim at |y| = 23.2 (`RIM_Y` = seat less `links.BODY_DT_H`), 7.5 mm of wall behind the motor's end as before;
    the rim is the wall's whole inside face (the agent's). Outline, rest blocks, screw seats: as they were.
    Gone with the floor: the plug slot, the 45 deg blend onto the body, the wall-to-floor fillets.
  - Edge chamfer (owner, on the renders: "the same amount of chamfer as the J2J3 plates", then "can we change this to chamfer
    also"): `wrist.BR_EDGE_BEVEL` = `links.MOTOR_PLATE_CHAMFER`, 2.0 mm x 45 deg (1.0 before), round the same outline (round end,
    side arcs, rest blocks, legs), and cut by `chamfer()` on each outside face's outline (`wrist._j5_plate_chamfer`, as
    `links._ua_plate_chamfer`); two lofts to an inset outline before. Built with it: plates 35.98 and 44.62 cm3, one valid solid
    each, 0 overlap with the J5 motor, 0.000 mm on both cup floors; the lofted 2 mm plates were 0.34 mm3 more each. Carrier
    59574.2 mm3, tabs 3501.8 mm3 (cut from the plates, so they changed again). `assembly_check.py`'s outer-skin probes follow
    the bevel's size (|x| = 21.9; not rerun).
  - Assembly changed: the cups hold the barrel, so the walls cannot be sprung over the motor. Motor and the two plates go
    together first (a plate comes off the motor's end along the J5 axis with 0 overlap; lowered between plates in place the
    motor cuts 354 mm3 at 2 mm), then slide onto the body's dovetails as one. `parts/wrist.py` docstring, README.
  - Measured with the 1 mm lofted bevel (the tree as first built; none of this rerun with the 2 mm chamfer): plates 36.44 and 45.08 cm3 (bracket 89.76), one valid solid each, 0 overlap with each other, with the J5 motor
    (0.000 mm on both cup floors) and with the body. The plug box on J5's lower port: 0.81 mm to the pivot plate's rim
    (1.59 to the bracket), 0 overlap; the box is the owner's assumed size, not a measured plug. Link 4 582.1 -> 574.8 g,
    moving 3166 -> 3158 g.
  - `wrist_j6_carrier` is not redrawn but its solid changed, because its stop tabs and limit cuts are cut from the plates:
    59551.0 -> 59553.6 mm3, tabs 3452.6 -> 3451.7 mm3 (1 mm bevel). J5 stops as before at the limits (0.000 mm at +/-120, clear at +/-119);
    one degree past they cut 99.49 mm3 (126.87 with the bracket). What on the bracket the difference was is not traced.
  - Checked with the 1 mm lofted bevel, on base 7d8be38, not rerun since (owner, asked full or reduced rerun: "eh, not needed"):
    `arm.py` 7 poses, 0 clashes. Exit 0: assembly, body, d405, dovetail, elbow_housing_mass, fastener,
    j2_range, j2_stop, j4_elbow, j5_sweep, joint, joint_stop (FAILURES: 0), loads, rest_contact, rest_stop, roll, spacer_fit.
    j6_sweep_check never finished on the split (stopped by hand after more than two hours beside another job): its record is the
    bracket's. Every `checks/*.txt` in this change is therefore of the 1 mm plates.
    Changed records: the part's name and count in assembly, dovetail, fastener (45 parts, 37 joints, 176 screws: the eight leg
    screws are two joints of four, `j5_plate_motor_legs`, `j5_plate_pivot_legs`), j4_elbow, joint, rest_stop, skeleton,
    spacer_fit; loads (mass); j5_sweep (overlaps of the carrier with the J2 motor outside the rest pose's range, 1 .. 2 mm3
    more); joint_stop (the +/-121 rows). assembly_check's "motor lowered into the bracket" rows are replaced by the rows above.
  - Written after the rebase onto main 9aac831, with the 2 mm chamfer: `exports/stl/wrist_j5_plate_motor.stl`,
    `wrist_j5_plate_pivot.stl` (66.5 x 113.5 x 9.85, closed meshes), `wrist_j6_carrier.stl`, `arm_home.step` (52 solids),
    `export_arm.txt`; `export_arm.py`'s 21 STLs came out byte for byte as on main. `bom_fasteners.txt` is of the first build.
    `wrist_j5_bracket.stl` deleted (not kept in `old/`: the agent's). Plates' print orientation: outside face on the bed, cup
    and pin up (the agent's). BOM: joint names only. Renders (new, of the lofted 2 mm build): `wrist_j5_plates_iso`,
    `wrist_j5_plates_inside` (`views/bracket_view.py`), `wrist_iso` (`views/wrist_view.py`).
  - Not done: nothing checked with the 2 mm chamfer or on the rebased tree: not `arm.py`, not one of the 18 checks; whether the
    J5 stops still land at +/-120 with the recut tabs is not known. `sim/` still has `wrist_j5_bracket` (owner); the ten `arm_*`
    and four `j4elbow_forearm_*` renders still show the bracket; nothing sized for load, and the two walls are now tied only by
    the motor and the body (stiffness not looked at); nothing printed; no review pass.

## Open
- J1/J2 draft, known issues ('folded' clashed with the round flange; clear with the
  rectangular one): J2's and J3's body-facing plugs point at the body's end wall, outside its cable opening (2026-12-02: the body's ends now stand 12.5 mm off the barrels, the plug sits in that gap);
  the pivot plate is 5.35 mm thick at the clamp screw's insert, from the floor of the ring's 0.6 mm recess to the floor of the 2.05 mm motor cup (probed on the built part at 8 points round the bore, 2026-12-04; the "7 mm" here before predates the cup and the recess); rest contact (J5 bracket on the
  shoulder) is missing: 5.5 mm gap when folded, see rest_contact.txt (6.95 mm before this change;
  elbow offset 66.5 - 32.5 plate end - 28.5 bracket end). Owner: fix on a later branch; no mated plugs in the clash list; nothing sized or load-checked. 2026-12-13: the rest contact is now the TPU ring on J5 against the J2 motor and the J6 carrier's tabs on the J2 plates (entry above); the bracket still stands 5.5 mm off the plates.
- Forearm: elbow bracket (66.5 mm offset) -> body -> J4 motor mount. Wrist bracket on J4's
  output carrying the J5 motor. To be designed.
- Rack-and-pinion gripper (2026-12-06; 2026-12-13): at full open the jaws and the carriages' ends meet the end walls
  of the carrier's end cups (rigid, no TPU); nothing but the pads meeting stops them closed. MGN7C carriage sizes in
  lib/mgn7c_linear_guide.py are still from memory, and the fingers now hang on its four M2 threads alone.
- Rest stops (2026-12-17): a plug on J5's upper port has 1.18 mm to the carrier (accepted by the owner, 2026-12-15);
  nothing holds J5 (tool pitch) or J6 (tool roll) when unpowered (the J6 carrier's rest tab is parked on
  `park/j6-rest-tab`); the cable from J5's upper port to J6 and the gripper motor is not routed; the blocks are not sized.
