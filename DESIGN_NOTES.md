# Design notes: `robstride_piper_arm_v2`

Decisions made with the owner, in order. Numbers live in `params.py`.

## Folders
Since 2026-11-21 (owner, branch reorg-dirs) the scripts are sorted by kind: `parts/` (links, shoulder, wrist,
gripper, gripper_mech), `checks/` (the `*_check.py` scripts, rest_contact.py and every `.txt` they and arm.py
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
- Joint order: PiPER (J4 roll, J5 pitch, J6 roll). J4 motor position: see 2026-11-20 below.
- Upper arm 220 mm. Forearm J3 to J5 also 220 mm, so J5 sits directly over J2 at rest.
- Elbow: in-plane offset of 66.5 mm, sized so the forearm folds flat onto the upper arm.
- Wrist: J5 motor centred across the forearm, J6 and gripper motors in line after it.
  The side-mounted J5 motor (Maker Arm style) was tried and rejected.
- Gripper: copy the Maker Arm gripper (crank and rods onto a 160 mm MGN7 rail, about 105 mm
  opening), housing resized for the EL05.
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

- 2026-11-20: J4 moved to the wrist end of the forearm. The forearm body is fixed to the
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
  - Plate screws: still 4 per plate (owner), at x = +/-13.5 (were 11) beside the socket, 7.5 mm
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

## Open
- J1/J2 draft, known issues ('folded' clashed with the round flange; clear with the
  rectangular one): J2's and J3's body-facing plugs point at the body's end wall, outside its cable opening;
  the pivot plate is 5 mm thick at the clamp screw's insert; rest contact (J5 bracket on the
  shoulder) is missing: 5.5 mm gap when folded, see rest_contact.txt (6.95 mm before this change;
  elbow offset 66.5 - 32.5 plate end - 28.5 bracket end). Owner: fix on a later branch; no mated plugs in the clash list; nothing sized or load-checked.
- Forearm: elbow bracket (66.5 mm offset) -> body -> J4 motor mount. Wrist bracket on J4's
  output carrying the J5 motor. To be designed.
