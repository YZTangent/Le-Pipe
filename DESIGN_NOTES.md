# Design notes: `robstride_piper_arm_v2`

Decisions made with the owner, in order. Numbers live in `params.py`.

## Settled
- Motors: RS00 at J1, J4, J5. RS10P at J2, J3. EL05 at J6 and the gripper.
- Joint order: PiPER (J4 roll, J5 pitch, J6 roll). J4 motor position: see 2026-11-20 below.
- Upper arm 220 mm. Forearm J3 to J5 also 220 mm, so J5 sits directly over J2 at rest.
- Elbow: in-plane offset of 66.5 mm, sized so the forearm folds flat onto the upper arm.
- Wrist: J5 motor centred across the forearm, J6 and gripper motors in line after it.
  The side-mounted J5 motor (Maker Arm style) was tried and rejected.
- Gripper: copy the Maker Arm gripper (crank and rods onto a 160 mm MGN7 rail, about 105 mm
  opening), housing resized for the EL05.
- Link bodies: bevelled boxes, 46 mm thick (thinned from 58 so the J4 bearing clears the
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
  sleeve. Owner is not yet convinced; this is a print-and-try prototype.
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
- 2026-11-20, later (owner; SUPERSEDES the two-C J4 mount and the 60 mm flat-floored wrist
  bracket above): the ring-and-legs piece round J4 (forearm_j4_front) is dropped; J4 is held
  by its rear cap only (forearm_j4_joint, as originally). The wrist bracket is 57 mm wide
  throughout and sits straight on the J4 output on a 1 mm spacer disc. It is ONE profile
  (owner, final reading): two 57 mm cylinders crossing exactly at right angles - one along
  the J5 axis and centred on it (only its ends exist, as the two round walls), one upright on
  the J4 axis from a flat 57 mm face up to the J5 axis (its sides are the tangents to the J5
  circle). No second, lower horizontal circle: that was my misreading and it showed as a
  "taper fade" in the view along J5. wrist_j4_spacer is a plain 1 mm disc the size of J4's
  output. Weak point: each wall joins the upright cylinder only over a strip about 27 mm wide
  and 3.5 mm (output side) / 2.5 mm (rear) deep; the J5 barrel is cut out between the
  walls (0.2 mm clear), which leaves the cradle. 1 mm bevel
  round the outline at both ends. Tried and dropped the same day: a round 57 mm foot under
  a cylindrical cradle with a hand-built fillet between them (the seam is a saddle curve the
  kernel will not fillet, and the hand-built one exported with open mesh edges). Six floor screws sunk below the cradle surface (2.3 mm
  under the heads). J4 output to J5 axis is 35.2 mm. links._j4_front is kept in the file,
  unused. Gripper joint: hex nuts 1.8 mm from the axis (M3x18 side screws); the disc's lower
  rim is stepped in 0.6 mm to clear the ring's four screw heads.
- All plate outline corners are rounded (6 mm).

## Open
- J1: same bearing idea, to be built with the turret.
- Forearm: elbow bracket (66.5 mm offset) -> body -> J4 motor mount. Wrist bracket on J4's
  output carrying the J5 motor. To be designed.
