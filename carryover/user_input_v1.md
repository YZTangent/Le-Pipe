# Owner input from v1 (verbatim from v1 design_scratchpad.md, "Inbox" section)

- "design a robotic arm with the following requirements:"
- "uses the robstride EL05 actuators for the 3 wrist and 1 gripper joints, RS10P for the shoulder and elbow lift, and RS00 for the shoulder pan."
- "the actuator layout should follow that of the agilex piper arm (NOT the YAM arm! different layout)"
- "the design should be done explicitly with 3d printing all parts, except screws and heat set inserts in mind; so take into consideration the following: 1. minimizing supports, and 2. how print orientation affects strenght."
- "the assembly should be taken into account (ie. design should not be theoratically possible but physically impossible to assemble due to occulsions."
- **Round 1 User Clarifications**:
  - Q1 Printer: `Prusa CORE One L` (`300 × 300 × 330 mm`, `0.4 mm` nozzle)
  - Q2 Material: `PETG` (`pre-approved`)
  - Q3 J2/J3 Actuator: `RobStride RS10P` confirmed exact (`42 N·m` peak / `14 N·m` rated, `25:1`)
  - Q4 Reach & Base: Compact 1-piece-printable PiPER proportion (`~500 mm` reach: `220 mm` upper arm, `200 mm` forearm) + bolt-down / C-clamp base
  - Q5 Gripper & COTS: `100 mm` max width between gripper jaws via Crank-Slider mechanism; miniature linear rail (`MGN9C`) allowed **ONLY** for gripper; ball bearings (`6806-2RS`, `625ZZ`) allowed for gripper & arm joints
  - Q6 Aesthetic & Defaults: Clean functional AgileX PiPER-style industrial aesthetic + Best-Guess Directive (`ACCEPTED_DEFAULT`) for minor mechanical parameters
