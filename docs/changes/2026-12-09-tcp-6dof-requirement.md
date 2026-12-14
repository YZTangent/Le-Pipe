# 6-DOF TCP motion about a neutral pose: requirement

Branch `mujoco-sim`, on top of `b1504d3`. Owner request 2026-12-09, run unattended (`/goal`):
"also make an animtion of JUST the arm showing off its 6 dof using the tcp at a fairly neutral pose
so its 6dof is well displayed". Choices below were ASSUMED without a design review.

## Requirements

| # | Requirement |
|---|---|
| R1 | `sim/tcp_6dof.py`, on `sim/scene.xml` (arm and floor only, no cube/target): headless, `--viewer`, `--loop`, `--video`, `--no-marker`, `--result`. No change to the model files. |
| R2 | Starts and ends at one neutral pose (`[0, 80, 75, 0, 50, 0]` deg; TCP at x 315.8, y 0, z 197.3 mm; jaws 40 mm apart so roll and yaw show clearly), so the animation loops cleanly. |
| R3 | Demonstrates all six Cartesian TCP DOFs one by one about that neutral pose: X (+/-100 mm), Y (+/-130 mm), Z (+/-90 mm) with orientation fixed; Roll (+/-75 deg about tool Z), Pitch (+/-25 deg about world Y), Yaw (+/-40 deg about world Z) with TCP position fixed. |
| R4 | Ends with a combined 6-DOF move: TCP position pinned at the neutral point while the tool orbits a 20 deg cone twice and rolls +/-25 deg. |
| R5 | Video names each DOF on screen and marks the neutral TCP point (blue dot during translations, red dot when pinned during rotations/cone). |

## Checks (printed, and in `sim/tcp_6dof.txt`)

| # | Check |
|---|---|
| C1 | Zero contacts of the arm with itself or the floor. |
| C2 | No motor above 90 % of peak torque; joint tracking lag under 3 deg. |
| C3 | Pure translations hold TCP orientation within 2 deg. |
| C4 | Pure rotations and the 6-DOF cone+roll hold TCP position within 3 mm of the neutral point. |
| C5 | All six joints swing more than 15 deg during the combined 6-DOF move. |
| C6 | Arm returns to the neutral pose within 0.5 deg per joint. |
