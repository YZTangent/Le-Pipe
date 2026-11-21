"""Render helper: the whole arm with no joint-axis markers and no reference table."""
from build123d import Compound

import arm


def build(pose: str = "home", jaws_open: bool = False) -> Compound:
    printed = Compound(children=arm.build_links(pose, jaws_open=jaws_open))
    printed.label = "printed_links"
    motors = Compound(children=arm.build_motors(pose))
    motors.label = "actuators"
    asm = Compound(children=[printed, motors])
    asm.label = f"robstride_piper_arm_v2_{pose}"
    return asm


assembly = build("home")
