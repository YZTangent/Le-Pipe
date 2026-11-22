"""Render helper: the J1 stack pulled apart along the J1 axis; the motor drawn below the sleeve it goes up into."""
from views.j1_stack_view import build

assembly = build(
    offsets={"as3552_j1_lower": 12, "axk3552_j1": 24, "j1_spacer": 38, "as3552_j1_upper": 52, "turret_fork": 70},
    motor_drop=75,
)
