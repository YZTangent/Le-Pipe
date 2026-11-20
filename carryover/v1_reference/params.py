#!/usr/bin/env python3
"""Skeleton parameters, COTS interface constants, and exact FK for robstride_piper_arm."""

from __future__ import annotations

import math
from build123d import Location, Pos, Rot

# ==============================================================================
# 1. PRINTER, MATERIAL & FASTENER KIT CONSTANTS (Prusa CORE One L — PETG)
# ==============================================================================
PRINTER_BED_X_MM = 300.0
PRINTER_BED_Y_MM = 300.0
PRINTER_BED_Z_MM = 330.0
NOZZLE_DIA_MM = 0.4

WALL_STD_MM = 4.0          # 10 perimeters @ 0.4 mm nozzle
WALL_HEAVY_MM = 4.8        # 12 perimeters @ 0.4 mm nozzle
EDGE_CHAMFER_MM = 1.0      # Clean industrial PiPER-style edge break
BED_CHAMFER_MM = 0.4       # Elephant's-foot relief on print bed datum faces
WIRE_FILLET_R_MM = 1.6     # >= 1.5 mm Rule 2C cable egress fillet radius
CLEARANCE_MM = 0.30        # Standard static running clearance

SELECTED_FASTENER_KITS = [
    "k1_kozelo_1305",
    "k1_kozelo_1080",
    "k5_ruthex_m2_m5_box",
    "k6_oeg_1000",
]

CUSTOM_PRINTED_PARTS = (
    "base_pedestal",
    "shoulder_turret",
    "shoulder_j2_bearing_cap",
    "upper_arm_link",
    "elbow_j3_j4_bracket",
    "elbow_j3_bearing_cap",
    "forearm_j4_j5_shell",
    "wrist_j5_j6_bracket",
    "wrist_j5_bearing_cap",
    "gripper_housing",
    "gripper_rail_bridge",
    "gripper_crank",
    "gripper_coupler_left",
    "gripper_coupler_right",
    "gripper_jaw_left",
    "gripper_jaw_right",
)

PART_MATERIALS = {
    "base_pedestal": "PETG",
    "shoulder_turret": "PETG",
    "shoulder_j2_bearing_cap": "PETG",
    "upper_arm_link": "PETG",
    "elbow_j3_j4_bracket": "PETG",
    "elbow_j3_bearing_cap": "PETG",
    "forearm_j4_j5_shell": "PETG",
    "wrist_j5_j6_bracket": "PETG",
    "wrist_j5_bearing_cap": "PETG",
    "gripper_housing": "PETG",
    "gripper_rail_bridge": "PETG",
    "gripper_crank": "PETG",
    "gripper_coupler_left": "PETG",
    "gripper_coupler_right": "PETG",
    "gripper_jaw_left": "PETG",
    "gripper_jaw_right": "PETG",
}

# ==============================================================================
# 2. SCALED AGILEX PIPER KINEMATIC SKELETON ([REQ-02], [REQ-LIT-01])
#    Z1 (pan) -> Y2 (lift) -> dog-leg a2/a3 -> Y3 (lift) -> Z4_inline (roll)
#    -> Y5 (wrist pitch) -> Z6_tool (roll) + J7 (100 mm crank-slider gripper)
# ==============================================================================
D1_BASE_TO_J2_MM = 115.0        # World Z = 0.0 to J2 shoulder pitch axis
A2_UPPER_ARM_MM = 220.0         # J2 to J3 center-to-center pitch link length
A3_ELBOW_DOGLEG_MM = -18.0      # Sagittal dog-leg offset lifting forearm over upper arm
D4_FOREARM_MM = 200.0           # J3 to intersecting J4/J5/J6 spherical wrist center
D5_WRIST_OFFSET_MM = 0.0        # Intersecting spherical wrist (d_5 = 0.0 mm)
D6_WRIST_TO_FLANGE_MM = 80.0    # J5 wrist center to J6 output rotor datum

# Horizontal wrist-flange reach from J1 axis when stretched horizontally:
# X_flange = A2 + D4 + D6 = 220 + 200 + 80 = 500.0 mm, Z_offset = -18.0 mm -> 500.32 mm radial
HORIZONTAL_FLANGE_REACH_MM = math.hypot(
    A2_UPPER_ARM_MM + D4_FOREARM_MM + D6_WRIST_TO_FLANGE_MM,
    A3_ELBOW_DOGLEG_MM,
)

# Joint ROM limits (degrees — covering all POSES & REQ-FN-01..06 acceptance sweeps)
J1_MIN_DEG, J1_MAX_DEG = -90.0, 90.0
J2_MIN_DEG, J2_MAX_DEG = -25.0, 90.0
J3_MIN_DEG, J3_MAX_DEG = -135.0, 0.0
J4_MIN_DEG, J4_MAX_DEG = -90.0, 90.0
J5_MIN_DEG, J5_MAX_DEG = -75.0, 95.0
J6_MIN_DEG, J6_MAX_DEG = -90.0, 90.0

# ==============================================================================
# 3. JOINT INTERFACE & FASTENER CLAMP-STACK CONSTANTS ([REQ-LIT-04], [REQ-LIT-05])
# ==============================================================================
# J1 Base Pedestal & RS00 (Stator front at Z = 58.0 mm, Rotor at Z = 59.0 mm)
BASE_FLANGE_OD_MM = 168.0
BASE_ANCHOR_BCD_MM = 146.0
BASE_FLANGE_H_MM = 12.0
J1_STATOR_Z_MM = 58.0
J1_ROTOR_Z_MM = J1_STATOR_Z_MM + 1.0  # RS00 ROTOR_FACE_Z = +1.0 mm
J1_STATOR_WEB_MM = 5.6                # M3x10 SHCS -> 4.4 mm <= 5.0 mm limit
J1_ROTOR_WEB_MM = 3.5                 # M3x8 SHCS  -> 4.5 mm <= 5.0 mm limit
J1_STATOR_BORE_D_MM = 38.0            # >= 37.0 mm RS00 rotor clearance bore

# J2 & J3 Dual-Supported RS10P + 6806-2RS Clevis Constants
# Config: RS10P mounted in host clevis with local +Z pointing -Y (outboard rotor on -Y),
# hollow 29.84 mm trunnion + 6806-2RS bearing + removable cap on +Y!
RS10P_STATOR_Y_MM = -29.2             # Host stator wall inner face at Y = -29.2 mm (clears R=28.5 J1 RS00!)
RS10P_ROTOR_Y_MM = -30.7              # RS10P rotor face at Y = -29.2 - 1.5 = -30.7 mm
RS10P_REAR_Y_MM = 29.9                # RS10P rear face at Y = -29.2 + 59.1 = +29.9 mm (centered on Y=0!)
RS10P_STATOR_WEB_MM = 5.8             # M4x10 SHCS -> 4.2 mm <= 4.5 mm limit
RS10P_STATOR_CBORE_DEPTH_MM = 4.5     # M4 SHCS head recess depth -> wall outer Y = -39.5 mm
RS10P_STATOR_OUTER_Y_MM = RS10P_STATOR_Y_MM - RS10P_STATOR_WEB_MM - RS10P_STATOR_CBORE_DEPTH_MM
RS10P_STATOR_BORE_D_MM = 40.0         # >= 38.0 mm RS10P rotor clearance bore

RS10P_ROTOR_WEB_MM = 5.5              # M4x10 SHCS -> 4.5 mm <= 5.0 mm limit
RS10P_PILOT_BOSS_D_MM = 17.7          # Slip fit into Ø18.0 x 5.0 mm RS10P rotor pilot
RS10P_PILOT_BOSS_L_MM = 2.2
RS00_PILOT_BOSS_D_MM = 9.2            # Slip fit into Ø9.5 x 3.5 mm RS00 rotor pilot
RS00_PILOT_BOSS_L_MM = 2.4
CLEVIS_NEG_Y_CHEEK_INNER_MM = -41.2   # 1.7 mm clear outboard of -39.5 mm stator wall
CLEVIS_NEG_Y_CHEEK_OUTER_MM = -47.7
CLEVIS_POS_Y_CHEEK_INNER_MM = 51.0    # Allows -11.5 mm -Y L-shift with >= 2.8 mm margin!
CLEVIS_POS_Y_CHEEK_OUTER_MM = 56.5

# 6806-2RS Bearing & Hollow Cable Trunnion (+Y side of J2 and J3)
B6806_JOURNAL_Y_START_MM = 57.5       # 1.0 mm Ø33.0 inner-race shoulder at [56.5, 57.5]
B6806_JOURNAL_OD_MM = 29.84           # Snug FDM fit inside Ø30.0 mm 6806-2RS bore
B6806_INNER_SHOULDER_OD_MM = 33.0     # Strictly in [32.0, 33.2] mm inner-race land!
B6806_HOLLOW_WIRE_BORE_D_MM = 18.0    # Concentric 48V+CAN conduit (R >= 1.6 mm bellmouths)
B6806_POCKET_BORE_D_MM = 42.24        # Slip-fit pocket (0.12 mm radial clearance -> 0 Z-split)
B6806_OUTER_LIP_ID_MM = 39.2          # Strictly in [38.8, 40.0] mm outer-race land!
B6806_CAP_MOUNT_Y_MM = 44.0           # Stepped cap seat on host (+Y) with 4x M4x8.1 inserts
B6806_CAP_WEB_MM = 6.0                # M4x14 SHCS -> 8.0 mm into 8.7 mm M4 insert bore

# Upper Arm Closed-Box Section ([REQ-LIT-03])
UPPER_ARM_BOX_W_MM = 64.0             # Sagittal height
UPPER_ARM_BOX_D_MM = 54.0             # Lateral / transverse width where boxed
UPPER_ARM_WALL_MM = 4.2               # > 3.6 mm heavy structural PETG wall

# J4 Inline Forearm Roll (EL05 mounted at s_forearm = 96.0 mm along forearm axis)
J4_STATOR_S_MM = 96.0                 # Housing spans s in [52.0, 96.0], clear of J3 drum
EL05_STATOR_WEB_MM = 3.6              # M3x8 SHCS -> 4.4 mm <= 4.7 mm blind limit
EL05_STATOR_BORE_D_MM = 36.2          # >= 36.0 mm mandatory rotor+dowel clearance bore
EL05_ROTOR_WEB_MM = 7.35              # 7.27 mm web + 0.08 gap = 7.35 -> M4x10 in [9.85, 10.35] mm ISO window!
EL05_DOWEL_POCKET_D_MM = 4.25         # Slip bore for 3x Ø4.0 x 3.0 mm rotor pins @ Ø17.70 BCD
EL05_DOWEL_POCKET_DEPTH_MM = 3.4      # >= 3.3 mm pocket depth

# J5 Wrist Pitch (EL05 on -Y cheek, compact 625ZZ off-side bearing cap on +Y)
J5_EL05_FACE_Y_MM = -31.5             # EL05 body spans Y in [-75.5, -31.5] (100% clear of J4 rays!)
J5_NEG_Y_ROTOR_HUB_OUTER_MM = -26.0   # 5.5 mm web [-31.5, -26.0] -> clears |Y| <= 24.5 mm J4 chimney
J5_POS_Y_CHEEK_INNER_MM = 26.0
J5_POS_Y_CHEEK_OUTER_MM = 31.5
J5_B625_CENTER_Y_MM = 35.0            # 625ZZ spans Y in [32.5, 37.5] (1.0 mm Ø7.2 shim [31.5, 32.5])

# J6 Tool Roll (EL05 at s_tool = 80.0 mm from J5 wrist center)
J6_FLANGE_S_MM = D6_WRIST_TO_FLANGE_MM  # 80.0 mm; EL05 housing spans s_tool in [36.0, 80.0]

# ==============================================================================
# 4. 100 MM POINT-SYMMETRIC CRANK-SLIDER GRIPPER ([REQ-06], [REQ-LIT-06])
# ==============================================================================
GRIPPER_J7_ROTOR_S_MM = 194.5         # Distance from J5 center to J7 EL05 rotor face (114.5 mm open palm)
# Relative to J6 flange (s_tool = 80.0): J7 EL05 housing spans z_palm in [70.5, 114.5] mm!
J7_ROTOR_Z_IN_PALM_MM = 114.5         # J7 EL05 housing spans [70.5, 114.5] above J6 flange (>60mm driver air!)

CRANK_RADIUS_MM = 30.30
COUPLER_LENGTH_MM = 65.00
WRIST_PIN_OFFSET_E_MM = 15.00
GRIPPER_MAX_OPENING_MM = 100.00
GRIPPER_SINGLE_JAW_STROKE_MM = 50.00

# Exact crank angles for 100.00 mm jaw opening and 0.00 mm jaw closure:
GRIPPER_THETA_OPEN_DEG = math.degrees(
    math.acos(GRIPPER_SINGLE_JAW_STROKE_MM / (2.0 * CRANK_RADIUS_MM))
)  # 22.191749 deg
GRIPPER_THETA_CLOSED_DEG = 180.0 - GRIPPER_THETA_OPEN_DEG  # 157.808251 deg

MGN9_RAIL_LENGTH_MM = 180.0
CARRIAGE_X_CLOSED_MM = 16.00          # ±16.00 mm closed -> ±66.00 mm at 100.00 mm open!
CARRIAGE_X_OPEN_MM = CARRIAGE_X_CLOSED_MM + GRIPPER_SINGLE_JAW_STROKE_MM  # 66.00 mm


def _right_wrist_pin_x(theta_deg: float) -> float:
    th = math.radians(theta_deg)
    dy = CRANK_RADIUS_MM * math.sin(th) - WRIST_PIN_OFFSET_E_MM
    return CRANK_RADIUS_MM * math.cos(th) + math.sqrt(COUPLER_LENGTH_MM**2 - dy**2)


WRIST_PIN_X_CLOSED_MM = _right_wrist_pin_x(GRIPPER_THETA_CLOSED_DEG)  # 39.822813 mm
WRIST_PIN_X_OPEN_MM = _right_wrist_pin_x(GRIPPER_THETA_OPEN_DEG)      # 89.822813 mm
JAW_WRIST_PIN_OUTBOARD_DX_MM = WRIST_PIN_X_CLOSED_MM - CARRIAGE_X_CLOSED_MM  # 23.822813 mm

# Gripper axial Z-stackup relative to J7 rotor face (z_j7 = 0.0 mm):
CRANK_CLEAR_GAP_Z_MM = 1.5            # Z_j7 in [1.5, 7.0]: 5.5 mm web (w/ 1.5 mm boss seating on Z=0!)
CRANK_TOP_Z_MM = 7.0                  # Crank disc top
CRANK_SHIM_TOP_Z_MM = 8.0             # 1.0 mm tall Ø7.2 mm inner-race-only shim for 625ZZ
COUPLER_BOT_Z_MM = 8.0                # 625ZZ sits in Z_j7 in [8.0, 13.0] (center Z_j7 = 10.5)
COUPLER_THICK_MM = 6.5                # Coupler spans Z_j7 in [8.0, 14.5] (1.35 mm Ø13.8 outer lip)
COUPLER_BEARING_CENTER_Z_MM = 10.5    # 625ZZ center ([-2.5, +2.5] -> [8.0, 13.0])
RAIL_BRIDGE_BOT_Z_MM = 18.5           # Clears M3 pin screw heads (top at ~16.5 mm) by 2.0 mm
RAIL_BRIDGE_THICK_MM = 7.0            # Spans Z_j7 in [18.5, 25.5]
RAIL_BASE_Z_MM = 25.5                 # MGN9 rail base at Z_j7 = 25.5; carriage top at Z_j7 = 35.5!
CARRIAGE_TOP_Z_MM = RAIL_BASE_Z_MM + 10.0  # 35.5 mm
JAW_CARRIAGE_WEB_MM = 3.4             # M3x6 SHCS -> 2.6 mm <= 3.0 mm MGN9C blind hole limit!
JAW_BASE_THICK_MM = 7.2               # 3.4 mm web + 3.8 mm counterbore recess -> top at 42.7 mm
JAW_FINGER_TOP_Z_MM = 76.0            # Fingertip top; grasp pad center at Z_j7 = 60.0 mm
TCP_Z_ABOVE_J7_MM = 60.0

# Bearing 625ZZ constants (from part_skills/bearing_625zz/SKILL.md)
B625_POCKET_D_MM = 16.25              # Snug Ø16.25 mm housing pocket (in [16.20, 16.30] mm)
B625_OUTER_LIP_ID_MM = 13.80          # Contacts outer ring only
B625_INNER_SHIM_OD_MM = 7.20          # Contacts inner ring only (<= 7.4 mm da_min)
B625_SPIGOT_OD_MM = 4.85              # Snug FDM fit inside Ø5.00 mm 625ZZ bore (BEARING_625ZZ_PRINTED_AXLE_SNUG_D)


def solve_crank_slider(q_j7_deg: float) -> dict[str, float | tuple[float, float]]:
    """Exact planar Watt-II crank-slider kinematics driven solely by q_j7_deg."""
    theta_deg = max(GRIPPER_THETA_OPEN_DEG, min(GRIPPER_THETA_CLOSED_DEG, float(q_j7_deg)))
    th_r = math.radians(theta_deg)
    # Right side (+X, +e): crank pin at theta
    px_r = CRANK_RADIUS_MM * math.cos(th_r)
    py_r = CRANK_RADIUS_MM * math.sin(th_r)
    dy_r = WRIST_PIN_OFFSET_E_MM - py_r
    dx_r = math.sqrt(COUPLER_LENGTH_MM**2 - dy_r**2)
    wx_r = px_r + dx_r
    wy_r = WRIST_PIN_OFFSET_E_MM
    beta_r_deg = math.degrees(math.atan2(dy_r, dx_r))
    carr_x_r = wx_r - JAW_WRIST_PIN_OUTBOARD_DX_MM

    # Left side (-X, -e): exact C2 central point inversion (x, y) -> (-x, -y)
    px_l, py_l = -px_r, -py_r
    wx_l, wy_l = -wx_r, -wy_r
    beta_l_deg = beta_r_deg + 180.0
    carr_x_l = -carr_x_r

    jaw_gap_mm = 2.0 * (carr_x_r - CARRIAGE_X_CLOSED_MM)
    return {
        "theta_deg": theta_deg,
        "crank_pin_r": (px_r, py_r),
        "crank_pin_l": (px_l, py_l),
        "wrist_pin_r": (wx_r, wy_r),
        "wrist_pin_l": (wx_l, wy_l),
        "coupler_angle_r_deg": beta_r_deg,
        "coupler_angle_l_deg": beta_l_deg,
        "carriage_x_r": carr_x_r,
        "carriage_x_l": carr_x_l,
        "jaw_gap_mm": jaw_gap_mm,
    }


# ==============================================================================
# 5. EXACT FORWARD KINEMATICS & DRIVER-ONLY POSES (Rule 12B)
# ==============================================================================
# Convention at zero joint angles (q_j1=0, q_j2=0, q_j3=0, q_j4=0, q_j5=0, q_j6=0):
# - Base pedestal sits on Z = 0; J1 rotates about World +Z at (0, 0, 0).
# - J2 sits at (0, 0, D1=115.0) and rotates about turret +Y (positive q_j2 pitches +Z toward +X).
#   At q_j2 = 0, upper arm points vertically +Z from (0,0,115) to J3 = (0, 0, 335).
# - J3 sits at local (0, 0, A2=220.0) on upper_arm_link and rotates about +Y.
#   At q_j3 = 0, forearm axis points horizontally forward along +X at Z_local = -A3 = +18.0 mm
#   (lifting forearm +18.0 mm clear above J3 so deep negative/positive folding clears the dog-leg!).
# - J4 rolls about forearm +X axis; J5 pitches about wrist +Y axis at X_forearm = D4 = 200.0 mm.
#   At q_j5 = 0, J6 tool axis continues horizontally along +X (so extended_reach is all 0s + q_j2=90?
#   Wait: if at q_j2=0 upper arm is vertical +Z and forearm is +X, then at q_j2=+90° and q_j3=-90°
#   BOTH upper arm (+220 X) and forearm (+200 X) and wrist (+80 X) stretch out straight along +X = 500 mm!).

POSES: dict[str, dict[str, float]] = {
    # Canonical upright ready pose: upper arm tilted +35 deg forward so J1 chimney is 100% clear to +Z_inf,
    # elbow pitched -35 deg so forearm is horizontal along +X, wrist pitched +90 deg so gripper points -Z
    # (classic tabletop manipulation pose, 100% tool-clearance ray clean!), jaws at 50 mm mid-open:
    "home_upright": {
        "q_j1_deg": 0.0,
        "q_j2_deg": 35.0,
        "q_j3_deg": -35.0,
        "q_j4_deg": 0.0,
        "q_j5_deg": 90.0,
        "q_j6_deg": -90.0,
        "q_j7_deg": 90.0,
    },
    # Full horizontal reach (~500.3 mm to J6 flange, ~612 mm to jaw tips):
    "extended_reach": {
        "q_j1_deg": 0.0,
        "q_j2_deg": 90.0,
        "q_j3_deg": -90.0,
        "q_j4_deg": 0.0,
        "q_j5_deg": 0.0,
        "q_j6_deg": 0.0,
        "q_j7_deg": GRIPPER_THETA_CLOSED_DEG,
    },
    # Compact folded stowed pose (forearm folded back over dog-leg upper arm):
    "folded_stowed": {
        "q_j1_deg": 0.0,
        "q_j2_deg": -25.0,
        "q_j3_deg": -135.0,
        "q_j4_deg": 0.0,
        "q_j5_deg": 45.0,
        "q_j6_deg": 0.0,
        "q_j7_deg": GRIPPER_THETA_CLOSED_DEG,
    },
    # Full 100.0 mm parallel jaw opening pose:
    "gripper_open_100mm": {
        "q_j1_deg": 0.0,
        "q_j2_deg": 35.0,
        "q_j3_deg": -35.0,
        "q_j4_deg": 0.0,
        "q_j5_deg": 90.0,
        "q_j6_deg": -90.0,
        "q_j7_deg": GRIPPER_THETA_OPEN_DEG,
    },
    # Service access pose (exposes all flange fasteners, grease ports & daisy-chain plugs):
    "service_access": {
        "q_j1_deg": 0.0,
        "q_j2_deg": 35.0,
        "q_j3_deg": -35.0,
        "q_j4_deg": 0.0,
        "q_j5_deg": 90.0,
        "q_j6_deg": -90.0,
        "q_j7_deg": 90.0,
    },
}


def compute_kinematic_frames(
    q_j1_deg: float = POSES["home_upright"]["q_j1_deg"],
    q_j2_deg: float = POSES["home_upright"]["q_j2_deg"],
    q_j3_deg: float = POSES["home_upright"]["q_j3_deg"],
    q_j4_deg: float = POSES["home_upright"]["q_j4_deg"],
    q_j5_deg: float = POSES["home_upright"]["q_j5_deg"],
    q_j6_deg: float = POSES["home_upright"]["q_j6_deg"],
    q_j7_deg: float = POSES["home_upright"]["q_j7_deg"],
) -> dict[str, object]:
    """Computes exact world build123d Locations for every rigid link and COTS body."""
    T_world = Location()
    # J1 pan about World +Z
    T_turret = Pos(0.0, 0.0, 0.0) * Rot(0.0, 0.0, q_j1_deg)
    # J2 shoulder pitch at (0, 0, D1=115.0) about +Y
    T_j2 = T_turret * Pos(0.0, 0.0, D1_BASE_TO_J2_MM) * Rot(0.0, q_j2_deg, 0.0)
    # J3 elbow pitch at (0, 0, A2=220.0) in J2 frame about +Y
    T_j3 = T_j2 * Pos(0.0, 0.0, A2_UPPER_ARM_MM) * Rot(0.0, q_j3_deg, 0.0)
    # Forearm inline roll frame: dog-leg lift -A3 = +18.0 mm in Z_j3, forearm axis along +X_j3!
    # Map local +Z_forearm -> +X_j3 via Rot(0, 90, 0):
    # Check: Rot(0, 90, 0) maps (0,0,1) -> (+1,0,0), (0,1,0) -> (0,1,0), (1,0,0) -> (0,0,-1)
    T_j4_base = T_j3 * Pos(0.0, 0.0, -A3_ELBOW_DOGLEG_MM)
    T_j4 = T_j4_base * Rot(0.0, 90.0, 0.0) * Rot(0.0, 0.0, q_j4_deg) * Rot(0.0, -90.0, 0.0)
    # Spherical wrist center at +D4 = +200.0 mm along forearm +X axis:
    # Positive q_j5 pitches +X downward toward -Z (since Rot(0, +90, 0) maps +X -> -Z!)
    T_j5 = T_j4 * Pos(D4_FOREARM_MM, 0.0, 0.0) * Rot(0.0, q_j5_deg, 0.0)
    # Tool frame: local +Z_tool points outward along wrist +X_j5!
    # Map +Z_tool -> +X_j5 via Rot(0, 90, 0), then roll q_j6_deg about local +Z_tool:
    T_j6_flange = T_j5 * Pos(D6_WRIST_TO_FLANGE_MM, 0.0, 0.0) * Rot(0.0, 90.0, 0.0) * Rot(0.0, 0.0, q_j6_deg)
    # J7 gripper datum (J7 EL05 rotor face at +J7_ROTOR_Z_IN_PALM_MM along +Z_tool):
    T_j7_datum = T_j6_flange * Pos(0.0, 0.0, J7_ROTOR_Z_IN_PALM_MM)

    cs = solve_crank_slider(q_j7_deg)
    T_tcp = T_j7_datum * Pos(0.0, 0.0, TCP_Z_ABOVE_J7_MM)

    return {
        "T_world": T_world,
        "T_turret": T_turret,
        "T_j2": T_j2,
        "T_j3": T_j3,
        "T_j4_base": T_j4_base,
        "T_j4": T_j4,
        "T_j5": T_j5,
        "T_j6_flange": T_j6_flange,
        "T_j7_datum": T_j7_datum,
        "T_tcp": T_tcp,
        "crank_slider": cs,
    }
