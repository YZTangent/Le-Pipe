"""RobStride RS00 (Lingzu RS00) 14 Nm QDD BLDC robotic actuator -- build123d COTS model.

Datasheet & Reference CAD Sources:
  - Official 3D STEP Model: RobStride/Product_Information
    `Product Literature/CAN2.0/RS00/RS00-20261030.stp`
    (sha256: 161ddbd84d04e7fa2731b0fb9a656e1c3a16cbcaba605d93f8805373cfc2c8c0)
  - Official User Manuals:
    `Product Literature/CAN2.0/RS00/RS00User Manual260713.pdf` (EN v1.0)
    `产品资料/CAN2.0/RS00/RS00使用说明书261009.pdf` (CN v1.1)
  - Manufacturer: RobStride Dynamics / Beijing Lingzu Shidai Technology Co., Ltd.
  - Part Integration Skill: part_skills/robstride_rs00/SKILL.md
  - Verification Status: STEP_AND_DATASHEET_VERIFIED

Canonical Coordinate Frame:
  - Origin (0, 0, 0): Center of the front stator mounting flange datum plane
    (`STATOR_FRONT_FACE_Z = 0.0 mm`) on the output rotation axis (`Axis.Z`).
  - +Z Axis: Points outward along the output rotation axis into the driven load.
    * Rotating Ø35.0 mm output rotor flange sits 1.0 mm proud at `ROTOR_FACE_Z = +1.0 mm`
      (spanning `Z = -1.5 mm` to `+1.0 mm`, with concentric Ø9.5 x 3.5 mm pilot bore,
      6x M3x5 blind tapped holes on Ø27.0 mm BCD, and 3x Ø3.0x3.8 mm dowel bores
      on Ø24.46 mm BCD).
    * Stationary Ø57.0 mm stator + integrated FOC driver housing extends along -Z
      from `STATOR_FRONT_FACE_Z = 0.0 mm` (6x M3x5 tapped holes + 2x Ø3.0x5.0 mm
      dowel bores on Ø50.0 mm BCD) down to `STATOR_REAR_FACE_Z = -51.1 mm`
      (4x M3x4 tapped holes on Ø38.0 mm BCD; `51 ± 1 mm` on 2D drawing).
  - +X / -X Axes: Aligned with front stator M3 holes at 0 deg / 180 deg and with
    the two diametrically-opposed side-recessed `AMASS XT30PB(2+2)-M.G.B` power +
    CAN daisy-chain receptacles (`+X` mouth at `X = +27.103 mm`, `-X` mouth at
    `X = -27.201 mm`, `Z in [-47.943, -41.643] mm`).
"""

from __future__ import annotations

import math

import build123d as bd

# ==============================================================================
# VERIFIED STEP & DATASHEET CONSTANTS (units: mm, g, V, A, N*m, rpm, deg)
# ==============================================================================

# --- Overall Envelope & Axial Z Datums (STEP & Manual §1.1 verified) ---
ROBSTRIDE_RS00_BODY_OD: float = 57.0
ROBSTRIDE_RS00_BODY_RADIUS: float = ROBSTRIDE_RS00_BODY_OD / 2.0  # 28.5 mm
ROBSTRIDE_RS00_STATOR_LENGTH: float = 51.1  # Drawing: 51 +/- 1 mm; STEP: 51.10 mm
ROBSTRIDE_RS00_ROTOR_PROTRUSION: float = 1.0  # Drawing: 1 mm; STEP: 1.00 mm
ROBSTRIDE_RS00_TOTAL_LENGTH: float = 52.1  # Z = -51.10 mm to +1.00 mm

STATOR_HOUSING_OD: float = ROBSTRIDE_RS00_BODY_OD
STATOR_HOUSING_RADIUS: float = ROBSTRIDE_RS00_BODY_RADIUS
STATOR_STACK_LENGTH: float = ROBSTRIDE_RS00_STATOR_LENGTH
TOTAL_LENGTH: float = ROBSTRIDE_RS00_TOTAL_LENGTH

ROTOR_FACE_Z: float = 1.0
STATOR_FRONT_FACE_Z: float = 0.0
ROTOR_SKIRT_BOTTOM_Z: float = -1.5
STATOR_CYL_TOP_Z: float = -5.2
STATOR_CYL_BOT_Z: float = -35.8
REAR_WINDOW_TOP_Z: float = -40.5
REAR_WINDOW_BOT_Z: float = -48.2
STATOR_REAR_FACE_Z: float = -51.1

# --- Output Rotor Flange, Pilot Bore & Relief Pockets (Z = +1.0 mm) ---
ROBSTRIDE_RS00_ROTOR_OD: float = 35.0
ROTOR_FLANGE_OD: float = ROBSTRIDE_RS00_ROTOR_OD
ROTOR_FLANGE_RADIUS: float = ROTOR_FLANGE_OD / 2.0  # 17.5 mm
ROTOR_PROTRUSION_H: float = ROTOR_FACE_Z - STATOR_FRONT_FACE_Z  # 1.0 mm
ROTOR_OUTER_BEVEL_DR: float = 0.2  # R=17.3 at Z=1.0 to R=17.5 at Z=0.5
ROTOR_OUTER_BEVEL_DZ: float = 0.5

STATOR_FRONT_INNER_BORE_D: float = 36.116  # R=18.058 mm in STEP at Z=0.0
STATOR_ROTOR_CLEARANCE_BORE_D: float = 37.0  # Recommended bracket center hole >= 37.0 mm

ROBSTRIDE_RS00_PILOT_BORE_D: float = 9.5  # Exact STEP center pilot bore Ø9.50 mm
ROTOR_PILOT_BORE_D: float = ROBSTRIDE_RS00_PILOT_BORE_D
ROTOR_PILOT_BORE_RADIUS: float = ROTOR_PILOT_BORE_D / 2.0  # 4.75 mm
ROTOR_PILOT_BORE_DEPTH: float = 3.5  # Z = +1.00 mm down to Z = -2.50 mm
ROTOR_PILOT_CHAMFER_MM: float = 0.2
ROTOR_INNER_RELIEF_D: float = 4.0  # Step bore Ø4.00 mm from Z = -2.50 to -3.00 mm
ROTOR_INNER_RELIEF_FLOOR_Z: float = -3.0

# --- Output Rotor Mounting Pattern (6x M3x5 blind on Ø27.0 mm BCD + 3x Ø3.0 dowels) ---
ROBSTRIDE_RS00_ROTOR_BCD: float = 27.0
ROTOR_MOUNT_BCD: float = ROBSTRIDE_RS00_ROTOR_BCD
ROTOR_MOUNT_RADIUS: float = ROTOR_MOUNT_BCD / 2.0  # 13.5 mm
ROTOR_MOUNT_BOLT: str = "M3"
ROTOR_MOUNT_HOLE_COUNT: int = 6
ROTOR_MOUNT_HOLE_D: float = 2.5  # Exact STEP tap-drill cylinder Ø2.50 mm for M3x0.5
ROTOR_MOUNT_BOLT_CLEARANCE_D: float = 3.4  # ISO 273 medium clearance for M3
ROTOR_MOUNT_HOLE_CHAMFER: float = 0.2
ROTOR_MOUNT_STEP_BORE_DEPTH: float = 6.0  # Z = +1.00 mm down to Z = -5.00 mm in STEP
ROTOR_MOUNT_MAX_ENGAGEMENT_MM: float = 5.0  # Manual drawing: 6-M3 depth 5 blind
ROTOR_MOUNT_ANGLES_DEG: tuple[float, ...] = (
    30.0,
    90.0,
    150.0,
    210.0,
    270.0,
    330.0,
)
ROTOR_MOUNT_HOLES_XY: tuple[tuple[float, float], ...] = tuple(
    (
        round(ROTOR_MOUNT_RADIUS * math.cos(math.radians(a)), 4),
        round(ROTOR_MOUNT_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in ROTOR_MOUNT_ANGLES_DEG
)

ROBSTRIDE_RS00_ROTOR_DOWEL_BCD: float = 24.46  # Manual drawing: 3-Ø3 on Ø24.46 +/- 0.1
ROTOR_DOWEL_BCD: float = ROBSTRIDE_RS00_ROTOR_DOWEL_BCD
ROTOR_DOWEL_RADIUS: float = ROTOR_DOWEL_BCD / 2.0  # 12.23 mm
ROTOR_DOWEL_HOLE_COUNT: int = 3
ROTOR_DOWEL_HOLE_D: float = 3.0
ROTOR_DOWEL_HOLE_DEPTH: float = 3.8  # Z = +1.00 mm down to Z = -2.80 mm in STEP
ROTOR_DOWEL_ANGLES_DEG: tuple[float, ...] = (0.0, 120.0, 240.0)
ROTOR_DOWEL_HOLES_XY: tuple[tuple[float, float], ...] = tuple(
    (
        round(ROTOR_DOWEL_RADIUS * math.cos(math.radians(a)), 4),
        round(ROTOR_DOWEL_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in ROTOR_DOWEL_ANGLES_DEG
)

# --- Front Stator Mounting Pattern (Z = 0.0 mm: 6x M3x5 + 2x Ø3.0H7 on Ø50.0 BCD) ---
ROBSTRIDE_RS00_STATOR_FRONT_BCD: float = 50.0
STATOR_FRONT_MOUNT_BCD: float = ROBSTRIDE_RS00_STATOR_FRONT_BCD
STATOR_FRONT_MOUNT_RADIUS: float = STATOR_FRONT_MOUNT_BCD / 2.0  # 25.0 mm
STATOR_MOUNT_BCD: float = STATOR_FRONT_MOUNT_BCD
STATOR_MOUNT_RADIUS: float = STATOR_FRONT_MOUNT_RADIUS
ROBSTRIDE_RS00_MOUNT_BOLT: str = "M3"
STATOR_MOUNT_BOLT: str = ROBSTRIDE_RS00_MOUNT_BOLT
STATOR_MOUNT_HOLE_COUNT: int = 6
STATOR_FRONT_HOLE_D: float = 2.5  # Exact STEP tap-drill cylinder Ø2.50 mm for M3x0.5
STATOR_MOUNT_BOLT_CLEARANCE_D: float = 3.4  # ISO 273 medium clearance for M3
STATOR_FRONT_HOLE_DEPTH: float = 5.0  # Z = 0.00 mm down to Z = -5.00 mm
STATOR_FRONT_MAX_ENGAGEMENT_MM: float = 5.0
STATOR_FRONT_MOUNT_ANGLES_DEG: tuple[float, ...] = (
    0.0,
    60.0,
    120.0,
    180.0,
    240.0,
    300.0,
)
STATOR_FRONT_MOUNT_HOLES_XY: tuple[tuple[float, float], ...] = tuple(
    (
        round(STATOR_FRONT_MOUNT_RADIUS * math.cos(math.radians(a)), 4),
        round(STATOR_FRONT_MOUNT_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in STATOR_FRONT_MOUNT_ANGLES_DEG
)
STATOR_MOUNT_HOLES_XY = STATOR_FRONT_MOUNT_HOLES_XY

# 2x Ø3 (+0.04/+0.02) depth 5 locating dowel pin holes on Ø50.0 mm front stator BCD
STATOR_FRONT_DOWEL_BCD: float = 50.0
STATOR_FRONT_DOWEL_RADIUS: float = 25.0
STATOR_FRONT_DOWEL_COUNT: int = 2
STATOR_FRONT_DOWEL_D: float = 3.0
STATOR_FRONT_DOWEL_DEPTH: float = 5.0
STATOR_FRONT_DOWEL_CHAMFER: float = 0.3
STATOR_FRONT_DOWEL_ANGLES_DEG: tuple[float, ...] = (-15.0, 165.0)
STATOR_FRONT_DOWEL_HOLES_XY: tuple[tuple[float, float], ...] = tuple(
    (
        round(STATOR_FRONT_DOWEL_RADIUS * math.cos(math.radians(a)), 4),
        round(STATOR_FRONT_DOWEL_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in STATOR_FRONT_DOWEL_ANGLES_DEG
)

# 10x factory perimeter housing retention screws on Ø53.0 mm BCD (recessed 0.5 mm)
FRONT_FACTORY_CBORE_BCD: float = 53.0
FRONT_FACTORY_CBORE_RADIUS: float = 26.5
FRONT_FACTORY_CBORE_D: float = 4.3
FRONT_FACTORY_CBORE_RIM_DEPTH: float = 0.5
FRONT_FACTORY_CBORE_ANGLES_DEG: tuple[float, ...] = (
    15.0,
    45.0,
    75.0,
    105.0,
    135.0,
    -45.0,
    -75.0,
    -105.0,
    -135.0,
    -165.0,
)

# --- Rear Stator / Driver Cap Mounting Pattern (Z = -51.1 mm: 4x M3x4 on Ø38.0 BCD) ---
ROBSTRIDE_RS00_STATOR_REAR_BCD: float = 38.0
STATOR_REAR_MOUNT_BCD: float = ROBSTRIDE_RS00_STATOR_REAR_BCD
STATOR_REAR_MOUNT_RADIUS: float = STATOR_REAR_MOUNT_BCD / 2.0  # 19.0 mm
STATOR_REAR_HOLE_COUNT: int = 4
STATOR_REAR_HOLE_D: float = 2.5  # Exact STEP tap-drill cylinder Ø2.50 mm for M3x0.5
STATOR_REAR_HOLE_DEPTH: float = 3.9  # Exact STEP bore depth 3.90 mm (drawing: 4-M3 depth 4)
STATOR_REAR_MAX_ENGAGEMENT_MM: float = 4.0
STATOR_REAR_MOUNT_ANGLES_DEG: tuple[float, ...] = (45.0, 135.0, 225.0, 315.0)
STATOR_REAR_MOUNT_HOLES_XY: tuple[tuple[float, float], ...] = tuple(
    (
        round(STATOR_REAR_MOUNT_RADIUS * math.cos(math.radians(a)), 4),
        round(STATOR_REAR_MOUNT_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in STATOR_REAR_MOUNT_ANGLES_DEG
)

REAR_FACTORY_CSK_BCD: float = 51.0
REAR_FACTORY_CSK_RADIUS: float = 25.5
REAR_FACTORY_CSK_D: float = 4.8
REAR_FACTORY_CSK_DEPTH: float = 0.31
REAR_FACTORY_CSK_ANGLES_DEG: tuple[float, ...] = (45.0, 135.0, 225.0, 315.0)

# --- Dual Daisy-Chain Power + CAN Connectors (+X and -X AMASS XT30PB(2+2)-M.G.B) ---
CONNECTOR_MODEL_BOARD: str = "AMASS XT30PB(2+2)-M.G.B"
CONNECTOR_MODEL_MATING: str = "AMASS XT30(2+2)-F.G.B"
CONNECTOR_CENTER_Z: float = -44.7931
CONNECTOR_SHROUD_Z_MIN: float = -47.9431
CONNECTOR_SHROUD_Z_MAX: float = -41.6431

POS_X_CONN_MOUTH_X: float = 27.1032
POS_X_CONN_CAVITY_FLOOR_X: float = 20.1031
POS_X_CONN_Y_MIN: float = -6.6830
POS_X_CONN_Y_MAX: float = 7.8170
POS_X_WINDOW_Y_MIN: float = -7.7320
POS_X_WINDOW_Y_MAX: float = 8.7720

NEG_X_CONN_MOUTH_X: float = -27.2009
NEG_X_CONN_CAVITY_FLOOR_X: float = -20.2009
NEG_X_CONN_Y_MIN: float = -7.8403
NEG_X_CONN_Y_MAX: float = 6.6597
NEG_X_WINDOW_Y_MIN: float = -9.0420
NEG_X_WINDOW_Y_MAX: float = 7.4620

# --- Cutout, Keep-Out & Cable Egress Constants (Rule 2C) ---
DEFAULT_CLEARANCE: float = 0.3
RECOMMENDED_CONNECTOR_CLEARANCE_MM: float = 1.5
WIRE_EXIT_DIRECTIONS: tuple[tuple[float, float, float], ...] = (
    (1.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0),
)
PLUG_PROTRUSION_PAST_HOUSING_MM: float = 8.0  # UNVERIFIED — approximate mated XT30(2+2)-F overmold protrusion past Ø57 barrel
CABLE_STRAIGHT_RUN_MM: float = 12.0  # UNVERIFIED — approximate straight wire bundle allowance before 5x OD bend
MIN_DYNAMIC_CABLE_BEND_RADIUS_MM: float = 15.0  # UNVERIFIED — approximate 5x OD dynamic CAN+power harness bend radius
WIRE_EXIT_MIN_FILLET_R: float = 1.5

# --- Electromechanical & Inertial Ratings (Manual §1.2–1.4 & §2.1 verified) ---
ROBSTRIDE_RS00_MASS_G: float = 310.0
ROBSTRIDE_RS00_MASS_TOL_G: float = 3.0
MASS_G: float = ROBSTRIDE_RS00_MASS_G
MASS_KG: float = MASS_G / 1000.0  # 0.310 kg
APPROX_COM_XYZ_MM: tuple[float, float, float] = (
    0.0,
    0.0,
    -24.5,
)  # UNVERIFIED — approximate axial CoM near stator/reducer midpoint

RATED_VOLTAGE_V: float = 48.0
MIN_OPERATING_VOLTAGE_V: float = 24.0
MAX_OPERATING_VOLTAGE_V: float = 60.0
GEAR_RATIO: float = 10.0
POLE_COUNT: int = 28
PHASE_COUNT: int = 3
RATED_TORQUE_NM: float = 5.0
RATED_TORQUE_STALL_NO_HEATSINK_NM: float = 3.6
PEAK_TORQUE_NM: float = 14.0
RATED_TEST_SPEED_RPM: float = 100.0
NO_LOAD_SPEED_RPM: float = 315.0
MAX_COMMAND_SPEED_RAD_S: float = 33.0
NO_LOAD_CURRENT_ARMS: float = 0.5
RATED_PHASE_CURRENT_APK: float = 4.7
PEAK_PHASE_CURRENT_APK: float = 15.5
TORQUE_CONSTANT_NM_PER_ARMS: float = 1.48
BACK_EMF_VRMS_PER_KRPM: float = 9.5
ENCODER_RESOLUTION_BITS: int = 14
ENCODER_COUNT: int = 2
CAN_BAUD_RATE_BPS: int = 1_000_000

_CACHED_SOLID: bd.Solid | None = None


def _zcyl(x: float, y: float, d: float, z_lo: float, z_hi: float) -> bd.Solid:
  """Builds an axial cylinder spanning [z_lo, z_hi] centered at (x, y)."""
  return bd.Pos(x, y, z_lo) * bd.Cylinder(
      d / 2.0,
      z_hi - z_lo,
      align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
  )


def _box_minmax(
    x_lo: float,
    y_lo: float,
    z_lo: float,
    x_hi: float,
    y_hi: float,
    z_hi: float,
) -> bd.Solid:
  """Builds an axis-aligned box from exact (min, max) corner coordinates."""
  return bd.Pos(
      0.5 * (x_lo + x_hi),
      0.5 * (y_lo + y_hi),
      0.5 * (z_lo + z_hi),
  ) * bd.Box(x_hi - x_lo, y_hi - y_lo, z_hi - z_lo)


def _build_revolved_housing() -> bd.Solid:
  """Builds the STEP-verified Ø57x51.1 stator + Ø35x1.0 rotor + Ø9.5x3.5 pilot using analytic Cylinders."""
  stator = _zcyl(0.0, 0.0, STATOR_HOUSING_OD, STATOR_REAR_FACE_Z, STATOR_FRONT_FACE_Z)
  rotor = _zcyl(0.0, 0.0, ROTOR_FLANGE_OD, -0.8, ROTOR_FACE_Z)
  moat = _zcyl(0.0, 0.0, 36.1, -0.8, STATOR_FRONT_FACE_Z + 0.05) - _zcyl(
      0.0, 0.0, ROTOR_FLANGE_OD, -0.9, STATOR_FRONT_FACE_Z + 0.1
  )
  pilot = _zcyl(
      0.0, 0.0, ROTOR_PILOT_BORE_D, ROTOR_FACE_Z - ROTOR_PILOT_BORE_DEPTH, ROTOR_FACE_Z + 0.2
  )
  relief = _zcyl(
      0.0, 0.0, ROTOR_INNER_RELIEF_D, ROTOR_INNER_RELIEF_FLOOR_Z, ROTOR_FACE_Z - ROTOR_PILOT_BORE_DEPTH + 0.1
  )
  return ((stator - moat) + rotor - pilot - relief).solids()[0]


# --- Output Rotor Relief Pockets (measured 2026-11-21 on RS00-20261117.stp,
# sha256 6e5ff8050df7434047f831b022a1d061fa234d757a2a9c4eb742818c71f3f1ca) ---
# Three pockets centred on 60/180/300 deg. Each lies between R 6.5 and R 16.0; its two straight
# sides open outward at 15 deg to the pocket's centreline (about 4.5 mm apart at the inner arc,
# 9.6 mm at the outer arc); corners R 2.0. Depth 3.3 mm from the rotor face (3.1 + 0.2 chamfer).
ROTOR_POCKET_ANGLES_DEG: tuple[float, ...] = (60.0, 180.0, 300.0)
ROTOR_POCKET_R_IN: float = 6.5
ROTOR_POCKET_R_OUT: float = 16.0
ROTOR_POCKET_SIDE_ANGLE_DEG: float = 15.0
ROTOR_POCKET_SIDE_REF_XY: tuple[float, float] = (10.64, 3.35)  # a point on the +Y side wall
ROTOR_POCKET_CORNER_R: float = 2.0
ROTOR_POCKET_DEPTH: float = 3.3


def robstride_rs00_rotor_pocket_outline() -> bd.Sketch:
  """Outline of one rotor relief pocket in the XY plane, centred on +X (rotate to `ROTOR_POCKET_ANGLES_DEG`)."""
  x0, y0 = ROTOR_POCKET_SIDE_REF_XY
  slope = math.tan(math.radians(ROTOR_POCKET_SIDE_ANGLE_DEG))
  xa, xb = 0.0, ROTOR_POCKET_R_OUT + 1.0
  ya, yb = y0 + slope * (xa - x0), y0 + slope * (xb - x0)
  wedge = bd.Polygon((xa, -ya), (xb, -yb), (xb, yb), (xa, ya), align=None)
  ring = bd.Circle(ROTOR_POCKET_R_OUT) - bd.Circle(ROTOR_POCKET_R_IN)
  outline = ring & wedge
  return bd.fillet(outline.vertices(), ROTOR_POCKET_CORNER_R)


def _apply_rotor_relief_pockets(body: bd.Solid) -> bd.Solid:
  """Carves the 3 weight-relief pockets on the Ø35 rotor face."""
  pocket = bd.Pos(0.0, 0.0, ROTOR_FACE_Z - ROTOR_POCKET_DEPTH) * bd.extrude(
      robstride_rs00_rotor_pocket_outline(), ROTOR_POCKET_DEPTH + 0.2
  )
  cutters = [bd.Rot(0.0, 0.0, ang) * pocket for ang in ROTOR_POCKET_ANGLES_DEG]
  return body - cutters


def _build_xt30_2plus2_pos_x() -> tuple[bd.Solid, bd.Solid, list[bd.Solid]]:
  """Builds the +X side window cutter, XT30PB(2+2)-M shroud, and 4 contact pins."""
  window = _box_minmax(
      16.30,
      POS_X_WINDOW_Y_MIN,
      REAR_WINDOW_BOT_Z,
      29.00,
      POS_X_WINDOW_Y_MAX,
      REAR_WINDOW_TOP_Z,
  )
  outer = _box_minmax(
      15.80,
      POS_X_CONN_Y_MIN,
      CONNECTOR_SHROUD_Z_MIN,
      POS_X_CONN_MOUTH_X,
      POS_X_CONN_Y_MAX,
      CONNECTOR_SHROUD_Z_MAX,
  )
  pwr_cav = _box_minmax(
      POS_X_CONN_CAVITY_FLOOR_X,
      -5.6330,
      -46.7431,
      27.50,
      2.3670,
      -42.8431,
  )
  can_cav = _box_minmax(
      POS_X_CONN_CAVITY_FLOOR_X,
      3.8670,
      -46.9431,
      27.50,
      6.8170,
      -42.6431,
  )
  shroud = (outer - [pwr_cav, can_cav]).solids()[0]

  pins: list[bd.Solid] = []
  for y_pin in (-3.6830, 1.3170):
    p_cyl = bd.Plane(
        origin=(19.80, y_pin, CONNECTOR_CENTER_Z),
        z_dir=(1.0, 0.0, 0.0),
    ) * bd.Cylinder(
        0.75,
        4.80,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    pins.append(p_cyl)
  for z_sig in (-43.9931, -45.5931):
    pins.append(_box_minmax(19.80, 5.09, z_sig - 0.25, 24.60, 5.59, z_sig + 0.25))
  return window, shroud, pins


def _build_xt30_2plus2_neg_x() -> tuple[bd.Solid, bd.Solid, list[bd.Solid]]:
  """Builds the -X side window cutter, XT30PB(2+2)-M shroud, and 4 contact pins."""
  window = _box_minmax(
      -29.00,
      NEG_X_WINDOW_Y_MIN,
      REAR_WINDOW_BOT_Z,
      -16.40,
      NEG_X_WINDOW_Y_MAX,
      REAR_WINDOW_TOP_Z,
  )
  outer = _box_minmax(
      NEG_X_CONN_MOUTH_X,
      NEG_X_CONN_Y_MIN,
      CONNECTOR_SHROUD_Z_MIN,
      -15.80,
      NEG_X_CONN_Y_MAX,
      CONNECTOR_SHROUD_Z_MAX,
  )
  pwr_cav = _box_minmax(
      -27.50,
      -2.3903,
      -46.7431,
      NEG_X_CONN_CAVITY_FLOOR_X,
      5.6097,
      -42.8431,
  )
  can_cav = _box_minmax(
      -27.50,
      -6.8403,
      -46.9431,
      NEG_X_CONN_CAVITY_FLOOR_X,
      -3.8903,
      -42.6431,
  )
  shroud = (outer - [pwr_cav, can_cav]).solids()[0]

  pins: list[bd.Solid] = []
  for y_pin in (-1.3403, 3.6597):
    p_cyl = bd.Plane(
        origin=(-19.90, y_pin, CONNECTOR_CENTER_Z),
        z_dir=(-1.0, 0.0, 0.0),
    ) * bd.Cylinder(
        0.75,
        4.80,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    pins.append(p_cyl)
  for z_sig in (-43.9931, -45.5931):
    pins.append(
        _box_minmax(-24.70, -5.61, z_sig - 0.25, -19.90, -5.11, z_sig + 0.25)
    )
  return window, shroud, pins


def _build_all_hole_cutters() -> list[bd.Solid]:
  """Builds B-Rep cutters for the 6x M3 rotor bores and 6x M3 front stator bores."""
  cutters: list[bd.Solid] = []

  # 1. 6x Output Rotor M3 blind bores on Ø27.0 mm BCD (Z = +1.0 down to -5.0 mm)
  for x, y in ROTOR_MOUNT_HOLES_XY:
    cutters.append(
        _zcyl(
            x,
            y,
            ROTOR_MOUNT_HOLE_D,
            ROTOR_FACE_Z - ROTOR_MOUNT_STEP_BORE_DEPTH,
            ROTOR_FACE_Z + 0.2,
        )
    )

  # 2. 6x Front Stator M3 blind bores on Ø50.0 mm BCD (Z = 0.0 down to -5.0 mm)
  for x, y in STATOR_FRONT_MOUNT_HOLES_XY:
    cutters.append(
        _zcyl(
            x,
            y,
            STATOR_FRONT_HOLE_D,
            STATOR_FRONT_FACE_Z - STATOR_FRONT_HOLE_DEPTH,
            STATOR_FRONT_FACE_Z + 0.2,
        )
    )

  return cutters


def build_robstride_rs00() -> bd.Solid:
  """Reconstructs the RobStride RS00 actuator as a single watertight B-Rep Solid."""
  global _CACHED_SOLID
  if _CACHED_SOLID is not None:
    return _CACHED_SOLID

  body = _apply_rotor_relief_pockets(_build_revolved_housing())

  win_p, shroud_p, _ = _build_xt30_2plus2_pos_x()
  win_n, shroud_n, _ = _build_xt30_2plus2_neg_x()
  body = (body - [win_p, win_n]).fuse(shroud_p, shroud_n)

  shape = body - _build_all_hole_cutters()
  solids = shape.solids()
  assert len(solids) == 1, f"expected 1 watertight solid, got {len(solids)}"
  solid = solids[0]
  solid.label = "robstride_rs00"
  solid.color = bd.Color(0.18, 0.19, 0.22)
  _CACHED_SOLID = solid
  return solid


def robstride_rs00(as_compound: bool = False) -> bd.Solid | bd.Compound:
  """Returns the RobStride RS00 solid model (or multi-material Compound if requested).

  Origin (0, 0, 0) lies at the center of the front stator mounting datum
  (`Z = 0.0 mm`) on the output rotation axis (`Axis.Z`), with `+Z` pointing
  outward through the `+1.0 mm` proud Ø35.0 mm output rotor flange.
  """
  base_solid = build_robstride_rs00()
  if not as_compound:
    return base_solid

  # Optional multi-material decomposition for GLB rendering (`cots_glb_exporter.py`)
  rotor_zone = _zcyl(0.0, 0.0, ROTOR_FLANGE_OD + 0.1, -1.45, ROTOR_FACE_Z + 0.1)
  rotor_part = (base_solid & rotor_zone).solids()[0]
  rotor_part.label = "rotor_flange_metal"
  rotor_part.color = bd.Color(0.76, 0.79, 0.82)

  _, shroud_p, pins_p = _build_xt30_2plus2_pos_x()
  _, shroud_n, pins_n = _build_xt30_2plus2_neg_x()
  conn_housing = shroud_p.fuse(shroud_n)
  conn_housing.label = "xt30_connector_housing"
  conn_housing.color = bd.Color(0.12, 0.12, 0.14)

  conn_pins = pins_p[0].fuse(*pins_p[1:], *pins_n)
  conn_pins.label = "xt30_gold_pins"
  conn_pins.color = bd.Color(0.86, 0.68, 0.20)

  stator_body = base_solid - [rotor_zone, conn_housing, conn_pins]
  stator_body.label = "stator_anodized_housing"
  stator_body.color = bd.Color(0.18, 0.19, 0.22)

  comp = bd.Compound(children=[stator_body, rotor_part, conn_housing, conn_pins])
  comp.label = "robstride_rs00"
  return comp


def cutout_robstride_rs00(
    clearance: float = DEFAULT_CLEARANCE,
    connector_clearance: float = 0.0,
) -> bd.Solid:
  """Returns a single manifold negative pocket envelope for bracket subtraction.

  Args:
    clearance: Radial and axial clearance around the Ø57.0 mm stator housing and
      Ø35.0 mm output rotor flange (default 0.3 mm).
    connector_clearance: Opt-in radial plug + cable bend keep-out dilation
      (defaults to 0.0 mm for body-only pocket; pass >= 1.0–1.5 mm whenever a
      shroud or collar wraps `Z in [-49, -40] mm` to carve radial corridors for
      both the `+X` and `-X` AMASS XT30(2+2) daisy-chain plugs and wire bundles).
      Consuming designs MUST fillet any resulting cable opening edges to at least
      `WIRE_EXIT_MIN_FILLET_R = 1.5 mm` (`fc_cad_critic` Rule 2C).
  """
  c = max(0.0, float(clearance))
  stator_cyl = _zcyl(
      0.0,
      0.0,
      STATOR_HOUSING_OD + 2.0 * c,
      STATOR_REAR_FACE_Z - c,
      STATOR_FRONT_FACE_Z + c,
  )
  rotor_cyl = _zcyl(
      0.0,
      0.0,
      ROTOR_FLANGE_OD + 2.0 * c,
      STATOR_FRONT_FACE_Z - 1.0,
      ROTOR_FACE_Z + c,
  )
  env = stator_cyl.fuse(rotor_cyl)

  if connector_clearance > 0.0:
    cc = float(connector_clearance)
    reach_x = (
        STATOR_HOUSING_RADIUS
        + PLUG_PROTRUSION_PAST_HOUSING_MM
        + CABLE_STRAIGHT_RUN_MM
        + cc
    )
    pos_x_corridor = _box_minmax(
        18.0,
        POS_X_WINDOW_Y_MIN - cc,
        REAR_WINDOW_BOT_Z - cc,
        reach_x,
        POS_X_WINDOW_Y_MAX + cc,
        REAR_WINDOW_TOP_Z + cc,
    )
    neg_x_corridor = _box_minmax(
        -reach_x,
        NEG_X_WINDOW_Y_MIN - cc,
        REAR_WINDOW_BOT_Z - cc,
        -18.0,
        NEG_X_WINDOW_Y_MAX + cc,
        REAR_WINDOW_TOP_Z + cc,
    )
    env = env.fuse(pos_x_corridor, neg_x_corridor)

  solids = env.solids()
  assert len(solids) == 1, f"cutout expected 1 solid, got {len(solids)}"
  out = solids[0]
  out.label = "cutout_robstride_rs00"
  return out


def robstride_rs00_stator_mount_holes(
    face: str = "front",
) -> list[tuple[float, float, float]]:
  """Returns `(x, y, z)` stator M3 mounting hole centers ('front' or 'rear').

  - `face='front'`: 6x M3x5 holes on Ø50.0 mm BCD at `Z = 0.0 mm`.
  - `face='rear'`: 4x M3x4 holes on Ø38.0 mm BCD at `Z = -51.1 mm`.
  """
  if face == "front":
    return [(x, y, STATOR_FRONT_FACE_Z) for x, y in STATOR_FRONT_MOUNT_HOLES_XY]
  if face == "rear":
    return [(x, y, STATOR_REAR_FACE_Z) for x, y in STATOR_REAR_MOUNT_HOLES_XY]
  raise ValueError(f"Invalid stator face '{face}'; expected 'front' or 'rear'.")


def robstride_rs00_stator_dowel_holes() -> list[tuple[float, float, float]]:
  """Returns the 2x `(x, y, z)` Ø3.0H7 front stator dowel bores on Ø50.0 mm BCD."""
  return [(x, y, STATOR_FRONT_FACE_Z) for x, y in STATOR_FRONT_DOWEL_HOLES_XY]


def robstride_rs00_rotor_mount_holes() -> list[tuple[float, float, float]]:
  """Returns the 6x `(x, y, z)` M3x5 output rotor hole centers on Ø27.0 mm BCD (`Z = +1.0`)."""
  return [(x, y, ROTOR_FACE_Z) for x, y in ROTOR_MOUNT_HOLES_XY]


def robstride_rs00_rotor_dowel_holes() -> list[tuple[float, float, float]]:
  """Returns the 3x `(x, y, z)` Ø3.0 output rotor dowel centers on Ø24.46 mm BCD (`Z = +1.0`)."""
  return [(x, y, ROTOR_FACE_Z) for x, y in ROTOR_DOWEL_HOLES_XY]


def robstride_rs00_mount_holes(
    face: str = "front",
) -> list[tuple[float, float, float]]:
  """Returns `(x, y, z)` M3 mounting hole centers for `'front'`, `'rear'`, or `'rotor'`."""
  if face == "rotor":
    return robstride_rs00_rotor_mount_holes()
  return robstride_rs00_stator_mount_holes(face=face)


def mounting_hole_locations() -> (
    list[tuple[float, float, float, float, tuple[float, float, float]]]
):
  """Returns `[(x, y, z_entry, diameter_mm, inward_axis)]` for all 16 M3 mounting holes."""
  holes: list[tuple[float, float, float, float, tuple[float, float, float]]] = [
      (x, y, STATOR_FRONT_FACE_Z, STATOR_FRONT_HOLE_D, (0.0, 0.0, -1.0))
      for x, y in STATOR_FRONT_MOUNT_HOLES_XY
  ]
  holes += [
      (x, y, STATOR_REAR_FACE_Z, STATOR_REAR_HOLE_D, (0.0, 0.0, 1.0))
      for x, y in STATOR_REAR_MOUNT_HOLES_XY
  ]
  holes += [
      (x, y, ROTOR_FACE_Z, ROTOR_MOUNT_HOLE_D, (0.0, 0.0, -1.0))
      for x, y in ROTOR_MOUNT_HOLES_XY
  ]
  return holes


# === BEGIN AUTO-GENERATED KEEPOUT_SOLIDS (synced from _spec.json) ===
def keepout_solids() -> dict[str, object]:
  """Returns keep-out volumes keyed by `keepouts[].id` in `robstride_rs00_spec.json`."""
  import build123d as _bd  # pylint: disable=g-import-not-at-top,reimported

  out: dict[str, object] = {}
  _s = _bd.Pos(28.3, 0.55, -44.8) * _bd.Box(16.4, 15.5, 7.0)
  _s.label = "power_can_pos_x_plug"
  out["power_can_pos_x_plug"] = _s

  _s = _bd.Pos(42.5, 0.5, -44.8) * _bd.Box(12.0, 12.0, 6.4)
  _s.label = "power_can_pos_x_cable"
  out["power_can_pos_x_cable"] = _s

  _s = _bd.Pos(-28.4, -0.55, -44.8) * _bd.Box(16.4, 15.5, 7.0)
  _s.label = "power_can_neg_x_plug"
  out["power_can_neg_x_plug"] = _s

  _s = _bd.Pos(-42.6, -0.5, -44.8) * _bd.Box(12.0, 12.0, 6.4)
  _s.label = "power_can_neg_x_cable"
  out["power_can_neg_x_cable"] = _s

  _s = _bd.Pos(0.0, 0.0, -1.5) * _bd.Cylinder(
      17.5, 2.5, align=(_bd.Align.CENTER, _bd.Align.CENTER, _bd.Align.MIN)
  )
  _s.label = "rotor_flange_swept"
  out["rotor_flange_swept"] = _s
  return out


# === END AUTO-GENERATED KEEPOUT_SOLIDS ===


def _main() -> None:
  """Self-test suite validating B-Rep topology, bounding box, cutouts, and keepouts."""
  model = robstride_rs00()
  assert len(model.solids()) == 1, "Visual model must be 1 watertight solid"
  bb = model.bounding_box()
  assert abs((bb.max.X - bb.min.X) - 57.0) < 0.1, f"Unexpected X span: {bb}"
  assert abs((bb.max.Y - bb.min.Y) - 57.0) < 0.1, f"Unexpected Y span: {bb}"
  assert abs(bb.max.Z - 1.0) < 0.05, f"Expected rotor face at Z=+1.0, got {bb.max.Z}"
  assert abs(bb.min.Z - (-51.1)) < 0.05, f"Expected rear face at Z=-51.1, got {bb.min.Z}"

  comp = robstride_rs00(as_compound=True)
  assert len(comp.solids()) >= 4

  cavity_body = cutout_robstride_rs00(clearance=0.3, connector_clearance=0.0)
  cavity_conn = cutout_robstride_rs00(
      clearance=0.3, connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM
  )
  assert len(cavity_body.solids()) == 1
  assert len(cavity_conn.solids()) == 1
  assert cavity_conn.volume > cavity_body.volume

  residual = model - cavity_body
  res_vol = residual.volume if residual.solids() else 0.0
  assert res_vol < 1e-2, f"Cutout must enclose actuator body, residual={res_vol}"

  assert len(robstride_rs00_stator_mount_holes("front")) == 6
  assert len(robstride_rs00_stator_mount_holes("rear")) == 4
  assert len(robstride_rs00_rotor_mount_holes()) == 6
  assert len(keepout_solids()) == 5

  print(
      f"Verified robstride_rs00: volume={model.volume:.2f} mm^3, "
      f"bbox=({bb.min.X:.2f},{bb.min.Y:.2f},{bb.min.Z:.2f}).."
      f"({bb.max.X:.2f},{bb.max.Y:.2f},{bb.max.Z:.2f})"
  )
  print(
      f"Verified cutout_robstride_rs00: body_vol={cavity_body.volume:.2f} mm^3, "
      f"conn_vol={cavity_conn.volume:.2f} mm^3"
  )


if __name__ == "__main__":
  _main()
