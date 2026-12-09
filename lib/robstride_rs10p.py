"""FluentCAD off-the-shelf component library module: robstride_rs10p.

RobStride RS10P (RobStride 10P / Lingzu RS10P) 48 V integrated quasi-direct-drive
(QDD) BLDC robotic actuator (25:1 machined-steel planetary reducer, 14 N*m rated
torque, 42 N*m peak torque, dual 14-bit absolute magnetic encoders, integrated
FOC CAN / CAN-FD driver).

Datasheet & CAD Sources:
  - Official 3D STEP: RobStride/Product_Information `Product Literature/CAN2.0/10P/RS10P-20261030.stp`
    (sha256: 75ac28cb069353c85131fdd35877bf54b134c3cf8e5d4389cad010ed3c26426b)
  - Official User Manuals: `RS10PUser Manual260907.pdf` & `RS10P使用说明书261016.pdf`
    (Beijing Lingzu Times Technology Co., Ltd. / https://www.robstride.com/)
Part Integration Skill: part_skills/robstride_rs10p/SKILL.md
Verification Status: DATASHEET_AND_STEP_VERIFIED

Canonical Coordinate Contract:
  - Origin `(0, 0, 0)` lies at the center of the stationary **front stator
    mounting flange datum plane (`Z = 0.0 mm`)** on the output rotation axis
    (`Axis.Z`).
  - `+Z` points outward along the output rotation axis into the driven load:
    * Rotating output rotor flange (`Ø35.0 mm` base, `Ø34.3 mm` top bevel)
      protrudes `+1.5 mm` proud of the stator datum to `Z = +1.5 mm`
      (`ROTOR_FACE_Z = 1.5`), with a central `Ø18.0 x 5.0 mm` pilot bore,
      6x `M4x0.7` (`↧5.0 mm`) tapped holes on `Ø27.0 mm` BCD, and 3x `Ø3.0`
      (`+0.03/+0.01`, `↧3.5 mm`) precision dowel holes on `Ø27.3 mm` BCD.
    * Stationary housing (`Ø57.0 mm` max OD) extends along `-Z` from the front
      stator mounting flange (`Z = 0.0 mm`: 6x `M4x0.7` `↧4.5 mm` tapped holes +
      3x `Ø3.0` `↧5.0 mm` dowel holes on `Ø51.0 mm` BCD) down to the rear
      end-cap planar face at `Z = -59.1 mm` (`STATOR_REAR_FACE_Z = -59.1`:
      4x `M3x0.5` `↧4.0 mm` auxiliary tapped holes on `Ø38.0 mm` BCD).
  - `-Y` and `+Y` face out of the **two opposing recessed radial AMASS
    `XT30PB(2+2)-M.G.B` power + CAN daisy-chain receptacles** (`180 deg` apart,
    centered at `Z = -52.793 mm`), enabling pass-through 48 V + CAN bus wiring.
"""

from __future__ import annotations

import math

import build123d as bd

# ==============================================================================
# VERIFIED DATASHEET & STEP CONSTANTS (units: mm, g, V, A, Nm, rpm, deg)
# ==============================================================================

# --- Overall Envelope & Axial Z Levels (STEP + 2D Drawing §1.1) ---------------
STATOR_HOUSING_OD = 57.0
STATOR_HOUSING_RADIUS = STATOR_HOUSING_OD / 2.0  # 28.5 mm
HOUSING_LENGTH = 59.1  # Z = 0.0 (stator front) to Z = -59.1 (stator rear)
ROTOR_PROTRUSION_H = 1.5  # Output rotor protrudes +1.5 mm above Z = 0.0
TOTAL_LENGTH = 60.6  # Z = +1.5 (rotor face) to Z = -59.1 (rear end-cap)

ROTOR_FACE_Z = 1.5
ROTOR_BEVEL_BASE_Z = 0.5
STATOR_FRONT_FACE_Z = 0.0
ROTOR_MOAT_FLOOR_Z = -1.5
FRONT_TAPER_END_Z = -13.2
REAR_TAPER_START_Z = -43.8
STATOR_REAR_FACE_Z = -59.1

# Prefixed aliases for project-wide namespace clarity
ROBSTRIDE_RS10P_BODY_OD = STATOR_HOUSING_OD
ROBSTRIDE_RS10P_BODY_L = HOUSING_LENGTH
ROBSTRIDE_RS10P_TOTAL_L = TOTAL_LENGTH
ROBSTRIDE_RS10P_ROTOR_FACE_Z = ROTOR_FACE_Z
ROBSTRIDE_RS10P_STATOR_FRONT_Z = STATOR_FRONT_FACE_Z
ROBSTRIDE_RS10P_STATOR_REAR_Z = STATOR_REAR_FACE_Z

# Outer housing draft & corner chamfers (STEP meridian exact)
STATOR_FRONT_RIM_R = 27.975
STATOR_FRONT_BEVEL_R = 28.275
STATOR_FRONT_BEVEL_Z = -0.295
STATOR_REAR_BEVEL_R = 28.105
STATOR_REAR_BEVEL_Z = -58.808
STATOR_REAR_RIM_R = 27.805

# Annular moat separating rotating rotor (r <= 17.5) from stationary stator
STATOR_FRONT_ID = 42.157  # r = 21.0786 mm at Z = 0.0 in STEP
STATOR_FRONT_INNER_RADIUS = STATOR_FRONT_ID / 2.0
ROTOR_CUTOUT_MIN_OD = 36.0  # Minimum bore in front stator plate (>= 0.5 mm/side gap)
RECOMMENDED_STATOR_PLATE_BORE_D = 38.0

# --- Output Rotor Flange, Pilot Bore & Dowels (Z = +1.5 mm) -------------------
ROTOR_FLANGE_OD = 35.0
ROTOR_FLANGE_RADIUS = ROTOR_FLANGE_OD / 2.0  # 17.5 mm
ROTOR_TOP_FACE_OD = 34.3
ROTOR_TOP_FACE_RADIUS = ROTOR_TOP_FACE_OD / 2.0  # 17.15 mm

ROTOR_PILOT_BORE_D = 18.0
ROTOR_PILOT_BORE_RADIUS = ROTOR_PILOT_BORE_D / 2.0  # 9.0 mm
ROTOR_PILOT_BORE_DEPTH = 5.0  # Z = +1.5 down to Z = -3.5 mm in STEP
ROTOR_PILOT_CHAMFER = 0.3  # 0.3 x 45 deg entry chamfer at Z = +1.5

ROTOR_MOUNT_BCD = 27.0  # 6x M4 on Ø27.0 +/- 0.05 mm BCD
ROTOR_MOUNT_RADIUS = ROTOR_MOUNT_BCD / 2.0  # 13.5 mm
ROTOR_MOUNT_BOLT = "M4"
ROTOR_MOUNT_HOLE_COUNT = 6
ROTOR_MOUNT_HOLE_D = 3.3  # Exact STEP cylinder Ø3.3 mm (M4x0.7 tap drill)
ROTOR_MOUNT_BOLT_CLEARANCE_D = 4.5
ROTOR_MOUNT_MIN_THREAD_DEPTH = 5.0  # 6-M4 ↧5.0 on official 2D drawing
ROTOR_MOUNT_STEP_BORE_DEPTH = 5.0  # Z = +1.5 down to Z = -3.5 mm
ROTOR_MOUNT_CHAMFER = 0.2
ROTOR_MOUNT_ANGLES_DEG = (30.0, 90.0, 150.0, 210.0, 270.0, 330.0)
ROTOR_MOUNT_HOLES_XY = tuple(
    (
        round(ROTOR_MOUNT_RADIUS * math.cos(math.radians(a)), 4),
        round(ROTOR_MOUNT_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in ROTOR_MOUNT_ANGLES_DEG
)

# 3x Ø3 (+0.03/+0.01) ↧3.5 mm precision dowel holes on rotor face (STEP R=13.65 mm)
ROTOR_DOWEL_BCD = 27.3  # Exact STEP B-Rep BCD = 27.300 mm (R = 13.650 mm)
ROTOR_DOWEL_RADIUS = ROTOR_DOWEL_BCD / 2.0
ROTOR_DOWEL_HOLE_COUNT = 3
ROTOR_DOWEL_HOLE_D = 3.0
ROTOR_DOWEL_HOLE_DEPTH = 3.5  # 3-Ø3 (+0.03/+0.01) ↧3.5 on 2D drawing
ROTOR_DOWEL_ANGLES_DEG = (0.0, 120.0, 240.0)
ROTOR_DOWEL_HOLES_XY = tuple(
    (
        round(ROTOR_DOWEL_RADIUS * math.cos(math.radians(a)), 4),
        round(ROTOR_DOWEL_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in ROTOR_DOWEL_ANGLES_DEG
)

# --- Stator Front Mounting Pattern (Z = 0.0 mm, Ø51.0 mm BCD) -----------------
STATOR_MOUNT_BCD = 51.0  # 6x M4 on Ø51.0 +/- 0.1 mm BCD
STATOR_MOUNT_RADIUS = STATOR_MOUNT_BCD / 2.0  # 25.5 mm
STATOR_MOUNT_BOLT = "M4"
STATOR_MOUNT_HOLE_COUNT = 6
STATOR_FRONT_HOLE_D = 3.3  # Exact STEP cylinder Ø3.3 mm (M4x0.7 tap drill)
STATOR_MOUNT_BOLT_CLEARANCE_D = 4.5
STATOR_FRONT_MIN_THREAD_DEPTH = 4.5  # 6-M4 ↧4.5 on official 2D drawing
STATOR_FRONT_STEP_BORE_DEPTH = 5.5  # Z = 0.0 down to Z = -5.5 mm in STEP
STATOR_FRONT_ANGLES_DEG = (30.0, 90.0, 150.0, 210.0, 270.0, 330.0)
STATOR_MOUNT_HOLES_XY = tuple(
    (
        round(STATOR_MOUNT_RADIUS * math.cos(math.radians(a)), 4),
        round(STATOR_MOUNT_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in STATOR_FRONT_ANGLES_DEG
)

# 3x Ø3 (+0.03/+0.01) ↧5.0 mm precision dowel holes on front stator face
STATOR_DOWEL_BCD = 51.0
STATOR_DOWEL_RADIUS = STATOR_DOWEL_BCD / 2.0  # 25.5 mm
STATOR_DOWEL_HOLE_COUNT = 3
STATOR_DOWEL_HOLE_D = 3.0
STATOR_DOWEL_HOLE_DEPTH = 5.0  # 3-Ø3 (+0.03/+0.01) ↧5.0 on 2D drawing
STATOR_DOWEL_ANGLES_DEG = (0.0, 120.0, 240.0)
STATOR_DOWEL_HOLES_XY = tuple(
    (
        round(STATOR_DOWEL_RADIUS * math.cos(math.radians(a)), 4),
        round(STATOR_DOWEL_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in STATOR_DOWEL_ANGLES_DEG
)

# 12x Perimeter factory gearbox-ring scalloped counterbores (non-user, Ø53 BCD)
FACTORY_FRONT_SCALLOP_BCD = 53.0
FACTORY_FRONT_SCALLOP_R = FACTORY_FRONT_SCALLOP_BCD / 2.0  # 26.5 mm
FACTORY_FRONT_SCALLOP_D = 4.3
FACTORY_FRONT_SCALLOP_DEPTH = 2.5
FACTORY_FRONT_SCREW_HEAD_D = 3.9
FACTORY_FRONT_SCREW_TOP_Z = -0.5
FACTORY_FRONT_ANGLES_DEG = tuple(15.0 + 30.0 * i for i in range(12))

# --- Stator Rear Auxiliary Mounting Pattern (Z = -59.1 mm, Ø38.0 mm BCD) ------
STATOR_REAR_MOUNT_BCD = 38.0  # 4x M3 on Ø38.0 +/- 0.1 mm BCD
STATOR_REAR_MOUNT_RADIUS = STATOR_REAR_MOUNT_BCD / 2.0  # 19.0 mm
STATOR_REAR_MOUNT_BOLT = "M3"
STATOR_REAR_HOLE_COUNT = 4
STATOR_REAR_HOLE_D = 2.5  # Exact STEP cylinder Ø2.5 mm (M3x0.5 tap drill)
STATOR_REAR_BOLT_CLEARANCE_D = 3.4
STATOR_REAR_MIN_THREAD_DEPTH = 4.0  # 4-M3 ↧4.0 on official 2D drawing
STATOR_REAR_STEP_BORE_DEPTH = 7.1  # Z = -59.1 up to Z = -52.0 mm in STEP
STATOR_REAR_ANGLES_DEG = (45.0, 135.0, 225.0, 315.0)
STATOR_REAR_HOLES_XY = tuple(
    (
        round(STATOR_REAR_MOUNT_RADIUS * math.cos(math.radians(a)), 4),
        round(STATOR_REAR_MOUNT_RADIUS * math.sin(math.radians(a)), 4),
    )
    for a in STATOR_REAR_ANGLES_DEG
)

# --- Dual Opposing AMASS XT30PB(2+2)-M.G.B Daisy-Chain Ports (-Y & +Y) --------
# Verified from STEP B-Rep & Manual §2.2/§2.3: two 180-deg-opposed radial combo
# receptacles (VBAT+, GND, CAN-L, CAN-H) centered at Z = -52.7931 mm.
CONN_CENTER_Z = -52.7931
CONN_WINDOW_Z_MIN = -55.3931
CONN_WINDOW_Z_MAX = -50.1931
CONN_CAVITY_Z_MIN = -54.7931
CONN_CAVITY_Z_MAX = -50.7931

# Port A (-Y primary port, mouth at Y = -27.103 mm, back wall at Y = -21.103 mm)
PORT_NEG_Y_WINDOW_X_MIN = -6.66
PORT_NEG_Y_WINDOW_X_MAX = 8.24
PORT_NEG_Y_MOUTH_Y = -27.103
PORT_NEG_Y_BACK_Y = -21.103
PORT_NEG_Y_PWR_X_MIN = -5.783
PORT_NEG_Y_PWR_X_MAX = 3.217
PORT_NEG_Y_SIG_X_MIN = 4.017
PORT_NEG_Y_SIG_X_MAX = 6.417
PORT_NEG_Y_PIN_XS = (-3.683, 1.317)
PORT_NEG_Y_PIN_TIP_Y = -25.103

# Port B (+Y daisy-chain port, mouth at Y = +27.201 mm, back wall at Y = +21.201 mm)
PORT_POS_Y_WINDOW_X_MIN = -7.54
PORT_POS_Y_WINDOW_X_MAX = 6.36
PORT_POS_Y_MOUTH_Y = 27.201
PORT_POS_Y_BACK_Y = 21.201
PORT_POS_Y_PWR_X_MIN = -3.24
PORT_POS_Y_PWR_X_MAX = 5.76
PORT_POS_Y_SIG_X_MIN = -6.44
PORT_POS_Y_SIG_X_MAX = -4.04
PORT_POS_Y_PIN_XS = (-1.340, 3.660)
PORT_POS_Y_PIN_TIP_Y = 25.201

XT30_PWR_PIN_D = 2.0
XT30_SIG_PIN_W = 0.5
XT30_PLUG_PROTRUSION_MM = 9.0  # UNVERIFIED — approximate mated XT30(2+2)-F body past mouth
CABLE_STRAIGHT_RUN_MM = 10.0  # UNVERIFIED — approximate straight cable egress before bend

# --- Cutout & Rule 2C Cable Egress Constants ----------------------------------
DEFAULT_CLEARANCE = 0.3
RECOMMENDED_CONNECTOR_CLEARANCE_MM = 1.0
WIRE_EXIT_DIRECTION = (0.0, -1.0, 0.0)
DAISY_CHAIN_EXIT_DIRECTION = (0.0, 1.0, 0.0)
WIRE_EXIT_MIN_FILLET_R = 1.5  # Mandatory Rule 2C cable exit edge fillet (mm)

# --- Mechanical & Electrical Ratings (Manual §1.2–§2.1 verified) --------------
MASS_G = 460.0
ROBSTRIDE_RS10P_MASS_G = MASS_G
MASS_KG = 0.460
CENTER_OF_MASS_MM = (0.0, 0.0, -29.2)  # UNVERIFIED — approximate from uniform B-Rep centroid
RATED_VOLTAGE_V = 48.0
OPERATING_VOLTAGE_MIN_V = 15.0
OPERATING_VOLTAGE_MAX_V = 60.0
GEAR_RATIO = 25.0
RATED_TORQUE_NM = 14.0
STALL_RATED_TORQUE_NM = 9.5  # 9.5 N*m in CN manual v1.1 (10 N*m on web summary)
PEAK_TORQUE_NM = 42.0
NO_LOAD_SPEED_RPM = 125.0
NO_LOAD_CURRENT_ARMS = 0.4
RATED_PHASE_CURRENT_APK = 5.3
PEAK_PHASE_CURRENT_APK = 19.0
TORQUE_CONSTANT_NM_PER_ARMS = 3.73
ENCODER_RESOLUTION_BITS = 14

_CACHED_SOLID: bd.Solid | None = None


def _box_from_bounds(
    lo: tuple[float, float, float], hi: tuple[float, float, float]
) -> bd.Solid:
    sx, sy, sz = hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]
    cx = (lo[0] + hi[0]) / 2.0
    cy = (lo[1] + hi[1]) / 2.0
    cz = (lo[2] + hi[2]) / 2.0
    return (bd.Pos(cx, cy, cz) * bd.Box(sx, sy, sz)).solids()[0]


def _zcyl(x: float, y: float, d: float, z0: float, z1: float) -> bd.Solid:
    return (
        bd.Pos(x, y, z0)
        * bd.Cylinder(
            d / 2.0,
            z1 - z0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
    ).solids()[0]


def _build_revolved_housing() -> bd.Solid:
    """Builds the STEP-verified Ø57x59.1 stator + Ø35x1.5 rotor + Ø18x5.0 pilot using analytic Cylinders."""
    pilot_floor_z = ROTOR_FACE_Z - ROTOR_PILOT_BORE_DEPTH  # -3.5 mm
    stator = _zcyl(0.0, 0.0, STATOR_HOUSING_OD, STATOR_REAR_FACE_Z, STATOR_FRONT_FACE_Z)
    moat = _zcyl(0.0, 0.0, STATOR_FRONT_ID, ROTOR_MOAT_FLOOR_Z, STATOR_FRONT_FACE_Z + 0.05) - _zcyl(
        0.0, 0.0, ROTOR_FLANGE_OD, ROTOR_MOAT_FLOOR_Z - 0.1, STATOR_FRONT_FACE_Z + 0.1
    )
    rotor = _zcyl(0.0, 0.0, ROTOR_FLANGE_OD, ROTOR_MOAT_FLOOR_Z, ROTOR_FACE_Z)
    pilot = _zcyl(0.0, 0.0, ROTOR_PILOT_BORE_D, pilot_floor_z, ROTOR_FACE_Z + 0.2)
    return ((stator - moat) + rotor - pilot).solids()[0]


def _build_xt30_ports() -> tuple[list[bd.Solid], list[bd.Solid]]:
    """Builds the -Y and +Y recessed XT30PB(2+2)-M.G.B cavities and male pins."""
    cuts: list[bd.Solid] = []
    pins: list[bd.Solid] = []

    # --- Port A (-Y side, opening toward -Y) ---
    cuts.append(
        _box_from_bounds(
            (PORT_NEG_Y_WINDOW_X_MIN, -29.0, CONN_WINDOW_Z_MIN),
            (PORT_NEG_Y_WINDOW_X_MAX, PORT_NEG_Y_MOUTH_Y, CONN_WINDOW_Z_MAX),
        )
    )
    cuts.append(
        _box_from_bounds(
            (PORT_NEG_Y_PWR_X_MIN, PORT_NEG_Y_MOUTH_Y - 0.5, CONN_CAVITY_Z_MIN),
            (PORT_NEG_Y_PWR_X_MAX, PORT_NEG_Y_BACK_Y, CONN_CAVITY_Z_MAX),
        )
    )
    cuts.append(
        _box_from_bounds(
            (PORT_NEG_Y_SIG_X_MIN, PORT_NEG_Y_MOUTH_Y - 0.5, CONN_CAVITY_Z_MIN),
            (PORT_NEG_Y_SIG_X_MAX, PORT_NEG_Y_BACK_Y, CONN_CAVITY_Z_MAX),
        )
    )
    pin_len_neg = (PORT_NEG_Y_BACK_Y + 0.6) - PORT_NEG_Y_PIN_TIP_Y
    for px in PORT_NEG_Y_PIN_XS:
        pins.append(
            (
                bd.Pos(px, PORT_NEG_Y_PIN_TIP_Y, CONN_CENTER_Z)
                * bd.Rot(-90.0, 0.0, 0.0)
                * bd.Cylinder(
                    XT30_PWR_PIN_D / 2.0,
                    pin_len_neg,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                )
            ).solids()[0]
        )
    sig_x_neg = 0.5 * (PORT_NEG_Y_SIG_X_MIN + PORT_NEG_Y_SIG_X_MAX)
    for sz in (CONN_CENTER_Z - 1.0, CONN_CENTER_Z + 1.0):
        pins.append(
            _box_from_bounds(
                (sig_x_neg - 0.25, PORT_NEG_Y_PIN_TIP_Y, sz - 0.25),
                (sig_x_neg + 0.25, PORT_NEG_Y_BACK_Y + 0.6, sz + 0.25),
            )
        )

    # --- Port B (+Y side, opening toward +Y, 180-deg daisy-chain twin) ---
    cuts.append(
        _box_from_bounds(
            (PORT_POS_Y_WINDOW_X_MIN, PORT_POS_Y_MOUTH_Y, CONN_WINDOW_Z_MIN),
            (PORT_POS_Y_WINDOW_X_MAX, 29.0, CONN_WINDOW_Z_MAX),
        )
    )
    cuts.append(
        _box_from_bounds(
            (PORT_POS_Y_PWR_X_MIN, PORT_POS_Y_BACK_Y, CONN_CAVITY_Z_MIN),
            (PORT_POS_Y_PWR_X_MAX, PORT_POS_Y_MOUTH_Y + 0.5, CONN_CAVITY_Z_MAX),
        )
    )
    cuts.append(
        _box_from_bounds(
            (PORT_POS_Y_SIG_X_MIN, PORT_POS_Y_BACK_Y, CONN_CAVITY_Z_MIN),
            (PORT_POS_Y_SIG_X_MAX, PORT_POS_Y_MOUTH_Y + 0.5, CONN_CAVITY_Z_MAX),
        )
    )
    pin_len_pos = PORT_POS_Y_PIN_TIP_Y - (PORT_POS_Y_BACK_Y - 0.6)
    for px in PORT_POS_Y_PIN_XS:
        pins.append(
            (
                bd.Pos(px, PORT_POS_Y_BACK_Y - 0.6, CONN_CENTER_Z)
                * bd.Rot(-90.0, 0.0, 0.0)
                * bd.Cylinder(
                    XT30_PWR_PIN_D / 2.0,
                    pin_len_pos,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                )
            ).solids()[0]
        )
    sig_x_pos = 0.5 * (PORT_POS_Y_SIG_X_MIN + PORT_POS_Y_SIG_X_MAX)
    for sz in (CONN_CENTER_Z - 1.0, CONN_CENTER_Z + 1.0):
        pins.append(
            _box_from_bounds(
                (sig_x_pos - 0.25, PORT_POS_Y_BACK_Y - 0.6, sz - 0.25),
                (sig_x_pos + 0.25, PORT_POS_Y_PIN_TIP_Y, sz + 0.25),
            )
        )

    return cuts, pins


def build_robstride_rs10p() -> bd.Solid:
    """Returns the RobStride RS10P actuator as a single manifold `bd.Solid`."""
    global _CACHED_SOLID
    if _CACHED_SOLID is not None:
        return _CACHED_SOLID

    body = _build_revolved_housing()

    # Dual opposing -Y and +Y XT30PB(2+2)-M.G.B connector recesses
    conn_cuts, _ = _build_xt30_ports()
    hole_cuts: list[bd.Solid] = list(conn_cuts)

    # 6x M4 output rotor tapped holes (Ø3.3 x 5.0 mm at Z = +1.5 on Ø27.0 BCD)
    for rx, ry in ROTOR_MOUNT_HOLES_XY:
        hole_cuts.append(
            _zcyl(
                rx,
                ry,
                ROTOR_MOUNT_HOLE_D,
                ROTOR_FACE_Z - ROTOR_MOUNT_STEP_BORE_DEPTH,
                ROTOR_FACE_Z + 0.1,
            )
        )

    # 3x Ø3.0 output rotor dowel holes (3.5 mm deep at Z = +1.5 on Ø27.3 BCD). Cut since 2026-12-08: the J2 and J3
    # spacers' nubs sit in them. Read again that day on RS10P-20261030.stp: three Ø3.0 bores on R 13.65, midway
    # between the M4 holes, 3.3 mm deep from the rotor's face (the 2D drawing says 3.5).
    for dx, dy in ROTOR_DOWEL_HOLES_XY:
        hole_cuts.append(
            _zcyl(
                dx,
                dy,
                ROTOR_DOWEL_HOLE_D,
                ROTOR_FACE_Z - ROTOR_DOWEL_HOLE_DEPTH,
                ROTOR_FACE_Z + 0.1,
            )
        )

    # 6x M4 front stator tapped holes (Ø3.3 x 5.5 mm at Z = 0.0 on Ø51.0 BCD)
    for sx, sy in STATOR_MOUNT_HOLES_XY:
        hole_cuts.append(
            _zcyl(
                sx,
                sy,
                STATOR_FRONT_HOLE_D,
                STATOR_FRONT_FACE_Z - STATOR_FRONT_STEP_BORE_DEPTH,
                STATOR_FRONT_FACE_Z + 0.1,
            )
        )

    body = body - hole_cuts

    solids = body.solids()
    assert (
        len(solids) == 1
    ), f"robstride_rs10p fractured into {len(solids)} solids; expected 1!"
    solid = solids[0]
    solid.label = "robstride_rs10p"
    solid.color = bd.Color(0.16, 0.17, 0.20)
    _CACHED_SOLID = solid
    return solid


def robstride_rs10p(as_compound: bool = False) -> bd.Solid | bd.Compound:
    """Visual/physical solid model of the RobStride RS10P actuator.

    Origin `(0, 0, 0)` lies at the center of the stationary front stator mounting
    datum (`Z = 0.0 mm`) on rotation axis `Axis.Z` (`+Z` outward through the
    `+1.5 mm` protruding output rotor flange; housing spans down to `Z = -59.1 mm`).
    """
    solid = build_robstride_rs10p()
    if as_compound:
        comp = bd.Compound(children=[solid])
        comp.label = "robstride_rs10p"
        return comp
    return solid


def cutout_robstride_rs10p(
    clearance: float = DEFAULT_CLEARANCE,
    connector_clearance: float = 0.0,
    daisy_chain: bool = True,
) -> bd.Solid:
    """Clearance cutout envelope for boolean subtraction from brackets/cradles.

    `connector_clearance` defaults to `0.0` (body-only negative envelope). Pass
    `connector_clearance > 0.0` (recommended `1.0 mm`) to additionally carve the
    opposing `-Y` (and `+Y` when `daisy_chain=True`) AMASS `XT30(2+2)-F` mated
    plug + 10 mm straight cable bend-radius corridors.

    IMPORTANT: Because connector corridors are raw prisms, any bracket opening
    created with `connector_clearance > 0` MUST be filleted to at least
    `WIRE_EXIT_MIN_FILLET_R = 1.5 mm` to satisfy `fc_cad_critic` Rule 2C.
    Origin matches `robstride_rs10p()`.
    """
    c = max(0.0, float(clearance))
    cc = max(0.0, float(connector_clearance))

    stator_env = _zcyl(
        0.0,
        0.0,
        STATOR_HOUSING_OD + 2.0 * c,
        STATOR_REAR_FACE_Z - c,
        STATOR_FRONT_FACE_Z + c,
    )
    rotor_env = _zcyl(
        0.0,
        0.0,
        ROTOR_CUTOUT_MIN_OD + 2.0 * c,
        ROTOR_MOAT_FLOOR_Z - c,
        ROTOR_FACE_Z + c,
    )
    env = stator_env + rotor_env

    if cc > 0.0:
        reach_y = abs(PORT_NEG_Y_MOUTH_Y) + XT30_PLUG_PROTRUSION_MM + CABLE_STRAIGHT_RUN_MM
        neg_y_corridor = _box_from_bounds(
            (-8.0 - cc, -reach_y - cc, -56.0 - cc),
            (8.5 + cc, -19.0, -49.5 + cc),
        )
        env = env + neg_y_corridor
        if daisy_chain:
            pos_y_corridor = _box_from_bounds(
                (-8.5 - cc, 19.0, -56.0 - cc),
                (8.0 + cc, reach_y + cc, -49.5 + cc),
            )
            env = env + pos_y_corridor

    solids = env.solids()
    assert (
        len(solids) == 1
    ), f"cutout_robstride_rs10p fractured into {len(solids)} solids!"
    cut = solids[0]
    cut.label = "cutout_robstride_rs10p"
    return cut


def robstride_rs10p_stator_mount_holes(
    face: str = "front",
) -> list[tuple[float, float, float]]:
    """Returns `(x, y, z)` stator hole centers for `'front'` (`Z=0.0`, 6x M4 on Ø51 BCD)
    or `'rear'` (`Z=-59.1`, 4x M3 on Ø38 BCD).
    """
    if face == "front":
        return [(x, y, STATOR_FRONT_FACE_Z) for x, y in STATOR_MOUNT_HOLES_XY]
    if face == "rear":
        return [(x, y, STATOR_REAR_FACE_Z) for x, y in STATOR_REAR_HOLES_XY]
    raise ValueError(f"Expected face 'front' or 'rear', got {face!r}")


def robstride_rs10p_rotor_mount_holes() -> list[tuple[float, float, float]]:
    """Returns the 6x `(x, y, +1.5)` M4 output rotor hole centers on Ø27.0 mm BCD."""
    return [(x, y, ROTOR_FACE_Z) for x, y in ROTOR_MOUNT_HOLES_XY]


def robstride_rs10p_stator_dowel_holes() -> list[tuple[float, float, float]]:
    """Returns the 3x `(x, y, 0.0)` Ø3.0 mm front stator dowel hole centers on Ø51.0 mm BCD."""
    return [(x, y, STATOR_FRONT_FACE_Z) for x, y in STATOR_DOWEL_HOLES_XY]


def robstride_rs10p_rotor_dowel_holes() -> list[tuple[float, float, float]]:
    """Returns the 3x `(x, y, +1.5)` Ø3.0 mm output rotor dowel hole centers on Ø27.3 mm BCD."""
    return [(x, y, ROTOR_FACE_Z) for x, y in ROTOR_DOWEL_HOLES_XY]


def robstride_rs10p_mount_holes(
    face: str = "front",
) -> list[tuple[float, float, float]]:
    """Returns `(x, y, z)` mounting hole centers for `'front'`, `'rear'`, or `'rotor'`."""
    if face == "rotor":
        return robstride_rs10p_rotor_mount_holes()
    return robstride_rs10p_stator_mount_holes(face=face)


def mounting_hole_locations() -> (
    list[tuple[float, float, float, float, tuple[int, int, int]]]
):
    """Returns `[(x, y, z_entry, diameter_mm, axis)]` for primary M4 user mounting holes."""
    out: list[tuple[float, float, float, float, tuple[int, int, int]]] = []
    for x, y in ROTOR_MOUNT_HOLES_XY:
        out.append((x, y, ROTOR_FACE_Z, ROTOR_MOUNT_HOLE_D, (0, 0, -1)))
    for x, y in STATOR_MOUNT_HOLES_XY:
        out.append((x, y, STATOR_FRONT_FACE_Z, STATOR_FRONT_HOLE_D, (0, 0, -1)))
    return out


# === BEGIN AUTO-GENERATED KEEPOUT_SOLIDS (synced from _spec.json) ===
def keepout_solids() -> dict[str, bd.Solid]:
    """Returns keep-out volumes keyed by `keepouts[].id` in `robstride_rs10p_spec.json`."""
    out: dict[str, bd.Solid] = {}

    s_rot = (
        bd.Pos(0.0, 0.0, -1.5)
        * bd.Cylinder(
            17.5,
            3.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
    ).solids()[0]
    s_rot.label = "rotor_swept"
    out["rotor_swept"] = s_rot

    s_np = _box_from_bounds((-8.0, -36.5, -56.0), (8.5, -26.5, -49.5))
    s_np.label = "xt30_neg_y_plug"
    out["xt30_neg_y_plug"] = s_np

    s_nc = _box_from_bounds((-8.0, -46.5, -56.0), (8.5, -36.5, -49.5))
    s_nc.label = "xt30_neg_y_cable"
    out["xt30_neg_y_cable"] = s_nc

    s_pp = _box_from_bounds((-8.5, 26.5, -56.0), (8.0, 36.5, -49.5))
    s_pp.label = "xt30_pos_y_plug"
    out["xt30_pos_y_plug"] = s_pp

    s_pc = _box_from_bounds((-8.5, 36.5, -56.0), (8.0, 46.5, -49.5))
    s_pc.label = "xt30_pos_y_cable"
    out["xt30_pos_y_cable"] = s_pc

    return out


# === END AUTO-GENERATED KEEPOUT_SOLIDS ===


if __name__ == "__main__":
    model = robstride_rs10p()
    cavity_body = cutout_robstride_rs10p()
    cavity_conn = cutout_robstride_rs10p(
        clearance=DEFAULT_CLEARANCE,
        connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM,
    )
    kos = keepout_solids()
    assert len(model.solids()) == 1
    assert len(cavity_body.solids()) == 1
    assert len(cavity_conn.solids()) == 1
    assert len(kos) == 5
    bb = model.bounding_box()
    print(
        f"Verified robstride_rs10p: solids={len(model.solids())}, "
        f"volume={model.volume:.2f} mm^3, "
        f"bbox=({bb.min.X:.2f},{bb.min.Y:.2f},{bb.min.Z:.2f})..({bb.max.X:.2f},{bb.max.Y:.2f},{bb.max.Z:.2f})"
    )
    print(
        f"Verified cutout_robstride_rs10p(0.3, 0.0): volume={cavity_body.volume:.2f} mm^3"
    )
    print(
        f"Verified cutout_robstride_rs10p(0.3, 1.0): volume={cavity_conn.volume:.2f} mm^3"
    )
