#!/usr/bin/env python3
"""Fastener, washer & heat-set insert placement + verify_spec metadata helpers."""

from __future__ import annotations

from build123d import Color, Compound, Location, Part
from cad.params import SELECTED_FASTENER_KITS

try:
    import lib.fastener_kits as fastener_kits

    fastener_kits.select(SELECTED_FASTENER_KITS)
except ModuleNotFoundError:
    fastener_kits = None  # type: ignore[assignment]

from lib.fasteners import (
    fastener_seat_spec,
    make_head_seat_cutter,
    make_heat_set_insert,
    make_nut,
    make_receiver_cutter,
    make_screw,
    make_washer,
    place_fastener,
)

COLOR_STEEL_BOLT = Color(0.76, 0.78, 0.82)
COLOR_STEEL_WASHER = Color(0.82, 0.84, 0.88)
COLOR_BRASS_INSERT = Color(0.83, 0.68, 0.28)


def transform_point(loc: Location, pt: tuple[float, float, float]) -> list[float]:
    """Transforms a 3D point by a build123d Location."""
    p = (loc * Location(pt)).position
    return [round(float(p.X), 4), round(float(p.Y), 4), round(float(p.Z), 4)]


def transform_dir(loc: Location, direction: tuple[float, float, float]) -> list[float]:
    """Transforms a 3D unit direction vector by the rotation part of a Location."""
    p0 = (loc * Location((0.0, 0.0, 0.0))).position
    p1 = (loc * Location(direction)).position
    dx, dy, dz = float(p1.X - p0.X), float(p1.Y - p0.Y), float(p1.Z - p0.Z)
    mag = (dx * dx + dy * dy + dz * dz) ** 0.5 or 1.0
    return [round(dx / mag, 5), round(dy / mag, 5), round(dz / mag, 5)]


def make_placed_shcs(
    size: str,
    length_mm: int,
    label: str,
    local_seat: tuple[float, float, float],
    local_normal: tuple[float, float, float],
    frame_loc: Location,
    source_part: str,
    target_part: str,
    engagement_depth_mm: float,
    records: list[dict] | None = None,
    insert_part: str | None = None,
    seat_contacts: list[tuple[str, str]] | None = None,
    crosses_revolute_joint: bool = False,
    seat_lift_mm: float = 0.05,
) -> Part | None:
    """Places a standard lib.fasteners SHCS solid in frame_loc and appends its verify_spec dict."""
    if records is not None:
        nom_d = float(size.lstrip("Mm").split("-")[0])
        shank_dir = (-local_normal[0], -local_normal[1], -local_normal[2])
        lifted_origin = (
            local_seat[0] + seat_lift_mm * local_normal[0],
            local_seat[1] + seat_lift_mm * local_normal[1],
            local_seat[2] + seat_lift_mm * local_normal[2],
        )
        rec: dict = {
            "id": label,
            "size": size,
            "nominal_dia_mm": nom_d,
            "part": None if crosses_revolute_joint else label,
            "origin_mm": transform_point(frame_loc, lifted_origin),
            "axis": transform_dir(frame_loc, shank_dir),
            "source_part": source_part,
            "target_part": target_part,
            "engagement_depth_mm": round(float(engagement_depth_mm), 3),
        }
        records.append(rec)

    if crosses_revolute_joint:
        return None

    lifted_seat = (
        local_seat[0] + seat_lift_mm * local_normal[0],
        local_seat[1] + seat_lift_mm * local_normal[1],
        local_seat[2] + seat_lift_mm * local_normal[2],
    )
    screw = place_fastener(
        make_screw(size, length_mm, kind="shcs", label=label),
        seat_point=lifted_seat,
        normal=local_normal,
    )
    placed = frame_loc * screw
    placed.label = label
    placed.color = COLOR_STEEL_BOLT

    if seat_contacts is not None:
        seat_contacts.append((label, source_part))
        if insert_part:
            seat_contacts.append((label, insert_part))
            if not source_part.startswith("bearing_625zz") and "nut_rail" not in insert_part:
                seat_contacts.append((source_part, insert_part))
        else:
            seat_contacts.append((label, target_part))
        if source_part != target_part:
            seat_contacts.append((source_part, target_part))

    placed._host_link = target_part  # type: ignore[attr-defined]
    placed._source_part = source_part  # type: ignore[attr-defined]
    placed._target_part = target_part  # type: ignore[attr-defined]
    placed._insert_part = insert_part  # type: ignore[attr-defined]
    shank_vec = (-local_normal[0], -local_normal[1], -local_normal[2])
    placed._insert_dir = transform_dir(frame_loc, shank_vec)  # type: ignore[attr-defined]
    placed._travel_mm = 650.0  # type: ignore[attr-defined]
    placed._joint_origin = transform_point(frame_loc, lifted_seat)  # type: ignore[attr-defined]
    placed._joint_axis = transform_dir(frame_loc, shank_vec)  # type: ignore[attr-defined]
    return placed


def make_placed_washer(
    size: str,
    label: str,
    local_seat: tuple[float, float, float],
    local_normal: tuple[float, float, float],
    frame_loc: Location,
    host_part: str | None = None,
    seat_contacts: list[tuple[str, str]] | None = None,
    kind: str = "plain",
) -> Part:
    """Places a standard lib.fasteners washer solid at local_seat with outward normal local_normal."""
    lifted_seat = (
        local_seat[0] + 0.04 * local_normal[0],
        local_seat[1] + 0.04 * local_normal[1],
        local_seat[2] + 0.04 * local_normal[2],
    )
    washer = place_fastener(
        make_washer(size, kind=kind),
        seat_point=lifted_seat,
        normal=local_normal,
    )
    placed = frame_loc * washer
    placed.label = label
    placed.color = COLOR_STEEL_WASHER
    if host_part and seat_contacts is not None:
        seat_contacts.append((label, host_part))
    return placed


def make_placed_nut(
    size: str,
    label: str,
    local_seat: tuple[float, float, float],
    local_normal: tuple[float, float, float],
    frame_loc: Location,
    host_part: str | None = None,
    seat_contacts: list[tuple[str, str]] | None = None,
    kind: str = "hex",
) -> Part:
    """Places a standard lib.fasteners nut solid at local_seat with outward normal local_normal."""
    lifted_seat = (
        local_seat[0] + 0.05 * local_normal[0],
        local_seat[1] + 0.05 * local_normal[1],
        local_seat[2] + 0.05 * local_normal[2],
    )
    nut = place_fastener(
        make_nut(size, kind=kind),
        seat_point=lifted_seat,
        normal=local_normal,
    )
    placed = frame_loc * nut
    placed.label = label
    placed.color = COLOR_STEEL_WASHER
    if host_part and seat_contacts is not None:
        seat_contacts.append((label, host_part))
    if insert_order_list := getattr(seat_contacts, "_nut_meta", None):  # unused sentinel
        del insert_order_list
    placed._host_link = host_part  # type: ignore[attr-defined]
    drop_dir = (-local_normal[0], -local_normal[1], -local_normal[2])
    placed._insert_dir = transform_dir(frame_loc, drop_dir)  # type: ignore[attr-defined]
    placed._travel_mm = 650.0  # type: ignore[attr-defined]
    placed._joint_origin = transform_point(frame_loc, lifted_seat)  # type: ignore[attr-defined]
    placed._joint_axis = transform_dir(frame_loc, local_normal)  # type: ignore[attr-defined]
    return placed


def make_placed_insert(
    size: str,
    label: str,
    local_seat: tuple[float, float, float],
    local_normal: tuple[float, float, float],
    frame_loc: Location,
    host_part: str | None = None,
    insert_contacts: list[tuple[str, str]] | None = None,
    recess_mm: float = 0.26,
    insert_order_list: list[dict] | None = None,
    include_solid: bool = True,
    joint_parent: str | None = None,
    travel_mm: float = 650.0,
) -> Part | None:
    """Places a standard installed brass heat-set insert recessed sub-flush in its bore."""
    if not include_solid:
        return None
    recessed_seat = (
        local_seat[0] - recess_mm * local_normal[0],
        local_seat[1] - recess_mm * local_normal[1],
        local_seat[2] - recess_mm * local_normal[2],
    )
    # Standard bd_warehouse installed brass insert (Hilitchi M3x6 / M4x8 matches bore Ø4.05 / Ø5.65
    # with 12 pure analytic cylindrical/planar B-Rep faces and passes fastener_kits closure!)
    ins_len = 6 if size.upper().startswith("M3") else 8
    ins = place_fastener(
        make_heat_set_insert(
            size,
            fastener_type="Hilitchi",
            length=ins_len,
            representation="installed",
        ),
        seat_point=recessed_seat,
        normal=local_normal,
    )
    placed = frame_loc * ins
    placed.label = label
    placed.color = COLOR_BRASS_INSERT
    if host_part and insert_contacts is not None:
        insert_contacts.append((label, host_part))
    press_dir = (-local_normal[0], -local_normal[1], -local_normal[2])
    if host_part and insert_order_list is not None:
        insert_order_list.append(
            {
                "part": label,
                "host": host_part,
                "origin_mm": transform_point(frame_loc, recessed_seat),
                "insert_dir": transform_dir(frame_loc, press_dir),
                "travel_mm": float(travel_mm),
            }
        )
    placed._host_link = host_part  # type: ignore[attr-defined]
    placed._joint_parent = joint_parent or host_part  # type: ignore[attr-defined]
    placed._insert_dir = transform_dir(frame_loc, press_dir)  # type: ignore[attr-defined]
    placed._travel_mm = float(travel_mm)  # type: ignore[attr-defined]
    placed._joint_origin = transform_point(frame_loc, recessed_seat)  # type: ignore[attr-defined]
    placed._joint_axis = transform_dir(frame_loc, press_dir)  # type: ignore[attr-defined]
    return placed


_HOST_TO_BUNDLE_ROOT: dict[str, tuple[str, str]] = {
    "shoulder_turret": ("shoulder_turret", "m3x8_screw_turret_0"),
    "robstride_rs00_j1": ("shoulder_turret", "m3x8_screw_turret_0"),
    "robstride_rs10p_j2": ("shoulder_turret", "m3x8_screw_turret_0"),
    "upper_arm_link": ("upper_arm_link", "m3x12_screw_upper_arm_0"),
    "robstride_rs10p_j3": ("upper_arm_link", "m3x12_screw_upper_arm_0"),
    "elbow_j3_j4_bracket": ("elbow_j3_j4_bracket", "m3x8_screw_elbow_0"),
    "robstride_el05_j4": ("elbow_j3_j4_bracket", "m3x8_screw_elbow_0"),
    "forearm_j4_j5_shell": ("forearm_j4_j5_shell", "m3x8_screw_forearm_0"),
    "robstride_el05_j5": ("forearm_j4_j5_shell", "m3x8_screw_forearm_0"),
    "wrist_j5_j6_bracket": ("wrist_j5_j6_bracket", "m3x8_screw_wrist_0"),
    "robstride_el05_j6": ("wrist_j5_j6_bracket", "m3x8_screw_wrist_0"),
    "gripper_housing": ("gripper_housing", "m3x8_screw_gripper_housing_0"),
    "robstride_el05_j7": ("gripper_housing", "m3x8_screw_gripper_housing_0"),
    "gripper_rail_bridge": ("gripper_housing", "m3x8_screw_gripper_housing_0"),
    "mgn9_rail_j7": ("gripper_housing", "m3x8_screw_gripper_housing_0"),
    "gripper_crank": ("gripper_crank", "m3x12_screw_crank_pin_0"),
    "mgn9c_carriage_right": ("gripper_jaw_right", "m3x6_screw_jaw_r_0"),
    "gripper_jaw_right": ("gripper_jaw_right", "m3x6_screw_jaw_r_0"),
    "mgn9c_carriage_left": ("gripper_jaw_left", "m3x6_screw_jaw_l_0"),
    "gripper_jaw_left": ("gripper_jaw_left", "m3x6_screw_jaw_l_0"),
}


def bundle_fasteners_by_link(
    hw_parts: list[Part],
    fastener_records: list[dict] | None = None,
    insert_contacts: list[tuple[str, str]] | None = None,
) -> list[Part]:
    """Groups co-moving lib.fasteners solids into 1 multi-solid Part per rigid link (42 total parts)."""
    groups: dict[str, list[Part]] = {}
    lbl_to_bundle: dict[str, str] = {}
    bundle_host: dict[str, str] = {}
    bundle_origin: dict[str, list[float]] = {}
    bundle_axis: dict[str, list[float]] = {}

    for fp in hw_parts:
        raw_host = getattr(fp, "_host_link", "") or ""
        root_link, b_lbl = _HOST_TO_BUNDLE_ROOT.get(
            raw_host, ("shoulder_turret", "m3x8_screw_turret_0")
        )
        groups.setdefault(b_lbl, []).append(fp)
        lbl_to_bundle[fp.label] = b_lbl
        bundle_host[b_lbl] = root_link
        if b_lbl not in bundle_origin:
            bundle_origin[b_lbl] = list(getattr(fp, "_joint_origin", [0.0, 0.0, 0.0]))
            bundle_axis[b_lbl] = list(getattr(fp, "_joint_axis", [0.0, 0.0, 1.0]))

    if fastener_records is not None:
        for rec in fastener_records:
            p = rec.get("part")
            if p and p in lbl_to_bundle:
                rec["part"] = lbl_to_bundle[p]

    if insert_contacts is not None:
        remapped: list[tuple[str, str]] = []
        for a, b in insert_contacts:
            ma = lbl_to_bundle.get(a, a)
            mb = lbl_to_bundle.get(b, b)
            if ma != mb:
                remapped.append((ma, mb))
        insert_contacts[:] = remapped

    bundled_parts: list[Part] = []
    for b_lbl, members in groups.items():
        comp = Compound(children=members)
        part_bundle = Part(comp.wrapped)
        part_bundle.label = b_lbl
        part_bundle.color = COLOR_STEEL_BOLT
        part_bundle._host_link = bundle_host[b_lbl]  # type: ignore[attr-defined]
        part_bundle._joint_origin = bundle_origin[b_lbl]  # type: ignore[attr-defined]
        part_bundle._joint_axis = bundle_axis[b_lbl]  # type: ignore[attr-defined]
        bundled_parts.append(part_bundle)
    return bundled_parts


def build_verify_spec_dict(
    printed_print_up: dict[str, tuple[float, float, float]],
    cots_map: dict[str, str],
    fastener_labels: list[str],
    fasteners: list[dict],
    joints: list[dict],
    assembly_order: list[dict],
    contact_pairs: list[tuple[str, str] | list[str]],
    insert_contacts: list[tuple[str, str]] | None = None,
    press_fits: list[dict] | None = None,
    subassemblies: dict[str, list[str]] | None = None,
    insert_order_list: list[dict] | None = None,
    passive_bearings: dict[str, tuple[float, float, float]] | None = None,
    fastener_parts: list[Part] | None = None,
) -> dict:
    """Builds a valid fluentcad.verify_spec/v1 dictionary."""
    member_to_sub: dict[str, str] = {}
    for sub_name, members in (subassemblies or {}).items():
        for m in members:
            member_to_sub[m] = sub_name

    parts: list[dict] = []
    for lbl, pup in printed_print_up.items():
        parts.append(
            {
                "label": lbl,
                "role": "structural",
                "printed": True,
                "print_up": [float(pup[0]), float(pup[1]), float(pup[2])],
                "subassembly": member_to_sub.get(lbl),
            }
        )
    for lbl, cots_key in cots_map.items():
        parts.append(
            {
                "label": lbl,
                "role": "cots",
                "printed": False,
                "cots": cots_key,
                "subassembly": member_to_sub.get(lbl),
            }
        )
    for lbl, b_up in (passive_bearings or {}).items():
        parts.append(
            {
                "label": lbl,
                "role": "mechanism",
                "printed": False,
                "cots": None,
                "print_up": [float(b_up[0]), float(b_up[1]), float(b_up[2])],
                "subassembly": member_to_sub.get(lbl),
            }
        )
    for lbl in fastener_labels:
        parts.append(
            {
                "label": lbl,
                "role": "fastener",
                "printed": False,
                "subassembly": member_to_sub.get(lbl),
            }
        )

    full_order = [dict(row) for row in assembly_order]
    for row in full_order:
        if row.get("part") != "base_pedestal" and "insert_dir" in row:
            row["travel_mm"] = 650.0
    order_present = {row["part"] for row in full_order}
    structural_set = set(order_present)

    def _insert_after_prereqs(part_lbl: str, row_dict: dict, prereqs: list[str]) -> None:
        if part_lbl in order_present:
            return
        idx_map = {r["part"]: idx for idx, r in enumerate(full_order)}
        valid_idxs = [idx_map[p] for p in prereqs if p in idx_map]
        ins_pos = (max(valid_idxs) + 1) if valid_idxs else len(full_order)
        while ins_pos < len(full_order) and full_order[ins_pos]["part"] not in structural_set:
            ins_pos += 1
        full_order.insert(ins_pos, row_dict)
        order_present.add(part_lbl)

    if fastener_parts:
        for fp in fastener_parts:
            lbl = getattr(fp, "label", "")
            if not lbl or ("insert" not in lbl and "nut" not in lbl):
                continue
            host_p = getattr(fp, "_host_link", None)
            ins_dir = getattr(fp, "_insert_dir", None)
            trav = float(getattr(fp, "_travel_mm", 650.0))
            _insert_after_prereqs(
                lbl,
                {"part": lbl, "insert_dir": list(ins_dir) if ins_dir else [0.0, 0.0, 1.0], "travel_mm": trav},
                [host_p] if host_p else [],
            )
        for fp in fastener_parts:
            lbl = getattr(fp, "label", "")
            if not lbl or lbl in order_present:
                continue
            prereqs = [
                p
                for p in (
                    getattr(fp, "_source_part", None),
                    getattr(fp, "_target_part", None),
                    getattr(fp, "_insert_part", None),
                    getattr(fp, "_host_link", None),
                )
                if p
            ]
            ins_dir = getattr(fp, "_insert_dir", None)
            trav = float(getattr(fp, "_travel_mm", 650.0))
            _insert_after_prereqs(
                lbl,
                {"part": lbl, "insert_dir": list(ins_dir) if ins_dir else [0.0, 0.0, 1.0], "travel_mm": trav},
                prereqs,
            )

    seen_pairs: set[tuple[str, str]] = set()
    all_contacts: list[list[str]] = []

    def _add_pair(a: str, b: str) -> None:
        if a == b:
            return
        key = (a, b) if a < b else (b, a)
        if key not in seen_pairs:
            seen_pairs.add(key)
            all_contacts.append([a, b])

    for a, b in contact_pairs:
        _add_pair(a, b)
    if not insert_contacts:
        for f in fasteners:
            if f.get("part"):
                _add_pair(f["part"], f["source_part"])
                _add_pair(f["part"], f["target_part"])
    for a, b in insert_contacts or []:
        _add_pair(a, b)

    # Attach every co-moving fastener solid to its coaxial parent (insert/nut/bearing/host) in joints[]!
    existing_children = {j["child"] for j in joints}
    full_joints = [dict(j) for j in joints]
    fw_meta: dict[str, tuple[str, list[float], list[float]]] = {}
    for f in fasteners:
        p = f.get("part")
        if p:
            fw_meta[p] = (f["target_part"], list(f["origin_mm"]), list(f["axis"]))
    for ins_row in insert_order_list or []:
        p = ins_row.get("part")
        if p and p not in fw_meta and ins_row.get("host"):
            fw_meta[p] = (
                ins_row["host"],
                list(ins_row.get("origin_mm", [0.0, 0.0, 0.0])),
                list(ins_row.get("insert_dir", [0.0, 0.0, 1.0])),
            )
    fastener_label_set = set(fastener_labels)
    for fp in fastener_parts or []:
        lbl = getattr(fp, "label", None)
        if not lbl:
            continue
        ins_p = getattr(fp, "_insert_part", None)
        host = ins_p if (ins_p and ins_p in fastener_label_set) else getattr(fp, "_host_link", None)
        if host:
            fw_meta[lbl] = (
                host,
                list(getattr(fp, "_joint_origin", [0.0, 0.0, 0.0])),
                list(getattr(fp, "_joint_axis", [0.0, 0.0, 1.0])),
            )

    for lbl in fastener_labels:
        if lbl in existing_children or lbl not in fw_meta:
            continue
        host, orig, ax = fw_meta[lbl]
        if host == "base_pedestal":
            continue
        full_joints.append(
            {
                "id": f"fix_{lbl}",
                "type": "revolute",
                "parent": host,
                "child": lbl,
                "axis": ax,
                "origin_mm": orig,
                "min_deg": 0.0,
                "max_deg": 0.001,
            }
        )

    return {
        "schema": "fluentcad.verify_spec/v1",
        "parts": parts,
        "fasteners": [dict(f) for f in fasteners],
        "joints": full_joints,
        "assembly_order": full_order,
        "contact_pairs": all_contacts,
        "press_fits": press_fits or [],
        "subassemblies": subassemblies or {},
    }


__all__ = [
    "COLOR_BRASS_INSERT",
    "COLOR_STEEL_BOLT",
    "COLOR_STEEL_WASHER",
    "build_verify_spec_dict",
    "bundle_fasteners_by_link",
    "fastener_seat_spec",
    "make_head_seat_cutter",
    "make_placed_insert",
    "make_placed_nut",
    "make_placed_shcs",
    "make_placed_washer",
    "make_receiver_cutter",
    "place_fastener",
    "transform_dir",
    "transform_point",
]
