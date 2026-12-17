"""MoveIt SRDF parser, validator against RobotModel, and semantic diffing."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING

from lxml import etree

from robotdiff.exceptions import ParseError
from robotdiff.models import RobotModel
from robotdiff.parsers._xml_utils import (
    local_tag,
    parse_float,
    parse_xml_bytes,
    parse_xml_file,
    require_attr,
)

if TYPE_CHECKING:
    from robotdiff.diff_engine import Regression


@dataclass(slots=True)
class SrdfGroup:
    """MoveIt planning group definition."""

    name: str
    links: list[str] = field(default_factory=list)
    joints: list[str] = field(default_factory=list)
    chains: list[tuple[str, str]] = field(default_factory=list)
    subgroups: list[str] = field(default_factory=list)
    source_line: int | None = None


@dataclass(slots=True)
class SrdfGroupState:
    """Named MoveIt joint-space pose configuration."""

    name: str
    group: str
    joint_values: dict[str, float] = field(default_factory=dict)
    source_line: int | None = None

    @property
    def state_key(self) -> tuple[str, str]:
        return (self.group, self.name)


@dataclass(slots=True)
class SrdfDisableCollision:
    """Disabled self-collision pair declared in SRDF."""

    link1: str
    link2: str
    reason: str | None = None
    source_line: int | None = None

    @property
    def pair_key(self) -> tuple[str, str]:
        return (self.link1, self.link2) if self.link1 <= self.link2 else (self.link2, self.link1)


@dataclass(slots=True)
class SrdfVirtualJoint:
    """MoveIt virtual joint attaching base frame to world/odom."""

    name: str
    joint_type: str
    parent_frame: str
    child_link: str
    source_line: int | None = None


@dataclass(slots=True)
class SrdfEndEffector:
    """MoveIt end-effector semantic attachment."""

    name: str
    parent_link: str
    group: str
    parent_group: str | None = None
    source_line: int | None = None


@dataclass(slots=True)
class SrdfModel:
    """Parsed MoveIt Semantic Robot Description Format (SRDF) document."""

    robot_name: str
    groups: dict[str, SrdfGroup] = field(default_factory=dict)
    group_states: dict[tuple[str, str], SrdfGroupState] = field(default_factory=dict)
    disabled_collisions: dict[tuple[str, str], SrdfDisableCollision] = field(default_factory=dict)
    virtual_joints: dict[str, SrdfVirtualJoint] = field(default_factory=dict)
    end_effectors: dict[str, SrdfEndEffector] = field(default_factory=dict)
    passive_joints: list[str] = field(default_factory=list)
    source_path: Path | None = None


@dataclass(slots=True)
class SrdfGroupDiff:
    """Membership differences within a single MoveIt planning group."""

    name: str
    added_links: list[str] = field(default_factory=list)
    removed_links: list[str] = field(default_factory=list)
    added_joints: list[str] = field(default_factory=list)
    removed_joints: list[str] = field(default_factory=list)
    added_chains: list[tuple[str, str]] = field(default_factory=list)
    removed_chains: list[tuple[str, str]] = field(default_factory=list)
    added_subgroups: list[str] = field(default_factory=list)
    removed_subgroups: list[str] = field(default_factory=list)


@dataclass(slots=True)
class SrdfGroupStateDiff:
    """Joint value changes within a named SRDF group state."""

    group: str
    name: str
    added_joints: dict[str, float] = field(default_factory=dict)
    removed_joints: dict[str, float] = field(default_factory=dict)
    changed_joints: dict[str, tuple[float, float]] = field(default_factory=dict)


@dataclass(slots=True)
class SrdfDiffResult:
    """Semantic SRDF diff and link/joint validity report."""

    old_robot_name: str | None = None
    new_robot_name: str | None = None
    added_groups: list[SrdfGroup] = field(default_factory=list)
    removed_groups: list[SrdfGroup] = field(default_factory=list)
    modified_groups: list[SrdfGroupDiff] = field(default_factory=list)
    added_group_states: list[SrdfGroupState] = field(default_factory=list)
    removed_group_states: list[SrdfGroupState] = field(default_factory=list)
    modified_group_states: list[SrdfGroupStateDiff] = field(default_factory=list)
    added_disabled_collisions: list[SrdfDisableCollision] = field(default_factory=list)
    removed_disabled_collisions: list[SrdfDisableCollision] = field(default_factory=list)
    stale_references: list[Regression] = field(default_factory=list)
    old_group_count: int = 0
    new_group_count: int = 0
    old_state_count: int = 0
    new_state_count: int = 0
    old_disabled_count: int = 0
    new_disabled_count: int = 0


def find_sibling_srdf(robot_path: Path) -> Path | None:
    """Auto-detect a sibling `.srdf` next to robot_path (or under a sibling config/ directory)."""
    if not robot_path.exists():
        return None
    stems = [robot_path.stem]
    inner_stem = Path(robot_path.stem).stem
    if inner_stem and inner_stem != robot_path.stem:
        stems.append(inner_stem)

    for stem in stems:
        direct = robot_path.parent / f"{stem}.srdf"
        if direct.is_file():
            return direct
        in_config = robot_path.parent / "config" / f"{stem}.srdf"
        if in_config.is_file():
            return in_config
    return None


def parse_srdf(path: str | Path) -> SrdfModel:
    """Parse a MoveIt `.srdf` file into an SrdfModel."""
    file_path = Path(path)
    return parse_srdf_element(parse_xml_file(file_path), source_path=file_path)


def parse_srdf_string(xml_content: str | bytes, *, source_path: Path | None = None) -> SrdfModel:
    """Parse an SRDF XML string or bytes into an SrdfModel."""
    return parse_srdf_element(
        parse_xml_bytes(xml_content, file_path=source_path),
        source_path=source_path,
    )


def parse_srdf_element(root: etree._Element, *, source_path: Path | None = None) -> SrdfModel:
    """Parse an lxml <robot> SRDF element into an SrdfModel."""
    if local_tag(root) != "robot":
        raise ParseError(
            f"Expected <robot> root element for SRDF, found <{local_tag(root)}>",
            file_path=source_path,
            line=root.sourceline,
        )

    robot_name = root.get("name", "unnamed_robot").strip() or "unnamed_robot"
    groups: dict[str, SrdfGroup] = {}
    group_states: dict[tuple[str, str], SrdfGroupState] = {}
    disabled_collisions: dict[tuple[str, str], SrdfDisableCollision] = {}
    virtual_joints: dict[str, SrdfVirtualJoint] = {}
    end_effectors: dict[str, SrdfEndEffector] = {}
    passive_joints: list[str] = []

    for elem in root.findall("group"):
        gname = require_attr(elem, "name", file_path=source_path)
        links = [require_attr(c, "name", file_path=source_path) for c in elem.findall("link")]
        joints = [require_attr(c, "name", file_path=source_path) for c in elem.findall("joint")]
        chains = [
            (
                require_attr(c, "base_link", file_path=source_path),
                require_attr(c, "tip_link", file_path=source_path),
            )
            for c in elem.findall("chain")
        ]
        subgroups = [require_attr(c, "name", file_path=source_path) for c in elem.findall("group")]
        groups[gname] = SrdfGroup(
            name=gname,
            links=links,
            joints=joints,
            chains=chains,
            subgroups=subgroups,
            source_line=elem.sourceline,
        )

    for elem in root.findall("group_state"):
        sname = require_attr(elem, "name", file_path=source_path)
        group_name = require_attr(elem, "group", file_path=source_path)
        joint_values: dict[str, float] = {}
        for j_elem in elem.findall("joint"):
            jname = require_attr(j_elem, "name", file_path=source_path)
            raw_val = require_attr(j_elem, "value", file_path=source_path)
            joint_values[jname] = parse_float(
                raw_val, field_name="joint@value", elem=j_elem, file_path=source_path
            )
        state = SrdfGroupState(
            name=sname,
            group=group_name,
            joint_values=joint_values,
            source_line=elem.sourceline,
        )
        group_states[state.state_key] = state

    for elem in root.findall("disable_collisions"):
        link1 = require_attr(elem, "link1", file_path=source_path)
        link2 = require_attr(elem, "link2", file_path=source_path)
        reason = elem.get("reason")
        dc = SrdfDisableCollision(
            link1=link1,
            link2=link2,
            reason=reason.strip() if reason else None,
            source_line=elem.sourceline,
        )
        disabled_collisions[dc.pair_key] = dc

    for elem in root.findall("virtual_joint"):
        vname = require_attr(elem, "name", file_path=source_path)
        vtype = require_attr(elem, "type", file_path=source_path)
        pframe = require_attr(elem, "parent_frame", file_path=source_path)
        clink = require_attr(elem, "child_link", file_path=source_path)
        virtual_joints[vname] = SrdfVirtualJoint(
            name=vname,
            joint_type=vtype,
            parent_frame=pframe,
            child_link=clink,
            source_line=elem.sourceline,
        )

    for elem in root.findall("end_effector"):
        ename = require_attr(elem, "name", file_path=source_path)
        plink = require_attr(elem, "parent_link", file_path=source_path)
        egroup = require_attr(elem, "group", file_path=source_path)
        pgroup = elem.get("parent_group")
        end_effectors[ename] = SrdfEndEffector(
            name=ename,
            parent_link=plink,
            group=egroup,
            parent_group=pgroup.strip() if pgroup else None,
            source_line=elem.sourceline,
        )

    for elem in root.findall("passive_joint"):
        passive_joints.append(require_attr(elem, "name", file_path=source_path))

    return SrdfModel(
        robot_name=robot_name,
        groups=groups,
        group_states=group_states,
        disabled_collisions=disabled_collisions,
        virtual_joints=virtual_joints,
        end_effectors=end_effectors,
        passive_joints=passive_joints,
        source_path=source_path,
    )


def validate_srdf(srdf: SrdfModel, model: RobotModel) -> list[Regression]:
    """Check all SRDF link and joint references against a RobotModel."""
    from robotdiff.diff_engine import Regression, Severity

    regs: list[Regression] = []
    seen: set[tuple[str, str, str]] = set()
    srdf_uri = str(srdf.source_path) if srdf.source_path is not None else None

    def _add_stale(
        ref_kind: str,
        ref_name: str,
        context: str,
        *,
        line: int | None = None,
    ) -> None:
        key = (ref_kind, ref_name, context)
        if key in seen:
            return
        seen.add(key)
        regs.append(
            Regression(
                severity=Severity.ERROR,
                code="stale_srdf_reference",
                message=(
                    f"SRDF references unknown {ref_kind} '{ref_name}' ({context}) "
                    f"missing from robot '{model.name}'"
                ),
                target=ref_name,
                target_kind="srdf",
                source_line=line,
                source_uri=srdf_uri,
            )
        )

    valid_links = model.links
    valid_joints = model.joints

    for group in srdf.groups.values():
        for link_name in group.links:
            if link_name not in valid_links:
                _add_stale("link", link_name, f"group '{group.name}'", line=group.source_line)
        for joint_name in group.joints:
            if joint_name not in valid_joints:
                _add_stale("joint", joint_name, f"group '{group.name}'", line=group.source_line)
        for base_link, tip_link in group.chains:
            if base_link not in valid_links:
                _add_stale(
                    "link",
                    base_link,
                    f"group '{group.name}' chain base_link",
                    line=group.source_line,
                )
            if tip_link not in valid_links:
                _add_stale(
                    "link",
                    tip_link,
                    f"group '{group.name}' chain tip_link",
                    line=group.source_line,
                )

    for state in srdf.group_states.values():
        for joint_name in state.joint_values:
            if joint_name not in valid_joints:
                _add_stale(
                    "joint",
                    joint_name,
                    f"group_state '{state.group}.{state.name}'",
                    line=state.source_line,
                )

    for dc in srdf.disabled_collisions.values():
        for link_name in (dc.link1, dc.link2):
            if link_name not in valid_links:
                _add_stale(
                    "link",
                    link_name,
                    f"disable_collisions ({dc.link1}, {dc.link2})",
                    line=dc.source_line,
                )

    for vj in srdf.virtual_joints.values():
        if vj.child_link not in valid_links:
            _add_stale(
                "link",
                vj.child_link,
                f"virtual_joint '{vj.name}'",
                line=vj.source_line,
            )

    for ee in srdf.end_effectors.values():
        if ee.parent_link not in valid_links:
            _add_stale(
                "link",
                ee.parent_link,
                f"end_effector '{ee.name}'",
                line=ee.source_line,
            )

    for jname in srdf.passive_joints:
        if jname not in valid_joints:
            _add_stale("joint", jname, "passive_joint")

    return regs


def diff_srdf(
    old_srdf: SrdfModel | None,
    new_srdf: SrdfModel | None,
    *,
    old_model: RobotModel | None = None,
    new_model: RobotModel | None = None,
) -> SrdfDiffResult:
    """Compare MoveIt SRDF groups, group states, and disabled collisions, checking stale refs."""
    result = SrdfDiffResult(
        old_robot_name=old_srdf.robot_name if old_srdf else None,
        new_robot_name=new_srdf.robot_name if new_srdf else None,
        old_group_count=len(old_srdf.groups) if old_srdf else 0,
        new_group_count=len(new_srdf.groups) if new_srdf else 0,
        old_state_count=len(old_srdf.group_states) if old_srdf else 0,
        new_state_count=len(new_srdf.group_states) if new_srdf else 0,
        old_disabled_count=len(old_srdf.disabled_collisions) if old_srdf else 0,
        new_disabled_count=len(new_srdf.disabled_collisions) if new_srdf else 0,
    )

    if old_srdf is not None and new_srdf is not None:
        for gname, g in new_srdf.groups.items():
            if gname not in old_srdf.groups:
                result.added_groups.append(g)
        for gname, g_old in old_srdf.groups.items():
            if gname not in new_srdf.groups:
                result.removed_groups.append(g_old)
            else:
                gdiff = _diff_group(g_old, new_srdf.groups[gname])
                if gdiff is not None:
                    result.modified_groups.append(gdiff)

        for key, st in new_srdf.group_states.items():
            if key not in old_srdf.group_states:
                result.added_group_states.append(st)
        for key, st_old in old_srdf.group_states.items():
            if key not in new_srdf.group_states:
                result.removed_group_states.append(st_old)
            else:
                sdiff = _diff_group_state(st_old, new_srdf.group_states[key])
                if sdiff is not None:
                    result.modified_group_states.append(sdiff)

        for key, dc in new_srdf.disabled_collisions.items():
            if key not in old_srdf.disabled_collisions:
                result.added_disabled_collisions.append(dc)
        for key, dc_old in old_srdf.disabled_collisions.items():
            if key not in new_srdf.disabled_collisions:
                result.removed_disabled_collisions.append(dc_old)
    elif new_srdf is not None:
        result.added_groups = list(new_srdf.groups.values())
        result.added_group_states = list(new_srdf.group_states.values())
        result.added_disabled_collisions = list(new_srdf.disabled_collisions.values())
    elif old_srdf is not None and new_model is None:
        # No change recorded when inspecting old SRDF only
        pass

    target_srdf = new_srdf if new_srdf is not None else old_srdf
    target_model = new_model if new_model is not None else old_model
    if target_srdf is not None and target_model is not None:
        result.stale_references = validate_srdf(target_srdf, target_model)

    return result


def _diff_group(old: SrdfGroup, new: SrdfGroup) -> SrdfGroupDiff | None:
    add_l = sorted(set(new.links) - set(old.links))
    rem_l = sorted(set(old.links) - set(new.links))
    add_j = sorted(set(new.joints) - set(old.joints))
    rem_j = sorted(set(old.joints) - set(new.joints))
    add_c = sorted(set(new.chains) - set(old.chains))
    rem_c = sorted(set(old.chains) - set(new.chains))
    add_s = sorted(set(new.subgroups) - set(old.subgroups))
    rem_s = sorted(set(old.subgroups) - set(new.subgroups))
    if not (add_l or rem_l or add_j or rem_j or add_c or rem_c or add_s or rem_s):
        return None
    return SrdfGroupDiff(
        name=old.name,
        added_links=add_l,
        removed_links=rem_l,
        added_joints=add_j,
        removed_joints=rem_j,
        added_chains=add_c,
        removed_chains=rem_c,
        added_subgroups=add_s,
        removed_subgroups=rem_s,
    )


def _diff_group_state(old: SrdfGroupState, new: SrdfGroupState) -> SrdfGroupStateDiff | None:
    added = {k: v for k, v in new.joint_values.items() if k not in old.joint_values}
    removed = {k: v for k, v in old.joint_values.items() if k not in new.joint_values}
    changed = {
        k: (old.joint_values[k], new.joint_values[k])
        for k in old.joint_values
        if k in new.joint_values
        and not math.isclose(old.joint_values[k], new.joint_values[k], abs_tol=1e-7)
    }
    if not (added or removed or changed):
        return None
    return SrdfGroupStateDiff(
        group=old.group,
        name=old.name,
        added_joints=added,
        removed_joints=removed,
        changed_joints=changed,
    )
