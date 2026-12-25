"""OpenUSD (.usda / optional binary .usd/.usdc via usd-core) parser producing RobotModel IR."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from robotdiff.exceptions import ParseError, UnsupportedFormatError
from robotdiff.models import (
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    ParseWarning,
    RobotModel,
    SensorMount,
    SourceFormat,
)
from robotdiff.parsers._xml_utils import (
    DEFAULT_MAX_MESH_FACES,
    DEFAULT_MAX_MESH_VERTICES,
    DEFAULT_MAX_XML_BYTES,
    _positive_env_int,
    resolve_mesh_path,
    rotation_matrix_to_rpy,
)
from robotdiff.parsers.urdf_parser import determine_root_link

_MAX_USD_TOKENS = 2_000_000
_MAX_USD_DEPTH = 128


def _max_usd_bytes() -> int:
    return _positive_env_int(
        "ROBOTDIFF_MAX_USD_BYTES",
        _positive_env_int("ROBOTDIFF_MAX_XML_BYTES", DEFAULT_MAX_XML_BYTES),
    )

_SHAPE_TYPES = frozenset({"Cube", "Sphere", "Cylinder", "Capsule", "Mesh"})
_JOINT_TYPE_MAP: dict[str, JointType] = {
    "PhysicsFixedJoint": JointType.FIXED,
    "UsdPhysicsFixedJoint": JointType.FIXED,
    "PhysicsRevoluteJoint": JointType.REVOLUTE,
    "UsdPhysicsRevoluteJoint": JointType.REVOLUTE,
    "PhysicsPrismaticJoint": JointType.PRISMATIC,
    "UsdPhysicsPrismaticJoint": JointType.PRISMATIC,
    "PhysicsSphericalJoint": JointType.BALL,
    "UsdPhysicsSphericalJoint": JointType.BALL,
    "PhysicsJoint": JointType.FLOATING,
    "UsdPhysicsJoint": JointType.FLOATING,
}
_SENSOR_KIND_MAP: dict[str, str] = {
    "Camera": "camera",
    "Lidar": "lidar",
    "OmniLidar": "lidar",
    "IsaacImuSensor": "imu",
    "ImuSensor": "imu",
    "ContactSensor": "contact",
}
_AXIS_VECTORS: dict[str, NDArray[np.float64]] = {
    "X": np.array([1.0, 0.0, 0.0], dtype=np.float64),
    "Y": np.array([0.0, 1.0, 0.0], dtype=np.float64),
    "Z": np.array([0.0, 0.0, 1.0], dtype=np.float64),
}


@dataclass(slots=True)
class _Token:
    kind: str
    value: str
    line: int


@dataclass
class _UsdPrim:
    specifier: str
    type_name: str
    name: str
    path: str
    metadata: dict[str, Any] = field(default_factory=dict)
    properties: dict[str, Any] = field(default_factory=dict)
    children: list[_UsdPrim] = field(default_factory=list)
    line: int = 1

    @property
    def api_schemas(self) -> set[str]:
        raw = self.metadata.get("apiSchemas")
        if isinstance(raw, list):
            return {str(x) for x in raw}
        if isinstance(raw, str):
            return {raw}
        return set()


def parse_usd(path: str | Path) -> RobotModel:
    """Parse an ASCII OpenUSD (.usda) file, or binary .usd/.usdc when usd-core is installed."""
    file_path = Path(path)
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)
    if not file_path.is_file():
        raise ParseError("Path is not a regular file", file_path=file_path)

    max_bytes = _max_usd_bytes()
    try:
        size_bytes = file_path.stat().st_size
        if size_bytes > max_bytes:
            raise ParseError(
                f"OpenUSD input exceeds {max_bytes} bytes; "
                "set ROBOTDIFF_MAX_USD_BYTES for larger assets",
                file_path=file_path,
            )
        raw_bytes = file_path.read_bytes()
    except OSError as exc:
        raise ParseError(f"Failed to read file: {exc}", file_path=file_path) from exc

    if _is_binary_usd(raw_bytes, file_path):
        ascii_text = _load_binary_usd_via_pxr(file_path, max_bytes=max_bytes)
        return parse_usd_string(ascii_text, source_path=file_path)

    try:
        text = raw_bytes.decode("utf-8-sig")
    except UnicodeDecodeError:
        ascii_text = _load_binary_usd_via_pxr(file_path, max_bytes=max_bytes)
        return parse_usd_string(ascii_text, source_path=file_path)

    return parse_usd_string(text, source_path=file_path)


def parse_usd_string(usda_content: str, *, source_path: Path | None = None) -> RobotModel:
    """Parse ASCII OpenUSD (.usda) content into a unified RobotModel."""
    if not usda_content.strip():
        raise ParseError("Empty OpenUSD document", file_path=source_path, line=1)
    max_bytes = _max_usd_bytes()
    if len(usda_content.encode("utf-8")) > max_bytes:
        raise ParseError(
            f"OpenUSD input exceeds {max_bytes} bytes; "
            "set ROBOTDIFF_MAX_USD_BYTES for larger assets",
            file_path=source_path,
        )

    tokens = _tokenize(usda_content, file_path=source_path)
    stage_meta, top_prims = _Parser(tokens, file_path=source_path).parse_stage()
    return _build_robot_model(stage_meta, top_prims, source_path=source_path)


def _is_binary_usd(raw_bytes: bytes, file_path: Path) -> bool:
    if raw_bytes.startswith(b"PXR-USDC"):
        return True
    stripped = raw_bytes.lstrip(b"\xef\xbb\xbf \t\r\n")
    if stripped.startswith(b"#usda"):
        return False
    if b"\x00" in raw_bytes[:4096]:
        return True
    return file_path.suffix.lower() == ".usdc"


def _load_binary_usd_via_pxr(file_path: Path, *, max_bytes: int | None = None) -> str:
    try:
        from pxr import Usd  # type: ignore[import-not-found]
    except ImportError as exc:
        raise UnsupportedFormatError(
            f"Binary OpenUSD file '{file_path.name}' requires optional 'usd-core'. "
            f"Install with 'pip install usd-core' or export ASCII .usda via "
            f"'usdcat {file_path.name} -o model.usda'.",
            file_path=file_path,
        ) from exc

    stage = Usd.Stage.Open(str(file_path))
    if stage is None:
        raise ParseError("Failed to open binary OpenUSD stage via pxr.Usd", file_path=file_path)
    try:
        exported = stage.Flatten().ExportToString()
    except Exception as exc:
        raise ParseError(
            f"Failed to export binary OpenUSD stage: {exc}", file_path=file_path
        ) from exc
    out = exported if isinstance(exported, str) else str(exported)
    limit = _max_usd_bytes() if max_bytes is None else max_bytes
    if len(out.encode("utf-8")) > limit:
        raise ParseError(
            f"Flattened OpenUSD stage exceeds {limit} bytes",
            file_path=file_path,
        )
    return out


# ---------------------------------------------------------------------------
# ASCII .usda Tokenizer & Recursive-Descent Parser
# ---------------------------------------------------------------------------

_SIMPLE_PUNCT = frozenset("{}()[],=;:")


def _tokenize(text: str, *, file_path: Path | None) -> list[_Token]:
    tokens: list[_Token] = []
    n = len(text)
    i = 0
    line = 1

    # Skip optional `#usda <version>` header line
    stripped = text.lstrip("\ufeff \t")
    if stripped.startswith("#usda"):
        nl = text.find("\n")
        if nl == -1:
            return tokens
        i = nl + 1
        line = 2

    while i < n:
        ch = text[i]
        if ch == "\n":
            line += 1
            i += 1
            continue
        if ch in " \t\r":
            i += 1
            continue
        if ch == "#":
            nl = text.find("\n", i)
            if nl == -1:
                break
            i = nl + 1
            line += 1
            continue
        if ch == "/" and i + 1 < n and text[i + 1] == "*":
            end = text.find("*/", i + 2)
            if end == -1:
                raise ParseError(
                    "Unterminated /* ... */ block comment", file_path=file_path, line=line
                )
            line += text[i:end].count("\n")
            i = end + 2
            continue
        if ch in _SIMPLE_PUNCT:
            tokens.append(_Token(ch, ch, line))
            i += 1
            continue
        if ch == '"' or (ch == "'" and not (i + 2 < n and text[i + 1 : i + 3] == "''")):
            val, next_i, next_line = _scan_quoted_string(
                text, i, ch, line=line, file_path=file_path
            )
            tokens.append(_Token("STRING", val, line))
            i, line = next_i, next_line
            continue
        if ch == "@":
            end = text.find("@", i + 1)
            if end == -1:
                raise ParseError("Unterminated @asset@ path", file_path=file_path, line=line)
            asset_val = text[i + 1 : end]
            line += asset_val.count("\n")
            tokens.append(_Token("ASSET", asset_val, line))
            i = end + 1
            continue
        if ch == "<":
            end = text.find(">", i + 1)
            if end == -1:
                raise ParseError(
                    "Unterminated <prim_path> reference", file_path=file_path, line=line
                )
            tokens.append(_Token("PATH", text[i + 1 : end].strip(), line))
            i = end + 1
            continue
        if (
            ch == "-"
            or ch == "+"
            or ch.isdigit()
            or (ch == "." and i + 1 < n and text[i + 1].isdigit())
        ):
            j = i + 1
            while j < n and (text[j].isalnum() or text[j] in ".+-_"):
                j += 1
            raw = text[i:j]
            if _is_number_token(raw):
                tokens.append(_Token("NUMBER", raw, line))
                i = j
                continue
        if ch.isalpha() or ch == "_" or ch == "!":
            j = i + 1
            while j < n and (text[j].isalnum() or text[j] in "_:.-!"):
                j += 1
            word = text[i:j]
            # Handle `.timeSamples` / `.connect` suffixes or array brackets attached without spaces
            if text[j : j + 2] == "[]":
                word += "[]"
                j += 2
            tokens.append(_Token("IDENT", word, line))
            if len(tokens) > _MAX_USD_TOKENS:
                raise ParseError(
                    f"OpenUSD token count exceeds {_MAX_USD_TOKENS}",
                    file_path=file_path,
                    line=line,
                )
            i = j
            continue

        raise ParseError(
            f"Unexpected character '{ch}' in OpenUSD file", file_path=file_path, line=line
        )

    return tokens


def _scan_quoted_string(
    text: str, start: int, quote: str, *, line: int, file_path: Path | None
) -> tuple[str, int, int]:
    n = len(text)
    if text[start : start + 3] == quote * 3:
        end = text.find(quote * 3, start + 3)
        if end == -1:
            raise ParseError("Unterminated triple-quoted string", file_path=file_path, line=line)
        body = text[start + 3 : end]
        return body, end + 3, line + body.count("\n")

    out: list[str] = []
    i = start + 1
    curr_line = line
    while i < n:
        c = text[i]
        if c == "\n":
            raise ParseError("Unterminated string literal", file_path=file_path, line=line)
        if c == "\\" and i + 1 < n:
            nxt = text[i + 1]
            out.append({"n": "\n", "t": "\t", "r": "\r", "\\": "\\", quote: quote}.get(nxt, nxt))
            i += 2
            continue
        if c == quote:
            return "".join(out), i + 1, curr_line
        out.append(c)
        i += 1
    raise ParseError("Unterminated string literal", file_path=file_path, line=line)


def _is_number_token(raw: str) -> bool:
    low = raw.lower()
    if low in ("inf", "-inf", "+inf", "nan"):
        return True
    try:
        float(raw)
    except ValueError:
        return False
    return True


_QUALIFIERS = frozenset({"custom", "uniform", "varying", "prepend", "append", "add", "delete"})


class _Parser:
    def __init__(self, tokens: list[_Token], *, file_path: Path | None) -> None:
        self.tokens = tokens
        self.pos = 0
        self.depth = 0
        self.file_path = file_path

    def _enter_block(self, line: int) -> None:
        self.depth += 1
        if self.depth > _MAX_USD_DEPTH:
            raise ParseError(
                f"OpenUSD nesting depth exceeds {_MAX_USD_DEPTH}",
                file_path=self.file_path,
                line=line,
            )

    def _peek(self, offset: int = 0) -> _Token | None:
        idx = self.pos + offset
        return self.tokens[idx] if idx < len(self.tokens) else None

    def _next(self) -> _Token:
        tok = self._peek()
        if tok is None:
            last_line = self.tokens[-1].line if self.tokens else 1
            raise ParseError(
                "Unexpected end of OpenUSD file", file_path=self.file_path, line=last_line
            )
        self.pos += 1
        return tok

    def _expect(self, kind_or_val: str) -> _Token:
        tok = self._peek()
        if tok is None:
            last_line = self.tokens[-1].line if self.tokens else 1
            raise ParseError(
                f"Expected '{kind_or_val}', reached end of file",
                file_path=self.file_path,
                line=last_line,
            )
        if tok.kind != kind_or_val and tok.value != kind_or_val:
            raise ParseError(
                f"Expected '{kind_or_val}', found '{tok.value}'",
                file_path=self.file_path,
                line=tok.line,
            )
        self.pos += 1
        return tok

    def parse_stage(self) -> tuple[dict[str, Any], list[_UsdPrim]]:
        stage_meta: dict[str, Any] = {}
        prims: list[_UsdPrim] = []
        if (tok := self._peek()) is not None and tok.kind == "(":
            stage_meta = self._parse_metadata()
        while (tok := self._peek()) is not None:
            if tok.kind == "IDENT" and tok.value in ("def", "over", "class"):
                prims.append(self._parse_prim(parent_path=""))
            else:
                raise ParseError(
                    f"Unexpected top-level token '{tok.value}' in OpenUSD stage",
                    file_path=self.file_path,
                    line=tok.line,
                )
        return stage_meta, prims

    def _parse_metadata(self) -> dict[str, Any]:
        open_tok = self._expect("(")
        self._enter_block(open_tok.line)
        try:
            meta: dict[str, Any] = {}
            while (tok := self._peek()) is not None and tok.kind != ")":
                if tok.kind in (",", ";"):
                    self._next()
                    continue
                if tok.kind == "STRING":
                    # Doc string metadata comment without key
                    self._next()
                    continue
                if tok.kind != "IDENT":
                    raise ParseError(
                        f"Expected metadata key, found '{tok.value}'",
                        file_path=self.file_path,
                        line=tok.line,
                    )
                while (
                    (p := self._peek()) is not None
                    and p.kind == "IDENT"
                    and p.value in _QUALIFIERS
                ):
                    self._next()
                key_tok = self._expect("IDENT")
                if self._peek() is not None and self._peek().kind == "=":
                    self._next()
                    meta[key_tok.value] = self._parse_value()
                else:
                    meta[key_tok.value] = True
            self._expect(")")
            return meta
        finally:
            self.depth -= 1

    def _parse_prim(self, *, parent_path: str) -> _UsdPrim:
        spec_tok = self._expect("IDENT")
        self._enter_block(spec_tok.line)
        try:
            nxt = self._peek()
            if nxt is None:
                raise ParseError(
                    f"Expected prim name after '{spec_tok.value}'",
                    file_path=self.file_path,
                    line=spec_tok.line,
                )
            if nxt.kind == "STRING":
                type_name = ""
                name_tok = self._next()
            elif nxt.kind == "IDENT":
                type_name = self._next().value
                name_tok = self._expect("STRING")
            else:
                raise ParseError(
                    f"Expected prim type or name after '{spec_tok.value}', found '{nxt.value}'",
                    file_path=self.file_path,
                    line=nxt.line,
                )

            prim_name = name_tok.value
            prim_path = f"{parent_path}/{prim_name}" if parent_path else f"/{prim_name}"
            meta = self._parse_metadata() if self._peek() and self._peek().kind == "(" else {}
            prim = _UsdPrim(
                specifier=spec_tok.value,
                type_name=type_name,
                name=prim_name,
                path=prim_path,
                metadata=meta,
                line=spec_tok.line,
            )

            self._expect("{")
            while (tok := self._peek()) is not None and tok.kind != "}":
                if tok.kind in (",", ";"):
                    self._next()
                    continue
                if tok.kind == "IDENT" and tok.value in ("def", "over", "class"):
                    prim.children.append(self._parse_prim(parent_path=prim_path))
                    continue
                if tok.kind == "IDENT" and tok.value in ("variantSet", "variant"):
                    self._skip_variant_block()
                    continue
                prop_name, prop_val = self._parse_property()
                if prop_name is not None:
                    prim.properties[prop_name] = prop_val
            self._expect("}")
            return prim
        finally:
            self.depth -= 1

    def _skip_variant_block(self) -> None:
        while (tok := self._peek()) is not None and tok.kind != "{":
            self._next()
        if self._peek() is None:
            return
        self._next()
        depth = 1
        while depth > 0 and (tok := self._peek()) is not None:
            if tok.kind == "{":
                depth += 1
            elif tok.kind == "}":
                depth -= 1
            self._next()

    def _parse_property(self) -> tuple[str | None, Any]:
        while (p := self._peek()) is not None and p.kind == "IDENT" and p.value in _QUALIFIERS:
            self._next()

        first = self._expect("IDENT")
        if first.value == "rel":
            name_tok = self._expect("IDENT")
            prop_name = name_tok.value
        else:
            # Type token optionally followed by `[]` (if tokenized separately) then attr name
            if (p := self._peek()) is not None and p.kind == "[":
                self._next()
                self._expect("]")
            name_tok = self._expect("IDENT")
            prop_name = name_tok.value

        value: Any = None
        if (eq := self._peek()) is not None and eq.kind == "=":
            self._next()
            value = self._parse_value()
        elif (eq_b := self._peek()) is not None and eq_b.kind == "{":
            # `.timeSamples = { t: val }` already handled after `=`, handle bare `{ ... }` safely
            value = self._parse_dict_literal()

        if (meta_b := self._peek()) is not None and meta_b.kind == "(":
            self._parse_metadata()

        if prop_name.endswith(".timeSamples") and isinstance(value, dict) and value:
            base_name = prop_name[: -len(".timeSamples")]
            first_key = next(iter(value))
            return base_name, value[first_key]

        return prop_name, value

    def _parse_value(self) -> Any:
        tok = self._peek()
        if tok is None:
            last_line = self.tokens[-1].line if self.tokens else 1
            raise ParseError(
                "Expected value, reached end of file", file_path=self.file_path, line=last_line
            )
        if tok.kind == "NUMBER":
            return _parse_usd_float(self._next().value, line=tok.line, file_path=self.file_path)
        if tok.kind == "STRING":
            return self._next().value
        if tok.kind == "ASSET":
            return ("ASSET", self._next().value)
        if tok.kind == "PATH":
            return ("PATH", self._next().value)
        if tok.kind == "IDENT":
            val = self._next().value
            low = val.lower()
            if low == "true":
                return True
            if low == "false":
                return False
            if low == "none":
                return None
            return val
        if tok.kind == "(":
            return self._parse_seq("(", ")")
        if tok.kind == "[":
            return self._parse_seq("[", "]")
        if tok.kind == "{":
            return self._parse_dict_literal()
        raise ParseError(
            f"Unexpected token '{tok.value}' while parsing property value",
            file_path=self.file_path,
            line=tok.line,
        )

    def _parse_seq(self, open_ch: str, close_ch: str) -> list[Any]:
        open_tok = self._expect(open_ch)
        self._enter_block(open_tok.line)
        try:
            items: list[Any] = []
            while (tok := self._peek()) is not None and tok.kind != close_ch:
                if tok.kind == ",":
                    self._next()
                    continue
                items.append(self._parse_value())
                if (comma := self._peek()) is not None and comma.kind == ",":
                    self._next()
            self._expect(close_ch)
            return items
        finally:
            self.depth -= 1

    def _parse_dict_literal(self) -> dict[Any, Any]:
        open_tok = self._expect("{")
        self._enter_block(open_tok.line)
        try:
            mapping: dict[Any, Any] = {}
            while (tok := self._peek()) is not None and tok.kind != "}":
                if tok.kind in (",", ";"):
                    self._next()
                    continue
                if tok.kind == "IDENT" and tok.value in ("def", "over", "class"):
                    self._parse_prim(parent_path="")
                    continue
                # Either `key = value`, `type key = value`, or `t: value`
                key_or_type = self._parse_value()
                nxt = self._peek()
                key = self._next().value if nxt is not None and nxt.kind == "IDENT" else key_or_type
                if (sep := self._peek()) is not None and (sep.kind == "=" or sep.value == ":"):
                    self._next()
                    mapping[key] = self._parse_value()
                else:
                    mapping[key] = None
            self._expect("}")
            return mapping
        finally:
            self.depth -= 1


def _parse_usd_float(raw: str, *, line: int, file_path: Path | None) -> float:
    low = raw.lower()
    if low in ("inf", "+inf"):
        return math.inf
    if low == "-inf":
        return -math.inf
    if low == "nan":
        return math.nan
    try:
        return float(raw)
    except ValueError as exc:
        raise ParseError(f"Invalid float '{raw}'", file_path=file_path, line=line) from exc


# ---------------------------------------------------------------------------
# Stage AST -> RobotModel IR Translation
# ---------------------------------------------------------------------------


def _build_robot_model(
    stage_meta: dict[str, Any],
    top_prims: list[_UsdPrim],
    *,
    source_path: Path | None,
) -> RobotModel:
    if not top_prims:
        raise ParseError(
            "OpenUSD document contains no prim definitions", file_path=source_path, line=1
        )

    meters_per_unit = _coerce_opt_float(stage_meta.get("metersPerUnit"))
    if meters_per_unit is None or meters_per_unit <= 0.0:
        meters_per_unit = 1.0

    up_axis = str(stage_meta.get("upAxis", "Z")).strip().upper()
    warnings: list[ParseWarning] = []
    if up_axis == "Y":
        warnings.append(
            ParseWarning(
                message=(
                    "OpenUSD stage declares upAxis='Y'; "
                    "link/joint coordinates preserved verbatim"
                ),
                line=1,
                code="up_axis_y",
            )
        )

    prim_map: dict[str, _UsdPrim] = {}
    _index_prims(top_prims, prim_map)

    default_prim_name = stage_meta.get("defaultPrim")
    root_prim = _select_robot_root(top_prims, default_prim_name)
    robot_name = (
        root_prim.name
        if root_prim is not None
        else (source_path.stem if source_path is not None else "unnamed_robot")
    )

    joint_prims = [p for p in prim_map.values() if p.type_name in _JOINT_TYPE_MAP]

    # Resolve all referenced body0/body1 paths
    joint_body_paths: set[str] = set()
    for jp in joint_prims:
        for rel_key in ("physics:body0", "physics:body1"):
            target = _extract_single_path(jp.properties.get(rel_key))
            if target:
                joint_body_paths.add(target)

    link_prims: list[_UsdPrim] = []
    for prim in prim_map.values():
        if prim.type_name in _JOINT_TYPE_MAP or prim.type_name in _SHAPE_TYPES:
            continue
        if _is_link_prim(prim, joint_body_paths=joint_body_paths):
            link_prims.append(prim)

    if not link_prims and root_prim is not None:
        # Single-link model directly authored on root Xform or immediate Xform children
        candidate_children = [
            c
            for c in root_prim.children
            if c.type_name == "Xform"
            and c.name.lower() not in {"visuals", "collisions", "materials", "looks"}
        ]
        if candidate_children and not any(c.type_name in _SHAPE_TYPES for c in root_prim.children):
            link_prims.extend(candidate_children)
        else:
            link_prims.append(root_prim)

    if not link_prims:
        raise ParseError("OpenUSD document contains no robot links", file_path=source_path, line=1)

    path_to_link_name = _assign_link_names(link_prims)
    link_path_set = set(path_to_link_name)

    # Precompute cumulative transform from stage root down to each prim for relative joint fallback
    prim_world_transforms: dict[str, NDArray[np.float64]] = {}
    for top in top_prims:
        _compute_prim_transforms(
            top,
            parent_transform=np.eye(4, dtype=np.float64),
            meters_per_unit=meters_per_unit,
            out=prim_world_transforms,
            file_path=source_path,
        )

    links: dict[str, Link] = {}
    sensors: list[SensorMount] = []

    for link_prim in link_prims:
        lname = path_to_link_name[link_prim.path]
        link_obj = _parse_usd_link(
            link_prim,
            link_name=lname,
            link_paths=link_path_set,
            prim_map=prim_map,
            meters_per_unit=meters_per_unit,
            warnings=warnings,
            sensors=sensors,
            base_dir=source_path.resolve().parent if source_path is not None else None,
            file_path=source_path,
        )
        links[lname] = link_obj

    joints: dict[str, Joint] = {}
    used_joint_names: set[str] = set()
    for jp in joint_prims:
        joint = _parse_usd_joint(
            jp,
            path_to_link_name=path_to_link_name,
            prim_map=prim_map,
            prim_world_transforms=prim_world_transforms,
            links=links,
            meters_per_unit=meters_per_unit,
            used_joint_names=used_joint_names,
            file_path=source_path,
        )
        joints[joint.name] = joint

    _warn_non_tree_articulation(links, joints, warnings)

    return RobotModel(
        name=robot_name,
        source_format=SourceFormat.USD,
        links=links,
        joints=joints,
        root_link=determine_root_link(links, joints),
        source_path=source_path,
        warnings=warnings,
        sensors=sensors,
    )


def _warn_non_tree_articulation(
    links: dict[str, Link], joints: dict[str, Joint], warnings: list[ParseWarning]
) -> None:
    children: dict[str, list[str]] = {name: [] for name in links}
    indegree = {name: 0 for name in links}
    for joint in joints.values():
        if joint.parent in children and joint.child in indegree:
            children[joint.parent].append(joint.child)
            indegree[joint.child] += 1
    if any(count > 1 for count in indegree.values()):
        warnings.append(
            ParseWarning(
                message=("OpenUSD articulation gives a link multiple parent joints; "
                         "tree-based kinematics cannot represent all constraints"),
                code="unsupported_multi_parent_articulation",
            )
        )
    queue = [name for name, count in indegree.items() if count == 0]
    visited = 0
    while queue:
        parent = queue.pop()
        visited += 1
        for child in children[parent]:
            indegree[child] -= 1
            if indegree[child] == 0:
                queue.append(child)
    if visited != len(links):
        warnings.append(
            ParseWarning(
                message=("Closed-loop OpenUSD articulation is unsupported for "
                         "tree-based kinematics; engineering calculations may be incomplete"),
                code="unsupported_closed_loop_articulation",
            )
        )


def _index_prims(prims: list[_UsdPrim], out: dict[str, _UsdPrim]) -> None:
    for p in prims:
        out[p.path] = p
        _index_prims(p.children, out)


def _select_robot_root(top_prims: list[_UsdPrim], default_prim_name: Any) -> _UsdPrim | None:
    if isinstance(default_prim_name, str) and default_prim_name:
        for p in top_prims:
            if p.name == default_prim_name:
                return p
    for p in top_prims:
        if "PhysicsArticulationRootAPI" in p.api_schemas:
            return p
    for p in top_prims:
        if p.type_name == "Xform":
            return p
    return top_prims[0] if top_prims else None


def _is_link_prim(prim: _UsdPrim, *, joint_body_paths: set[str]) -> bool:
    if prim.path in joint_body_paths:
        return True
    schemas = prim.api_schemas
    if "PhysicsMassAPI" in schemas or "PhysicsRigidBodyAPI" in schemas:
        return True
    for k in ("physics:mass", "physics:centerOfMass", "physics:diagonalInertia"):
        if k in prim.properties:
            return True
    return False


def _assign_link_names(link_prims: list[_UsdPrim]) -> dict[str, str]:
    counts: dict[str, int] = {}
    for p in link_prims:
        counts[p.name] = counts.get(p.name, 0) + 1
    out: dict[str, str] = {}
    used: set[str] = set()
    for p in link_prims:
        cand = p.name
        if counts[cand] > 1 or cand in used:
            cand = p.path.lstrip("/").replace("/", "_")
        while cand in used:
            cand = f"{cand}_dup"
        out[p.path] = cand
        used.add(cand)
    return out


def _compute_prim_transforms(
    prim: _UsdPrim,
    *,
    parent_transform: NDArray[np.float64],
    meters_per_unit: float,
    out: dict[str, NDArray[np.float64]],
    file_path: Path | None,
) -> None:
    t_local, _ = _local_transform_and_scale(
        prim, meters_per_unit=meters_per_unit, file_path=file_path
    )
    t_world = parent_transform @ t_local
    out[prim.path] = t_world
    for child in prim.children:
        _compute_prim_transforms(
            child,
            parent_transform=t_world,
            meters_per_unit=meters_per_unit,
            out=out,
            file_path=file_path,
        )


def _local_transform_and_scale(
    prim: _UsdPrim,
    *,
    meters_per_unit: float,
    file_path: Path | None,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    props = prim.properties
    raw_order = props.get("xformOpOrder")
    if isinstance(raw_order, list):
        op_names = [str(item) for item in raw_order]
    else:
        # Fallback canonical USD TRS order when xformOpOrder is omitted
        op_names = [
            key
            for key in (
                "xformOp:transform",
                "xformOp:translate",
                "xformOp:orient",
                "xformOp:rotateXYZ",
                "xformOp:rotateXZY",
                "xformOp:rotateYXZ",
                "xformOp:rotateYZX",
                "xformOp:rotateZXY",
                "xformOp:rotateZYX",
                "xformOp:rotateX",
                "xformOp:rotateY",
                "xformOp:rotateZ",
                "xformOp:scale",
            )
            if key in props
        ]

    mat = np.eye(4, dtype=np.float64)
    scale = np.ones(3, dtype=np.float64)

    for raw_op in op_names:
        invert = False
        op_name = raw_op
        if op_name.startswith("!invert!"):
            invert = True
            op_name = op_name[len("!invert!") :]
        val = props.get(op_name)
        if val is None:
            continue

        base = op_name.split(":", 1)[1] if op_name.startswith("xformOp:") else op_name
        base_kind = base.split(":", 1)[0]

        if base_kind == "scale":
            s = _as_vec3(val, field_name=op_name, line=prim.line, file_path=file_path)
            if invert:
                s = np.where(np.abs(s) > 1e-12, 1.0 / s, 1.0)
            scale = scale * s
            continue

        step = np.eye(4, dtype=np.float64)
        if base_kind == "translate":
            step[:3, 3] = (
                _as_vec3(val, field_name=op_name, line=prim.line, file_path=file_path)
                * meters_per_unit
            )
        elif base_kind == "orient":
            step[:3, :3] = _quat_wxyz_to_matrix(
                val, field_name=op_name, line=prim.line, file_path=file_path
            )
        elif base_kind == "transform":
            step = _matrix4d_to_col_major(
                val, meters_per_unit=meters_per_unit, line=prim.line, file_path=file_path
            )
        elif base_kind in ("rotateX", "rotateY", "rotateZ"):
            angle_deg = _as_float(val, field_name=op_name, line=prim.line, file_path=file_path)
            step[:3, :3] = Rotation.from_euler(
                base_kind[-1].lower(), angle_deg, degrees=True
            ).as_matrix()
        elif base_kind.startswith("rotate") and len(base_kind) == 9:
            seq = base_kind[6:]
            if set(seq) == {"X", "Y", "Z"}:
                vec = _as_vec3(val, field_name=op_name, line=prim.line, file_path=file_path)
                step[:3, :3] = _usd_rotate_euler(seq, vec)
        else:
            continue

        if invert:
            step = np.linalg.inv(step)
        mat = mat @ step

    return mat, scale


def _usd_rotate_euler(seq: str, vec: NDArray[np.float64]) -> NDArray[np.float64]:
    """Convert OpenUSD `rotate<ABC>(rx, ry, rz)` degrees to a column-vector 3x3 matrix."""
    # Vector entries represent (X, Y, Z) regardless of axis order; row-vector composition
    # M_A * M_B * M_C transposes to extrinsic column-vector R_C^T * R_B^T * R_A^T.
    idx_map = {"X": 0, "Y": 1, "Z": 2}
    angles = [float(vec[idx_map[axis]]) for axis in seq]
    return Rotation.from_euler(seq.lower(), angles, degrees=True).as_matrix()


def _parse_usd_link(
    link_prim: _UsdPrim,
    *,
    link_name: str,
    link_paths: set[str],
    prim_map: dict[str, _UsdPrim],
    meters_per_unit: float,
    warnings: list[ParseWarning],
    sensors: list[SensorMount],
    base_dir: Path | None,
    file_path: Path | None,
) -> Link:
    props = link_prim.properties
    if "PhysicsRigidBodyAPI" in link_prim.api_schemas:
        if "physics:mass" not in props:
            warnings.append(
                ParseWarning(
                    message=(f"OpenUSD rigid body '{link_name}' has no explicit mass; "
                             "derived mass is unsupported and reported as zero"),
                    line=link_prim.line,
                    link_name=link_name,
                    code="usd_mass_unspecified",
                )
            )
        if "physics:diagonalInertia" not in props:
            warnings.append(
                ParseWarning(
                    message=(f"OpenUSD rigid body '{link_name}' has no explicit inertia; "
                             "derived inertia is unsupported and reported as zero"),
                    line=link_prim.line,
                    link_name=link_name,
                    code="usd_inertia_unspecified",
                )
            )
    has_inertial = "PhysicsMassAPI" in link_prim.api_schemas or any(
        k in props for k in ("physics:mass", "physics:centerOfMass", "physics:diagonalInertia")
    )
    raw_mass = props.get("physics:mass")
    mass = (
        _as_float(raw_mass, field_name="physics:mass", line=link_prim.line, file_path=file_path)
        if raw_mass is not None
        else 0.0
    )

    com_local = np.zeros(3, dtype=np.float64)
    if (com_val := props.get("physics:centerOfMass")) is not None:
        com_local = (
            _as_vec3(
                com_val, field_name="physics:centerOfMass", line=link_prim.line, file_path=file_path
            )
            * meters_per_unit
        )

    inertia_local = np.zeros((3, 3), dtype=np.float64)
    if (diag_val := props.get("physics:diagonalInertia")) is not None:
        diag = _as_vec3(
            diag_val,
            field_name="physics:diagonalInertia",
            line=link_prim.line,
            file_path=file_path,
        ) * (meters_per_unit**2)
        inertia_pa = np.diag(diag)
        if (pa_val := props.get("physics:principalAxes")) is not None:
            r_pa = _quat_wxyz_to_matrix(
                pa_val,
                field_name="physics:principalAxes",
                line=link_prim.line,
                file_path=file_path,
            )
            inertia_local = r_pa @ inertia_pa @ r_pa.T
        else:
            inertia_local = inertia_pa

    visuals: list[Geometry] = []
    collisions: list[Geometry] = []

    _, link_scale = _local_transform_and_scale(
        link_prim, meters_per_unit=meters_per_unit, file_path=file_path
    )

    def _walk_children(
        node: _UsdPrim,
        *,
        rel_transform: NDArray[np.float64],
        rel_scale: NDArray[np.float64],
        in_visual_scope: bool,
        in_collision_scope: bool,
    ) -> None:
        for child in node.children:
            if child.path in link_paths or child.type_name in _JOINT_TYPE_MAP:
                continue

            c_mat, c_scale = _local_transform_and_scale(
                child, meters_per_unit=meters_per_unit, file_path=file_path
            )
            child_mat = rel_transform @ c_mat
            child_scale = rel_scale * c_scale

            cname_low = child.name.lower()
            purpose = str(child.properties.get("purpose", "")).strip().lower()
            has_col_api = (
                "PhysicsCollisionAPI" in child.api_schemas
                or "physics:collisionEnabled" in child.properties
            )
            child_is_vis_scope = in_visual_scope or cname_low in {"visual", "visuals", "render"}
            child_is_col_scope = (
                in_collision_scope
                or cname_low in {"collision", "collisions", "collider"}
                or purpose in {"guide", "proxy"}
            )

            if child.type_name in _SHAPE_TYPES:
                geom = _parse_usd_shape(
                    child,
                    link_name=link_name,
                    rel_transform=child_mat,
                    rel_scale=child_scale,
                    prim_map=prim_map,
                    meters_per_unit=meters_per_unit,
                    base_dir=base_dir,
                    warnings=warnings,
                    file_path=file_path,
                )
                is_col_name = cname_low.endswith(("_col", "_collision")) or cname_low.startswith(
                    "collision"
                )
                col_only = child_is_col_scope or is_col_name
                if col_only:
                    collisions.append(geom)
                elif child_is_vis_scope or not has_col_api:
                    visuals.append(geom)
                else:
                    visuals.append(geom)
                    collisions.append(geom)
                continue

            sensor_kind = _SENSOR_KIND_MAP.get(child.type_name)
            if sensor_kind is not None:
                sensors.append(
                    SensorMount(
                        name=child.name,
                        kind=sensor_kind,
                        parent_link=link_name,
                        origin_xyz=child_mat[:3, 3],
                        origin_rpy=rotation_matrix_to_rpy(child_mat[:3, :3]),
                        source_line=child.line,
                    )
                )

            _walk_children(
                child,
                rel_transform=child_mat,
                rel_scale=child_scale,
                in_visual_scope=child_is_vis_scope,
                in_collision_scope=child_is_col_scope,
            )

    _walk_children(
        link_prim,
        rel_transform=np.eye(4, dtype=np.float64),
        rel_scale=link_scale,
        in_visual_scope=False,
        in_collision_scope=False,
    )

    return Link(
        name=link_name,
        mass=mass,
        com_local=com_local,
        inertia_local_3x3=inertia_local,
        visuals=visuals,
        collisions=collisions,
        has_inertial=has_inertial,
        source_line=link_prim.line,
    )


def _parse_usd_shape(
    shape_prim: _UsdPrim,
    *,
    link_name: str,
    rel_transform: NDArray[np.float64],
    rel_scale: NDArray[np.float64],
    prim_map: dict[str, _UsdPrim],
    meters_per_unit: float,
    base_dir: Path | None,
    warnings: list[ParseWarning],
    file_path: Path | None,
) -> Geometry:
    props = shape_prim.properties
    xyz = rel_transform[:3, 3].copy()
    rot = rel_transform[:3, :3].copy()
    rgba = _extract_display_rgba(shape_prim, prim_map=prim_map)
    sx, sy, sz = (abs(float(rel_scale[0])), abs(float(rel_scale[1])), abs(float(rel_scale[2])))

    if shape_prim.type_name == "Cube":
        raw_size = _coerce_opt_float(props.get("size"))
        side = (raw_size if raw_size is not None else 2.0) * meters_per_unit
        return Geometry(
            kind=GeometryKind.BOX,
            size=(side * sx, side * sy, side * sz),
            origin_xyz=xyz,
            origin_rpy=rotation_matrix_to_rpy(rot),
            name=shape_prim.name,
            material_rgba=rgba,
        )

    if shape_prim.type_name == "Sphere":
        raw_radius = _coerce_opt_float(props.get("radius"))
        radius = (raw_radius if raw_radius is not None else 1.0) * meters_per_unit
        radius_scale = float((sx * sy * sz) ** (1.0 / 3.0))
        return Geometry(
            kind=GeometryKind.SPHERE,
            radius=radius * radius_scale,
            origin_xyz=xyz,
            origin_rpy=rotation_matrix_to_rpy(rot),
            name=shape_prim.name,
            material_rgba=rgba,
        )

    if shape_prim.type_name in ("Cylinder", "Capsule"):
        is_cap = shape_prim.type_name == "Capsule"
        default_r = 0.5 if is_cap else 1.0
        default_h = 1.0 if is_cap else 2.0
        raw_r = _coerce_opt_float(props.get("radius"))
        raw_h = _coerce_opt_float(props.get("height"))
        radius = (raw_r if raw_r is not None else default_r) * meters_per_unit
        height = (raw_h if raw_h is not None else default_h) * meters_per_unit

        axis_tok = str(props.get("axis", "Z")).strip().upper()
        if axis_tok == "X":
            r_scale = math.hypot(sy, sz) / math.sqrt(2.0)
            h_scale = sx
            rot = rot @ Rotation.from_euler("y", 90.0, degrees=True).as_matrix()
        elif axis_tok == "Y":
            r_scale = math.hypot(sx, sz) / math.sqrt(2.0)
            h_scale = sy
            rot = rot @ Rotation.from_euler("x", -90.0, degrees=True).as_matrix()
        else:
            r_scale = math.hypot(sx, sy) / math.sqrt(2.0)
            h_scale = sz

        return Geometry(
            kind=GeometryKind.CAPSULE if is_cap else GeometryKind.CYLINDER,
            radius=radius * r_scale,
            length=height * h_scale,
            origin_xyz=xyz,
            origin_rpy=rotation_matrix_to_rpy(rot),
            name=shape_prim.name,
            material_rgba=rgba,
        )

    if shape_prim.type_name == "Mesh":
        rpy = rotation_matrix_to_rpy(rot)
        scale_tuple = (float(rel_scale[0]), float(rel_scale[1]), float(rel_scale[2]))

        pts_raw = props.get("points")
        idx_raw = props.get("faceVertexIndices")
        cnt_raw = props.get("faceVertexCounts")
        if isinstance(pts_raw, list) and isinstance(idx_raw, list):
            max_verts = _positive_env_int("ROBOTDIFF_MAX_MESH_VERTICES", DEFAULT_MAX_MESH_VERTICES)
            max_faces = _positive_env_int("ROBOTDIFF_MAX_MESH_FACES", DEFAULT_MAX_MESH_FACES)
            if len(pts_raw) > max_verts:
                raise ParseError(
                    f"Inline USD mesh '{shape_prim.name}' has {len(pts_raw)} vertices "
                    f"(limit {max_verts})",
                    file_path=file_path,
                    line=shape_prim.line,
                )
            counts = (
                [int(c) for c in cnt_raw]
                if isinstance(cnt_raw, list)
                else [3] * (len(idx_raw) // 3)
            )
            if len(counts) > max_faces:
                raise ParseError(
                    f"Inline USD mesh '{shape_prim.name}' has {len(counts)} polygons "
                    f"(limit {max_faces})",
                    file_path=file_path,
                    line=shape_prim.line,
                )
            verts = (
                _parse_point3_array(pts_raw, line=shape_prim.line, file_path=file_path)
                * meters_per_unit
            )
            if len(verts) > 0 and not np.all(np.isfinite(verts)):
                raise ParseError(
                    f"Inline USD mesh '{shape_prim.name}' contains non-finite vertex coordinates",
                    file_path=file_path,
                    line=shape_prim.line,
                )
            faces = _triangulate_faces(
                counts, [int(k) for k in idx_raw], line=shape_prim.line, file_path=file_path
            )
            if len(faces) > max_faces:
                raise ParseError(
                    f"Inline USD mesh '{shape_prim.name}' has {len(faces)} triangles "
                    f"(limit {max_faces})",
                    file_path=file_path,
                    line=shape_prim.line,
                )
            return Geometry(
                kind=GeometryKind.MESH,
                mesh_path=f"usd://{shape_prim.path}",
                scale=scale_tuple,
                origin_xyz=xyz,
                origin_rpy=rpy,
                name=shape_prim.name,
                mesh_exists=True,
                mesh_raw_uri=f"usd://{shape_prim.path}",
                material_rgba=rgba,
                mesh_vertices=verts,
                mesh_faces=faces,
            )

        raw_uri = _extract_mesh_asset_uri(shape_prim) or f"{shape_prim.name}.usd"
        resolved, exists = resolve_mesh_path(raw_uri, base_dir=base_dir)
        if not exists:
            warnings.append(
                ParseWarning(
                    message=f"Mesh file not found for link '{link_name}': '{raw_uri}'",
                    line=shape_prim.line,
                    link_name=link_name,
                    code="missing_mesh",
                )
            )
        return Geometry(
            kind=GeometryKind.MESH,
            mesh_path=resolved,
            scale=scale_tuple,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=shape_prim.name,
            mesh_exists=exists,
            mesh_raw_uri=raw_uri,
            material_rgba=rgba,
            source_line=shape_prim.line,
        )

    raise ParseError(
        f"Unsupported OpenUSD shape prim type '{shape_prim.type_name}'",
        file_path=file_path,
        line=shape_prim.line,
    )


def _extract_display_rgba(
    prim: _UsdPrim,
    *,
    prim_map: dict[str, _UsdPrim],
) -> tuple[float, float, float, float] | None:
    dc = prim.properties.get("primvars:displayColor")
    if isinstance(dc, list) and dc:
        first = dc[0] if isinstance(dc[0], list) else dc
        if isinstance(first, list) and len(first) >= 3:
            opacity = _coerce_opt_float(prim.properties.get("primvars:displayOpacity"))
            alpha = opacity if opacity is not None else 1.0
            return (float(first[0]), float(first[1]), float(first[2]), float(alpha))
    mat_path = _extract_single_path(prim.properties.get("material:binding"))
    if mat_path and mat_path in prim_map:
        mat_prim = prim_map[mat_path]
        for child in (mat_prim, *mat_prim.children):
            c_val = child.properties.get("inputs:diffuseColor")
            if isinstance(c_val, list) and len(c_val) >= 3:
                return (float(c_val[0]), float(c_val[1]), float(c_val[2]), 1.0)
    return None


def _extract_mesh_asset_uri(shape_prim: _UsdPrim) -> str | None:
    for key in ("file", "assetPath", "physics:mesh"):
        val = shape_prim.properties.get(key)
        if isinstance(val, tuple) and len(val) == 2 and val[0] == "ASSET":
            return str(val[1])
        if isinstance(val, str) and val:
            return val
    refs = shape_prim.metadata.get("references")
    if isinstance(refs, tuple) and len(refs) == 2 and refs[0] == "ASSET":
        return str(refs[1])
    if isinstance(refs, list) and refs:
        first = refs[0]
        if isinstance(first, tuple) and len(first) == 2 and first[0] == "ASSET":
            return str(first[1])
    return None


def _parse_point3_array(
    raw: list[Any], *, line: int, file_path: Path | None
) -> NDArray[np.float64]:
    pts: list[list[float]] = []
    for item in raw:
        if not isinstance(item, list) or len(item) != 3:
            raise ParseError(
                "USD Mesh points entries must be 3-tuples", file_path=file_path, line=line
            )
        pts.append([float(item[0]), float(item[1]), float(item[2])])
    return np.asarray(pts, dtype=np.float64)


def _triangulate_faces(
    counts: list[int],
    indices: list[int],
    *,
    line: int,
    file_path: Path | None,
) -> NDArray[np.int64]:
    tris: list[list[int]] = []
    cursor = 0
    for cnt in counts:
        if cursor + cnt > len(indices):
            raise ParseError(
                "USD Mesh faceVertexCounts exceeds faceVertexIndices length",
                file_path=file_path,
                line=line,
            )
        if cnt >= 3:
            v0 = indices[cursor]
            for k in range(1, cnt - 1):
                tris.append([v0, indices[cursor + k], indices[cursor + k + 1]])
        cursor += cnt
    if not tris:
        return np.empty((0, 3), dtype=np.int64)
    return np.asarray(tris, dtype=np.int64)


def _parse_usd_joint(
    jp: _UsdPrim,
    *,
    path_to_link_name: dict[str, str],
    prim_map: dict[str, _UsdPrim],
    prim_world_transforms: dict[str, NDArray[np.float64]],
    links: dict[str, Link],
    meters_per_unit: float,
    used_joint_names: set[str],
    file_path: Path | None,
) -> Joint:
    props = jp.properties
    jname = jp.name
    if jname in used_joint_names:
        jname = jp.path.lstrip("/").replace("/", "_")
    used_joint_names.add(jname)

    base_jtype = _JOINT_TYPE_MAP[jp.type_name]
    body0_path = _extract_single_path(props.get("physics:body0"))
    body1_path = _extract_single_path(props.get("physics:body1"))

    if body1_path is None or body1_path not in path_to_link_name:
        raise ParseError(
            f"Joint '{jp.name}' references missing or unknown physics:body1 '{body1_path}'",
            file_path=file_path,
            line=jp.line,
        )
    child_link = path_to_link_name[body1_path]

    if body0_path is None:
        parent_link = "world"
        if "world" not in links:
            links["world"] = Link(name="world")
            prim_world_transforms["/world"] = np.eye(4, dtype=np.float64)
        body0_transform = np.eye(4, dtype=np.float64)
    elif body0_path in path_to_link_name:
        parent_link = path_to_link_name[body0_path]
        body0_transform = prim_world_transforms.get(body0_path, np.eye(4, dtype=np.float64))
    else:
        raise ParseError(
            f"Joint '{jp.name}' references unknown physics:body0 '{body0_path}'",
            file_path=file_path,
            line=jp.line,
        )

    body1_transform = prim_world_transforms.get(body1_path, np.eye(4, dtype=np.float64))

    has_local0 = "physics:localPos0" in props or "physics:localRot0" in props
    t_local0 = _pose_from_local_props(
        props,
        pos_key="physics:localPos0",
        rot_key="physics:localRot0",
        meters_per_unit=meters_per_unit,
        line=jp.line,
        file_path=file_path,
    )
    t_local1 = _pose_from_local_props(
        props,
        pos_key="physics:localPos1",
        rot_key="physics:localRot1",
        meters_per_unit=meters_per_unit,
        line=jp.line,
        file_path=file_path,
    )

    if body0_path is not None:
        _, body0_scale = _local_transform_and_scale(
            prim_map[body0_path], meters_per_unit=meters_per_unit, file_path=file_path
        )
        t_local0[:3, 3] *= body0_scale
    _, body1_scale = _local_transform_and_scale(
        prim_map[body1_path], meters_per_unit=meters_per_unit, file_path=file_path
    )
    t_local1[:3, 3] *= body1_scale

    t_local1_inv = np.linalg.inv(t_local1)
    if has_local0:
        t_origin = t_local0
    else:
        t_origin = np.linalg.inv(body0_transform) @ body1_transform @ t_local1

    origin_xyz = t_origin[:3, 3].copy()
    origin_rpy = rotation_matrix_to_rpy(t_origin[:3, :3])
    child_origin_xyz = t_local1_inv[:3, 3].copy()
    child_origin_rpy = rotation_matrix_to_rpy(t_local1_inv[:3, :3])

    raw_axis_prop = props.get("physics:axis", "X")
    if isinstance(raw_axis_prop, list):
        axis_local_j = _as_vec3(
            raw_axis_prop, field_name="physics:axis", line=jp.line, file_path=file_path
        )
    else:
        axis_tok = str(raw_axis_prop).strip().upper()
        if axis_tok not in _AXIS_VECTORS:
            raise ParseError(
                f"Unsupported physics:axis '{raw_axis_prop}' on joint '{jp.name}'",
                file_path=file_path,
                line=jp.line,
            )
        axis_local_j = _AXIS_VECTORS[axis_tok]
    axis = axis_local_j.astype(np.float64)

    lower_raw = _finite_or_none(_coerce_opt_float(props.get("physics:lowerLimit")))
    upper_raw = _finite_or_none(_coerce_opt_float(props.get("physics:upperLimit")))

    lower: float | None = None
    upper: float | None = None
    joint_type = base_jtype
    if base_jtype == JointType.REVOLUTE:
        if lower_raw is None and upper_raw is None:
            joint_type = JointType.CONTINUOUS
        else:
            lower = math.radians(lower_raw) if lower_raw is not None else None
            upper = math.radians(upper_raw) if upper_raw is not None else None
    elif base_jtype == JointType.BALL:
        lower = math.radians(lower_raw) if lower_raw is not None else None
        upper = math.radians(upper_raw) if upper_raw is not None else None
    elif base_jtype == JointType.PRISMATIC:
        lower = lower_raw * meters_per_unit if lower_raw is not None else None
        upper = upper_raw * meters_per_unit if upper_raw is not None else None

    effort = _extract_drive_float(props, suffix=":physics:maxForce")
    damping = _extract_drive_float(props, suffix=":physics:damping")
    raw_friction = _coerce_opt_float(props.get("physxJoint:jointFriction"))
    if raw_friction is None:
        raw_friction = _coerce_opt_float(props.get("physics:friction"))
    friction = _finite_or_none(raw_friction)

    return Joint(
        name=jname,
        joint_type=joint_type,
        parent=parent_link,
        child=child_link,
        origin_xyz=origin_xyz,
        origin_rpy=origin_rpy,
        axis=axis,
        lower=lower,
        upper=upper,
        effort=effort,
        velocity=None,
        damping=damping,
        friction=friction,
        child_origin_xyz=child_origin_xyz,
        child_origin_rpy=child_origin_rpy,
        source_line=jp.line,
    )


def _pose_from_local_props(
    props: dict[str, Any],
    *,
    pos_key: str,
    rot_key: str,
    meters_per_unit: float,
    line: int,
    file_path: Path | None,
) -> NDArray[np.float64]:
    mat = np.eye(4, dtype=np.float64)
    if (pos_val := props.get(pos_key)) is not None:
        mat[:3, 3] = (
            _as_vec3(pos_val, field_name=pos_key, line=line, file_path=file_path) * meters_per_unit
        )
    if (rot_val := props.get(rot_key)) is not None:
        mat[:3, :3] = _quat_wxyz_to_matrix(
            rot_val, field_name=rot_key, line=line, file_path=file_path
        )
    return mat


def _extract_drive_float(props: dict[str, Any], *, suffix: str) -> float | None:
    preferred_prefixes = ("drive:angular", "drive:linear")
    for prefix in preferred_prefixes:
        cand = props.get(f"{prefix}{suffix}")
        val = _finite_or_none(_coerce_opt_float(cand))
        if val is not None:
            return val
    for key, raw in props.items():
        if key.startswith("drive:") and key.endswith(suffix):
            val = _finite_or_none(_coerce_opt_float(raw))
            if val is not None:
                return val
    return None


def _extract_single_path(val: Any) -> str | None:
    if isinstance(val, tuple) and len(val) == 2 and val[0] == "PATH":
        return str(val[1])
    if isinstance(val, list):
        for item in val:
            if isinstance(item, tuple) and len(item) == 2 and item[0] == "PATH":
                return str(item[1])
    return None


def _coerce_opt_float(val: Any) -> float | None:
    if val is None or isinstance(val, (bool, list, dict, tuple, str)):
        return None
    return float(val)


def _finite_or_none(val: float | None) -> float | None:
    if val is None or not math.isfinite(val):
        return None
    return val


def _as_float(val: Any, *, field_name: str, line: int, file_path: Path | None) -> float:
    if isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val)):
        return float(val)
    raise ParseError(f"Expected finite float for '{field_name}'", file_path=file_path, line=line)


def _as_vec3(
    val: Any, *, field_name: str, line: int, file_path: Path | None
) -> NDArray[np.float64]:
    if not isinstance(val, list) or len(val) != 3:
        raise ParseError(f"Expected 3-vector for '{field_name}'", file_path=file_path, line=line)
    out: list[float] = []
    for x in val:
        out.append(_as_float(x, field_name=field_name, line=line, file_path=file_path))
    return np.asarray(out, dtype=np.float64)


def _quat_wxyz_to_matrix(
    val: Any, *, field_name: str, line: int, file_path: Path | None
) -> NDArray[np.float64]:
    if not isinstance(val, list) or len(val) != 4:
        raise ParseError(
            f"Expected 4-element quaternion (w, x, y, z) for '{field_name}'",
            file_path=file_path,
            line=line,
        )
    w, x, y, z = (
        _as_float(val[0], field_name=field_name, line=line, file_path=file_path),
        _as_float(val[1], field_name=field_name, line=line, file_path=file_path),
        _as_float(val[2], field_name=field_name, line=line, file_path=file_path),
        _as_float(val[3], field_name=field_name, line=line, file_path=file_path),
    )
    q_xyzw = np.array([x, y, z, w], dtype=np.float64)
    norm = float(np.linalg.norm(q_xyzw))
    if norm < 1e-12:
        raise ParseError(f"Zero-norm quaternion in '{field_name}'", file_path=file_path, line=line)
    return Rotation.from_quat(q_xyzw / norm).as_matrix()


def _matrix4d_to_col_major(
    val: Any, *, meters_per_unit: float, line: int, file_path: Path | None
) -> NDArray[np.float64]:
    if not isinstance(val, list) or len(val) != 4:
        raise ParseError(
            "Expected 4x4 matrix4d for xformOp:transform", file_path=file_path, line=line
        )
    rows: list[list[float]] = []
    for row in val:
        if not isinstance(row, list) or len(row) != 4:
            raise ParseError(
                "Expected 4x4 matrix4d rows of length 4", file_path=file_path, line=line
            )
        rows.append(
            [
                _as_float(x, field_name="xformOp:transform", line=line, file_path=file_path)
                for x in row
            ]
        )
    # OpenUSD stores transforms in row-vector convention; transpose to column-vector SE(3).
    mat = np.asarray(rows, dtype=np.float64).T
    mat[:3, 3] *= meters_per_unit
    return mat
