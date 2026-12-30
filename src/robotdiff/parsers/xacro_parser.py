"""Xacro parser: uses xacro CLI when available, with a pure-Python fallback expander."""

from __future__ import annotations

import ast
import copy
import math
import operator
import re
import shutil
import subprocess
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml
from lxml import etree

from robotdiff.exceptions import ParseError, XacroExpansionError
from robotdiff.models import ParseWarning, RobotModel, SourceFormat
from robotdiff.parsers._xml_utils import (
    is_path_within_allowed_roots,
    local_tag,
    parse_xml_file,
    resolve_package_dir,
)
from robotdiff.parsers.urdf_parser import parse_urdf_element, parse_urdf_string

_MAX_MACRO_DEPTH = 64
_MAX_INCLUDE_DEPTH = 32
_MAX_EXPANDED_ELEMENTS = 100_000
_MAX_EXPR_LENGTH = 4096
_MAX_AST_DEPTH = 64
_MAX_POW_EXPONENT = 1024
_MAX_SEQ_REPEAT = 100_000


class _XacroYamlLoader(yaml.SafeLoader):
    """Safe YAML loader with Xacro's numeric angle tag."""


def _degrees_constructor(loader: yaml.SafeLoader, node: yaml.Node) -> float:
    return math.radians(float(loader.construct_scalar(node)))


_XacroYamlLoader.add_constructor("!degrees", _degrees_constructor)

_XACRO_NS = "http://www.ros.org/wiki/xacro"
_EXPR_PATTERN = re.compile(r"\$\{([^{}]+)\}")
_ARG_PATTERN = re.compile(r"\$\(\s*arg\s+([A-Za-z0-9_.-]+)\s*\)")
_FIND_PATTERN = re.compile(
    r"\$\(\s*(find-pkg-share|find-pkg-prefix|find)\s+([A-Za-z0-9_.-]+)\s*\)"
)
_XACRO_DIRECTIVES = frozenset(
    {"arg", "property", "if", "unless", "include", "macro", "insert_block"}
)
_URDF_RESERVED_TAGS = frozenset(
    {"robot", "link", "joint", "material", "gazebo", "sensor", "transmission", "ros2_control"}
)
_SAFE_STR_METHODS = frozenset(
    {"strip", "lstrip", "rstrip", "lower", "upper", "replace", "startswith", "endswith", "split"}
)

_SAFE_MATH_FUNCS: dict[str, Any] = {
    "pi": math.pi,
    "e": math.e,
    "tau": math.tau,
    "sin": math.sin,
    "cos": math.cos,
    "tan": math.tan,
    "asin": math.asin,
    "acos": math.acos,
    "atan": math.atan,
    "atan2": math.atan2,
    "sqrt": math.sqrt,
    "pow": pow,
    "abs": abs,
    "min": min,
    "max": max,
    "radians": math.radians,
    "degrees": math.degrees,
    "floor": math.floor,
    "ceil": math.ceil,
    "round": round,
    "float": float,
    "int": int,
    "str": str,
    "bool": bool,
    "len": len,
    "true": True,
    "false": False,
    "True": True,
    "False": False,
}

_BIN_OPS: dict[type[ast.operator], Any] = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.FloorDiv: operator.floordiv,
    ast.Mod: operator.mod,
    ast.Pow: operator.pow,
}

_UNARY_OPS: dict[type[ast.unaryop], Any] = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
    ast.Not: operator.not_,
}

_CMP_OPS: dict[type[ast.cmpop], Any] = {
    ast.Eq: operator.eq,
    ast.NotEq: operator.ne,
    ast.Lt: operator.lt,
    ast.LtE: operator.le,
    ast.Gt: operator.gt,
    ast.GtE: operator.ge,
    ast.In: lambda a, b: a in b,
    ast.NotIn: lambda a, b: a not in b,
}


@dataclass(slots=True)
class _MacroDef:
    name: str
    params: list[tuple[str, str | None, bool]]  # (param_name, default_expr, is_block)
    body: list[etree._Element]
    source_path: Path
    line: int | None


_MAX_XACRO_DEPTH = 64


@dataclass
class _XacroContext:
    args: dict[str, Any] = field(default_factory=dict)
    properties: dict[str, Any] = field(default_factory=dict)
    macros: dict[str, _MacroDef] = field(default_factory=dict)
    blocks: dict[str, list[etree._Element]] = field(default_factory=dict)
    include_stack: list[Path] = field(default_factory=list)
    global_properties: dict[str, Any] | None = None
    parent: _XacroContext | None = None
    macro_depth: int = 0
    expanded_count: list[int] = field(default_factory=lambda: [0])
    block_depth: int = 0

    def __post_init__(self) -> None:
        if self.global_properties is None:
            self.global_properties = self.properties

    def child_scope(self, *, increment_macro_depth: bool = False) -> _XacroContext:
        return _XacroContext(
            args=dict(self.args),
            properties=dict(self.properties),
            macros=dict(self.macros),
            blocks=dict(self.blocks),
            include_stack=list(self.include_stack),
            global_properties=self.global_properties,
            parent=self,
            macro_depth=self.macro_depth + (1 if increment_macro_depth else 0),
            expanded_count=self.expanded_count,
            block_depth=self.block_depth,
        )


def parse_xacro(
    path: str | Path,
    *,
    use_cli: bool = True,
    xacro_args: Mapping[str, str] | None = None,
) -> RobotModel:
    """Parse a Xacro file into a RobotModel.

    Uses the `xacro` CLI when installed (`use_cli=True`), falling back to a built-in
    pure-Python macro/property expander if the CLI is absent or fails on non-ROS packages.
    """
    file_path = Path(path)
    args = {str(k): str(v) for k, v in (xacro_args or {}).items()}
    if any(not name or any(ch.isspace() for ch in name) for name in args):
        raise XacroExpansionError("Xacro argument names must be non-empty and contain no spaces")
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)

    cli_error: str | None = None
    xacro_bin = shutil.which("xacro") if use_cli else None
    if xacro_bin is not None:
        try:
            proc = subprocess.run(
                [xacro_bin, str(file_path), *(f"{name}:={value}" for name, value in args.items())],
                capture_output=True,
                text=True,
                check=False,
                timeout=30,
            )
            if proc.returncode == 0 and proc.stdout.strip():
                return parse_urdf_string(
                    proc.stdout,
                    source_path=file_path,
                    source_format=SourceFormat.XACRO,
                )
            cli_error = (proc.stderr or proc.stdout).strip() or f"exit code {proc.returncode}"
        except (OSError, subprocess.SubprocessError) as exc:
            cli_error = str(exc)

    expanded_root = _expand_xacro_file(file_path, xacro_args=args)
    model = parse_urdf_element(
        expanded_root,
        source_path=file_path,
        source_format=SourceFormat.XACRO,
    )
    if cli_error is not None:
        first_line = cli_error.splitlines()[-1] if cli_error else "unknown error"
        msg = (
            f"xacro CLI failed ({first_line}); expanded using built-in fallback expander"
        )
    else:
        msg = "xacro CLI not found; expanded using built-in fallback expander"
    model.warnings.insert(0, ParseWarning(message=msg, code="xacro_fallback"))
    return model


def _is_xacro_elem(elem: etree._Element, ctx: _XacroContext) -> bool:
    tag = elem.tag
    if not isinstance(tag, str):
        return False
    if tag.startswith("{"):
        ns, _ = tag[1:].split("}", 1)
        if ns == _XACRO_NS or "xacro" in ns.lower():
            return True
    if elem.prefix == "xacro":
        return True
    ltag = local_tag(elem)
    if ltag in _XACRO_DIRECTIVES:
        return True
    return ltag not in _URDF_RESERVED_TAGS and ltag in ctx.macros


def _expand_xacro_file(
    file_path: Path, *, xacro_args: Mapping[str, str] | None = None
) -> etree._Element:
    resolved = file_path.resolve()
    root = parse_xml_file(resolved)
    ctx = _XacroContext(args=dict(xacro_args or {}), include_stack=[resolved])
    expanded = _expand_root(root, ctx=ctx, file_path=resolved)
    return _strip_xacro_namespaces(expanded)


def _expand_root(
    root: etree._Element,
    *,
    ctx: _XacroContext,
    file_path: Path,
) -> etree._Element:
    if local_tag(root) != "robot":
        raise XacroExpansionError(
            f"Expected <robot> root element in xacro file, found <{local_tag(root)}>",
            file_path=file_path,
            line=root.sourceline,
        )

    new_root = etree.Element("robot")
    children = _expand_children(list(root), ctx=ctx, file_path=file_path)
    for attr_name, attr_val in root.attrib.items():
        if not attr_name.startswith("{"):
            new_root.set(attr_name, _eval_string(attr_val, ctx, file_path, root.sourceline))
    for child in children:
        new_root.append(child)
    return new_root


def _expand_children(
    elements: list[etree._Element],
    *,
    ctx: _XacroContext,
    file_path: Path,
) -> list[etree._Element]:
    out: list[etree._Element] = []
    for elem in elements:
        if not isinstance(elem.tag, str):
            continue
        ctx.expanded_count[0] += 1
        if ctx.expanded_count[0] > _MAX_EXPANDED_ELEMENTS:
            raise XacroExpansionError(
                f"Xacro expansion exceeds element limit ({_MAX_EXPANDED_ELEMENTS})",
                file_path=file_path,
                line=elem.sourceline,
            )
        if _is_xacro_elem(elem, ctx):
            out.extend(_handle_xacro_directive(elem, ctx=ctx, file_path=file_path))
        else:
            clone = etree.Element(local_tag(elem))
            if elem.text and elem.text.strip():
                clone.text = _eval_string(elem.text, ctx, file_path, elem.sourceline)
            for k, v in elem.attrib.items():
                if not k.startswith("{"):
                    clone.set(k, _eval_string(v, ctx, file_path, elem.sourceline))
            for child in _expand_children(list(elem), ctx=ctx, file_path=file_path):
                clone.append(child)
            out.append(clone)
    return out


def _handle_xacro_directive(
    elem: etree._Element,
    *,
    ctx: _XacroContext,
    file_path: Path,
) -> list[etree._Element]:
    tag = local_tag(elem)

    if tag == "arg":
        name = elem.get("name")
        if not name:
            raise XacroExpansionError(
                "<xacro:arg> missing 'name' attribute",
                file_path=file_path,
                line=elem.sourceline,
            )
        default_val = elem.get("default", "")
        if name not in ctx.args:
            ctx.args[name] = _eval_string(default_val, ctx, file_path, elem.sourceline)
        return []

    if tag == "property":
        name = elem.get("name")
        if not name:
            raise XacroExpansionError(
                "<xacro:property> missing 'name' attribute",
                file_path=file_path,
                line=elem.sourceline,
            )
        raw_val = elem.get("value")
        if raw_val is None:
            raw_val = elem.get("default")
        elem_children = [copy.deepcopy(c) for c in elem if isinstance(c.tag, str)]
        if raw_val is None and not elem_children and elem.text and elem.text.strip():
            raw_val = elem.text.strip()
        if raw_val is not None:
            val = _eval_typed_value(raw_val, ctx, file_path, elem.sourceline)
            ctx.properties[name] = val
            if (elem.get("scope") or "").strip().lower() == "parent" and ctx.parent is not None:
                ctx.parent.properties[name] = val
            if (elem.get("scope") or "").strip().lower() == "global" and (
                ctx.global_properties is not None
            ):
                ctx.global_properties[name] = val
        else:
            # Block property
            ctx.blocks[name] = elem_children
        return []

    if tag in ("if", "unless"):
        raw_cond = elem.get("value")
        if raw_cond is None:
            raise XacroExpansionError(
                f"<xacro:{tag}> missing 'value' attribute",
                file_path=file_path,
                line=elem.sourceline,
            )
        cond_val = _to_bool(_eval_typed_value(raw_cond, ctx, file_path, elem.sourceline))
        should_expand = cond_val if tag == "if" else not cond_val
        if should_expand:
            return _expand_children(list(elem), ctx=ctx, file_path=file_path)
        return []

    if tag == "include":
        filename = elem.get("filename")
        if not filename:
            raise XacroExpansionError(
                "<xacro:include> missing 'filename' attribute",
                file_path=file_path,
                line=elem.sourceline,
            )
        resolved_str = _eval_string(filename, ctx, file_path, elem.sourceline)
        inc_path = _resolve_include_path(
            resolved_str,
            current_file=file_path,
            line=elem.sourceline,
        )
        if inc_path in ctx.include_stack:
            raise XacroExpansionError(
                f"Circular <xacro:include> detected for '{inc_path}'",
                file_path=file_path,
                line=elem.sourceline,
            )
        if len(ctx.include_stack) >= _MAX_INCLUDE_DEPTH:
            raise XacroExpansionError(
                f"Maximum <xacro:include> nesting depth ({_MAX_INCLUDE_DEPTH}) exceeded",
                file_path=file_path,
                line=elem.sourceline,
            )
        inc_root = parse_xml_file(inc_path)
        ns_raw = elem.get("ns")
        if ns_raw is not None:
            ns_name = _eval_string(ns_raw, ctx, file_path, elem.sourceline).strip()
            if not ns_name or any(ch.isspace() or ch == "." for ch in ns_name):
                raise XacroExpansionError(
                    f"Invalid <xacro:include> namespace '{ns_name}'",
                    file_path=file_path,
                    line=elem.sourceline,
                )
            inc_ctx = _XacroContext(
                args=dict(ctx.args),
                properties=dict(ctx.properties),
                macros=dict(ctx.macros),
                blocks=dict(ctx.blocks),
                include_stack=[*ctx.include_stack, inc_path],
                global_properties=ctx.global_properties,
            )
            expanded = _expand_children(list(inc_root), ctx=inc_ctx, file_path=inc_path)
            ctx.args.update(inc_ctx.args)
            for mname, macro_def in inc_ctx.macros.items():
                if mname not in ctx.macros or macro_def is not ctx.macros[mname]:
                    ctx.macros[f"{ns_name}.{mname}"] = macro_def
            ns_props = dict(ctx.properties.get(ns_name, {})) if isinstance(
                ctx.properties.get(ns_name), Mapping
            ) else {}
            for pname, pval in inc_ctx.properties.items():
                if pname not in ctx.properties or ctx.properties[pname] != pval:
                    ns_props[pname] = pval
            ctx.properties[ns_name] = ns_props
            return expanded

        ctx.include_stack.append(inc_path)
        try:
            return _expand_children(list(inc_root), ctx=ctx, file_path=inc_path)
        finally:
            ctx.include_stack.pop()

    if tag == "macro":
        name = elem.get("name")
        if not name:
            raise XacroExpansionError(
                "<xacro:macro> missing 'name' attribute",
                file_path=file_path,
                line=elem.sourceline,
            )
        if name.startswith("xacro:"):
            name = name.split(":", 1)[1]
        params_str = elem.get("params", "")
        params = _parse_macro_params(params_str)
        ctx.macros[name] = _MacroDef(
            name=name,
            params=params,
            body=[copy.deepcopy(c) for c in elem if isinstance(c.tag, str)],
            source_path=file_path,
            line=elem.sourceline,
        )
        return []

    if tag == "insert_block":
        block_name = elem.get("name")
        if not block_name:
            raise XacroExpansionError(
                "<xacro:insert_block> missing 'name' attribute",
                file_path=file_path,
                line=elem.sourceline,
            )
        if block_name not in ctx.blocks:
            raise XacroExpansionError(
                f"Unknown block '{block_name}' in <xacro:insert_block>",
                file_path=file_path,
                line=elem.sourceline,
            )
        if ctx.block_depth >= _MAX_XACRO_DEPTH:
            raise XacroExpansionError(
                f"Maximum Xacro block insertion depth ({_MAX_XACRO_DEPTH}) exceeded",
                file_path=file_path,
                line=elem.sourceline,
            )
        ctx.block_depth += 1
        try:
            return _expand_children(
                [copy.deepcopy(c) for c in ctx.blocks[block_name]],
                ctx=ctx,
                file_path=file_path,
            )
        finally:
            ctx.block_depth -= 1

    if tag in ctx.macros:
        return _invoke_macro(ctx.macros[tag], call_elem=elem, ctx=ctx, file_path=file_path)

    raise XacroExpansionError(
        f"Unsupported or unknown xacro directive/macro '<xacro:{tag}>'",
        file_path=file_path,
        line=elem.sourceline,
    )


def _resolve_block_arg_inserts(
    elem: etree._Element,
    *,
    ctx: _XacroContext,
    file_path: Path,
    depth: int = 0,
) -> list[etree._Element]:
    """Expand nested <xacro:insert_block> in a macro's block argument using caller scope."""
    if depth >= _MAX_XACRO_DEPTH:
        raise XacroExpansionError(
            f"Maximum Xacro block insertion depth ({_MAX_XACRO_DEPTH}) exceeded",
            file_path=file_path,
            line=elem.sourceline,
        )
    if (
        isinstance(elem.tag, str)
        and _is_xacro_elem(elem, ctx)
        and local_tag(elem) == "insert_block"
    ):
        bname = elem.get("name")
        if bname and bname in ctx.blocks:
            resolved: list[etree._Element] = []
            for item in ctx.blocks[bname]:
                resolved.extend(
                    _resolve_block_arg_inserts(
                        copy.deepcopy(item), ctx=ctx, file_path=file_path, depth=depth + 1
                    )
                )
            return resolved
    clone = copy.deepcopy(elem)
    new_children: list[etree._Element] = []
    changed = False
    for child in list(clone):
        if not isinstance(child.tag, str):
            continue
        expanded = _resolve_block_arg_inserts(child, ctx=ctx, file_path=file_path, depth=depth + 1)
        if len(expanded) != 1 or expanded[0] is not child:
            changed = True
        new_children.extend(expanded)
    if changed:
        for old_c in list(clone):
            clone.remove(old_c)
        for new_c in new_children:
            clone.append(new_c)
    return [clone]


def _parse_macro_params(params_str: str) -> list[tuple[str, str | None, bool]]:
    params: list[tuple[str, str | None, bool]] = []
    tokens: list[str] = []
    current: list[str] = []
    depth = 0
    quote: str | None = None
    for char in params_str:
        if char in ("'", '"'):
            quote = None if quote == char else char if quote is None else quote
        elif quote is None:
            if char in "({":
                depth += 1
            elif char in ")}":
                depth = max(0, depth - 1)
            elif depth == 0 and (char.isspace() or char == ","):
                if current:
                    tokens.append("".join(current))
                    current = []
                continue
        current.append(char)
    if current:
        tokens.append("".join(current))
    for tok in tokens:
        if tok.startswith("**"):
            params.append((tok[2:], None, True))
        elif tok.startswith("*"):
            params.append((tok[1:], None, True))
        elif ":=" in tok:
            pname, default_val = tok.split(":=", 1)
            if (
                len(default_val) >= 2
                and default_val[0] == default_val[-1]
                and default_val[0] in "\"'"
            ):
                default_val = default_val[1:-1]
            params.append((pname, default_val, False))
        elif "=" in tok:
            pname, default_val = tok.split("=", 1)
            params.append((pname, default_val, False))
        else:
            params.append((tok, None, False))
    return params


def _invoke_macro(
    macro: _MacroDef,
    *,
    call_elem: etree._Element,
    ctx: _XacroContext,
    file_path: Path,
) -> list[etree._Element]:
    if ctx.macro_depth >= _MAX_MACRO_DEPTH:
        raise XacroExpansionError(
            f"Maximum Xacro macro recursion depth ({_MAX_MACRO_DEPTH}) exceeded",
            file_path=file_path,
            line=call_elem.sourceline,
        )
    local_ctx = ctx.child_scope(increment_macro_depth=True)
    call_children = [copy.deepcopy(c) for c in call_elem if isinstance(c.tag, str)]
    child_idx = 0

    for pname, default_expr, is_block in macro.params:
        if is_block:
            if child_idx < len(call_children):
                local_ctx.blocks[pname] = _resolve_block_arg_inserts(
                    call_children[child_idx], ctx=ctx, file_path=file_path
                )
                child_idx += 1
            else:
                raise XacroExpansionError(
                    f"Macro '<xacro:{macro.name}>' missing block parameter '*{pname}'",
                    file_path=file_path,
                    line=call_elem.sourceline,
                )
        else:
            raw = call_elem.get(pname)
            if raw is not None:
                local_ctx.properties[pname] = _eval_typed_value(
                    raw, ctx, file_path, call_elem.sourceline
                )
            elif default_expr is not None:
                if default_expr == "^":
                    if pname not in ctx.properties:
                        raise XacroExpansionError(
                            f"Macro '<xacro:{macro.name}>' missing outer property "
                            f"'{pname}' for '^'",
                            file_path=file_path,
                            line=call_elem.sourceline,
                        )
                    local_ctx.properties[pname] = ctx.properties[pname]
                elif default_expr.startswith("^|"):
                    local_ctx.properties[pname] = (
                        ctx.properties[pname]
                        if pname in ctx.properties
                        else _eval_typed_value(
                            default_expr[2:], local_ctx, macro.source_path, macro.line
                        )
                    )
                else:
                    local_ctx.properties[pname] = _eval_typed_value(
                        default_expr, local_ctx, macro.source_path, macro.line
                    )
            else:
                raise XacroExpansionError(
                    f"Macro '<xacro:{macro.name}>' missing required parameter '{pname}'",
                    file_path=file_path,
                    line=call_elem.sourceline,
                )

    return _expand_children(
        [copy.deepcopy(c) for c in macro.body],
        ctx=local_ctx,
        file_path=macro.source_path,
    )


def _resolve_include_path(
    raw_path: str,
    *,
    current_file: Path,
    line: int | None,
) -> Path:
    low = raw_path.strip().lower()
    if low.startswith(("http://", "https://", "ftp://", "data:", "//", "\\\\")):
        raise XacroExpansionError(
            f"Unsupported remote Xacro include URI '{raw_path}'",
            file_path=current_file,
            line=line,
        )
    candidate = Path(raw_path)
    if not candidate.is_absolute():
        candidate = (current_file.parent / candidate).resolve()
    else:
        candidate = candidate.resolve()
    if not is_path_within_allowed_roots(candidate, base_dir=current_file.parent):
        raise XacroExpansionError(
            f"Included xacro path escapes workspace or package root: '{raw_path}'",
            file_path=current_file,
            line=line,
        )
    if not candidate.is_file():
        raise XacroExpansionError(
            f"Included xacro file not found: '{raw_path}'",
            file_path=current_file,
            line=line,
        )
    return candidate


def _substitute_dollars(
    text: str,
    ctx: _XacroContext,
    file_path: Path,
    line: int | None,
) -> str:
    def _replace_arg(match: re.Match[str]) -> str:
        arg_name = match.group(1)
        if arg_name not in ctx.args:
            raise XacroExpansionError(
                f"Undefined xacro arg '{arg_name}'",
                file_path=file_path,
                line=line,
            )
        return str(ctx.args[arg_name])

    def _replace_find(match: re.Match[str]) -> str:
        directive = match.group(1)
        pkg_name = match.group(2)
        pkg_dir = resolve_package_dir(pkg_name, base_dir=file_path.resolve().parent)
        if pkg_dir is not None:
            if directive == "find-pkg-prefix" and pkg_dir.parent.name == "share":
                return pkg_dir.parent.parent.as_posix()
            return pkg_dir.as_posix()
        raise XacroExpansionError(
            f"Could not resolve '$({directive} {pkg_name})' without ROS installed",
            file_path=file_path,
            line=line,
        )

    out = _ARG_PATTERN.sub(_replace_arg, text)
    out = _FIND_PATTERN.sub(_replace_find, out)
    return out


def _eval_typed_value(
    raw: str,
    ctx: _XacroContext,
    file_path: Path,
    line: int | None,
) -> Any:
    prepared = _substitute_dollars(raw, ctx, file_path, line).strip()
    full_match = _EXPR_PATTERN.fullmatch(prepared)
    if full_match is not None:
        return _safe_eval_expr(full_match.group(1), ctx, file_path, line)
    if _EXPR_PATTERN.search(prepared):
        return _eval_string(prepared, ctx, file_path, line)
    if prepared in ("true", "True"):
        return True
    if prepared in ("false", "False"):
        return False
    # Try numeric literal if clean float/int
    try:
        return float(prepared) if "." in prepared or "e" in prepared.lower() else int(prepared)
    except ValueError:
        return prepared


def _eval_string(
    raw: str,
    ctx: _XacroContext,
    file_path: Path,
    line: int | None,
) -> str:
    def _repl(match: re.Match[str]) -> str:
        val = _safe_eval_expr(match.group(1), ctx, file_path, line)
        if isinstance(val, bool):
            return "true" if val else "false"
        return str(val)

    # Alternate $(arg)/$(find) and ${...} until fixed point so $(find ${pkg}) works cleanly.
    prev = None
    curr = raw
    for _ in range(10):
        if curr == prev:
            break
        prev = curr
        curr = _substitute_dollars(curr, ctx, file_path, line)
        if "${" in curr:
            curr = _EXPR_PATTERN.sub(_repl, curr)
    return curr


def _bounded_pow(
    base: Any, exp: Any, *, expr: str, file_path: Path, line: int | None
) -> Any:
    if (
        isinstance(base, (int, float))
        and isinstance(exp, (int, float))
        and (
            abs(exp) > _MAX_POW_EXPONENT
            or (isinstance(base, int) and abs(base) > 10 and exp > 64)
        )
    ):
        raise XacroExpansionError(
            f"Exponent exceeds safe Xacro bounds in '${{{expr}}}'",
            file_path=file_path,
            line=line,
        )
    try:
        return pow(base, exp)
    except (OverflowError, ValueError, TypeError) as exc:
        raise XacroExpansionError(
            f"Invalid power operation in xacro expression '${{{expr}}}': {exc}",
            file_path=file_path,
            line=line,
        ) from exc


def _safe_eval_expr(
    expr: str,
    ctx: _XacroContext,
    file_path: Path,
    line: int | None,
) -> Any:
    if len(expr) > _MAX_EXPR_LENGTH:
        raise XacroExpansionError(
            f"Xacro expression exceeds maximum length ({_MAX_EXPR_LENGTH} chars)",
            file_path=file_path,
            line=line,
        )
    env: dict[str, Any] = dict(_SAFE_MATH_FUNCS)
    env["pow"] = lambda a, b: _bounded_pow(a, b, expr=expr, file_path=file_path, line=line)
    if ctx.global_properties is not None:
        env.update(ctx.global_properties)
    env.update(ctx.properties)

    def _load_yaml(raw_path: str) -> Any:
        low = raw_path.strip().lower()
        if low.startswith(("http://", "https://", "ftp://", "data:", "//", "\\\\")):
            raise XacroExpansionError(
                f"Unsupported remote URI in xacro.load_yaml: '{raw_path}'",
                file_path=file_path,
                line=line,
            )
        source = Path(raw_path)
        if not source.is_absolute():
            source = (file_path.parent / source).resolve()
        else:
            source = source.resolve()
        if not is_path_within_allowed_roots(source, base_dir=file_path.parent):
            raise XacroExpansionError(
                f"xacro.load_yaml path escapes workspace or package root: '{raw_path}'",
                file_path=file_path,
                line=line,
            )
        if not source.is_file():
            raise XacroExpansionError(
                f"xacro.load_yaml file not found: '{source}'", file_path=file_path, line=line
            )
        if source.stat().st_size > 4 * 1024 * 1024:
            raise XacroExpansionError(
                f"xacro.load_yaml file exceeds 4 MiB: '{source}'", file_path=file_path, line=line
            )
        try:
            return yaml.load(source.read_text(encoding="utf-8"), Loader=_XacroYamlLoader)
        except (yaml.YAMLError, ValueError) as exc:
            raise XacroExpansionError(
                f"Invalid xacro YAML file '{source}': {exc}", file_path=file_path, line=line
            ) from exc

    env["xacro.load_yaml"] = _load_yaml
    env["load_yaml"] = _load_yaml
    env["math"] = dict(_SAFE_MATH_FUNCS)

    try:
        node = ast.parse(expr.strip(), mode="eval")
    except SyntaxError as exc:
        raise XacroExpansionError(
            f"Invalid xacro expression '${{{expr}}}': {exc.msg}",
            file_path=file_path,
            line=line,
        ) from exc

    return _eval_ast_node(node.body, env, expr, file_path, line, depth=0)


def _eval_ast_node(
    node: ast.AST,
    env: dict[str, Any],
    expr: str,
    file_path: Path,
    line: int | None,
    *,
    depth: int = 0,
) -> Any:
    if depth > _MAX_AST_DEPTH:
        raise XacroExpansionError(
            f"Xacro expression AST depth exceeds {_MAX_AST_DEPTH}",
            file_path=file_path,
            line=line,
        )
    nxt = depth + 1
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.Name):
        if node.id not in env:
            raise XacroExpansionError(
                f"Undefined property or symbol '{node.id}' in xacro expression '${{{expr}}}'",
                file_path=file_path,
                line=line,
            )
        return env[node.id]
    if isinstance(node, ast.BinOp):
        op_fn = _BIN_OPS.get(type(node.op))
        if op_fn is None:
            raise XacroExpansionError(
                f"Unsupported operator in xacro expression '${{{expr}}}'",
                file_path=file_path,
                line=line,
            )
        left = _eval_ast_node(node.left, env, expr, file_path, line, depth=nxt)
        right = _eval_ast_node(node.right, env, expr, file_path, line, depth=nxt)
        if isinstance(node.op, ast.Pow):
            return _bounded_pow(left, right, expr=expr, file_path=file_path, line=line)
        if isinstance(node.op, ast.Mult):
            seq_too_large = (
                isinstance(left, (str, bytes, list, tuple))
                and isinstance(right, int)
                and len(left) * max(right, 0) > _MAX_SEQ_REPEAT
            ) or (
                isinstance(right, (str, bytes, list, tuple))
                and isinstance(left, int)
                and len(right) * max(left, 0) > _MAX_SEQ_REPEAT
            )
            if seq_too_large:
                raise XacroExpansionError(
                    f"Sequence repetition exceeds safe Xacro bounds in '${{{expr}}}'",
                    file_path=file_path,
                    line=line,
                )
        try:
            return op_fn(left, right)
        except (OverflowError, ZeroDivisionError, TypeError, ValueError) as exc:
            raise XacroExpansionError(
                f"Invalid arithmetic in xacro expression '${{{expr}}}': {exc}",
                file_path=file_path,
                line=line,
            ) from exc
    if isinstance(node, ast.UnaryOp):
        op_fn = _UNARY_OPS.get(type(node.op))
        if op_fn is None:
            raise XacroExpansionError(
                f"Unsupported unary operator in xacro expression '${{{expr}}}'",
                file_path=file_path,
                line=line,
            )
        operand = _eval_ast_node(node.operand, env, expr, file_path, line, depth=nxt)
        return op_fn(operand)
    if isinstance(node, ast.BoolOp):
        if isinstance(node.op, ast.And):
            result: Any = True
            for v in node.values:
                result = _eval_ast_node(v, env, expr, file_path, line, depth=nxt)
                if not result:
                    return result
            return result
        if isinstance(node.op, ast.Or):
            result = False
            for v in node.values:
                result = _eval_ast_node(v, env, expr, file_path, line, depth=nxt)
                if result:
                    return result
            return result
    if isinstance(node, ast.Compare):
        left = _eval_ast_node(node.left, env, expr, file_path, line, depth=nxt)
        for op, comp in zip(node.ops, node.comparators, strict=True):
            op_fn = _CMP_OPS.get(type(op))
            if op_fn is None:
                raise XacroExpansionError(
                    f"Unsupported comparison in xacro expression '${{{expr}}}'",
                    file_path=file_path,
                    line=line,
                )
            right = _eval_ast_node(comp, env, expr, file_path, line, depth=nxt)
            if not op_fn(left, right):
                return False
            left = right
        return True
    if isinstance(node, ast.IfExp):
        cond = _eval_ast_node(node.test, env, expr, file_path, line, depth=nxt)
        branch = node.body if cond else node.orelse
        return _eval_ast_node(branch, env, expr, file_path, line, depth=nxt)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
        fn = env.get(node.func.id)
        if not callable(fn) or node.keywords:
            raise XacroExpansionError(
                f"Unsupported function call '{node.func.id}' in xacro expression '${{{expr}}}'",
                file_path=file_path,
                line=line,
            )
        args = [_eval_ast_node(arg, env, expr, file_path, line, depth=nxt) for arg in node.args]
        try:
            return fn(*args)
        except (OverflowError, ValueError, TypeError, ZeroDivisionError) as exc:
            raise XacroExpansionError(
                f"Error calling '{node.func.id}' in xacro expression '${{{expr}}}': {exc}",
                file_path=file_path,
                line=line,
            ) from exc
    if (
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and not node.keywords
    ):
        attr_name = node.func.attr
        args = [_eval_ast_node(arg, env, expr, file_path, line, depth=nxt) for arg in node.args]
        if (
            isinstance(node.func.value, ast.Name)
            and node.func.value.id == "xacro"
            and attr_name == "load_yaml"
        ):
            if len(args) != 1 or not isinstance(args[0], str):
                raise XacroExpansionError(
                    "xacro.load_yaml expects one file path", file_path=file_path, line=line
                )
            return env["xacro.load_yaml"](args[0])
        target = _eval_ast_node(node.func.value, env, expr, file_path, line, depth=nxt)
        if isinstance(target, Mapping) and attr_name in target and callable(target[attr_name]):
            return target[attr_name](*args)
        if isinstance(target, str) and attr_name in _SAFE_STR_METHODS:
            return getattr(target, attr_name)(*args)
        raise XacroExpansionError(
            f"Unsupported method call '{attr_name}' in xacro expression '${{{expr}}}'",
            file_path=file_path,
            line=line,
        )
    if isinstance(node, ast.Subscript):
        obj = _eval_ast_node(node.value, env, expr, file_path, line, depth=nxt)
        if isinstance(node.slice, ast.Slice):
            if not isinstance(obj, (list, tuple, str)):
                raise XacroExpansionError(
                    f"Invalid slice target in xacro expression '${{{expr}}}'",
                    file_path=file_path,
                    line=line,
                )
            lower = (
                _eval_ast_node(node.slice.lower, env, expr, file_path, line, depth=nxt)
                if node.slice.lower is not None
                else None
            )
            upper = (
                _eval_ast_node(node.slice.upper, env, expr, file_path, line, depth=nxt)
                if node.slice.upper is not None
                else None
            )
            step = (
                _eval_ast_node(node.slice.step, env, expr, file_path, line, depth=nxt)
                if node.slice.step is not None
                else None
            )
            try:
                return obj[slice(lower, upper, step)]
            except (TypeError, ValueError) as exc:
                raise XacroExpansionError(
                    f"Invalid slice in xacro expression '${{{expr}}}': {exc}",
                    file_path=file_path,
                    line=line,
                ) from exc
        key = _eval_ast_node(node.slice, env, expr, file_path, line, depth=nxt)
        if isinstance(obj, Mapping) and isinstance(key, (str, int)) and key in obj:
            return obj[key]
        if (
            isinstance(obj, (list, tuple, str))
            and isinstance(key, int)
            and -len(obj) <= key < len(obj)
        ):
            return obj[key]
        raise XacroExpansionError(
            f"Invalid lookup in xacro expression '${{{expr}}}'", file_path=file_path, line=line
        )
    if isinstance(node, ast.Attribute):
        if node.attr.startswith("_"):
            raise XacroExpansionError(
                f"Forbidden attribute '{node.attr}' in xacro expression '${{{expr}}}'",
                file_path=file_path,
                line=line,
            )
        obj = _eval_ast_node(node.value, env, expr, file_path, line, depth=nxt)
        if isinstance(obj, Mapping) and node.attr in obj:
            return obj[node.attr]
        raise XacroExpansionError(
            f"Invalid attribute lookup '{node.attr}' in xacro expression '${{{expr}}}'",
            file_path=file_path,
            line=line,
        )
    if isinstance(node, (ast.Tuple, ast.List)):
        return [_eval_ast_node(elt, env, expr, file_path, line, depth=nxt) for elt in node.elts]

    raise XacroExpansionError(
        f"Unsupported syntax in xacro expression '${{{expr}}}'",
        file_path=file_path,
        line=line,
    )


def _to_bool(val: Any) -> bool:
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        return val != 0
    if isinstance(val, str):
        norm = val.strip().lower()
        if norm in ("true", "1", "yes"):
            return True
        if norm in ("false", "0", "no", ""):
            return False
    return bool(val)


def _strip_xacro_namespaces(root: etree._Element) -> etree._Element:
    xml_bytes = etree.tostring(root, encoding="utf-8")
    clean_root = etree.fromstring(xml_bytes)
    etree.cleanup_namespaces(clean_root)
    return clean_root
