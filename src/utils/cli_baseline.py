#!/usr/bin/env python3
#
# This file is part of Betaflight.
#
# Betaflight is free software. You can redistribute this software
# and/or modify this software under the terms of the GNU General
# Public License as published by the Free Software Foundation,
# either version 3 of the License, or (at your option) any later
# version.
#
# Betaflight is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
#
# See the GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public
# License along with this software.
#
# If not, see <http://www.gnu.org/licenses/>.
#

"""CLI baselines and version migrations, read from the firmware source.

A *baseline* records what one firmware version's CLI accepts, read from the
source at a git ref: every `set` setting from valueTable[] in
src/main/cli/settings.c (scope, type, range or allowed values, and the
#if condition it is built under), the feature names and the CLI commands from
src/main/cli/cli.c. Nothing is built or run, so every feature is covered and
any release tag can be read.

A *migration* says how CLI text written for one version maps onto another. Its
mechanical part comes from diffing two baselines. Renames, value transforms and
changes of meaning cannot be seen in a diff; they come from hand-written rule
files, src/main/cli/migrations/<series>.json, added in the PR that makes the
change. Consumers (the Configurator, firmware-presets) apply migrations; this
script only produces and validates them.

Usage:
    cli_baseline.py capture [--ref 2026.12.1] -o baseline.json
    cli_baseline.py migrate 2026.12.1 HEAD -o migration.json
    cli_baseline.py check   2026.12.1 HEAD
    cli_baseline.py check   2026.12.1 "#16100"      (a firmware pull request)

OLD and NEW are baseline files, git refs, or pull requests ("#N" or URL). `migrate` and `check` read every
rule file whose series is newer than OLD and not newer than NEW from
--rules-dir, and fail when the diff contains a change that no rule covers.

Standard library only.
"""

import argparse
import ast
import difflib
import json
import operator
import re
import subprocess
import sys
from pathlib import Path

SCHEMA = 1

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RULES_DIR = REPO_ROOT / "src" / "main" / "cli" / "migrations"

SETTINGS_C = "src/main/cli/settings.c"
SETTINGS_H = "src/main/cli/settings.h"
CLI_C = "src/main/cli/cli.c"
VERSION_H = "src/main/build/version.h"
DEFINE_PATHS = ("src/main",)

SCOPES = {
    "MASTER_VALUE": "master",
    "HARDWARE_VALUE": "hardware",
    "PROFILE_VALUE": "profile",
    "PROFILE_RATE_VALUE": "rateprofile",
    "PROFILE_BATTERY_VALUE": "battery_profile",
}

STDINT_LIMITS = {
    "INT8_MAX": 127, "INT8_MIN": -128, "UINT8_MAX": 255,
    "INT16_MAX": 32767, "INT16_MIN": -32768, "UINT16_MAX": 65535,
    "INT32_MAX": 2147483647, "INT32_MIN": -2147483648, "UINT32_MAX": 4294967295,
}

RULE_TYPES = {
    # type: (fields naming settings in the OLD baseline, fields naming settings in the NEW baseline)
    "rename": (("from",), ("to",)),
    "remove": (("name",), ()),
    "reset": (("name",), ("name",)),
    "reinterpret": (("name",), ("name",)),
    "value_map": (("name",), ("name",)),
    "transform": (("name",), ("name",)),
    "merge": (("from",), ("to",)),
    "split": (("from",), ("to",)),
    "command": ((), ()),
    "feature": ((), ()),
}

# Fields every rule of a type must carry, besides "type" and "note".
RULE_REQUIRED = {
    "rename": ("from", "to"),
    "remove": ("name",),
    "reset": ("name",),
    "reinterpret": ("name",),
    "value_map": ("name", "map"),
    "transform": ("name",),
    "merge": ("from", "to"),
    "split": ("from", "to"),
    "command": ("name",),
    "feature": ("name",),
}


# --------------------------------------------------------------------------
# Reading the source at a git ref


class Source:
    """Files of the firmware tree at a git ref, or the working tree when ref is None."""

    def __init__(self, repo, ref=None):
        self.repo = Path(repo)
        self.ref = ref
        self._defines = None

    def _git(self, *args):
        return subprocess.run(
            ["git", "-C", str(self.repo), *args], capture_output=True, text=True, check=True
        ).stdout

    def read(self, path):
        if self.ref is None:
            return (self.repo / path).read_text(encoding="utf-8", errors="replace")
        return self._git("show", f"{self.ref}:{path}")

    def grep_files(self, pattern, paths=DEFINE_PATHS):
        args = ["grep", "-l", "-E", pattern]
        if self.ref is not None:
            args.append(self.ref)
        try:
            out = self._git(*args, "--", *paths)
        except subprocess.CalledProcessError:
            return []
        # With a ref, git grep prints "<ref>:<path>".
        return [line.split(":", 1)[1] if self.ref is not None else line for line in out.splitlines()]

    def _grep_lines(self, pattern):
        args = ["grep", "-h", "-E", pattern]
        if self.ref is not None:
            args.append(self.ref)
        return self._git(*args, "--", *DEFINE_PATHS).splitlines()

    def defines(self):
        """{name: set of values} for every single-line object-like #define and every enum
        constant with an explicit integer value under DEFINE_PATHS, plus <stdint.h> limits.
        A name with more than one value (defined per build) is left unresolved."""
        if self._defines is None:
            defines = {name: {str(value)} for name, value in STDINT_LIMITS.items()}
            for line in self._grep_lines(r"^\s*#\s*define\s+[A-Za-z_]\w*[ \t]"):
                m = re.match(r"\s*#\s*define\s+([A-Za-z_]\w*)[ \t]+(.*)$", line)
                if m and not m[2].rstrip().endswith("\\"):
                    body = strip_comments(m[2]).strip()
                    if body:
                        defines.setdefault(m[1], set()).add(body)
            for line in self._grep_lines(r"^\s*[A-Z_][A-Z0-9_]*\s*=\s*-?(0[xX][0-9a-fA-F]+|[0-9]+)\s*,?\s*(//.*|/\*.*)?$"):
                m = re.match(r"\s*([A-Z_][A-Z0-9_]*)\s*=\s*(-?(?:0[xX][0-9a-fA-F]+|\d+))", line)
                if m:
                    defines.setdefault(m[1], set()).add(m[2])
            self._defines = defines
        return self._defines

    def describe(self):
        """(short commit, exact tag or None)."""
        ref = self.ref or "HEAD"
        commit = self._git("rev-parse", "--short=9", ref).strip()
        try:
            tag = self._git("describe", "--tags", "--exact-match", ref).strip()
        except subprocess.CalledProcessError:
            tag = None
        return commit, tag


# --------------------------------------------------------------------------
# C text helpers


def strip_comments(text):
    """Remove // and /* */ comments, leaving string and character literals intact."""
    out = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c in "\"'":
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == "\\" else 1
            out.append(text[i:j + 1])
            i = j + 1
        elif text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            out.append(" " if j < 0 else " " + "\n" * text.count("\n", i, j))
            i = n if j < 0 else j + 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


def string_literals(text):
    """Every C string literal in text, unescaped, adjacent literals not joined."""
    return [bytes(m[1], "utf-8").decode("unicode_escape") for m in re.finditer(r'"((?:[^"\\]|\\.)*)"', text)]


def joined_literal(text):
    """Adjacent string literals joined ("a" "b" -> "ab"), or None when text has none."""
    parts = string_literals(text)
    return "".join(parts) if parts else None


def split_top_level(text, sep=","):
    """Split on sep outside strings, parentheses and braces."""
    parts, depth, start, i = [], 0, 0, 0
    while i < len(text):
        c = text[i]
        if c == '"':
            i += 1
            while i < len(text) and text[i] != '"':
                i += 2 if text[i] == "\\" else 1
        elif c in "({[":
            depth += 1
        elif c in ")}]":
            depth -= 1
        elif c == sep and depth == 0:
            parts.append(text[start:i])
            start = i + 1
        i += 1
    parts.append(text[start:])
    return [p.strip() for p in parts]


def normalise_condition(expr):
    expr = re.sub(r"\bdefined\s*\(\s*(\w+)\s*\)", r"\1", expr)
    expr = re.sub(r"\bdefined\s+(\w+)", r"\1", expr)
    return " ".join(expr.split())


def _wrap(cond):
    return f"({cond})" if ("&&" in cond or "||" in cond or " " in cond) else cond


def _negate(cond):
    if re.fullmatch(r"!\w+", cond):
        return cond[1:]
    return f"!{_wrap(cond)}"


def lines_with_conditions(text):
    """Yield (line, condition) for every non-directive line; condition is None or a C expression.

    Conditions are recorded, not evaluated: a baseline covers every build.
    """
    text = strip_comments(text).replace("\\\n", " ")
    stack = []  # per #if level: list of branch conditions seen so far, plus "else" flag

    def current():
        parts = []
        for branches, is_else in stack:
            negated = [_negate(c) for c in (branches if is_else else branches[:-1])]
            parts.extend(negated + ([] if is_else else [branches[-1]]))
        if not parts:
            return None
        if len(parts) == 1:
            return parts[0]
        return " && ".join(p if p.startswith("!") else _wrap(p) for p in parts)

    for line in text.split("\n"):
        stripped = line.strip()
        m = re.match(r"#\s*(ifdef|ifndef|if|elif|else|endif)\b\s*(.*)$", stripped)
        if not m:
            if stripped.startswith("#"):
                continue
            yield line, current()
            continue
        kind, arg = m[1], normalise_condition(m[2])
        if kind == "ifdef":
            stack.append(([arg], False))
        elif kind == "ifndef":
            stack.append(([f"!{arg}"], False))
        elif kind == "if":
            stack.append(([arg], False))
        elif kind == "elif" and stack:
            stack[-1][0].append(arg)
        elif kind == "else" and stack:
            stack[-1] = (stack[-1][0], True)
        elif kind == "endif" and stack:
            stack.pop()


def braced_body(text, start_pattern):
    """The text between the '{' after start_pattern and its matching '}', comments removed.

    Braces inside comments and string literals are not counted.
    """
    text = strip_comments(text)
    m = re.search(start_pattern, text)
    if not m:
        return None
    i = text.index("{", m.end() - 1)
    depth, j = 0, i
    while j < len(text):
        c = text[j]
        if c == '"':
            j += 1
            while j < len(text) and text[j] != '"':
                j += 2 if text[j] == "\\" else 1
        elif c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return text[i + 1:j]
        j += 1
    return None


def braced_items_with_conditions(body):
    """Split body into top-level { ... } items, each with the condition at its opening brace.

    Scans characters, not lines: a macro expansion puts several items on one line.
    """
    items, buf, cond, depth = [], None, None, 0
    for line, line_cond in lines_with_conditions(body):
        i = 0
        while i < len(line):
            c = line[i]
            if c == '"':
                j = i + 1
                while j < len(line) and line[j] != '"':
                    j += 2 if line[j] == "\\" else 1
                if buf is not None:
                    buf += line[i:j + 1]
                i = j + 1
                continue
            if c == "{":
                if depth == 0:
                    buf, cond = "", line_cond
                depth += 1
            if buf is not None:
                buf += c
            if c == "}":
                depth -= 1
                if depth == 0 and buf is not None:
                    items.append((buf, cond))
                    buf = None
            i += 1
        if buf is not None:
            buf += " "
    return items


def function_macros(text):
    """{name: (params, body)} for function-like #defines in text (continuation lines joined)."""
    macros = {}
    joined = strip_comments(text).replace("\\\n", " ")
    for m in re.finditer(r"^\s*#\s*define\s+(\w+)\(([^)]*)\)[ \t]*(.*)$", joined, re.M):
        macros[m[1]] = ([p.strip() for p in m[2].split(",") if p.strip()], m[3].strip())
    return macros


def expand_macros(text, macros):
    """Expand invocations of the given function-like macros; STR(x) becomes "x"."""
    for name, (params, body) in macros.items():
        def expand(m, params=params, body=body):
            args = split_top_level(m[1])
            out = body
            for param, arg in zip(params, args):
                out = re.sub(rf"\bSTR\(\s*{param}\s*\)", f'"{arg}"', out)
                out = re.sub(rf"\b{param}\b", arg, out)
            return out
        text = re.sub(rf"\b{name}\(([^()]*)\)", expand, text)
    return text


def items_with_conditions(body, start_re, open_char="(", close_char=")"):
    """Split body into items starting at start_re, each spanning balanced brackets, with its condition."""
    items, buf, cond, depth = [], None, None, 0
    for line, line_cond in lines_with_conditions(body):
        if buf is None:
            m = re.search(start_re, line)
            if not m:
                continue
            buf, cond, depth = "", line_cond, 0
            line = line[m.start():]
        buf += line + "\n"
        depth += line.count(open_char) - line.count(close_char)
        if depth <= 0:
            items.append((buf.strip(), cond))
            buf = None
    return items


# --------------------------------------------------------------------------
# Macro values


_BINOPS = {
    ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.FloorDiv: operator.floordiv,
    ast.Div: operator.floordiv, ast.Mod: operator.mod, ast.LShift: operator.lshift, ast.RShift: operator.rshift,
    ast.BitOr: operator.or_, ast.BitAnd: operator.and_, ast.BitXor: operator.xor,
}


def _eval_int(node):
    if isinstance(node, ast.Expression):
        return _eval_int(node.body)
    if isinstance(node, ast.Constant) and isinstance(node.value, int):
        return node.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd, ast.Invert)):
        v = _eval_int(node.operand)
        return -v if isinstance(node.op, ast.USub) else (~v if isinstance(node.op, ast.Invert) else v)
    if isinstance(node, ast.BinOp) and type(node.op) in _BINOPS:
        return _BINOPS[type(node.op)](_eval_int(node.left), _eval_int(node.right))
    raise ValueError("not an integer expression")


def resolve_value(expr, defines, depth=0):
    """Resolve a C constant expression to an int using single-valued #defines; else return it as text."""
    expr = " ".join(expr.split())
    if depth > 20:
        return expr
    text = re.sub(r"\(\s*(?:u?int(?:8|16|32|64)_t|unsigned|int|long|float)\s*\)", "", expr)
    text = re.sub(r"\b(0[xX][0-9a-fA-F]+|\d+)[uUlL]+\b", r"\1", text)

    def substitute(m):
        name = m[1]
        bodies = defines.get(name)
        if bodies and len(bodies) == 1:
            value = resolve_value(next(iter(bodies)), defines, depth + 1)
            if isinstance(value, int):
                return str(value)
        return name

    text = re.sub(r"\b([A-Za-z_]\w*)\b", substitute, text)
    try:
        return _eval_int(ast.parse(text, mode="eval"))
    except (SyntaxError, ValueError, ZeroDivisionError, TypeError):
        return expr


# --------------------------------------------------------------------------
# Parsing the firmware tables


def parse_version(source):
    text = source.read(VERSION_H)

    def define(name):
        m = re.search(rf"#define\s+{name}\s+(\d+)", text)
        return int(m[1]) if m else None

    year, month = define("FC_VERSION_YEAR"), define("FC_VERSION_MONTH")
    if year is not None:
        series = f"{year}.{month}"
    else:
        series = f"{define('FC_VERSION_MAJOR')}.{define('FC_VERSION_MINOR')}"
    commit, tag = source.describe()
    if tag and re.fullmatch(r"v?\d+\.\d+\.\d+", tag) and series_of(tag.lstrip("v")) == series:
        version, dev = tag.lstrip("v"), False
    else:
        version, dev = f"{series}.0-dev", True
    return {"version": version, "series": series, "git": commit, "dev": dev}


def parse_table_index(settings_h):
    body = braced_body(settings_h, r"typedef\s+enum\s*\{(?=[^}]*\bTABLE_OFF_ON\b)")
    if body is None:
        raise ValueError("lookupTableIndex_e not found in settings.h")
    names = []
    for line, _cond in lines_with_conditions(body):
        for m in re.finditer(r"\b(TABLE_\w+)\b", line):
            names.append(m[1])
    return names


def parse_lookup_entries(settings_c):
    body = braced_body(settings_c, r"lookupTableEntry_t\s+lookupTables\s*\[\s*\]\s*=\s*\{")
    if body is None:
        raise ValueError("lookupTables[] not found in settings.c")
    # Entries are LOOKUP_TABLE_ENTRY(array) or, for tables sized by an enum count, { array, COUNT }.
    entries = []
    for line, _cond in lines_with_conditions(body):
        for m in re.finditer(r"LOOKUP_TABLE_ENTRY\(\s*(\w+)\s*\)|\{\s*(\w+)\s*,[^}]*\}", line):
            entries.append(m[1] or m[2])
    return entries


def find_string_array(source, name, settings_c):
    pattern = rf"\b{name}\s*\[[^\]]*\]\s*=\s*\{{"
    text = settings_c if re.search(pattern, settings_c) else None
    if text is None:
        for path in source.grep_files(rf"\b{name}\s*\[[^]]*\]\s*="):
            candidate = source.read(path)
            if re.search(pattern, candidate):
                text = candidate
                break
    if text is None:
        raise ValueError(f"lookup table {name} not found")
    body = braced_body(text, pattern)
    values, conditions = [], {}
    for line, cond in lines_with_conditions(body):
        for literal in string_literals(line):
            if literal not in values:
                values.append(literal)
                if cond:
                    conditions[literal] = cond
    return values, conditions


def parse_lookup_tables(source, settings_c, settings_h):
    index = parse_table_index(settings_h)
    entries = parse_lookup_entries(settings_c)
    if len(index) != len(entries):
        raise ValueError(f"{len(index)} TABLE_* names but {len(entries)} lookupTables[] entries")
    tables = {}
    for table, array in zip(index, entries):
        values, conditions = find_string_array(source, array, settings_c)
        tables[table] = {"values": values}
        if conditions:
            tables[table]["value_conditions"] = conditions
    return tables


def parse_setting(entry, defines, tables):
    inner = entry.strip().rstrip(",").strip()
    if inner.startswith("{"):
        inner = inner[1:]
    if inner.endswith("}"):
        inner = inner[:-1]
    fields = split_top_level(inner)
    name_field = fields[0]
    name = joined_literal(name_field)
    if name is None:
        bodies = defines.get(name_field, set())
        name = joined_literal(next(iter(bodies))) if len(bodies) == 1 else None
    if name is None:
        raise ValueError(f"cannot resolve setting name {name_field!r}")

    flags = {f.strip() for f in fields[1].split("|")}
    setting = {"scope": next((SCOPES[f] for f in flags if f in SCOPES), "master")}
    var = next((f for f in flags if f.startswith("VAR_")), None)
    mode = next((f for f in flags if f.startswith("MODE_")), "MODE_DIRECT")
    setting["var"] = var.replace("VAR_", "").lower() if var else None

    config = " ".join(fields[2:3])
    m = re.match(r"\.config\.(\w+)(?:\.(\w+))?\s*=\s*(.*)$", config, re.S)
    key, subkey, value = (m[1], m[2], m[3].strip()) if m else (None, None, "")
    inside = value.strip("{} ")

    if mode == "MODE_LOOKUP":
        table = inside.split(",")[0].strip()
        setting["type"] = "lookup"
        setting["table"] = table
        setting["values"] = list(tables.get(table, {}).get("values", []))
        # Values that only some builds accept (e.g. DRONECAN under ENABLE_DRONECAN).
        if tables.get(table, {}).get("value_conditions"):
            setting["value_conditions"] = dict(tables[table]["value_conditions"])
    elif mode == "MODE_BITSET":
        setting["type"] = "bitset"
        setting["bit"] = resolve_value(inside, defines)
        setting["values"] = ["OFF", "ON"]
    elif mode == "MODE_ARRAY":
        setting["type"] = "array"
        setting["length"] = resolve_value(value, defines)
    elif mode == "MODE_STRING":
        parts = split_top_level(inside)
        setting["type"] = "string"
        setting["min"] = resolve_value(parts[0], defines)
        setting["max"] = resolve_value(parts[1], defines)
    elif mode == "MODE_LOOKUP_IDENTIFIER":
        setting["type"] = "identifier"
        setting["identifier"] = inside.split(",")[0].strip()
    elif key == "u32Max":
        setting["type"] = "range"
        setting["min"], setting["max"] = 0, resolve_value(value, defines)
    elif key == "d32Max":
        setting["type"] = "range"
        limit = resolve_value(value, defines)
        setting["min"] = -limit if isinstance(limit, int) else f"-{limit}"
        setting["max"] = limit
    elif key in ("minmax", "minmaxUnsigned"):
        lo, hi = split_top_level(inside)[:2]
        setting["type"] = "range"
        setting["min"], setting["max"] = resolve_value(lo, defines), resolve_value(hi, defines)
    else:
        setting["type"] = "other"
        setting["mode"] = mode
    return name, setting


def parse_settings(source, settings_c, defines, tables):
    body = braced_body(settings_c, r"const\s+clivalue_t\s+valueTable\s*\[\s*\]\s*=\s*\{")
    if body is None:
        raise ValueError("valueTable[] not found in settings.c")
    # Some entries are generated by macros defined in settings.c (e.g. GYRO_DEVICE_RECORDS).
    macros = {name: m for name, m in function_macros(settings_c).items() if "{" in m[1]}
    body = expand_macros(body, macros)
    settings = {}
    for entry, cond in braced_items_with_conditions(body):
        name, setting = parse_setting(entry, defines, tables)
        if cond:
            setting["when"] = cond
        settings.setdefault(name, []).append(setting)
    return {name: (v[0] if len(v) == 1 else {"variants": v}) for name, v in sorted(settings.items())}


def parse_commands(cli_c):
    body = braced_body(cli_c, r"const\s+clicmd_t\s+cmdTable\s*\[\s*\]\s*=\s*\{")
    if body is None:
        raise ValueError("cmdTable[] not found in cli.c")
    commands = {}
    for item, cond in items_with_conditions(body, r"CLI_COMMAND_DEF\s*\("):
        args = split_top_level(item[item.index("(") + 1:item.rindex(")")])
        name = joined_literal(args[0])
        if name is None:
            continue
        command = {"desc": joined_literal(args[1]) or "", "args": joined_literal(args[2]) if len(args) > 2 else None}
        if cond:
            command["when"] = cond
        commands.setdefault(name, []).append(command)
    return {name: (v[0] if len(v) == 1 else {"variants": v}) for name, v in sorted(commands.items())}


def parse_features(cli_c):
    body = braced_body(cli_c, r"featureNames\s*\[[^\]]*\]\s*=\s*\{")
    if body is None:
        raise ValueError("featureNames[] not found in cli.c")
    features = {}
    for line, cond in lines_with_conditions(body):
        for literal in string_literals(line):
            # Older firmware lists every feature bit, with "" for an unused one.
            if literal:
                features[literal] = cond
    return dict(sorted(features.items()))


def capture(repo, ref=None):
    source = Source(repo, ref)
    settings_c = source.read(SETTINGS_C)
    settings_h = source.read(SETTINGS_H)
    cli_c = source.read(CLI_C)
    defines = source.defines()
    tables = parse_lookup_tables(source, settings_c, settings_h)
    return {
        "schema": SCHEMA,
        "firmware": parse_version(source),
        "settings": parse_settings(source, settings_c, defines, tables),
        "features": parse_features(cli_c),
        "commands": parse_commands(cli_c),
    }


# --------------------------------------------------------------------------
# Versions


def series_of(version):
    """'2026.12.1' -> '2026.12', '4.5.5' -> '4.5'."""
    parts = version.split(".")
    if len(parts) < 2:
        raise ValueError(f"not a firmware version: {version!r}")
    return ".".join(parts[:2])


def series_key(series):
    return tuple(int(p) for p in series.split("."))


# --------------------------------------------------------------------------
# Diffing baselines


def variants(entry):
    return entry["variants"] if "variants" in entry else [entry]


def shape(entry):
    """What a setting accepts, without its build condition."""
    return [{k: v for k, v in variant.items() if k != "when"} for variant in variants(entry)]


def all_values(entry):
    values = []
    for variant in variants(entry):
        for value in variant.get("values", []):
            if value not in values:
                values.append(value)
    return values


def diff_baselines(old, new):
    """Mechanical differences between two baselines, as a list of change records."""
    changes = []
    old_s, new_s = old["settings"], new["settings"]

    for name in sorted(old_s.keys() - new_s.keys()):
        changes.append({"type": "setting_removed", "name": name})
    for name in sorted(new_s.keys() - old_s.keys()):
        changes.append({"type": "setting_added", "name": name})

    for name in sorted(old_s.keys() & new_s.keys()):
        a, b = old_s[name], new_s[name]
        if shape(a) == shape(b):
            continue
        va, vb = variants(a), variants(b)
        if len(va) == 1 and len(vb) == 1:
            a1, b1 = va[0], vb[0]
            if a1["scope"] != b1["scope"]:
                changes.append({"type": "scope_changed", "name": name, "from": a1["scope"], "to": b1["scope"]})
            if a1["type"] != b1["type"]:
                changes.append({"type": "type_changed", "name": name, "from": a1["type"], "to": b1["type"]})
                continue
            if a1["type"] in ("range", "string") and (a1["min"], a1["max"]) != (b1["min"], b1["max"]):
                changes.append(
                    {"type": "range_changed", "name": name, "from": [a1["min"], a1["max"]], "to": [b1["min"], b1["max"]]}
                )
            if a1["type"] == "array" and a1["length"] != b1["length"]:
                changes.append({"type": "length_changed", "name": name, "from": a1["length"], "to": b1["length"]})
        else:
            changes.append({"type": "variants_changed", "name": name, "from": shape(a), "to": shape(b)})
        removed = [v for v in all_values(a) if v not in all_values(b)]
        added = [v for v in all_values(b) if v not in all_values(a)]
        if removed:
            changes.append({"type": "values_removed", "name": name, "values": removed})
        if added:
            changes.append({"type": "values_added", "name": name, "values": added})

    for feature in sorted(old["features"].keys() - new["features"].keys()):
        changes.append({"type": "feature_removed", "name": feature})
    for feature in sorted(new["features"].keys() - old["features"].keys()):
        changes.append({"type": "feature_added", "name": feature})

    old_c, new_c = old["commands"], new["commands"]
    for name in sorted(old_c.keys() - new_c.keys()):
        changes.append({"type": "command_removed", "name": name})
    for name in sorted(new_c.keys() - old_c.keys()):
        changes.append({"type": "command_added", "name": name})
    for name in sorted(old_c.keys() & new_c.keys()):
        args_a = [v.get("args") for v in variants(old_c[name])]
        args_b = [v.get("args") for v in variants(new_c[name])]
        if args_a != args_b:
            changes.append({"type": "command_changed", "name": name, "from": args_a, "to": args_b})
    return changes


def rename_candidates(old, new, changes):
    """Removed/added setting pairs that look like a rename: same scope, type and range or values."""
    removed = [c["name"] for c in changes if c["type"] == "setting_removed"]
    added = [c["name"] for c in changes if c["type"] == "setting_added"]
    candidates = []
    for r in removed:
        shape_r = [{k: v for k, v in s.items() if k != "table"} for s in shape(old["settings"][r])]
        for n in added:
            shape_n = [{k: v for k, v in s.items() if k != "table"} for s in shape(new["settings"][n])]
            if shape_r == shape_n:
                score = difflib.SequenceMatcher(None, r, n).ratio()
                candidates.append({"from": r, "to": n, "score": round(score, 2)})
    candidates.sort(key=lambda c: (-c["score"], c["from"], c["to"]))
    return candidates


# --------------------------------------------------------------------------
# Rules


def _as_list(value):
    if value is None:
        return []
    return value if isinstance(value, list) else [value]


def load_rules(rules_dir, old_series, new_series):
    """Rules from every <series>.json with old_series < series <= new_series, oldest first."""
    rules_dir = Path(rules_dir)
    files = []
    if rules_dir.is_dir():
        for path in rules_dir.glob("*.json"):
            try:
                key = series_key(path.stem)
            except ValueError:
                continue
            if series_key(old_series) < key <= series_key(new_series):
                files.append((key, path))
    rules = []
    for _, path in sorted(files):
        doc = json.loads(path.read_text(encoding="utf-8"))
        for i, rule in enumerate(doc.get("rules", [])):
            # validate() reports a rule that is not an object.
            rules.append(dict(rule, _source=f"{path.name}#{i}") if isinstance(rule, dict) else rule)
    return rules


def _rule_names(rule, side):
    """Setting names a rule reads (side 0, OLD) or writes (side 1, NEW)."""
    fields = RULE_TYPES.get(rule.get("type"), ((), ()))[side]
    return {name for field in fields for name in _as_list(rule.get(field))}


def _is_value(value):
    """True for a value a CLI line can carry: a string or a number."""
    return isinstance(value, (str, int, float)) and not isinstance(value, bool)


def _rule_shape_problem(rule):
    """Why a rule cannot be applied, or None."""
    kind = rule["type"]
    missing = [field for field in RULE_REQUIRED[kind] if not rule.get(field)]
    if missing:
        return f"{kind} rule has no {', '.join(missing)}"
    if "name" in rule and not isinstance(rule["name"], str):
        return f"{kind} name is not a string"
    for field in ("from", "to"):
        if field in rule and not all(isinstance(n, str) for n in _as_list(rule[field])):
            return f"{kind} {field} is not a string or a list of strings"
    if kind == "value_map" and not isinstance(rule["map"], dict):
        return "value_map map is not an object"
    if kind == "value_map" and not all(_is_value(t) for t in rule["map"].values()):
        return "value_map target is not a string or a number"
    if kind == "transform" and not any(isinstance(rule.get(k), (int, float)) for k in ("scale", "offset")):
        return "transform rule has no numeric scale or offset"
    return None


def _rule_name_problems(rule, before, after, old, new):
    """Problems with the names and values a rule uses. `before` and `after` are the
    valid rules that apply before and after it."""
    where, kind = rule.get("_source", "?"), rule["type"]
    old_s, new_s = old["settings"], new["settings"]
    old_v, new_v = old["firmware"]["version"], new["firmware"]["version"]
    problems = []
    written_before = set().union(*(_rule_names(r, 1) for r in before))
    read_after = set().union(*(_rule_names(r, 0) for r in after))
    old_fields, new_fields = RULE_TYPES[kind]
    for field in old_fields:
        for name in _as_list(rule.get(field)):
            if name not in old_s and name not in written_before:
                problems.append(f"{where}: {kind} {field} {name!r} is not a setting in {old_v}")
    for field in new_fields:
        for name in _as_list(rule.get(field)):
            if name not in new_s and name not in read_after:
                problems.append(f"{where}: {kind} {field} {name!r} is not a setting in {new_v}")
    if kind == "value_map" and rule["name"] in new_s:
        allowed = all_values(new_s[rule["name"]])
        # A later value_map of the same setting may map the target again (A -> B, then B -> C).
        mapped_after = set()
        for later in after:
            if later["type"] == "value_map" and later["name"] == rule["name"]:
                mapped_after.update(later["map"].keys())
        for target in rule["map"].values():
            if allowed and target not in allowed and target not in mapped_after:
                problems.append(f"{where}: value_map target {target!r} is not allowed for {rule['name']!r}")
    if kind == "transform" and rule["name"] in new_s:
        if any(v["type"] != "range" for v in variants(new_s[rule["name"]])):
            problems.append(f"{where}: transform on non-numeric setting {rule['name']!r}")
    return problems


def validate(old, new, changes, rules):
    """Return a list of problems: invalid rules and changes that no rule covers.

    Rules from several series apply in order, so a name may exist only between
    them: a rule may read a name an earlier rule wrote, and write a name a later
    rule reads (A -> B in one series, B -> C in the next).

    An invalid rule covers nothing. A rule that depends only on an invalid rule
    is also invalid, so the check repeats until no more rules drop out."""
    problems = []
    found = {}
    valid = []
    for index, rule in enumerate(rules):
        if not isinstance(rule, dict):
            problems.append(f"rule {index}: {rule!r} is not an object")
            continue
        where = rule.get("_source", "?")
        kind = rule.get("type")
        if not isinstance(kind, str) or kind not in RULE_TYPES:
            problems.append(f"{where}: unknown rule type {kind!r}")
            continue
        if not rule.get("note"):
            problems.append(f"{where}: {kind} rule has no note")
        shape_problem = _rule_shape_problem(rule)
        if shape_problem:
            problems.append(f"{where}: {shape_problem}")
            continue
        valid.append(rule)
    while True:
        kept = []
        for index, rule in enumerate(valid):
            rule_problems = _rule_name_problems(rule, valid[:index], valid[index + 1:], old, new)
            if rule_problems:
                found[id(rule)] = rule_problems
            else:
                kept.append(rule)
        if len(kept) == len(valid):
            break
        valid = kept
    for rule in rules:
        problems.extend(found.get(id(rule), ()))
    rules = valid

    def covered(name, kinds, fields):
        return any(
            rule.get("type") in kinds and any(name in _as_list(rule.get(f)) for f in fields) for rule in rules
        )

    whole_setting = ("rename", "remove", "reset", "merge", "split")
    for change in changes:
        kind, name = change["type"], change.get("name")
        if kind == "setting_removed":
            if not covered(name, ("rename", "remove", "merge", "split"), ("from", "name")):
                problems.append(f"setting {name!r} was removed: add a rename, remove, merge or split rule")
        elif kind in ("type_changed", "scope_changed"):
            if not covered(name, whole_setting + ("reinterpret", "transform", "value_map"), ("from", "name")):
                problems.append(f"setting {name!r}: {kind.replace('_', ' ')} ({change['from']} -> {change['to']}) needs a rule")
        elif kind == "values_removed":
            mapped = set()
            for rule in rules:
                if rule.get("type") == "value_map" and rule.get("name") == name:
                    mapped.update((rule.get("map") or {}).keys())
            missing = [v for v in change["values"] if v not in mapped]
            if missing and not covered(name, whole_setting, ("from", "name")):
                problems.append(f"setting {name!r}: values {missing} were removed: add a value_map (or reset) rule")
        elif kind == "feature_removed":
            if not covered(name, ("feature",), ("name",)):
                problems.append(f"feature {name!r} was removed: add a feature rule")
        elif kind == "command_removed":
            if not covered(name, ("command",), ("name",)):
                problems.append(f"command {name!r} was removed: add a command rule")
    return problems


def build_migration(old, new, rules, problems=()):
    """The migration document. `problems` (from validate) is empty unless written with --allow-uncovered:
    consumers then know which changes have no rule and must not treat the migration as complete."""
    return {
        "schema": SCHEMA,
        "from": dict(old["firmware"]),
        "to": dict(new["firmware"]),
        "changes": diff_baselines(old, new),
        "rules": [{k: v for k, v in r.items() if not k.startswith("_")} for r in rules if isinstance(r, dict)],
        "problems": list(problems),
    }


# --------------------------------------------------------------------------
# Command line


def write_json(doc, path):
    text = json.dumps(doc, indent=1, ensure_ascii=False) + "\n"
    if path in (None, "-"):
        sys.stdout.write(text)
    else:
        Path(path).write_text(text, encoding="utf-8")


UPSTREAM_URL = "https://github.com/betaflight/betaflight.git"


def pr_number(arg):
    """15938, "#15938" or a pull request URL -> 15938; anything else -> None."""
    m = re.fullmatch(r"#?(\d+)|https?://github\.com/[^/]+/[^/]+/pull/(\d+)/?", arg.strip())
    return int(m[1] or m[2]) if m else None


def fetch_pr(repo, number):
    """Fetch a firmware pull request's head from upstream; return its commit."""
    subprocess.run(
        ["git", "-C", str(repo), "fetch", "--quiet", UPSTREAM_URL, f"refs/pull/{number}/head"],
        check=True,
    )
    return subprocess.run(
        ["git", "-C", str(repo), "rev-parse", "FETCH_HEAD"], capture_output=True, text=True, check=True
    ).stdout.strip()


def load_baseline(arg, repo):
    """A baseline file, a pull request (#N or URL), or a git ref to read one from."""
    path = Path(arg)
    if path.suffix == ".json" and path.is_file():
        return json.loads(path.read_text(encoding="utf-8"))
    # A bare number could be an abbreviated commit, so only "#N" and URLs name a pull request here.
    if arg.startswith(("#", "http")) and pr_number(arg):
        return capture(repo, fetch_pr(repo, pr_number(arg)))
    return capture(repo, arg)


def settings_history(repo, old_git, new_git):
    try:
        out = subprocess.run(
            ["git", "-C", str(repo), "log", "--format=%h %s", f"{old_git}..{new_git}", "--", SETTINGS_C],
            capture_output=True, text=True, check=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError):
        return []
    return [line for line in out.splitlines() if line.strip()]


def report(old, new, changes, rules, problems, repo, out):
    counts = {}
    for change in changes:
        counts[change["type"]] = counts.get(change["type"], 0) + 1
    print(f"{old['firmware']['version']} -> {new['firmware']['version']}: "
          f"{len(changes)} changes, {len(rules)} rules", file=out)
    for kind, n in sorted(counts.items()):
        print(f"  {kind}: {n}", file=out)
    if not problems:
        return
    print(f"\n{len(problems)} problem(s):", file=out)
    for p in problems:
        print(f"  - {p}", file=out)
    candidates = rename_candidates(old, new, changes)
    if candidates:
        print("\nrename candidates (same scope, type and range or values):", file=out)
        for c in candidates[:20]:
            print(f"  {c['from']} -> {c['to']}  ({c['score']})", file=out)
    history = settings_history(repo, old["firmware"]["git"], new["firmware"]["git"])
    if history:
        print(f"\ncommits touching {SETTINGS_C}:", file=out)
        for line in history:
            print(f"  {line}", file=out)


def cmd_capture(args):
    ref = args.ref
    if args.pr:
        number = pr_number(args.pr)
        if number is None:
            raise SystemExit(f"not a pull request: {args.pr!r} (use 15938, #15938 or the URL)")
        ref = fetch_pr(args.repo, number)
    baseline = capture(args.repo, ref)
    write_json(baseline, args.output)
    fw = baseline["firmware"]
    print(f"{fw['version']} ({fw['git']}): {len(baseline['settings'])} settings, "
          f"{len(baseline['features'])} features, {len(baseline['commands'])} commands", file=sys.stderr)
    return 0


def _diff_and_validate(args):
    old, new = load_baseline(args.old, args.repo), load_baseline(args.new, args.repo)
    rules = load_rules(args.rules_dir, old["firmware"]["series"], new["firmware"]["series"])
    changes = diff_baselines(old, new)
    problems = validate(old, new, changes, rules)
    report(old, new, changes, rules, problems, args.repo, sys.stderr)
    return old, new, rules, problems


def cmd_migrate(args):
    old, new, rules, problems = _diff_and_validate(args)
    if problems and not args.allow_uncovered:
        return 1
    write_json(build_migration(old, new, rules, problems), args.output)
    return 0


def cmd_check(args):
    return 1 if _diff_and_validate(args)[3] else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--repo", default=str(REPO_ROOT), help="firmware git checkout (default: this one)")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("capture", help="read a baseline from the source at a git ref")
    which = p.add_mutually_exclusive_group()
    which.add_argument("--ref", help="tag, branch or commit (default: the working tree)")
    which.add_argument("--pr", help="firmware pull request, fetched from upstream: 15938, #15938 or its URL")
    p.add_argument("-o", "--output", default="-")
    p.set_defaults(func=cmd_capture)

    for name, func, help_text in (
        ("migrate", cmd_migrate, "diff two baselines, apply rules, write the migration"),
        ("check", cmd_check, "fail when a change between two baselines has no rule"),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("old", help="baseline .json or git ref")
        p.add_argument("new", help="baseline .json or git ref")
        p.add_argument("--rules-dir", default=str(DEFAULT_RULES_DIR))
        if name == "migrate":
            p.add_argument("-o", "--output", default="-")
            p.add_argument("--allow-uncovered", action="store_true", help="write the migration even with problems")
        p.set_defaults(func=func)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
