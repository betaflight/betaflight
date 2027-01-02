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

"""Generate src/main/cli/settings_absent.inc from valueTable in settings.c.

Every setting name that is inside a preprocessor conditional in valueTable
gets one entry: its name hash, wrapped in the negation of the conditions
that compile the setting in. settings.c includes the output after
valueTable, so a build keeps only the hashes of the settings that it
leaves out. The CLI uses them to tell "not in this build" apart from an
unknown name.

Usage:
    gen-settings-absent.py            write the output file
    gen-settings-absent.py --check    exit 1 if the output file is not current
"""

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SETTINGS_C = ROOT / "src/main/cli/settings.c"
PARAMETER_NAMES_H = ROOT / "src/main/fc/parameter_names.h"
OUTPUT = ROOT / "src/main/cli/settings_absent.inc"
LICENSE = ROOT / "DEFAULT_LICENSE.md"

TABLE_START = "const clivalue_t valueTable[] = {"
TABLE_END = "};"


def setting_name_hash(name):
    """Must give the same result as settingNameHash() in settings_value.c."""
    h = 0x811C9DC5  # FNV-1a, 32 bit
    for ch in name.lower().encode("ascii"):
        h ^= ch
        h = (h * 0x01000193) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFF
    return h if h != 0 else 1  # 0 marks the end of the table


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", " ", text)
    return re.sub(r"//.*", "", text)


def read_parameter_names():
    names = {}
    for match in re.finditer(r'^#define\s+(PARAM_NAME_\w+)\s+"([^"]+)"', PARAMETER_NAMES_H.read_text(), re.M):
        names[match.group(1)] = match.group(2)
    return names


def read_table_lines():
    lines = SETTINGS_C.read_text().splitlines()
    try:
        start = lines.index(TABLE_START)
        end = lines.index(TABLE_END, start)
    except ValueError:
        sys.exit(f"{SETTINGS_C}: valueTable start or end not found")

    # join continuation lines, so that a #define is one line
    joined = []
    pending = ""
    pending_line = 0
    for number, line in enumerate(lines[start + 1:end], start + 2):
        if not pending:
            pending_line = number
        if line.endswith("\\"):
            pending += line[:-1] + " "
            continue
        joined.append((pending_line, pending + line))
        pending = ""
    return joined


class Condition:
    """One #if/#elif/#else chain."""

    def __init__(self, expression):
        self.previous = []
        self.current = expression

    def terms(self):
        terms = [negate(expression) for expression in self.previous]
        if self.current is not None:
            terms.append(group(self.current))
        return terms


def wrapped(expression):
    """True if the outer parentheses enclose all of expression."""
    if not (expression.startswith("(") and expression.endswith(")")):
        return False
    depth = 0
    for position, ch in enumerate(expression):
        depth += {"(": 1, ")": -1}.get(ch, 0)
        if depth == 0 and position < len(expression) - 1:
            return False
    return True


def group(expression):
    simple = re.fullmatch(r"!?\s*(defined\s*\(\s*\w+\s*\)|\w+)", expression)
    return expression if simple or wrapped(expression) else f"({expression})"


def negate(expression):
    if expression.startswith("!") and group(expression[1:]) == expression[1:]:
        return expression[1:]
    return "!" + group(expression)


def parse_name(expression, parameter_names, line):
    """Evaluate the name part of an entry: string literals, PARAM_NAME_ macros and STR(x)."""
    name = ""
    position = 0
    token = re.compile(r'\s*(?:"([^"]*)"|(PARAM_NAME_\w+)|STR\((\w+)\))')
    while position < len(expression.rstrip()):
        match = token.match(expression, position)
        if not match:
            sys.exit(f"{SETTINGS_C}:{line}: cannot read the setting name '{expression.strip()}'")
        literal, parameter, stringified = match.groups()
        if literal is not None:
            name += literal
        elif parameter is not None:
            if parameter not in parameter_names:
                sys.exit(f"{SETTINGS_C}:{line}: {parameter} is not in {PARAMETER_NAMES_H.name}")
            name += parameter_names[parameter]
        else:
            name += stringified
        position = match.end()
    return name


def entry_names(text, parameter_names, line):
    """Names of the entries in text, which holds zero or more '{ name, ... }' entries."""
    names = []
    depth = 0
    start = None
    for position, ch in enumerate(text):
        if ch == "{":
            depth += 1
            if depth == 1:
                start = position + 1
        elif ch == "}":
            depth -= 1
        elif ch == "," and depth == 1 and start is not None:
            names.append(parse_name(text[start:position], parameter_names, line))
            start = None
    return names


def collect(parameter_names):
    """Return {name: [conditions]} in table order. A condition is a list of C terms."""
    stack = []
    macros = {}
    found = {}

    for line, raw in read_table_lines():
        text = strip_comments(raw).strip()
        if not text:
            continue

        directive = re.match(r"#\s*(\w+)\s*(.*)", text)
        if directive:
            keyword, argument = directive.group(1), directive.group(2).strip()
            if keyword == "if":
                stack.append(Condition(argument))
            elif keyword == "ifdef":
                stack.append(Condition(f"defined({argument})"))
            elif keyword == "ifndef":
                stack.append(Condition(f"!defined({argument})"))
            elif keyword in ("elif", "else"):
                if not stack:
                    sys.exit(f"{SETTINGS_C}:{line}: #{keyword} without #if")
                stack[-1].previous.append(stack[-1].current)
                stack[-1].current = argument if keyword == "elif" else None
            elif keyword == "endif":
                if not stack:
                    sys.exit(f"{SETTINGS_C}:{line}: #endif without #if")
                stack.pop()
            elif keyword == "define":
                macro = re.match(r"(\w+)\(([^)]*)\)\s*(.*)", argument)
                if not macro:
                    sys.exit(f"{SETTINGS_C}:{line}: only function-like #define is supported in valueTable")
                parameters = [p.strip() for p in macro.group(2).split(",")]
                macros[macro.group(1)] = (parameters, macro.group(3))
            elif keyword == "undef":
                macros.pop(argument, None)
            else:
                sys.exit(f"{SETTINGS_C}:{line}: #{keyword} is not supported in valueTable")
            continue

        if text.startswith("{"):
            names = entry_names(text, parameter_names, line)
        else:
            invocation = re.match(r"(\w+)\(([^)]*)\)\s*,?$", text)
            if not invocation or invocation.group(1) not in macros:
                sys.exit(f"{SETTINGS_C}:{line}: cannot read '{text}'")
            parameters, body = macros[invocation.group(1)]
            arguments = [a.strip() for a in invocation.group(2).split(",")]
            if len(arguments) != len(parameters):
                sys.exit(f"{SETTINGS_C}:{line}: wrong argument count for {invocation.group(1)}")
            for parameter, argument in zip(parameters, arguments):
                body = re.sub(rf"\b{parameter}\b", argument, body)
            names = entry_names(body, parameter_names, line)

        if not names:
            sys.exit(f"{SETTINGS_C}:{line}: no setting found in '{text}'")
        terms = [term for condition in stack for term in condition.terms()]
        for name in names:
            found.setdefault(name, []).append(terms)

    if stack:
        sys.exit(f"{SETTINGS_C}: #if without #endif in valueTable")
    return found


def generate():
    found = collect(read_parameter_names())

    out = [
        LICENSE.read_text().rstrip(),
        "",
        "// Generated by src/utils/gen-settings-absent.py from valueTable in settings.c. Do not edit.",
        "// Run 'make settings-absent' after a change to valueTable.",
        "//",
        "// Each entry is the hash of a setting name that valueTable compiles in only under",
        "// some condition. The entry is compiled in when the setting is not.",
        "",
    ]
    for name, conditions in found.items():
        if any(not terms for terms in conditions):
            continue  # the name is always in valueTable
        compiled_in = " || ".join(group(" && ".join(terms)) if len(conditions) > 1 else " && ".join(terms)
                                  for terms in conditions)
        out.append(f"#if {negate(compiled_in)}")
        out.append(f"    0x{setting_name_hash(name):04x}, // {name}")
        out.append("#endif")
    return "\n".join(out) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="exit 1 if the output file is not current")
    args = parser.parse_args()

    text = generate()
    if args.check:
        if not OUTPUT.exists() or OUTPUT.read_text() != text:
            print(f"{OUTPUT.relative_to(ROOT)} is not current, run 'make settings-absent'")
            return 1
        return 0
    OUTPUT.write_text(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
