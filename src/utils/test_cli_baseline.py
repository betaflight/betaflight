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

"""Unit tests for cli_baseline.py. Run: python3 -m unittest src/utils/test_cli_baseline.py"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cli_baseline as cb  # noqa: E402


class FakeSource:
    """Files and #defines in memory, in place of a git ref."""

    def __init__(self, files, defines=None):
        self.files = files
        self._defines = {k: {v} for k, v in (defines or {}).items()}
        for name, value in cb.STDINT_LIMITS.items():
            self._defines.setdefault(name, {str(value)})

    def read(self, path):
        return self.files[path]

    def grep_files(self, pattern, paths=None):
        import re
        return [p for p, text in self.files.items() if re.search(pattern, text)]

    def defines(self):
        return self._defines


SETTINGS_H = """
typedef enum {
    TABLE_OFF_ON = 0,
#ifdef USE_GPS
    TABLE_GPS_PROVIDER,
#endif
    TABLE_ACC_HARDWARE,
    LOOKUP_TABLE_COUNT
} lookupTableIndex_e;
"""

SETTINGS_C = """
static const char * const lookupTableOffOn[] = { "OFF", "ON" };
#ifdef USE_GPS
static const char * const lookupTableGpsProvider[] = {
    "NMEA", "UBLOX",
#ifdef USE_GPS_MSP
    "MSP",
#endif
};
#endif

#define LOOKUP_TABLE_ENTRY(name) { name, ARRAYLEN(name) }

const lookupTableEntry_t lookupTables[] = {
    LOOKUP_TABLE_ENTRY(lookupTableOffOn),
#ifdef USE_GPS
    LOOKUP_TABLE_ENTRY(lookupTableGpsProvider),
#endif
    { lookupTableAccHardware, ACC_HARDWARE_COUNT },
};

const clivalue_t valueTable[] = {
    { PARAM_NAME_GYRO_LPF1_STATIC_HZ, VAR_UINT16 | MASTER_VALUE, .config.minmaxUnsigned = { 0, LPF_MAX_HZ }, PG_GYRO_CONFIG, offsetof(gyroConfig_t, x) },
    { "acc_hardware", VAR_UINT8 | HARDWARE_VALUE | MODE_LOOKUP, .config.lookup = { TABLE_ACC_HARDWARE }, PG_ACC, 0 },
#ifdef USE_GPS
    { "gps_provider", VAR_UINT8 | MASTER_VALUE | MODE_LOOKUP, .config.lookup = { TABLE_GPS_PROVIDER }, PG_GPS, 0 },
#endif
#ifndef USE_WING
    { "tpa_rate", VAR_UINT8 | PROFILE_VALUE, .config.minmaxUnsigned = { 0, 100 }, PG_PID, 0 },
#else
    { "tpa_rate", VAR_UINT8 | PROFILE_VALUE, .config.minmaxUnsigned = { 0, 200 }, PG_PID, 0 },
#endif
    { "d_offset", VAR_INT16 | MASTER_VALUE, .config.minmax = { -OFFSET_MAX, OFFSET_MAX }, PG_X, 0 },
    { "big", VAR_UINT32 | MASTER_VALUE, .config.u32Max = UINT32_MAX, PG_X, 0 },
    { "signed32", VAR_INT32 | MASTER_VALUE, .config.d32Max = 1000, PG_X, 0 },
    { "osd_warn_bit", VAR_UINT16 | MASTER_VALUE | MODE_BITSET, .config.bitpos = 3, PG_OSD, 0 },
    { "craft_name", VAR_UINT8 | MASTER_VALUE | MODE_STRING, .config.string = { 1, MAX_NAME_LENGTH, STRING_FLAGS_NONE }, PG_X, 0 },
    { "acc_calibration", VAR_INT16 | MASTER_VALUE | MODE_ARRAY, .config.array.length = 4, PG_ACC, 0 },
    { "rx_uart", VAR_INT8 | MASTER_VALUE | MODE_LOOKUP_IDENTIFIER, .config.identifier = { IDENTIFIER_LOOKUP_SERIAL_PORT }, PG_RX, 0 },
    { "rate_limit", VAR_UINT16 | PROFILE_RATE_VALUE, .config.minmaxUnsigned = { 0, 1998 }, PG_RATES, 0 }, // a comment { with a brace
#define DEVICE_RECORDS(N, IDX) \\
    /* bus */ \\
    { "gyro_" STR(N) "_bustype", VAR_UINT8 | HARDWARE_VALUE | MODE_LOOKUP, .config.lookup = { TABLE_OFF_ON }, PG_GYRO, IDX },\\
    { "gyro_" STR(N) "_spibus", VAR_UINT8 | HARDWARE_VALUE, .config.minmaxUnsigned = { 0, SPIDEV_COUNT }, PG_GYRO, IDX }

    DEVICE_RECORDS(1, 0),
#if GYRO_COUNT > 1
    DEVICE_RECORDS(2, 1),
#endif
};
"""

ACC_C = """
const char * const lookupTableAccHardware[] = {
    "AUTO", "NONE",
#ifdef USE_ACC_MPU6050
    "MPU6050",
#endif
};
"""

CLI_C = """
static const char * const featureNames[] = {
    _R(FEATURE_RX_PPM, "RX_PPM"),
    _R(FEATURE_GPS, "GPS"),
};

const clicmd_t cmdTable[] = {
    CLI_COMMAND_DEF("aux", "configure modes", "<index> <mode>", cliAux),
#ifdef USE_DMA_SPEC
    CLI_COMMAND_DEF("dma", "show/set DMA assignments", "<> | list", cliDma),
#else
    CLI_COMMAND_DEF("dma", "show DMA assignments", "show", cliDma),
#endif
    CLI_COMMAND_DEF("dump", "dump configuration",
        "[master|profile] "
        "{defaults|bare}", cliDump),
    CLI_COMMAND_DEF("version", "show version", NULL, cliVersion),
};
"""

DEFINES = {
    "PARAM_NAME_GYRO_LPF1_STATIC_HZ": '"gyro_lpf1_static_hz"',
    "LPF_MAX_HZ": "1000",
    "OFFSET_MAX": "(LPF_MAX_HZ / 2)",
    "MAX_NAME_LENGTH": "16u",
}


def fake_source():
    return FakeSource(
        {cb.SETTINGS_C: SETTINGS_C, cb.SETTINGS_H: SETTINGS_H, cb.CLI_C: CLI_C, "src/main/sensors/acc.c": ACC_C},
        DEFINES,
    )


def parse_fake():
    source = fake_source()
    tables = cb.parse_lookup_tables(source, SETTINGS_C, SETTINGS_H)
    return tables, cb.parse_settings(source, SETTINGS_C, source.defines(), tables)


class ConditionTest(unittest.TestCase):
    def test_nested_else_and_elif(self):
        text = "\n".join([
            "a", "#ifdef X", "b", "#if defined(Y) && Z", "c", "#elif W", "d", "#else", "e", "#endif", "#endif",
            "#ifndef V", "f", "#else", "g", "#endif", "#if GYRO_COUNT > 1", "h", "#else", "i", "#endif",
        ])
        got = {line: cond for line, cond in cb.lines_with_conditions(text) if line}
        self.assertIsNone(got["a"])
        self.assertEqual(got["b"], "X")
        self.assertEqual(got["c"], "X && (Y && Z)")
        self.assertEqual(got["d"], "X && !(Y && Z) && W")
        self.assertEqual(got["e"], "X && !(Y && Z) && !W")
        self.assertEqual(got["f"], "!V")
        self.assertEqual(got["g"], "V")
        self.assertEqual(got["h"], "GYRO_COUNT > 1")
        self.assertEqual(got["i"], "!(GYRO_COUNT > 1)")

    def test_comments_are_ignored(self):
        lines = [line for line, _ in cb.lines_with_conditions('x /* #ifdef A */ "// kept"\n// y\n')]
        self.assertEqual(lines[0].strip(), 'x   "// kept"')


class ValueTest(unittest.TestCase):
    def test_resolves_macros_casts_and_suffixes(self):
        defines = {"A": {"(B * 2)"}, "B": {"0x10"}, "C": {"(uint8_t)7u"}, **{k: {str(v)} for k, v in cb.STDINT_LIMITS.items()}}
        self.assertEqual(cb.resolve_value("A + 1", defines), 33)
        self.assertEqual(cb.resolve_value("C", defines), 7)
        self.assertEqual(cb.resolve_value("-UINT8_MAX", defines), -255)
        self.assertEqual(cb.resolve_value("(1 << 3) - 1", defines), 7)

    def test_ambiguous_or_unknown_stays_symbolic(self):
        defines = {"PER_BUILD": {"30", "1000"}}
        self.assertEqual(cb.resolve_value("PER_BUILD", defines), "PER_BUILD")
        self.assertEqual(cb.resolve_value("TASK_COUNT", {}), "TASK_COUNT")


class TableTest(unittest.TestCase):
    def test_tables_pair_by_position_and_read_external_arrays(self):
        tables, _ = parse_fake()
        self.assertEqual(tables["TABLE_OFF_ON"]["values"], ["OFF", "ON"])
        self.assertEqual(tables["TABLE_GPS_PROVIDER"]["values"], ["NMEA", "UBLOX", "MSP"])
        self.assertEqual(tables["TABLE_GPS_PROVIDER"]["value_conditions"], {"MSP": "USE_GPS_MSP"})
        self.assertEqual(tables["TABLE_ACC_HARDWARE"]["values"], ["AUTO", "NONE", "MPU6050"])

    def test_count_mismatch_is_an_error(self):
        source = fake_source()
        with self.assertRaises(ValueError):
            cb.parse_lookup_tables(source, SETTINGS_C, SETTINGS_H.replace("    TABLE_ACC_HARDWARE,\n", ""))


class SettingsTest(unittest.TestCase):
    def setUp(self):
        _, self.settings = parse_fake()

    def test_range_from_param_name_and_macro(self):
        self.assertEqual(
            self.settings["gyro_lpf1_static_hz"],
            {"scope": "master", "var": "uint16", "type": "range", "min": 0, "max": 1000},
        )
        self.assertEqual((self.settings["d_offset"]["min"], self.settings["d_offset"]["max"]), (-500, 500))
        self.assertEqual(self.settings["big"]["max"], 4294967295)
        self.assertEqual((self.settings["signed32"]["min"], self.settings["signed32"]["max"]), (-1000, 1000))

    def test_lookup_scope_and_condition(self):
        gps = self.settings["gps_provider"]
        self.assertEqual(gps["values"], ["NMEA", "UBLOX", "MSP"])
        self.assertEqual(gps["when"], "USE_GPS")
        self.assertEqual(self.settings["acc_hardware"]["scope"], "hardware")
        self.assertEqual(self.settings["rate_limit"]["scope"], "rateprofile")

    def test_variants_per_condition(self):
        variants = self.settings["tpa_rate"]["variants"]
        self.assertEqual([(v["max"], v["when"]) for v in variants], [(100, "!USE_WING"), (200, "USE_WING")])

    def test_other_modes(self):
        self.assertEqual(self.settings["osd_warn_bit"]["type"], "bitset")
        self.assertEqual(self.settings["craft_name"], {"scope": "master", "var": "uint8", "type": "string", "min": 1, "max": 16})
        self.assertEqual(self.settings["acc_calibration"]["length"], 4)
        self.assertEqual(self.settings["rx_uart"]["type"], "identifier")

    def test_macro_generated_entries(self):
        self.assertEqual(self.settings["gyro_1_bustype"]["values"], ["OFF", "ON"])
        self.assertNotIn("when", self.settings["gyro_1_bustype"])
        self.assertEqual(self.settings["gyro_2_spibus"]["when"], "GYRO_COUNT > 1")
        self.assertEqual(self.settings["gyro_2_spibus"]["max"], "SPIDEV_COUNT")


class CliTest(unittest.TestCase):
    def test_commands(self):
        commands = cb.parse_commands(CLI_C)
        self.assertEqual(commands["aux"]["args"], "<index> <mode>")
        self.assertEqual(commands["dump"]["args"], "[master|profile] {defaults|bare}")
        self.assertIsNone(commands["version"]["args"])
        self.assertEqual([v["when"] for v in commands["dma"]["variants"]], ["USE_DMA_SPEC", "!USE_DMA_SPEC"])

    def test_features(self):
        self.assertEqual(cb.parse_features(CLI_C), {"GPS": None, "RX_PPM": None})

    def test_lookup_value_conditions_are_kept(self):
        tables = {"TABLE_X": {"values": ["A", "B"], "value_conditions": {"B": "USE_B"}}}
        entry = '{ "x", VAR_UINT8 | MASTER_VALUE | MODE_LOOKUP, .config.lookup = { TABLE_X }, PG_X, 0 }'
        _name, setting = cb.parse_setting(entry, {}, tables)
        self.assertEqual(setting["value_conditions"], {"B": "USE_B"})

    def test_unused_feature_bits_are_not_features(self):
        cli_c = 'static const char * const featureNames[] = {\n    "RX_PPM", "", "GPS", "", NULL\n};\n'
        self.assertEqual(cb.parse_features(cli_c), {"GPS": None, "RX_PPM": None})


def baseline(version, settings, features=None, commands=None):
    return {
        "schema": cb.SCHEMA,
        "firmware": {"version": version, "series": cb.series_of(version), "git": "", "dev": False},
        "settings": settings,
        "features": features or {},
        "commands": commands or {},
    }


RANGE = {"scope": "master", "var": "uint8", "type": "range", "min": 0, "max": 100}
LOOKUP = {"scope": "master", "var": "uint8", "type": "lookup", "table": "T", "values": ["A", "B", "C"]}


class DiffAndRulesTest(unittest.TestCase):
    def setUp(self):
        self.old = baseline("2026.6.2", {"old_name": RANGE, "kept": RANGE, "mode": LOOKUP, "gone": RANGE},
                            {"OLD_FEATURE": None}, {"serial": {"desc": "", "args": "x"}})
        self.new = baseline("2026.12.1", {"new_name": RANGE, "kept": dict(RANGE, max=200),
                                          "mode": dict(LOOKUP, values=["A", "C", "D"])})
        self.changes = cb.diff_baselines(self.old, self.new)

    def test_diff(self):
        kinds = {(c["type"], c["name"]) for c in self.changes}
        self.assertIn(("setting_removed", "old_name"), kinds)
        self.assertIn(("setting_added", "new_name"), kinds)
        self.assertIn(("range_changed", "kept"), kinds)
        self.assertIn(("values_removed", "mode"), kinds)
        self.assertIn(("values_added", "mode"), kinds)
        self.assertIn(("feature_removed", "OLD_FEATURE"), kinds)
        self.assertIn(("command_removed", "serial"), kinds)

    def test_uncovered_changes_are_problems(self):
        problems = cb.validate(self.old, self.new, self.changes, [])
        self.assertEqual(len(problems), 5)

    def test_rules_cover_changes(self):
        rules = [
            {"type": "rename", "from": "old_name", "to": "new_name", "note": "n"},
            {"type": "remove", "name": "gone", "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": "D"}, "note": "n"},
            {"type": "feature", "name": "OLD_FEATURE", "note": "n"},
            {"type": "command", "name": "serial", "note": "n"},
        ]
        self.assertEqual(cb.validate(self.old, self.new, self.changes, rules), [])

    def test_invalid_rules(self):
        rules = [
            {"type": "rename", "from": "nope", "to": "new_name", "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": "Z"}, "note": "n"},
            {"type": "remove", "name": "gone"},
            {"type": "teleport", "name": "gone", "note": "n"},
        ]
        problems = "\n".join(cb.validate(self.old, self.new, self.changes, rules))
        self.assertIn("'nope' is not a setting in 2026.6.2", problems)
        self.assertIn("value_map target 'Z'", problems)
        self.assertIn("remove rule has no note", problems)
        self.assertIn("unknown rule type 'teleport'", problems)

    def test_rules_missing_fields_cover_nothing(self):
        rules = [
            {"type": "rename", "from": "old_name", "note": "n"},
            {"type": "transform", "name": "kept", "note": "n"},
        ]
        problems = "\n".join(cb.validate(self.old, self.new, self.changes, rules))
        self.assertIn("rename rule has no to", problems)
        self.assertIn("transform rule has no numeric scale or offset", problems)
        self.assertIn("setting 'old_name' was removed", problems)

    def test_rules_with_bad_targets_cover_nothing(self):
        rules = [
            {"type": "rename", "from": "old_name", "to": "absent", "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": "Z"}, "note": "n"},
        ]
        problems = "\n".join(cb.validate(self.old, self.new, self.changes, rules))
        self.assertIn("'absent' is not a setting in 2026.12.1", problems)
        self.assertIn("setting 'old_name' was removed", problems)
        self.assertIn("setting 'mode': values ['B'] were removed", problems)

    def test_rules_that_depend_on_bad_rules_cover_nothing(self):
        rules = [
            {"type": "rename", "from": "old_name", "to": "middle_name", "note": "n"},
            {"type": "rename", "from": "middle_name", "to": "absent", "note": "n"},
        ]
        problems = "\n".join(cb.validate(self.old, self.new, self.changes, rules))
        self.assertIn("'absent' is not a setting in 2026.12.1", problems)
        self.assertIn("'middle_name' is not a setting in 2026.12.1", problems)
        self.assertIn("setting 'old_name' was removed", problems)

    def test_value_maps_from_several_series_compose(self):
        rules = [
            {"type": "rename", "from": "old_name", "to": "new_name", "note": "n"},
            {"type": "remove", "name": "gone", "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": "X"}, "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"X": "D"}, "note": "n"},
            {"type": "feature", "name": "OLD_FEATURE", "note": "n"},
            {"type": "command", "name": "serial", "note": "n"},
        ]
        self.assertEqual(cb.validate(self.old, self.new, self.changes, rules), [])

    def test_value_map_targets_must_be_values(self):
        rules = [
            {"type": "value_map", "name": "mode", "map": {"B": ["D"]}, "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": {"to": "D"}}, "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": None}, "note": "n"},
        ]
        problems = cb.validate(self.old, self.new, self.changes, rules)
        self.assertEqual(sum("value_map target is not a string or a number" in p for p in problems), 3)
        self.assertIn("setting 'mode': values ['B'] were removed: add a value_map (or reset) rule", problems)

    def test_malformed_rules_are_problems(self):
        rules = [
            "rename old_name",
            {"type": ["rename"], "from": "old_name", "to": "new_name", "note": "n"},
            {"type": "rename", "from": {"a": 1}, "to": "new_name", "note": "n"},
            {"type": "rename", "from": [["old_name"]], "to": "new_name", "note": "n"},
            {"type": "value_map", "name": ["mode"], "map": {"B": "D"}, "note": "n"},
            {"type": "transform", "name": ["kept"], "scale": 2, "note": "n"},
        ]
        problems = "\n".join(cb.validate(self.old, self.new, self.changes, rules))
        self.assertIn("'rename old_name' is not an object", problems)
        self.assertIn("unknown rule type ['rename']", problems)
        self.assertEqual(problems.count("rename from is not a string or a list of strings"), 2)
        self.assertIn("value_map name is not a string", problems)
        self.assertIn("transform name is not a string", problems)
        self.assertIn("setting 'old_name' was removed", problems)
        migration = cb.build_migration(self.old, self.new, rules)
        self.assertNotIn("rename old_name", migration["rules"])

    def test_load_rules_keeps_rules_that_are_not_objects(self):
        with tempfile.TemporaryDirectory() as d:
            Path(d, "2026.12.json").write_text(json.dumps({"rules": ["bad", {"type": "remove", "name": "x"}]}))
            rules = cb.load_rules(d, "2026.6", "2026.12")
        self.assertEqual(rules[0], "bad")
        self.assertEqual(rules[1]["_source"], "2026.12.json#1")

    def test_rules_from_several_series_compose(self):
        rules = [
            {"type": "rename", "from": "old_name", "to": "middle_name", "note": "n"},
            {"type": "rename", "from": "middle_name", "to": "new_name", "note": "n"},
            {"type": "remove", "name": "gone", "note": "n"},
            {"type": "value_map", "name": "mode", "map": {"B": "D"}, "note": "n"},
            {"type": "feature", "name": "OLD_FEATURE", "note": "n"},
            {"type": "command", "name": "serial", "note": "n"},
        ]
        self.assertEqual(cb.validate(self.old, self.new, self.changes, rules), [])

    def test_migration_records_uncovered_problems(self):
        problems = cb.validate(self.old, self.new, self.changes, [])
        migration = cb.build_migration(self.old, self.new, [], problems)
        self.assertEqual(migration["problems"], problems)
        self.assertEqual(cb.build_migration(self.old, self.new, [])["problems"], [])

    def test_rename_candidates(self):
        candidates = cb.rename_candidates(self.old, self.new, self.changes)
        self.assertEqual(candidates[0]["from"], "old_name")
        self.assertEqual(candidates[0]["to"], "new_name")

    def test_load_rules_by_series(self):
        with tempfile.TemporaryDirectory() as d:
            for series in ("2026.6", "2026.12", "2027.6", "notes"):
                Path(d, f"{series}.json").write_text(json.dumps({"rules": [{"type": "remove", "name": series}]}))
            names = [r["name"] for r in cb.load_rules(d, "2026.6", "2027.6")]
        self.assertEqual(names, ["2026.12", "2027.6"])


class VersionTest(unittest.TestCase):
    def test_series(self):
        self.assertEqual(cb.series_of("2026.12.1"), "2026.12")
        self.assertEqual(cb.series_of("4.5.5"), "4.5")
        self.assertLess(cb.series_key("4.5"), cb.series_key("2025.12"))

    def test_pr_number(self):
        self.assertEqual(cb.pr_number("15938"), 15938)
        self.assertEqual(cb.pr_number("#15938"), 15938)
        self.assertEqual(cb.pr_number("https://github.com/betaflight/betaflight/pull/15938"), 15938)
        self.assertIsNone(cb.pr_number("master"))


if __name__ == "__main__":
    unittest.main()
