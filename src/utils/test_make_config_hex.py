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

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


@unittest.skipUnless(shutil.which("bash") and shutil.which("srec_cat"), "requires bash and srec_cat")
class TestConfigHex(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.script = Path(__file__).with_name("make_config_hex.sh").resolve()

    def pack(self, source, output, address):
        return subprocess.run(
            ["bash", str(self.script), str(source), str(output), address],
            capture_output=True,
        )

    def assert_payload(self, image, address, payload):
        decoded = subprocess.run(
            ["srec_cat", str(image), "-intel", "-offset", "-" + address,
             "-output", "-", "-binary"],
            capture_output=True,
        )
        self.assertEqual(decoded.returncode, 0, decoded.stderr)
        self.assertEqual(decoded.stdout, payload + b"\0")

    def test_paths_with_spaces_produce_the_same_hex(self):
        payload = b"# Packing fixture\nname Bench Test\nsave\n"
        for address in ("0x080FC000", "0x08002808"):
            with self.subTest(address=address):
                plain = self.root / address
                plain.mkdir()
                source = plain / "defaults.config"
                source.write_bytes(payload)
                result = self.pack(source, plain, address)
                self.assertEqual(result.returncode, 0, result.stderr)
                expected = (plain / "defaults.config.hex").read_bytes()
                self.assert_payload(plain / "defaults.config.hex", address, payload)

                for input_dir, name, output_dir in (
                    ("input folder", "defaults.config", "output"),
                    ("input", "My Defaults.config", "output"),
                    ("input", "defaults.config", "output folder"),
                    ("input folder", "My Defaults.config", "output folder"),
                ):
                    with self.subTest(input_dir=input_dir, name=name, output_dir=output_dir):
                        with tempfile.TemporaryDirectory(dir=plain) as case:
                            folder = Path(case)
                            source = folder / input_dir / name
                            source.parent.mkdir()
                            source.write_bytes(payload)
                            output = folder / output_dir
                            output.mkdir()
                            result = self.pack(source, output, address)
                            self.assertEqual(result.returncode, 0, result.stderr)
                            image = output / (name + ".hex")
                            self.assertEqual(image.read_bytes(), expected)
                            self.assert_payload(image, address, payload)

    def test_empty_config_still_fails(self):
        source = self.root / "empty.config"
        source.write_bytes(b"")
        result = self.pack(source, self.root, "0x080FC000")
        self.assertNotEqual(result.returncode, 0)

    def test_invalid_arguments_still_fail(self):
        source = self.root / "defaults.config"
        source.write_bytes(b"name Bench Test\n")
        for input_file, output, address in (
            (self.root / "missing.config", self.root, "0x080FC000"),
            (source, self.root, "invalid-address"),
            (source, self.root / "missing-output", "0x080FC000"),
        ):
            with self.subTest(input_file=input_file, output=output, address=address):
                self.assertNotEqual(self.pack(input_file, output, address).returncode, 0)


if __name__ == "__main__":
    unittest.main()
