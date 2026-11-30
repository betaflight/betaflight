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

"""Report the memory usage of a firmware build.

The link step prints a table of the linker memory regions
(-Wl,--print-memory-usage). This script reads a build log, finds that
table and prints it as a Markdown table with the free bytes of each region.

The script fails if ITCM_RAM has less free space than ITCM_RAM_MIN_FREE.

Example:
    make TARGET=STM32F722 clean
    make TARGET=STM32F722 | python3 src/utils/memory-report.py --target STM32F722
"""

import argparse
import re
import sys

# The minimum free space in ITCM_RAM, in bytes. A build with less free
# space fails the report. This is the only place that sets the value.
ITCM_RAM_MIN_FREE = 128

ITCM_REGION = 'ITCM_RAM'

UNITS = {'B': 1, 'KB': 1024, 'MB': 1024 ** 2, 'GB': 1024 ** 3}

HEADER_RE = re.compile(r'^Memory region\s+Used Size\s+Region Size')
REGION_RE = re.compile(r'^\s*(\w+):\s+(\d+) (B|KB|MB|GB)\s+(\d+) (B|KB|MB|GB)')


def parse_memory_usage(lines):
    """Return the (region, used, size) rows of the last table in the log."""
    regions = []
    in_table = False
    for line in lines:
        if HEADER_RE.match(line):
            regions = []
            in_table = True
            continue
        if not in_table:
            continue
        match = REGION_RE.match(line)
        if not match:
            in_table = False
            continue
        name, used, used_unit, size, size_unit = match.groups()
        regions.append((name, int(used) * UNITS[used_unit], int(size) * UNITS[size_unit]))
    return regions


def format_report(target, regions):
    out = ['### Memory usage: {}'.format(target), '']
    if not regions:
        out.append('The build log has no memory usage table.')
        return out
    out.append('| Region | Used (B) | Size (B) | Free (B) | Used |')
    out.append('|--------|---------:|---------:|---------:|-----:|')
    for name, used, size in regions:
        # Regions that the target does not use only add noise.
        if size == 0 or used == 0:
            continue
        out.append('| {} | {} | {} | {} | {:.2f}% |'.format(name, used, size, size - used, 100.0 * used / size))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('log', nargs='?', default='-', help="build log file, or '-' for stdin (default)")
    parser.add_argument('--target', default='firmware', help='target name for the heading')
    args = parser.parse_args()

    if args.log == '-':
        regions = parse_memory_usage(sys.stdin)
    else:
        with open(args.log, errors='replace') as log:
            regions = parse_memory_usage(log)

    report = format_report(args.target, regions)

    status = 0
    for name, used, size in regions:
        if name == ITCM_REGION and size - used < ITCM_RAM_MIN_FREE:
            message = '{}: {} has {} B free. The minimum is {} B (ITCM_RAM_MIN_FREE in src/utils/memory-report.py).'.format(
                args.target, name, size - used, ITCM_RAM_MIN_FREE)
            report += ['', '**Error:** ' + message]
            print('error: ' + message + ' Remove FAST_CODE from code that is not in the hot path.', file=sys.stderr)
            status = 1

    print('\n'.join(report))
    return status


if __name__ == '__main__':
    sys.exit(main())
