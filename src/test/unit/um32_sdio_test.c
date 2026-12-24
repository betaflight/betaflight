/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Compile the production C driver with this test's hardware model.
#include "../../platform/UM32/sdio_um324xx.c"

SD_Error_t testSdDoInit(void);
SD_Error_t testSdPowerOn(void);
bool testSdSetClockDivider(uint8_t divider);

SD_Error_t testSdDoInit(void)
{
    return SD_DoInit();
}

SD_Error_t testSdPowerOn(void)
{
    return SD_PowerON();
}

bool testSdSetClockDivider(uint8_t divider)
{
    return sdioSetClockDivider(divider);
}
