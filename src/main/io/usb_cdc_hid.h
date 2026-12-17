/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define USB_CDC_HID_NUM_AXES 8
#define USB_CDC_HID_NUM_BUTTONS 8

// Each axis is a 16-bit little-endian value in microseconds (1000..2000), followed by one byte of button bits.
// Must match the HID report descriptor (REPORT_SIZE 16, REPORT_COUNT 8, then 8 x 1-bit buttons).
#define USB_CDC_HID_REPORT_SIZE (USB_CDC_HID_NUM_AXES * 2 + 1)

void sendRcDataToHid(void);
bool cdcDeviceIsMayBeActive(void);
void sendReport(uint8_t *report, uint8_t len);
uint8_t usbIsConnected(void);
