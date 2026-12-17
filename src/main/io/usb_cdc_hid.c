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

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_USB_CDC_HID

#include "common/maths.h"
#include "fc/rc_controls.h"
#include "rx/rx.h"
#include "pg/usb.h"
#include "sensors/battery.h"
#include "usb_cdc_hid.h"

// Matches LOGICAL_MINIMUM/LOGICAL_MAXIMUM in the HID report descriptor
#define USB_CDC_HID_RANGE_MAX 32767

// A button is pressed when its channel is clearly above centre. The deadband keeps a
// centred or jittering switch (e.g. the middle of a 3-position switch) from toggling it.
#define USB_CDC_HID_BUTTON_THRESHOLD_US 4.0f

// In the windows joystick driver, the axes are defined as shown in the second column.

const uint8_t hidChannelMapping[] = {
    ROLL,     // X
    PITCH,    // Y
    AUX3,     // Z
    YAW,      // X Rotation
    AUX1,     // Z Rotation
    THROTTLE, // Y Rotation
    AUX4,     // Slider
    AUX2,     // Dial
    AUX5,     // Button 1
    AUX6,     // Button 2
    AUX7,     // Button 3
    AUX8,     // Button 4
    AUX9,     // Button 5
    AUX10,    // Button 6
    AUX11,    // Button 7
    AUX12     // Button 8
};

static int16_t hidAxisValue(uint8_t channel)
{
    const float value = constrainf(rcGetChannel(channel), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX);
    return (int16_t)lrintf(value * USB_CDC_HID_RANGE_MAX);
}

void sendRcDataToHid(void)
{
    uint8_t report[USB_CDC_HID_REPORT_SIZE];

    // Axes, signed 16-bit little-endian
    for (unsigned i = 0; i < USB_CDC_HID_NUM_AXES; i++) {
        const uint8_t channel = hidChannelMapping[i];
        int16_t value = hidAxisValue(channel);
        if (channel == PITCH) {
            // PITCH is inverted in Windows
            value = -value;
        }
        report[i * 2] = (uint16_t)value & 0xff;
        report[i * 2 + 1] = (uint16_t)value >> 8;
    }

    // Buttons
    // Each bit in one byte represents one button so we have 8 buttons in one-byte-data
    uint8_t buttons = 0;
    for (unsigned i = 0; i < USB_CDC_HID_NUM_BUTTONS; i++) {
        const uint8_t channel = hidChannelMapping[i + USB_CDC_HID_NUM_AXES];
        if (rcGetChannel(channel) > rcUsSpanToNorm(USB_CDC_HID_BUTTON_THRESHOLD_US)) {
            buttons |= (1 << i);
        }
    }
    report[USB_CDC_HID_NUM_AXES * 2] = buttons;

    sendReport(report, sizeof(report));
}

bool cdcDeviceIsMayBeActive(void)
{
    return usbDevConfig()->type == COMPOSITE && usbIsConnected() && (getBatteryState() == BATTERY_NOT_PRESENT || batteryConfig()->voltageMeterSource == VOLTAGE_METER_NONE);
}
#endif
