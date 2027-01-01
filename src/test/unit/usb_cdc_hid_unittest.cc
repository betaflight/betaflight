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

#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "fc/rc_controls.h"
    #include "io/usb_cdc_hid.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/usb.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"

    float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    PG_REGISTER(usbDev_t, usbDevConfig, PG_USB_CONFIG, 0);
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
}

#include "gtest/gtest.h"

// Indices into the report, in the order of the usages in the HID report descriptor
enum {
    AXIS_X = 0,     // ROLL
    AXIS_Y,         // PITCH
    AXIS_Z,         // AUX3
    AXIS_RX,        // YAW
    AXIS_RZ,        // AUX1
    AXIS_RY,        // THROTTLE
    AXIS_SLIDER,    // AUX4
    AXIS_DIAL,      // AUX2
};

// The report descriptor declares 8 axes of 16 bits and 8 buttons of 1 bit
static const uint8_t REPORT_SIZE = 8 * 2 + 1;
static const uint8_t BUTTONS_OFFSET = 8 * 2;

static uint8_t sentReport[64];
static uint8_t sentLen;
static unsigned sendCount;

class UsbCdcHidTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        for (unsigned i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++) {
            rcData[i] = 0.0f;
        }
        memset(sentReport, 0xAA, sizeof(sentReport));
        sentLen = 0;
        sendCount = 0;
    }

    uint16_t axis(unsigned index)
    {
        return sentReport[index * 2] | (sentReport[index * 2 + 1] << 8);
    }

    uint8_t buttons()
    {
        return sentReport[BUTTONS_OFFSET];
    }
};

TEST_F(UsbCdcHidTest, ReportLengthMatchesDescriptor)
{
    sendRcDataToHid();

    EXPECT_EQ(1u, sendCount);
    EXPECT_EQ(REPORT_SIZE, sentLen);
    EXPECT_EQ(REPORT_SIZE, USB_CDC_HID_REPORT_SIZE);
}

TEST_F(UsbCdcHidTest, CentredSticksReport1500)
{
    sendRcDataToHid();

    for (unsigned i = 0; i < USB_CDC_HID_NUM_AXES; i++) {
        EXPECT_EQ(1500, axis(i)) << "axis " << i;
    }
    // little-endian: 1500 = 0x05DC
    EXPECT_EQ(0xDC, sentReport[0]);
    EXPECT_EQ(0x05, sentReport[1]);
    EXPECT_EQ(0, buttons());
}

TEST_F(UsbCdcHidTest, AxesFollowTheChannelMapping)
{
    rcData[ROLL] = rcUsToNorm(1100);
    rcData[AUX3] = rcUsToNorm(1200);
    rcData[YAW] = rcUsToNorm(1300);
    rcData[AUX1] = rcUsToNorm(1400);
    rcData[THROTTLE] = rcUsToNorm(1600);
    rcData[AUX4] = rcUsToNorm(1700);
    rcData[AUX2] = rcUsToNorm(1800);

    sendRcDataToHid();

    EXPECT_EQ(1100, axis(AXIS_X));
    EXPECT_EQ(1200, axis(AXIS_Z));
    EXPECT_EQ(1300, axis(AXIS_RX));
    EXPECT_EQ(1400, axis(AXIS_RZ));
    EXPECT_EQ(1600, axis(AXIS_RY));
    EXPECT_EQ(1700, axis(AXIS_SLIDER));
    EXPECT_EQ(1800, axis(AXIS_DIAL));
}

TEST_F(UsbCdcHidTest, AxisEndpointsAre1000And2000)
{
    rcData[ROLL] = NORMALISED_RANGE_MIN;
    rcData[YAW] = NORMALISED_RANGE_MAX;

    sendRcDataToHid();

    EXPECT_EQ(1000, axis(AXIS_X));
    EXPECT_EQ(2000, axis(AXIS_RX));
}

TEST_F(UsbCdcHidTest, AxisIsClampedToTheLogicalRange)
{
    rcData[ROLL] = rcUsToNorm(800);
    rcData[YAW] = rcUsToNorm(2200);
    rcData[PITCH] = rcUsToNorm(2200);

    sendRcDataToHid();

    EXPECT_EQ(1000, axis(AXIS_X));
    EXPECT_EQ(2000, axis(AXIS_RX));
    EXPECT_EQ(1000, axis(AXIS_Y));
}

TEST_F(UsbCdcHidTest, AxisIsRoundedToTheNearestMicrosecond)
{
    rcData[ROLL] = rcUsToNorm(1499.6f);
    rcData[YAW] = rcUsToNorm(1500.4f);

    sendRcDataToHid();

    EXPECT_EQ(1500, axis(AXIS_X));
    EXPECT_EQ(1500, axis(AXIS_RX));
}

TEST_F(UsbCdcHidTest, PitchIsMirroredAroundCentre)
{
    rcData[PITCH] = rcUsToNorm(2000);
    sendRcDataToHid();
    EXPECT_EQ(1000, axis(AXIS_Y));

    rcData[PITCH] = rcUsToNorm(1000);
    sendRcDataToHid();
    EXPECT_EQ(2000, axis(AXIS_Y));

    rcData[PITCH] = rcUsToNorm(1600);
    sendRcDataToHid();
    EXPECT_EQ(1400, axis(AXIS_Y));
}

TEST_F(UsbCdcHidTest, ButtonsFollowAux5ToAux12)
{
    for (unsigned i = 0; i < USB_CDC_HID_NUM_BUTTONS; i++) {
        rcData[AUX5 + i] = rcUsToNorm(2000);
        sendRcDataToHid();
        EXPECT_EQ(1 << i, buttons()) << "button " << i;
        rcData[AUX5 + i] = rcUsToNorm(1000);
    }

    // The axes do not change with the button channels
    for (unsigned i = 0; i < USB_CDC_HID_NUM_AXES; i++) {
        EXPECT_EQ(1500, axis(i)) << "axis " << i;
    }
}

TEST_F(UsbCdcHidTest, ButtonHasDeadbandAboveCentre)
{
    rcData[AUX5] = rcUsToNorm(1000);
    sendRcDataToHid();
    EXPECT_EQ(0, buttons());

    // not pressed at the threshold of 4 us above centre
    rcData[AUX5] = rcUsToNorm(1504);
    sendRcDataToHid();
    EXPECT_EQ(0, buttons());

    rcData[AUX5] = rcUsToNorm(1505);
    sendRcDataToHid();
    EXPECT_EQ(1, buttons());
}

// STUBS

extern "C" {
    void sendReport(uint8_t *report, uint8_t len)
    {
        sendCount++;
        sentLen = len;
        memcpy(sentReport, report, len < sizeof(sentReport) ? len : sizeof(sentReport));
    }

    uint8_t usbIsConnected(void) { return 0; }
    batteryState_e getBatteryState(void) { return BATTERY_NOT_PRESENT; }
}
