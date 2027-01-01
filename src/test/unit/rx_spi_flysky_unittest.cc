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
    #include "config/config.h"
    #include "drivers/io.h"
    #include "drivers/rx/rx_a7105.h"
    #include "drivers/time.h"
    #include "rx/a7105_flysky.h"
    #include "rx/rx.h"
    #include "rx/rx_spi.h"
    #include "rx/rx_spi_common.h"
    #include "sensors/battery.h"
}

#include "gtest/gtest.h"

extern "C" {

    rssiSource_e rssiSource = RSSI_SOURCE_NONE;

    timeUs_t micros(void) { return 0; }
    void setRssiDirect(uint16_t, rssiSource_e) {}
    uint16_t getBatteryVoltage(void) { return 0; }
    void writeEEPROM(void) {}

    void A7105Init(uint32_t, IO_t) {}
    void A7105Config(const uint8_t *, uint8_t) {}
    uint8_t A7105ReadReg(A7105Reg_t) { return 0; }
    void A7105WriteReg(A7105Reg_t, uint8_t) {}
    void A7105Strobe(A7105State_t) {}
    void A7105ReadFIFO(uint8_t *, uint8_t) {}
    void A7105WriteFIFO(uint8_t *, uint8_t) {}
    bool A7105RxTxFinished(uint32_t *) { return false; }

    bool rxSpiExtiConfigured(void) { return true; }
    void rxSpiCommonIOInit(const rxSpiConfig_t *) {}
    bool rxSpiCheckBindRequested(bool) { return false; }
    void rxSpiLedBlinkRxLoss(rx_spi_received_e) {}
    void rxSpiLedBlinkBind(void) {}
}

static void set_protocol(rx_spi_protocol_e protocol)
{
    rxSpiConfig_t rxSpiConfig = {};
    rxRuntimeState_t rxRuntimeState = {};
    rxSpiExtiConfig_t extiConfig = {};

    rxSpiConfig.rx_spi_protocol = protocol;
    ASSERT_TRUE(flySkyInit(&rxSpiConfig, &rxRuntimeState, &extiConfig));
}

static void buildFlySkyPayload(uint8_t *payload, const uint16_t *channels)
{
    memset(payload, 0, 28);
    uint16_t val;

    for (uint8_t ch = 0; ch < 8; ch++) {
        val = channels[ch];

        payload[0 + ch * 2] = val;
        payload[1 + ch * 2] = (val >> 8) & 0x0F;
    }
}

static void buildFlySky2APayload(uint8_t *payload, const uint16_t *channels)
{
    memset(payload, 0, 28);
    uint16_t val;

    /* packing analog to Multiprotocol module code */
    for (uint8_t ch = 0; ch < 16; ch++) {
        val = channels[ch];

        if (ch < 14) {
            payload[0 + ch * 2] = val;
            payload[1 + ch * 2] = (val >> 8) & 0x0F;
        } else {
            payload[1 + (ch - 14) * 6] |= val << 4;
            payload[3 + (ch - 14) * 6] |= val & 0xF0;
            payload[5 + (ch - 14) * 6] |= (val >> 4) & 0xF0;
        }
    }
}

TEST(RxSpiFlySkyUnitTest, TestConvert8ChannelPayload)
{
    uint8_t payload[28] = {0};
    uint16_t rcData[16] = {0};
    uint16_t channels[16] = {0};

    for (unsigned i = 0; i < 8; i++) {
        channels[i] = 0x320 + i;
    }

    set_protocol(RX_SPI_A7105_FLYSKY);
    buildFlySkyPayload(payload, channels);

    flySkySetRcDataFromPayload(rcData, payload);

    for (unsigned i = 0; i < 8; i++) {
        EXPECT_EQ(channels[i], rcData[i]);
    }

    for (unsigned i = 8; i < 16; i++) {
        EXPECT_EQ(0, rcData[i]);
    }
}

TEST(RxSpiFlySkyUnitTest, TestConvertPacked16ChannelPayload)
{
    uint8_t payload[28] = {0};
    uint16_t rcData[16] = {0};
    uint16_t channels[16] = {0};

    for (unsigned i = 0; i < 14; i++) {
        channels[i] = 0x210 + i;
    }

    channels[14] = 0xABC;
    channels[15] = 0xDEF;

    set_protocol(RX_SPI_A7105_FLYSKY_2A);
    buildFlySky2APayload(payload, channels);

    flySkySetRcDataFromPayload(rcData, payload);

    for (unsigned i = 0; i < 14; i++) {
        EXPECT_EQ(channels[i], rcData[i]);
    }
    EXPECT_EQ(channels[14], rcData[14]);
    EXPECT_EQ(channels[15], rcData[15]);
}

TEST(RxSpiFlySkyUnitTest, TestConvertLegacy14ChannelPayload)
{
    uint8_t payload[28] = {0};
    uint16_t rcData[16] = {0};
    uint16_t channels[16] = {0};

    for (unsigned i = 0; i < 14; i++) {
        channels[i] = 0x320 + i;
    }

    set_protocol(RX_SPI_A7105_FLYSKY_2A);
    buildFlySky2APayload(payload, channels);

    flySkySetRcDataFromPayload(rcData, payload);

    for (unsigned i = 0; i < 14; i++) {
        EXPECT_EQ(channels[i], rcData[i]);
    }

    for (unsigned i = 14; i < 16; i++) {
        EXPECT_EQ(PWM_RANGE_MIDDLE, rcData[i]);
    }
}
