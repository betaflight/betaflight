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

#include <algorithm>
#include <cstring>
#include <functional>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "um32_sdio/platform.h"
#include "drivers/sdmmc_sdio.h"
#include "drivers/time.h"
#include "pg/sdio.h"
#include "platform/io_impl.h"
#include "platform/rcc.h"

SD_Error_t SD_GetStatus(void);
void SDIO_IRQHandler(void);
SD_Error_t testSdDoInit(void);
SD_Error_t testSdPowerOn(void);
bool testSdSetClockDivider(uint8_t divider);

SDIO_TypeDef mockSdio;
sdioConfig_t sdioConfig_System;
sdioConfig_t sdioConfig_Copy;
}

namespace {

// The driver only reads bit 31 of RINTSTS and IDSTS through masks that do not include it.
// The model keeps it set, so that it can see when the driver writes 1 to clear other bits.
constexpr uint32_t writeDetectBit = 1U << 31;

constexpr uint32_t SD_CMD_HS_SWITCH = 6;
constexpr uint32_t SD_CMD_SEND_STATUS = 13;
constexpr uint32_t SD_CMD_SET_BLOCKLEN = 16;
constexpr uint32_t SD_CMD_READ_SINGLE_BLOCK = 17;
constexpr uint32_t SD_CMD_READ_MULT_BLOCK = 18;
constexpr uint32_t SD_CMD_WRITE_SINGLE_BLOCK = 24;
constexpr uint32_t SD_CMD_SD_APP_OP_COND = 41;
constexpr uint32_t SD_CMD_SD_APP_SEND_SCR = 51;
constexpr uint32_t SD_CMD_APP_CMD = 55;
constexpr uint32_t SD_CARD_STATE_TRANSFER = 4U << 9;
constexpr uint32_t OCR_POWER_UP_DONE = 1U << 31;
constexpr uint32_t OCR_HIGH_CAPACITY = 1U << 30;

struct ClockUpdate {
    uint32_t clkena;
    uint32_t clkdiv;
    uint32_t cmd;
};

struct CommandRecord {
    uint32_t index;
    uint32_t arg;
};

struct SdioModel {
    uint32_t rintstsRaw;
    uint32_t idstsRaw;
    uint32_t busy;
    uint32_t responseIndex;
    bool pioDataAvailable;
    bool acceptCommands;
    std::vector<uint32_t> commands;
    std::vector<CommandRecord> commandRecords;
    std::vector<ClockUpdate> clockUpdates;
    std::function<uint32_t(uint32_t index)> response;
};

SdioModel model;
timeMs_t mockTimeMs;

void syncWriteOneToClear(volatile uint32_t &reg, uint32_t &raw)
{
    if (reg != (raw | writeDetectBit)) {
        raw &= ~reg;
    }
    reg = raw | writeDetectBit;
}

void raiseRintsts(uint32_t flags)
{
    syncWriteOneToClear(mockSdio.RINTSTS, model.rintstsRaw);
    model.rintstsRaw |= flags;
    mockSdio.RINTSTS = model.rintstsRaw | writeDetectBit;
}

void raiseIdsts(uint32_t flags)
{
    syncWriteOneToClear(mockSdio.IDSTS, model.idstsRaw);
    model.idstsRaw |= flags;
    mockSdio.IDSTS = model.idstsRaw | writeDetectBit;
}

void executeCommand(uint32_t cmd)
{
    if (cmd & SDIO_CMD_UPDATE_CLK) {
        model.clockUpdates.push_back({mockSdio.CLKENA, mockSdio.CLKDIV, cmd});
        return;
    }
    const uint32_t index = cmd & SDIO_CMD_CMD_INDEX;
    model.commands.push_back(index);
    model.commandRecords.push_back({index, mockSdio.CMDARG});
    model.responseIndex = index;
    mockSdio.RESP0 = model.response ? model.response(index) : 0;
    uint32_t flags = SDIO_RINTSTS_CMD_FINISH;
    if ((cmd & SDIO_CMD_DATA_TRANSFER_EXPECTED)
        && (index == SD_CMD_SD_APP_SEND_SCR || index == SD_CMD_HS_SWITCH)) {
        // Palindrome word: SCR reports SD_SPEC=1 with 1-bit and 4-bit support;
        // CMD6 status reports group 1 switched to High Speed (function 1).
        mockSdio.DATA = 0x01050501U;
        model.pioDataAvailable = true;
        flags |= SDIO_RINTSTS_DATA_FINISH;
    }
    raiseRintsts(flags);
}

}

extern "C" {

SDIO_TypeDef *mockSdioAccess(void)
{
    syncWriteOneToClear(mockSdio.RINTSTS, model.rintstsRaw);
    syncWriteOneToClear(mockSdio.IDSTS, model.idstsRaw);
    mockSdio.CTRL &= ~(SDIO_CTRL_FIFO_RST | SDIO_CTRL_DMA_RST);
    mockSdio.BMOD &= ~SDIO_BMOD_SWR;
    const uint32_t cmd = mockSdio.CMD;
    if ((cmd & SDIO_CMD_START_CMD) && model.acceptCommands) {
        mockSdio.CMD = cmd & ~SDIO_CMD_START_CMD;
        executeCommand(cmd);
    }
    const uint32_t fifoFlags = model.pioDataAvailable ? 0U : SDIO_STATUS_FIFO_EMPTY;
    mockSdio.STATUS = model.busy | fifoFlags
        | (model.responseIndex << SDIO_STATUS_RESPONSE_INDEX_Pos);
    return &mockSdio;
}

uint32_t __get_PRIMASK(void) { return 0; }
void __set_PRIMASK(uint32_t) {}
void __disable_irq(void) {}
void __DSB(void) {}
void HAL_NVIC_SetPriority(int, int, int) {}
void HAL_NVIC_EnableIRQ(int) {}
void RCC_ClockCmd(rccPeriphTag_t, FunctionalState) {}
void RCC_ResetCmd(rccPeriphTag_t, FunctionalState) {}
IO_t IOGetByTag(ioTag_t) { return IO_NONE; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIOAF(IO_t, ioConfig_t, uint8_t) {}
GPIO_TypeDef *IO_GPIO(IO_t) { return nullptr; }
int IO_GPIOPinIdx(IO_t) { return 0; }
uint32_t getCycleCounter(void) { return 0; }
uint32_t clockMicrosToCycles(uint32_t micros) { return micros; }
timeMs_t millis(void) { return mockTimeMs; }
void delay(timeMs_t ms) { mockTimeMs += ms; }

}

class Um32SdioTest : public ::testing::Test {
protected:
    uint32_t buffer[2 * 512 / sizeof(uint32_t)];
    unsigned busyReplies;

    void SetUp() override
    {
        std::memset(&mockSdio, 0, sizeof(mockSdio));
        std::memset(&sdioConfig_System, 0, sizeof(sdioConfig_System));
        model = SdioModel{};
        model.acceptCommands = true;
        mockTimeMs = 1000;
        SD_CardType = SD_HIGH_CAPACITY;
        SD_CardInfo.CardCapacity = 1000;
        std::memset(buffer, 0, sizeof(buffer));
        busyReplies = 0;
        model.response = [this](uint32_t index) -> uint32_t {
            if (index == 8) {
                return 0x1AA;
            }
            if (index == SD_CMD_SD_APP_OP_COND) {
                if (busyReplies == 0) {
                    return OCR_POWER_UP_DONE | OCR_HIGH_CAPACITY;
                }
                busyReplies--;
                return 0;
            }
            if (index == SD_CMD_SEND_STATUS) {
                return SD_CARD_STATE_TRANSFER;
            }
            return 0;
        };
    }

    unsigned commandCount(uint32_t index) const
    {
        return std::count(model.commands.begin(), model.commands.end(), index);
    }
};

// A busy card holds DAT0 low. CMD13 must not wait for it.
TEST_F(Um32SdioTest, StatusPollReturnsBusyWithoutCommandWhileCardHoldsDat0)
{
    model.busy = SDIO_STATUS_DATA_BUSY;

    EXPECT_EQ(SD_BUSY, SD_GetStatus());
    EXPECT_TRUE(model.commands.empty());
}

TEST_F(Um32SdioTest, StatusPollReturnsBusyWithoutCommandWhileDataPathIsActive)
{
    model.busy = SDIO_STATUS_DATA_STATE_MACHINE_BUSY;

    EXPECT_EQ(SD_BUSY, SD_GetStatus());
    EXPECT_TRUE(model.commands.empty());
}

TEST_F(Um32SdioTest, StatusPollSendsCmd13WhenCardIsIdle)
{
    EXPECT_EQ(SD_OK, SD_GetStatus());
    EXPECT_EQ(std::vector<uint32_t>{SD_CMD_SEND_STATUS}, model.commands);
}

// The filesystem polls the card status as soon as a read completes.
TEST_F(Um32SdioTest, ReadIsNotCompleteUntilDataPathIsIdle)
{
    ASSERT_EQ(SD_OK, SD_ReadBlocks_DMA(5, buffer, 512, 1));
    raiseIdsts(SDIO_IDSTS_RI);
    SDIO_IRQHandler();
    raiseRintsts(SDIO_RINTSTS_DATA_FINISH);
    model.busy = SDIO_STATUS_DATA_STATE_MACHINE_BUSY;

    EXPECT_EQ(SD_BUSY, SD_CheckRead());

    model.busy = 0;
    EXPECT_EQ(SD_OK, SD_CheckRead());
}

// UM3241F/UM3247F User Manual, Chapter 33 (SDIO): stop the clock, change the divider, then start the clock.
TEST_F(Um32SdioTest, ClockDividerChangeStopsClockFirst)
{
    mockSdio.CLKENA = SDIO_CLKENA_CLK_EN;
    mockSdio.CLKDIV = 1;

    EXPECT_TRUE(testSdSetClockDivider(0));

    ASSERT_EQ(3u, model.clockUpdates.size());
    EXPECT_EQ(0u, model.clockUpdates[0].clkena);
    EXPECT_EQ(1u, model.clockUpdates[0].clkdiv);
    EXPECT_EQ(0u, model.clockUpdates[1].clkena);
    EXPECT_EQ(0u, model.clockUpdates[1].clkdiv);
    EXPECT_EQ(SDIO_CLKENA_CLK_EN, model.clockUpdates[2].clkena);
    EXPECT_EQ(0u, model.clockUpdates[2].clkdiv);
    for (const ClockUpdate &update : model.clockUpdates) {
        EXPECT_TRUE(update.cmd & SDIO_CMD_WAIT_PRV_DATA_FINISH);
    }
}

TEST_F(Um32SdioTest, ClockDividerChangeFailsWhenHostDoesNotAcceptUpdate)
{
    mockSdio.CLKENA = SDIO_CLKENA_CLK_EN;
    model.acceptCommands = false;

    EXPECT_FALSE(testSdSetClockDivider(0));
}

TEST_F(Um32SdioTest, DoInitBypassesClockDividerInHighSpeedMode)
{
    sdioConfigMutable()->use4BitWidth = 1;
    sdioConfigMutable()->clockBypass = 1;

    ASSERT_EQ(SD_OK, testSdDoInit());

    EXPECT_EQ(0u, mockSdio.CLKDIV);
    EXPECT_EQ(SDIO_CLKENA_CLK_EN, mockSdio.CLKENA);
    EXPECT_EQ(SDIO_WIDTH_WIDTH0, mockSdio.WIDTH);
}

TEST_F(Um32SdioTest, DoInitKeepsDefaultTransferDividerWhenClockBypassIsDisabled)
{
    sdioConfigMutable()->use4BitWidth = 1;
    sdioConfigMutable()->clockBypass = 0;

    ASSERT_EQ(SD_OK, testSdDoInit());

    EXPECT_EQ(1u, mockSdio.CLKDIV);
    EXPECT_EQ(SDIO_CLKENA_CLK_EN, mockSdio.CLKENA);
}

// SD_DoInit() sets the 512-byte block length. Transfers must not send CMD16 again.
TEST_F(Um32SdioTest, SingleBlockReadSendsOnlyReadCommand)
{
    EXPECT_EQ(SD_OK, SD_ReadBlocks_DMA(5, buffer, 512, 1));
    EXPECT_EQ(std::vector<uint32_t>{SD_CMD_READ_SINGLE_BLOCK}, model.commands);
}

TEST_F(Um32SdioTest, MultiBlockReadSendsOnlyReadCommand)
{
    EXPECT_EQ(SD_OK, SD_ReadBlocks_DMA(5, buffer, 512, 2));
    EXPECT_EQ(std::vector<uint32_t>{SD_CMD_READ_MULT_BLOCK}, model.commands);
}

TEST_F(Um32SdioTest, WriteSendsOnlyWriteCommand)
{
    EXPECT_EQ(SD_OK, SD_WriteBlocks_DMA(5, buffer, 512, 1));
    EXPECT_EQ(std::vector<uint32_t>{SD_CMD_WRITE_SINGLE_BLOCK}, model.commands);
}

TEST_F(Um32SdioTest, DoInitRestoresBlockLengthAfterScrAndSwitch)
{
    sdioConfigMutable()->use4BitWidth = 1;
    sdioConfigMutable()->clockBypass = 1;

    ASSERT_EQ(SD_OK, testSdDoInit());

    ASSERT_FALSE(model.commandRecords.empty());
    EXPECT_EQ(SD_CMD_SET_BLOCKLEN, model.commandRecords.back().index);
    EXPECT_EQ(512u, model.commandRecords.back().arg);
}

// SD Physical Layer Simplified Specification, section 4.2.3: ACMD41 completes within 1 s.
TEST_F(Um32SdioTest, StopsPollingAcmd41AfterOneSecond)
{
    SD_CardType = SD_STD_CAPACITY_V1_1;
    busyReplies = UINT32_MAX;
    const timeMs_t start = mockTimeMs;

    EXPECT_EQ(SD_INVALID_VOLTRANGE, testSdPowerOn());

    const timeMs_t elapsed = mockTimeMs - start;
    EXPECT_GE(elapsed, 1000u);
    EXPECT_LE(elapsed, 1010u);
    EXPECT_EQ(commandCount(SD_CMD_SD_APP_OP_COND), commandCount(SD_CMD_APP_CMD) - 1);
}

TEST_F(Um32SdioTest, ReturnsAsSoonAsCardReportsPowerUp)
{
    SD_CardType = SD_STD_CAPACITY_V1_1;
    busyReplies = 2;
    const timeMs_t start = mockTimeMs;

    EXPECT_EQ(SD_OK, testSdPowerOn());

    // 5 ms power-up wait and one 1 ms wait after each busy reply.
    EXPECT_EQ(7u, mockTimeMs - start);
    EXPECT_EQ(3u, commandCount(SD_CMD_SD_APP_OP_COND));
    EXPECT_EQ(SD_HIGH_CAPACITY, SD_CardType);
}
