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

#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

extern "C" {
#include "platform.h"
#include "common/crc.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "io/ota.h"
#include "platform/ota.h"

uint32_t serialRxBytesWaiting(const serialPort_t *instance);
uint8_t serialRead(serialPort_t *instance);
uint32_t serialTxBytesFree(const serialPort_t *instance);
void serialWriteBufBlockingShim(void *instance, const uint8_t *data, int count);
timeMs_t millis(void);
}

#include "gtest/gtest.h"

namespace {

constexpr uint8_t SOH = 0x01;
constexpr uint8_t STX = 0x02;
constexpr uint8_t EOT = 0x04;
constexpr uint8_t ACK = 0x06;
constexpr uint8_t NAK = 0x15;
constexpr uint8_t CAN = 0x18;
constexpr uint8_t CRC_CHAR = 0x43; // 'C'

struct RxSegment {
    std::vector<uint8_t> bytes;
    bool waitForTime = false;
    uint32_t releaseAtMs = 0;
    bool waitForTx = false;
    uint8_t waitTxByte = 0;
    size_t waitTxCount = 0;
};

serialPort_t port;
std::deque<RxSegment> rxSegments;
std::deque<uint8_t> rxReady;
std::vector<uint8_t> txBytes;
uint32_t nowMs;

otaSlotInfo_t slotInfo;
otaResult_t beginResult;
otaResult_t finishResult;
otaResult_t writeFailure;
uint32_t failWriteCall;
uint32_t beginCalls;
uint32_t writeCalls;
uint32_t finishCalls;
uint32_t abortCalls;
std::vector<uint8_t> writtenBytes;
std::vector<uint32_t> writeSizes;

size_t countTx(uint8_t value)
{
    size_t count = 0;
    for (uint8_t byte : txBytes) {
        if (byte == value) {
            count++;
        }
    }
    return count;
}

void expectTxEndsWithCancel()
{
    ASSERT_GE(txBytes.size(), 2u);
    EXPECT_EQ(CAN, txBytes[txBytes.size() - 2]);
    EXPECT_EQ(CAN, txBytes[txBytes.size() - 1]);
}

void queueBytes(const std::vector<uint8_t> &bytes, bool waitForTx = false, uint8_t txByte = 0, size_t txCount = 0,
                bool waitForTime = false, uint32_t releaseAtMs = 0)
{
    RxSegment segment;
    segment.bytes = bytes;
    segment.waitForTx = waitForTx;
    segment.waitTxByte = txByte;
    segment.waitTxCount = txCount;
    segment.waitForTime = waitForTime;
    segment.releaseAtMs = releaseAtMs;
    rxSegments.push_back(segment);
}

std::vector<uint8_t> makeBlock(uint8_t number, uint32_t dataSize, bool badCrc = false)
{
    std::vector<uint8_t> bytes;
    bytes.push_back(dataSize == 1024 ? STX : SOH);
    bytes.push_back(number);
    bytes.push_back((uint8_t)~number);
    std::vector<uint8_t> data(dataSize);
    for (uint32_t i = 0; i < dataSize; i++) {
        data[i] = (uint8_t)((i * 7u) + number);
    }
    bytes.insert(bytes.end(), data.begin(), data.end());
    uint16_t crc = crc16_ccitt_update(0, data.data(), dataSize);
    if (badCrc) {
        crc ^= 0xFFFFu;
    }
    bytes.push_back((uint8_t)(crc >> 8));
    bytes.push_back((uint8_t)(crc & 0xFFu));
    return bytes;
}

bool segmentReady(const RxSegment &segment)
{
    if (segment.waitForTime && nowMs < segment.releaseAtMs) {
        return false;
    }
    if (segment.waitForTx && countTx(segment.waitTxByte) < segment.waitTxCount) {
        return false;
    }
    return true;
}

void pumpRx()
{
    while (!rxSegments.empty() && segmentReady(rxSegments.front())) {
        const RxSegment &segment = rxSegments.front();
        rxReady.insert(rxReady.end(), segment.bytes.begin(), segment.bytes.end());
        rxSegments.pop_front();
    }
}

} // namespace

extern "C" {

// The millis stub must advance on every call or serialReadTimeout() never ends.
timeMs_t millis(void)
{
    nowMs += 1;
    return nowMs;
}

uint32_t serialRxBytesWaiting(const serialPort_t *instance)
{
    (void)instance;
    pumpRx();
    return (uint32_t)rxReady.size();
}

uint8_t serialRead(serialPort_t *instance)
{
    (void)instance;
    pumpRx();
    const uint8_t byte = rxReady.front();
    rxReady.pop_front();
    return byte;
}

uint32_t serialTxBytesFree(const serialPort_t *instance)
{
    (void)instance;
    return 1024;
}

void serialWriteBufBlockingShim(void *instance, const uint8_t *data, int count)
{
    (void)instance;
    txBytes.insert(txBytes.end(), data, data + count);
}

bool otaPlatformGetSlotInfo(otaSlotInfo_t *info)
{
    *info = slotInfo;
    return true;
}

otaResult_t otaPlatformBegin(otaSlotInfo_t *info)
{
    *info = slotInfo;
    beginCalls++;
    return beginResult;
}

otaResult_t otaPlatformWrite(const void *data, uint32_t len)
{
    writeCalls++;
    if (failWriteCall && writeCalls == failWriteCall) {
        return writeFailure;
    }
    const uint8_t *bytes = (const uint8_t *)data;
    writtenBytes.insert(writtenBytes.end(), bytes, bytes + len);
    writeSizes.push_back(len);
    return OTA_RESULT_OK;
}

otaResult_t otaPlatformFinish(void)
{
    finishCalls++;
    return finishResult;
}

void otaPlatformAbort(void)
{
    abortCalls++;
}

} // extern "C"

class OtaXmodemTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        rxSegments.clear();
        rxReady.clear();
        txBytes.clear();
        nowMs = 0;
        slotInfo = { 0, 1, 0x100000 };
        beginResult = OTA_RESULT_OK;
        finishResult = OTA_RESULT_OK;
        writeFailure = OTA_RESULT_FLASH;
        failWriteCall = 0;
        beginCalls = 0;
        writeCalls = 0;
        finishCalls = 0;
        abortCalls = 0;
        writtenBytes.clear();
        writeSizes.clear();
    }

    static void queueBlock(uint8_t number, uint32_t dataSize, bool badCrc = false)
    {
        queueBytes(makeBlock(number, dataSize, badCrc));
    }
};

TEST_F(OtaXmodemTest, Receives128ByteBlock)
{
    queueBlock(1, 128);
    queueBytes({ EOT });
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(128u, writtenBytes.size());
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_EQ(CRC_CHAR, txBytes.front());
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, Receives1024ByteBlock)
{
    queueBlock(1, 1024);
    queueBytes({ EOT });
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(1024u, writtenBytes.size());
    ASSERT_EQ(1u, writeSizes.size());
    EXPECT_EQ(1024u, writeSizes[0]);
    EXPECT_EQ(1u, finishCalls);
}

TEST_F(OtaXmodemTest, RetransmittedBlockIsAckedWithoutWritingTwice)
{
    queueBlock(1, 128);
    queueBlock(1, 128);
    queueBytes({ EOT });
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(128u, writtenBytes.size());
    EXPECT_EQ(3u, countTx(ACK));
}

TEST_F(OtaXmodemTest, BadCrcIsNakedAndRetryAccepted)
{
    queueBlock(1, 128, true);
    const std::vector<uint8_t> retry = makeBlock(1, 128);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 1);
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, IncorrectBlockNumberIsNaked)
{
    queueBlock(2, 128);
    const std::vector<uint8_t> retry = makeBlock(1, 128);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 1);
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, BlockZeroBeforeBlockOneIsNaked)
{
    queueBlock(0, 128);
    const std::vector<uint8_t> retry = makeBlock(1, 128);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 1);
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(128u, writtenBytes.size());
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, ShortBlockDrainsLateControlBytesBeforeRetry)
{
    std::vector<uint8_t> shortBlock = { SOH, 1, (uint8_t)~1 };
    shortBlock.insert(shortBlock.end(), 8, 0xAA);
    queueBytes(shortBlock);
    // These bytes arrive while the receiver is waiting for the rest of the
    // short block, and are consumed by the drain after the byte timeout.
    queueBytes({ CAN, EOT, 0x03, 0x55 }, false, 0, 0, true, 1050);
    const std::vector<uint8_t> retry = makeBlock(1, 128);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 1);

    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(128u, writtenBytes.size());
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, DamagedStartByteDrainsPayloadControlBytes)
{
    queueBlock(1, 128);
    // A 1024 byte block whose STX was damaged into an unknown start byte. Its
    // payload contains CAN and EOT; the drain must consume them.
    std::vector<uint8_t> damaged = makeBlock(2, 1024);
    damaged[0] = 0x7F;
    damaged[3 + 10] = CAN;
    damaged[3 + 11] = EOT;
    damaged[3 + 12] = 0x03;
    const std::vector<uint8_t> retry = makeBlock(2, 1024);
    queueBytes(damaged);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 2);

    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(2u, writeCalls);
    EXPECT_EQ(128u + 1024u, writtenBytes.size());
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(3u, countTx(ACK));
}

TEST_F(OtaXmodemTest, StxDamagedToSohDrainsRemainingBlock)
{
    queueBlock(1, 128);
    // The sender sends a 1024 byte block but its STX arrives as SOH. The
    // receiver reads only 128 payload bytes, rejects the block, and must drain
    // the remaining payload instead of treating its CAN/EOT as control bytes.
    std::vector<uint8_t> damaged = makeBlock(2, 1024);
    damaged[0] = SOH;
    damaged[3 + 500] = CAN;
    damaged[3 + 501] = EOT;
    damaged[3 + 502] = 0x03;
    const std::vector<uint8_t> retry = makeBlock(2, 1024);
    queueBytes(damaged);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 2);

    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(2u, writeCalls);
    EXPECT_EQ(128u + 1024u, writtenBytes.size());
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(3u, countTx(ACK));
}

TEST_F(OtaXmodemTest, StrayByteBeforeFirstBlockIsDrainedWithoutNak)
{
    queueBytes({ 0x0A, CAN, EOT });
    const std::vector<uint8_t> firstBlock = makeBlock(1, 128);
    queueBytes(firstBlock, false, 0, 0, true, 150);
    queueBytes({ EOT }, true, ACK, 1);

    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(128u, writtenBytes.size());
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_EQ(0u, countTx(NAK));
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, StartupRetriesDoNotConsumeBlockErrorBudget)
{
    queueBytes(makeBlock(1, 128, true), false, 0, 0, true, 31000);
    const std::vector<uint8_t> retry = makeBlock(1, 128);
    queueBytes(retry, true, NAK, 1);
    queueBytes({ EOT }, true, ACK, 1);

    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(128u, writtenBytes.size());
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_GE(countTx(CRC_CHAR), 11u);
    EXPECT_EQ(1u, countTx(NAK));
    EXPECT_EQ(2u, countTx(ACK));
}

TEST_F(OtaXmodemTest, EotBeforeBlockCancelsWithoutFinalizing)
{
    queueBytes({ EOT });
    ASSERT_EQ(OTA_RESULT_SIZE, otaXmodemReceive(&port));
    EXPECT_EQ(0u, writeCalls);
    EXPECT_EQ(0u, finishCalls);
    EXPECT_EQ(1u, abortCalls);
    expectTxEndsWithCancel();
}

TEST_F(OtaXmodemTest, PlatformWriteErrorCancels)
{
    failWriteCall = 1;
    queueBlock(1, 128);
    queueBytes({ EOT });
    ASSERT_EQ(OTA_RESULT_FLASH, otaXmodemReceive(&port));
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(0u, finishCalls);
    EXPECT_EQ(1u, abortCalls);
    expectTxEndsWithCancel();
    EXPECT_EQ(0u, serialRxBytesWaiting(&port));
}

TEST_F(OtaXmodemTest, FinishErrorCancelsWithoutTerminalAck)
{
    finishResult = OTA_RESULT_IMAGE_HEADER;
    queueBlock(1, 128);
    queueBytes({ EOT });
    ASSERT_EQ(OTA_RESULT_IMAGE_HEADER, otaXmodemReceive(&port));
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(1u, abortCalls);
    EXPECT_EQ(1u, countTx(ACK)); // block ACK only, no terminal ACK
    EXPECT_EQ(0u, countTx(EOT));
    expectTxEndsWithCancel();
    EXPECT_EQ(0u, serialRxBytesWaiting(&port));
}

TEST_F(OtaXmodemTest, RepeatedEotAfterFinishErrorIsDrained)
{
    finishResult = OTA_RESULT_IMAGE_HEADER;
    queueBlock(1, 128);
    queueBytes({ EOT });
    queueBytes({ EOT, EOT }, true, CAN, 2);
    queueBytes({ EOT }, true, CAN, 4);
    queueBytes({ EOT }, true, CAN, 6);

    ASSERT_EQ(OTA_RESULT_IMAGE_HEADER, otaXmodemReceive(&port));
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(1u, abortCalls);
    EXPECT_EQ(1u, countTx(ACK)); // block ACK only
    EXPECT_GE(countTx(CAN), 8u);
    expectTxEndsWithCancel();
    EXPECT_EQ(0u, serialRxBytesWaiting(&port));
    EXPECT_TRUE(rxSegments.empty());
    EXPECT_TRUE(rxReady.empty());
}

TEST_F(OtaXmodemTest, RepeatedEotAfterLostAckIsReAckedWithoutRefinishing)
{
    queueBlock(1, 128);
    queueBytes({ EOT });
    queueBytes({ EOT }, true, ACK, 2);
    queueBytes({ EOT }, true, ACK, 3);
    ASSERT_EQ(OTA_RESULT_OK, otaXmodemReceive(&port));
    EXPECT_EQ(1u, finishCalls);
    EXPECT_EQ(1u, writeCalls);
    EXPECT_EQ(0u, abortCalls);
    EXPECT_EQ(4u, countTx(ACK)); // block + first EOT + two repeated EOTs
}

TEST_F(OtaXmodemTest, CancelByteAborts)
{
    queueBytes({ CAN });
    ASSERT_EQ(OTA_RESULT_CANCELLED, otaXmodemReceive(&port));
    EXPECT_EQ(1u, abortCalls);
    EXPECT_EQ(0u, finishCalls);
    expectTxEndsWithCancel();
}

TEST_F(OtaXmodemTest, NoSenderTimesOutAfterStartRetries)
{
    ASSERT_EQ(OTA_RESULT_TIMEOUT, otaXmodemReceive(&port));
    EXPECT_EQ(0u, writeCalls);
    EXPECT_EQ(0u, finishCalls);
    EXPECT_EQ(1u, abortCalls);
    EXPECT_EQ(20u, countTx(CRC_CHAR));
    EXPECT_GE(nowMs, 60000u);
    expectTxEndsWithCancel();
}
