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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <limits.h>
#include <ctype.h>

#include "platform.h"

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_io.h"

#include "build/build_config.h"
#include "build/debug.h"
#include "build/version.h"

#include "cli/cli.h"
#include "cli/settings.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/color.h"
#include "common/huffman.h"
#include "common/maths.h"
#include "common/streambuf.h"
#include "common/utils.h"

#include "config/config.h"
#include "config/config_eeprom.h"
#include "config/feature.h"
#include "config/simplified_tuning.h"
#include "config/config_psas.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_spi.h"
#include "drivers/camera_control.h"
#include "drivers/compass/compass.h"
#include "drivers/display.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/flash/flash.h"
#if ENABLE_HX711
#include "drivers/hx711.h"
#endif
#include "drivers/io.h"
#include "drivers/motor.h"
#include "drivers/osd.h"
#include "drivers/pwm_output.h"
#include "drivers/sdcard.h"
#include "drivers/serial.h"
#include "drivers/serial_escserial.h"
#include "drivers/system.h"
#include "drivers/transponder_ir.h"
#include "drivers/usb_msc.h"
#include "drivers/vtx_common.h"
#include "drivers/vtx_table.h"
#include "drivers/rangefinder/rangefinder_lidarmt.h"
#include "drivers/rangefinder/rangefinder_pb04.h"

#include "fc/board_info.h"
#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/dispatch.h"
#include "fc/rc.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/pid_init.h"
#include "flight/position.h"
#include "flight/rpm_filter.h"
#include "flight/servos.h"
#include "flight/psas.h"

#include "io/asyncfatfs/asyncfatfs.h"
#include "io/beeper.h"
#include "io/displayport_msp.h"
#include "io/flashfs.h"
#include "io/gimbal.h"
#include "io/gps.h"
#include "io/ledstrip.h"
#include "io/serial.h"
#include "io/serial_4way.h"
#include "io/serial_feature_map.h"
#include "io/transponder_ir.h"
#include "io/usb_msc.h"
#include "io/vtx_control.h"
#include "io/vtx.h"
#include "io/vtx_msp.h"

#include "msp/msp_box.h"
#include "msp/msp_build_info.h"
#include "msp/msp_protocol.h"
#include "msp/msp_reboot.h"
#include "msp/msp_protocol_v2_betaflight.h"
#include "msp/msp_protocol_v2_common.h"
#include "msp/msp_serial.h"

#include "osd/osd.h"
#include "osd/osd_elements.h"
#include "osd/osd_warnings.h"

#include "pg/autopilot.h"
#include "pg/beeper.h"
#include "pg/board.h"
#include "pg/dyn_notch.h"
#include "pg/gps_rescue.h"
#include "pg/gyrodev.h"
#include "pg/motor.h"
#include "pg/pilot.h"
#include "pg/pos_hold.h"
#include "pg/rx.h"
#include "pg/rx_spi.h"
#ifdef USE_RX_EXPRESSLRS
#include "pg/rx_spi_expresslrs.h"
#endif
#include "pg/usb.h"
#include "pg/vcd.h"
#include "pg/vtx_table.h"

#include "rx/crsf.h"
#include "rx/rx.h"
#include "rx/spektrum.h"
#include "rx/rx_bind.h"
#include "rx/msp.h"

#include "scheduler/scheduler.h"

#include "sensors/acceleration.h"
#include "sensors/adcinternal.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/gyro_init.h"
#include "sensors/rangefinder.h"
#include "sensors/opticalflow.h"
#include "sensors/pitot.h"

#include "telemetry/msp_shared.h"
#include "telemetry/telemetry.h"

#ifdef USE_HARDWARE_REVISION_DETECTION
#include "hardware_revision.h"
#endif

#include "msp.h"

static const char * const flightControllerIdentifier = FC_FIRMWARE_IDENTIFIER; // 4 UPPER CASE alpha numeric characters that identify the flight controller.
#define MSP2_SENSOR_GPS_PAYLOAD_SIZE 52 // full packed MSP2_SENSOR_GPS payload

enum {
    MSP_REBOOT_FIRMWARE = 0,
    MSP_REBOOT_BOOTLOADER_ROM,
    MSP_REBOOT_MSC,
    MSP_REBOOT_MSC_UTC,
    MSP_REBOOT_BOOTLOADER_FLASH,
    MSP_REBOOT_COUNT,
};

static uint8_t rebootMode;

typedef enum {
    MSP_SDCARD_STATE_NOT_PRESENT = 0,
    MSP_SDCARD_STATE_FATAL       = 1,
    MSP_SDCARD_STATE_CARD_INIT   = 2,
    MSP_SDCARD_STATE_FS_INIT     = 3,
    MSP_SDCARD_STATE_READY       = 4
} mspSDCardState_e;

typedef enum {
    MSP_SDCARD_FLAG_SUPPORTED   = 1
} mspSDCardFlags_e;

typedef enum {
    MSP_FLASHFS_FLAG_READY       = 1,
    MSP_FLASHFS_FLAG_SUPPORTED  = 2
} mspFlashFsFlags_e;

typedef enum {
    MSP_PASSTHROUGH_ESC_SIMONK = PROTOCOL_SIMONK,
    MSP_PASSTHROUGH_ESC_BLHELI = PROTOCOL_BLHELI,
    MSP_PASSTHROUGH_ESC_KISS = PROTOCOL_KISS,
    MSP_PASSTHROUGH_ESC_KISSALL = PROTOCOL_KISSALL,
    MSP_PASSTHROUGH_ESC_CASTLE = PROTOCOL_CASTLE,

    MSP_PASSTHROUGH_SERIAL_ID = 0xFD,

    MSP_PASSTHROUGH_ESC_4WAY = 0xFF,
} mspPassthroughType_e;

#define RATEPROFILE_MASK (1 << 7)
#define BATTERYPROFILE_MASK (1 << 6)
#define PSASPROFILE_MASK (1 << 5)

#define RTC_NOT_SUPPORTED 0xff

typedef enum {
    DEFAULTS_TYPE_BASE = 0,
    DEFAULTS_TYPE_CUSTOM,
} defaultsType_e;

#ifdef USE_VTX_TABLE
static bool vtxTableNeedsInit = false;
#endif

#ifdef USE_OSD
static bool fontHasBeenUpdated = false;
#endif

static int mspDescriptor = 0;

RAM_CODE mspDescriptor_t mspDescriptorAlloc(void)
{
    return (mspDescriptor_t)mspDescriptor++;
}

static uint32_t mspArmingDisableFlags = 0;

#if ENABLE_MSP_ARMING_DISABLE
RAM_CODE static void mspArmingDisableByDescriptor(mspDescriptor_t desc)
{
    mspArmingDisableFlags |= (1 << desc);
}
#endif

RAM_CODE static void mspArmingEnableByDescriptor(mspDescriptor_t desc)
{
    mspArmingDisableFlags &= ~(1 << desc);
}

RAM_CODE static bool mspIsMspArmingEnabled(void)
{
    return mspArmingDisableFlags == 0;
}

#define MSP_PASSTHROUGH_ESC_4WAY 0xff

static uint8_t mspPassthroughMode;
static uint8_t mspPassthroughArgument;

#if defined(USE_ESCSERIAL) && defined(USE_SERIAL_4WAY_BLHELI_INTERFACE)
RAM_CODE static void mspEscPassthroughFn(serialPort_t *serialPort)
{
    escEnablePassthrough(serialPort, &motorConfig()->dev, mspPassthroughArgument, mspPassthroughMode);
}
#endif

#ifdef USE_SERIAL_PASSTHROUGH
RAM_CODE static serialPort_t *mspFindPassthroughSerialPort(void)
{
    serialPortUsage_t *portUsage = NULL;

    switch (mspPassthroughMode) {
    case MSP_PASSTHROUGH_SERIAL_ID:
    {
        portUsage = findSerialPortUsageByIdentifier(mspPassthroughArgument);
        break;
    }
    }
    return portUsage ? portUsage->serialPort : NULL;
}

RAM_CODE static void mspSerialPassthroughFn(serialPort_t *serialPort)
{
    serialPort_t *passthroughPort = mspFindPassthroughSerialPort();
    if (passthroughPort && serialPort) {
        serialPassthrough(passthroughPort, serialPort, NULL, NULL);
    }
}
#endif

RAM_CODE static void mspFcSetPassthroughCommand(sbuf_t *dst, sbuf_t *src, mspPostProcessFnPtr *mspPostProcessFn)
{
#ifndef USE_SERIAL_PASSTHROUGH
    UNUSED(mspPostProcessFn);
#endif
    const unsigned int dataSize = sbufBytesRemaining(src);
    if (dataSize == 0) {
        // Legacy format
        mspPassthroughMode = MSP_PASSTHROUGH_ESC_4WAY;
    } else {
        mspPassthroughMode = sbufReadU8(src);
        mspPassthroughArgument = sbufReadU8(src);
    }

    switch (mspPassthroughMode) {
#ifdef USE_SERIAL_PASSTHROUGH
    case MSP_PASSTHROUGH_SERIAL_ID:
        if (mspFindPassthroughSerialPort()) {
            if (mspPostProcessFn) {
                *mspPostProcessFn = mspSerialPassthroughFn;
            }
            sbufWriteU8(dst, 1);
        } else {
            sbufWriteU8(dst, 0);
        }
        break;
#endif
#ifdef USE_SERIAL_4WAY_BLHELI_INTERFACE
    case MSP_PASSTHROUGH_ESC_4WAY:
        // get channel number
        // switch all motor lines HI
        // reply with the count of ESC found
        sbufWriteU8(dst, esc4wayInit());

        if (mspPostProcessFn) {
            *mspPostProcessFn = esc4wayProcess;
        }
        break;

#ifdef USE_ESCSERIAL
    case MSP_PASSTHROUGH_ESC_SIMONK:
    case MSP_PASSTHROUGH_ESC_BLHELI:
    case MSP_PASSTHROUGH_ESC_KISS:
    case MSP_PASSTHROUGH_ESC_KISSALL:
    case MSP_PASSTHROUGH_ESC_CASTLE:
        if (mspPassthroughArgument < getMotorCount() || (mspPassthroughMode == MSP_PASSTHROUGH_ESC_KISS && mspPassthroughArgument == ALL_MOTORS)) {
            sbufWriteU8(dst, 1);

            if (mspPostProcessFn) {
                *mspPostProcessFn = mspEscPassthroughFn;
            }

            break;
        }
        FALLTHROUGH;
#endif // USE_ESCSERIAL
#endif // USE_SERIAL_4WAY_BLHELI_INTERFACE
    default:
        sbufWriteU8(dst, 0);
    }
}

RAM_CODE MAYBE_UNUSED static void configRebootUpdateCheckU8(uint8_t *parm, uint8_t value)
{
    if (*parm != value) {
        setRebootRequired();
    }
    *parm = value;
}

// Read a value and clamp it to its CLI range. Kept out of line so each
// call site is a single call rather than an inlined read and clamp.
RAM_CODE NOINLINE static uint8_t sbufReadU8Constrained(sbuf_t *src, uint8_t min, uint8_t max)
{
    return constrain(sbufReadU8(src), min, max);
}

RAM_CODE NOINLINE static uint16_t sbufReadU16Constrained(sbuf_t *src, uint16_t min, uint16_t max)
{
    return constrain(sbufReadU16(src), min, max);
}

RAM_CODE NOINLINE static int8_t sbufReadS8Constrained(sbuf_t *src, int8_t min, int8_t max)
{
    return constrain((int8_t)sbufReadU8(src), min, max);
}

RAM_CODE NOINLINE static int16_t sbufReadS16Constrained(sbuf_t *src, int16_t min, int16_t max)
{
    return constrain((int16_t)sbufReadU16(src), min, max);
}

// Read a lookup value and clamp it to the range of its CLI lookup table
RAM_CODE NOINLINE static uint8_t sbufReadLookupIndex(sbuf_t *src, lookupTableIndex_e table)
{
    return MIN(sbufReadU8(src), lookupTables[table].valueCount - 1);
}

#ifdef USE_OSD
RAM_CODE static void fontUpdateCompletion(void)
{
    displayPort_t *osdDisplayPort = osdGetDisplayPort(NULL);
    if (osdDisplayPort) {
        displayFontUpdateCompletion(osdDisplayPort);
    }
}
#endif

RAM_CODE static void mspRebootFn(serialPort_t *serialPort)
{
    UNUSED(serialPort);

    if (!mspRebootIsAllowed()) {
        return;
    }

    motorShutdown();

    switch (rebootMode) {
    case MSP_REBOOT_FIRMWARE:
#ifdef USE_OSD
        if (fontHasBeenUpdated) {
            fontUpdateCompletion();
            fontHasBeenUpdated = false;
        }
#endif

        systemReset();

        break;
    case MSP_REBOOT_BOOTLOADER_ROM:
        systemResetToBootloader(BOOTLOADER_REQUEST_ROM);

        break;
#if defined(USE_USB_MSC)
    case MSP_REBOOT_MSC:
    case MSP_REBOOT_MSC_UTC: {
#ifdef USE_RTC_TIME
        const int16_t timezoneOffsetMinutes = (rebootMode == MSP_REBOOT_MSC) ? timeConfig()->tz_offsetMinutes : 0;
        systemResetToMsc(timezoneOffsetMinutes);
#else
        systemResetToMsc(0);
#endif
        }
        break;
#endif
#if defined(USE_FLASH_BOOT_LOADER)
    case MSP_REBOOT_BOOTLOADER_FLASH:
        systemResetToBootloader(BOOTLOADER_REQUEST_FLASH);

        break;
#endif
    default:

        return;
    }

    // control should never return here.
    while (true) ;
}

#define MSP_DISPATCH_DELAY_US 1000000

RAM_CODE static void mspReboot(dispatchEntry_t* self)
{
    UNUSED(self);

    if (!mspRebootIsAllowed()) {
        return;
    }

    mspRebootFn(NULL);
}

dispatchEntry_t mspRebootEntry = {
    mspReboot, 0, NULL, false
};

RAM_CODE static void writeReadEeprom(dispatchEntry_t* self)
{
    UNUSED(self);

    if (ARMING_FLAG(ARMED)) {
        return;
    }

    writeEEPROM();
    readEEPROM();

#ifdef USE_VTX_TABLE
    if (vtxTableNeedsInit) {
        vtxTableNeedsInit = false;
        vtxTableInit();  // Reinitialize and refresh the in-memory copies
    }
#endif
}

dispatchEntry_t writeReadEepromEntry = {
    writeReadEeprom, 0, NULL, false
};

RAM_CODE static void serializeSDCardSummaryReply(sbuf_t *dst)
{
    uint8_t flags = 0;
    uint8_t state = 0;
    uint8_t lastError = 0;
    uint32_t freeSpace = 0;
    uint32_t totalSpace = 0;

#if defined(USE_SDCARD)
    if (sdcardConfig()->mode != SDCARD_MODE_NONE) {
        flags = MSP_SDCARD_FLAG_SUPPORTED;

        // Merge the card and filesystem states together
        if (!sdcard_isInserted()) {
            state = MSP_SDCARD_STATE_NOT_PRESENT;
        } else if (!sdcard_isFunctional()) {
            state = MSP_SDCARD_STATE_FATAL;
        } else {
            switch (afatfs_getFilesystemState()) {
            case AFATFS_FILESYSTEM_STATE_READY:
                state = MSP_SDCARD_STATE_READY;
                break;

            case AFATFS_FILESYSTEM_STATE_INITIALIZATION:
             if (sdcard_isInitialized()) {
                 state = MSP_SDCARD_STATE_FS_INIT;
             } else {
                 state = MSP_SDCARD_STATE_CARD_INIT;
             }
             break;

            case AFATFS_FILESYSTEM_STATE_FATAL:
            case AFATFS_FILESYSTEM_STATE_UNKNOWN:
            default:
                state = MSP_SDCARD_STATE_FATAL;
                break;
            }
        }

        lastError = afatfs_getLastError();
        // Write free space and total space in kilobytes
        if (state == MSP_SDCARD_STATE_READY) {
            freeSpace = afatfs_getContiguousFreeSpace() / 1024;
            totalSpace = sdcard_getMetadata()->numBlocks / 2;
        }
    }
#endif

    sbufWriteU8(dst, flags);
    sbufWriteU8(dst, state);
    sbufWriteU8(dst, lastError);
    sbufWriteU32(dst, freeSpace);
    sbufWriteU32(dst, totalSpace);
}

RAM_CODE static void serializeDataflashSummaryReply(sbuf_t *dst)
{
#ifdef USE_FLASHFS
    if (flashfsIsSupported()) {
        uint8_t flags = MSP_FLASHFS_FLAG_SUPPORTED;
        flags |= (flashfsIsReady() ? MSP_FLASHFS_FLAG_READY : 0);

        const flashPartition_t *flashPartition = flashPartitionFindByType(FLASH_PARTITION_TYPE_FLASHFS);

        sbufWriteU8(dst, flags);
        sbufWriteU32(dst, FLASH_PARTITION_SECTOR_COUNT(flashPartition));
        sbufWriteU32(dst, flashfsGetSize());
        sbufWriteU32(dst, flashfsGetOffset()); // Effectively the current number of bytes stored on the volume
    } else
#endif

    // FlashFS is not configured or valid device is not detected
    {
        sbufWriteU8(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
    }
}

#ifdef USE_FLASHFS
enum compressionType_e {
    NO_COMPRESSION,
    HUFFMAN
};

RAM_CODE static void serializeDataflashReadReply(sbuf_t *dst, uint32_t address, const uint16_t size, bool useLegacyFormat, bool allowCompression)
{
    STATIC_ASSERT(MSP_PORT_DATAFLASH_INFO_SIZE >= 16, MSP_PORT_DATAFLASH_INFO_SIZE_invalid);

    uint16_t readLen = size;
    const int bytesRemainingInBuf = sbufBytesRemaining(dst) - MSP_PORT_DATAFLASH_INFO_SIZE;
    if (readLen > bytesRemainingInBuf) {
        readLen = bytesRemainingInBuf;
    }
    // size will be lower than that requested if we reach end of volume
    const uint32_t flashfsSize = flashfsGetSize();
    readLen = flashfsReadLength(flashfsSize, address, readLen);
    sbufWriteU32(dst, address);

    // legacy format does not support compression
#ifdef USE_HUFFMAN
    const uint8_t compressionMethod = (!allowCompression || useLegacyFormat) ? NO_COMPRESSION : HUFFMAN;
#else
    const uint8_t compressionMethod = NO_COMPRESSION;
    UNUSED(allowCompression);
#endif

    if (compressionMethod == NO_COMPRESSION) {

        // may be at an odd address, so it is updated byte by byte below
        uint8_t *readLenPtr = sbufPtr(dst);
        if (!useLegacyFormat) {
            // new format supports variable read lengths
            sbufWriteU16(dst, readLen);
            sbufWriteU8(dst, 0); // placeholder for compression format
        }

        const int bytesRead = flashfsReadAbs(address, sbufPtr(dst), readLen);

        if (!useLegacyFormat) {
            // update the 'read length' with the actual amount read from flash.
            readLenPtr[0] = bytesRead & 0xff;
            readLenPtr[1] = (bytesRead >> 8) & 0xff;
        }

        sbufAdvance(dst, bytesRead);

        if (useLegacyFormat) {
            // pad the buffer with zeros
            for (int i = bytesRead; i < size; i++) {
                sbufWriteU8(dst, 0);
            }
        }
    } else {
#ifdef USE_HUFFMAN
        // compress in 256-byte chunks
        const uint16_t READ_BUFFER_SIZE = 256;
        // This may be DMAable, so make it cache aligned
        __attribute__ ((aligned(32))) uint8_t readBuffer[READ_BUFFER_SIZE];

        huffmanState_t state = {
            .bytesWritten = 0,
            .outByte = sbufPtr(dst) + sizeof(uint16_t) + sizeof(uint8_t) + HUFFMAN_INFO_SIZE,
            .outBufLen = readLen,
            .outBit = 0x80,
        };
        *state.outByte = 0;

        uint16_t bytesReadTotal = 0;
        // read until output buffer overflows or flash is exhausted
        while (state.bytesWritten < state.outBufLen && address + bytesReadTotal < flashfsSize) {
            const int bytesRead = flashfsReadAbs(address + bytesReadTotal, readBuffer,
                MIN(sizeof(readBuffer), flashfsSize - address - bytesReadTotal));

            const int status = huffmanEncodeBufStreaming(&state, readBuffer, bytesRead, huffmanTable);
            if (status == -1) {
                // overflow
                break;
            }

            bytesReadTotal += bytesRead;
        }

        if (state.outBit != 0x80) {
            ++state.bytesWritten;
        }

        // header
        sbufWriteU16(dst, HUFFMAN_INFO_SIZE + state.bytesWritten);
        sbufWriteU8(dst, compressionMethod);
        // payload
        sbufWriteU16(dst, bytesReadTotal);
        sbufAdvance(dst, state.bytesWritten);
#endif
    }
}
#endif // USE_FLASHFS

/*
 * Returns true when the request arrived on the UART shared between FUNCTION_MSP and
 * FUNCTION_VTX_MSP, i.e. from an HD VTX rather than from Configurator.
 *
 * Replies to that port have to stay within the wire format the oldest MSP-query type OSD
 * consumers can still parse. The DJI V1 air unit / Caddx Vista renders the OSD itself from
 * MSP_OSD_CONFIG and silently drops the whole reply - and with it every OSD element - once it
 * outgrows the Betaflight 4.5 layout. Configurator, on VCP, keeps receiving the full reply.
 */
// The serial-config commands still present four baud rates per port on the
// wire.  They are rebuilt from the feature PGs that own them so existing
// Configurator builds keep working unchanged.
RAM_CODE static void mspWritePortBaudRates(sbuf_t *dst, serialPortIdentifier_e identifier)
{
    for (unsigned i = 0; i < SERIAL_BAUD_CLASS_COUNT; i++) {
        sbufWriteU8(dst, serialSynthesizePortBaud(identifier, i));
    }
}

RAM_CODE static bool mspSrcIsVtxPort(mspDescriptor_t srcDesc)
{
#ifdef USE_MSP_DISPLAYPORT
    const serialPortIdentifier_e vtxPort = displayPortMspGetSerial();

    return vtxPort != SERIAL_PORT_NONE && srcDesc == getMspSerialPortDescriptor(vtxPort);
#else
    UNUSED(srcDesc);

    return false;
#endif
}

/*
 * Returns true if the command was processd, false otherwise.
 * May set mspPostProcessFunc to a function to be called once the command has been processed
 */
RAM_CODE static bool mspCommonProcessOutCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *dst, mspPostProcessFnPtr *mspPostProcessFn)
{
    UNUSED(mspPostProcessFn);

    switch (cmdMSP) {
    case MSP_API_VERSION:
        sbufWriteU8(dst, MSP_PROTOCOL_VERSION);
        sbufWriteU8(dst, API_VERSION_MAJOR);
        sbufWriteU8(dst, API_VERSION_MINOR);
        break;

    case MSP_FC_VARIANT:
        sbufWriteData(dst, flightControllerIdentifier, FLIGHT_CONTROLLER_IDENTIFIER_LENGTH);
        break;

    case MSP_FC_VERSION:
        sbufWriteU8(dst, (uint8_t)(FC_VERSION_YEAR - FC_CALVER_BASE_YEAR)); // year since 2000
        sbufWriteU8(dst, FC_VERSION_MONTH);
        sbufWriteU8(dst, FC_VERSION_PATCH_LEVEL);
        if (!mspSrcIsVtxPort(srcDesc)) {
            // this reply was 3 bytes up to and including API 1.46; keep that shape for HD VTXs
            sbufWritePString(dst, FC_VERSION_STRING);
        }
        break;

    case MSP2_MCU_INFO: {
        sbufWriteU8(dst, MCU_TYPE_ID_PROVIDED_BY_NAME);
        sbufWritePString(dst, getMcuTypeName());
        break;
    }

    case MSP_BOARD_INFO: {
        sbufWriteData(dst, systemConfig()->boardIdentifier, BOARD_IDENTIFIER_LENGTH);
#ifdef USE_HARDWARE_REVISION_DETECTION
        sbufWriteU16(dst, hardwareRevision);
#else
        sbufWriteU16(dst, 0); // No other build targets currently have hardware revision detection.
#endif
#if defined(USE_MAX7456)
        sbufWriteU8(dst, 2);  // 2 == FC with MAX7456
#else
        sbufWriteU8(dst, 0);  // 0 == FC
#endif

        // Target capabilities (uint8)
#define TARGET_HAS_VCP 0
#define TARGET_HAS_SOFTSERIAL 1
#define TARGET_HAS_FLASH_BOOTLOADER 3
#define TARGET_SUPPORTS_RX_BIND 6

        uint8_t targetCapabilities = 0;
#ifdef USE_VCP
        targetCapabilities |= BIT(TARGET_HAS_VCP);
#endif
#if defined(USE_SOFTSERIAL)
        targetCapabilities |= BIT(TARGET_HAS_SOFTSERIAL);
#endif
#if defined(USE_FLASH_BOOT_LOADER)
        targetCapabilities |= BIT(TARGET_HAS_FLASH_BOOTLOADER);
#endif
#if defined(USE_RX_BIND)
        if (getRxBindSupported()) {
            targetCapabilities |= BIT(TARGET_SUPPORTS_RX_BIND);
        }
#endif

        sbufWriteU8(dst, targetCapabilities);

        // Target name with explicit length
        sbufWritePString(dst, targetName);

#if defined(USE_BOARD_INFO)
        // Board name with explicit length
        sbufWritePString(dst, getBoardName());

        // Manufacturer id with explicit length
        sbufWritePString(dst, getManufacturerId());
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif

#if defined(USE_SIGNATURE)
        // Signature
        sbufWriteData(dst, getSignature(), SIGNATURE_LENGTH);
#else
        uint8_t emptySignature[SIGNATURE_LENGTH];
        memset(emptySignature, 0, sizeof(emptySignature));
        sbufWriteData(dst, &emptySignature, sizeof(emptySignature));
#endif

        sbufWriteU8(dst, MCU_TYPE_ID_PROVIDED_BY_NAME);

        // Added in API version 1.42
        sbufWriteU8(dst, systemConfig()->configurationState);

        // Added in API version 1.43
        sbufWriteU16(dst, gyro.sampleRateHz); // informational so the configurator can display the correct gyro/pid frequencies in the drop-down

        // Configuration warnings / problems (uint32_t)
#define PROBLEM_ACC_NEEDS_CALIBRATION 0
#define PROBLEM_MOTOR_PROTOCOL_DISABLED 1

        uint32_t configurationProblems = 0;

#if defined(USE_ACC)
        if (!accHasBeenCalibrated()) {
            configurationProblems |= BIT(PROBLEM_ACC_NEEDS_CALIBRATION);
        }
#endif

        if (!checkMotorProtocolEnabled(&motorConfig()->dev, NULL)) {
            configurationProblems |= BIT(PROBLEM_MOTOR_PROTOCOL_DISABLED);
        }

        sbufWriteU32(dst, configurationProblems);

        // Added in MSP API 1.44
#if defined(USE_SPI)
        sbufWriteU8(dst, spiGetRegisteredDeviceCount());
#else
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_I2C)
        sbufWriteU8(dst, i2cGetRegisteredDeviceCount());
#else
        sbufWriteU8(dst, 0);
#endif

        break;
    }

    case MSP_BUILD_INFO:
        sbufWriteData(dst, buildDate, BUILD_DATE_LENGTH);
        sbufWriteData(dst, buildTime, BUILD_TIME_LENGTH);
        sbufWriteData(dst, shortGitRevision, GIT_SHORT_REVISION_LENGTH);
        // Added in API version 1.46
        sbufWriteBuildInfoFlags(dst);
        break;

#if ENABLE_HX711
    case MSP2_SENSOR_HX711: {
        hx711Sample_t sample;
        hx711GetSample(&sample);
        sbufWriteU8(dst, sample.flags);
        sbufWriteU32(dst, sample.raw);
        sbufWriteU32(dst, sample.sequence);
        sbufWriteU32(dst, sample.ageMs);
        sbufWriteU32(dst, sample.timeUs);
        break;
    }
#endif
    case MSP_ANALOG:
        sbufWriteU8(dst, (uint8_t)constrain(getLegacyBatteryVoltage(), 0, 255));
        sbufWriteU16(dst, (uint16_t)constrain(getMAhDrawn(), 0, 0xFFFF)); // milliamp hours drawn from battery
        sbufWriteU16(dst, getRssi());
        sbufWriteU16(dst, (int16_t)constrain(getAmperage(), -0x8000, 0x7FFF)); // send current in 0.01 A steps, range is -320A to 320A
        sbufWriteU16(dst, getBatteryVoltage());
        break;

    case MSP_DEBUG:
        for (int i = 0; i < DEBUG16_VALUE_COUNT; i++) {
            sbufWriteU16(dst, debug[i]);      // 4 variables are here for general monitoring purpose
        }
        break;

    case MSP_UID:
        sbufWriteU32(dst, U_ID_0);
        sbufWriteU32(dst, U_ID_1);
        sbufWriteU32(dst, U_ID_2);
        break;

    case MSP_FEATURE_CONFIG:
        sbufWriteU32(dst, featureConfig()->enabledFeatures);
        break;

#ifdef USE_BEEPER
    case MSP_BEEPER_CONFIG:
        sbufWriteU32(dst, beeperConfig()->beeper_off_flags);
        sbufWriteU8(dst, beeperConfig()->dshotBeaconTone);
        sbufWriteU32(dst, beeperConfig()->dshotBeaconOffFlags);
        break;
#endif

    case MSP_BATTERY_STATE: {
        // battery characteristics
        sbufWriteU8(dst, (uint8_t)constrain(getBatteryCellCount(), 0, 255)); // 0 indicates battery not detected.
        sbufWriteU16(dst, currentBatteryProfile->batteryCapacity); // in mAh

        // battery state
        sbufWriteU8(dst, (uint8_t)constrain(getLegacyBatteryVoltage(), 0, 255)); // in 0.1V steps
        sbufWriteU16(dst, (uint16_t)constrain(getMAhDrawn(), 0, 0xFFFF)); // milliamp hours drawn from battery
        sbufWriteU16(dst, (int16_t)constrain(getAmperage(), -0x8000, 0x7FFF)); // send current in 0.01 A steps, range is -320A to 320A

        // battery alerts
        sbufWriteU8(dst, (uint8_t)getBatteryState());

        sbufWriteU16(dst, getBatteryVoltage()); // in 0.01V steps
        break;
    }

    case MSP_VOLTAGE_METERS: {
        // write out id and voltage meter values, once for each meter we support
        uint8_t count = supportedVoltageMeterCount;
#ifdef USE_ESC_SENSOR
        count -= VOLTAGE_METER_ID_ESC_COUNT - getMotorCount();
#endif

        for (int i = 0; i < count; i++) {

            voltageMeter_t meter;
            uint8_t id = (uint8_t)voltageMeterIds[i];
            voltageMeterRead(id, &meter);

            sbufWriteU8(dst, id);
            sbufWriteU8(dst, (uint8_t)constrain((meter.displayFiltered + 5) / 10, 0, 255));
        }
        break;
    }

    case MSP_CURRENT_METERS: {
        // write out id and current meter values, once for each meter we support
        uint8_t count = supportedCurrentMeterCount;
#ifdef USE_ESC_SENSOR
        count -= VOLTAGE_METER_ID_ESC_COUNT - getMotorCount();
#endif
        for (int i = 0; i < count; i++) {

            currentMeter_t meter;
            uint8_t id = (uint8_t)currentMeterIds[i];
            currentMeterRead(id, &meter);

            sbufWriteU8(dst, id);
            sbufWriteU16(dst, (uint16_t)constrain(meter.mAhDrawn, 0, 0xFFFF)); // milliamp hours drawn from battery
            sbufWriteU16(dst, (uint16_t)constrain(meter.amperage * 10, 0, 0xFFFF)); // send amperage in 0.001 A steps (mA). Negative range is truncated to zero
        }
        break;
    }

    case MSP_VOLTAGE_METER_CONFIG: {
        // by using a sensor type and a sub-frame length it's possible to configure any type of voltage meter,
        // e.g. an i2c/spi/can sensor or any sensor not built directly into the FC such as ESC/RX/SPort/SBus that has
        // different configuration requirements.
        STATIC_ASSERT(VOLTAGE_SENSOR_ADC_VBAT == 0, VOLTAGE_SENSOR_ADC_VBAT_incorrect); // VOLTAGE_SENSOR_ADC_VBAT should be the first index
        sbufWriteU8(dst, MAX_VOLTAGE_SENSOR_ADC); // voltage meters in payload
        for (int i = VOLTAGE_SENSOR_ADC_VBAT; i < MAX_VOLTAGE_SENSOR_ADC; i++) {
            const uint8_t adcSensorSubframeLength = 1 + 1 + 1 + 1 + 1; // length of id, type, vbatscale, vbatresdivval, vbatresdivmultipler, in bytes
            sbufWriteU8(dst, adcSensorSubframeLength); // ADC sensor sub-frame length

            sbufWriteU8(dst, voltageMeterADCtoIDMap[i]); // id of the sensor
            sbufWriteU8(dst, VOLTAGE_SENSOR_TYPE_ADC_RESISTOR_DIVIDER); // indicate the type of sensor that the next part of the payload is for

            sbufWriteU8(dst, voltageSensorADCConfig(i)->vbatscale);
            sbufWriteU8(dst, voltageSensorADCConfig(i)->vbatresdivval);
            sbufWriteU8(dst, voltageSensorADCConfig(i)->vbatresdivmultiplier);
        }
        // if we had any other voltage sensors, this is where we would output any needed configuration
        break;
    }

    case MSP_CURRENT_METER_CONFIG: {
        // the ADC and VIRTUAL sensors have the same configuration requirements, however this API reflects
        // that this situation may change and allows us to support configuration of any current sensor with
        // specialist configuration requirements.

        int currentMeterCount = 1;

#ifdef USE_VIRTUAL_CURRENT_METER
        currentMeterCount++;
#endif
        sbufWriteU8(dst, currentMeterCount);

        const uint8_t adcSensorSubframeLength = 1 + 1 + 2 + 2; // length of id, type, scale, offset, in bytes
        sbufWriteU8(dst, adcSensorSubframeLength);
        sbufWriteU8(dst, CURRENT_METER_ID_BATTERY_1); // the id of the meter
        sbufWriteU8(dst, CURRENT_SENSOR_ADC); // indicate the type of sensor that the next part of the payload is for
        sbufWriteU16(dst, currentSensorADCConfig()->scale);
        sbufWriteU16(dst, currentSensorADCConfig()->offset);

#ifdef USE_VIRTUAL_CURRENT_METER
        const int8_t virtualSensorSubframeLength = 1 + 1 + 2 + 2; // length of id, type, scale, offset, in bytes
        sbufWriteU8(dst, virtualSensorSubframeLength);
        sbufWriteU8(dst, CURRENT_METER_ID_VIRTUAL_1); // the id of the meter
        sbufWriteU8(dst, CURRENT_SENSOR_VIRTUAL); // indicate the type of sensor that the next part of the payload is for
        sbufWriteU16(dst, currentSensorVirtualConfig()->scale);
        sbufWriteU16(dst, currentSensorVirtualConfig()->offset);
#endif

        // if we had any other current sensors, this is where we would output any needed configuration
        break;
    }

    case MSP_BATTERY_CONFIG:
        sbufWriteU8(dst, (currentBatteryProfile->vbatmincellvoltage + 5) / 10);
        sbufWriteU8(dst, (currentBatteryProfile->vbatmaxcellvoltage + 5) / 10);
        sbufWriteU8(dst, (currentBatteryProfile->vbatwarningcellvoltage + 5) / 10);
        sbufWriteU16(dst, currentBatteryProfile->batteryCapacity);
        sbufWriteU8(dst, batteryConfig()->voltageMeterSource);
        sbufWriteU8(dst, batteryConfig()->currentMeterSource);
        sbufWriteU16(dst, currentBatteryProfile->vbatmincellvoltage);
        sbufWriteU16(dst, currentBatteryProfile->vbatmaxcellvoltage);
        sbufWriteU16(dst, currentBatteryProfile->vbatwarningcellvoltage);
        break;

    case MSP_TRANSPONDER_CONFIG: {
#ifdef USE_TRANSPONDER
        // Backward compatibility to BFC 3.1.1 is lost for this message type
        sbufWriteU8(dst, TRANSPONDER_PROVIDER_COUNT);
        for (unsigned int i = 0; i < TRANSPONDER_PROVIDER_COUNT; i++) {
            sbufWriteU8(dst, transponderRequirements[i].provider);
            sbufWriteU8(dst, transponderRequirements[i].dataLength);
        }

        uint8_t provider = transponderConfig()->provider;
        sbufWriteU8(dst, provider);

        if (provider) {
            uint8_t requirementIndex = provider - 1;
            uint8_t providerDataLength = transponderRequirements[requirementIndex].dataLength;

            for (unsigned int i = 0; i < providerDataLength; i++) {
                sbufWriteU8(dst, transponderConfig()->data[i]);
            }
        }
#else
        sbufWriteU8(dst, 0); // no providers
#endif
        break;
    }

#if defined(USE_OSD)
    case MSP_OSD_CONFIG: {
#define OSD_FLAGS_OSD_FEATURE           (1 << 0)
//#define OSD_FLAGS_OSD_SLAVE             (1 << 1)
#define OSD_FLAGS_OSD_HARDWARE_FB_OSD   (1 << 2) // was OSD_FLAGS_RESERVED_1
#define OSD_FLAGS_OSD_HARDWARE_FRSKYOSD (1 << 3)
#define OSD_FLAGS_OSD_HARDWARE_MAX_7456 (1 << 4)
#define OSD_FLAGS_OSD_DEVICE_DETECTED   (1 << 5)
#define OSD_FLAGS_OSD_MSP_DEVICE        (1 << 6)
#define OSD_FLAGS_OSD_HARDWARE_AIRBOT_THEIA_OSD (1 << 7)

        // HD VTXs are served the MSP API 1.46 layout, see mspSrcIsVtxPort()
        const bool legacyLayout = mspSrcIsVtxPort(srcDesc);
        const uint8_t itemCount = legacyLayout ? OSD_ITEM_COUNT_API_1_46 : OSD_ITEM_COUNT;

        uint8_t osdFlags = 0;

        osdFlags |= OSD_FLAGS_OSD_FEATURE;

        osdDisplayPortDevice_e deviceType;
        displayPort_t *osdDisplayPort = osdGetDisplayPort(&deviceType);
        bool displayIsReady = osdDisplayPort && displayCheckReady(osdDisplayPort, true);
        switch (deviceType) {
        case OSD_DISPLAYPORT_DEVICE_MAX7456:
            osdFlags |= OSD_FLAGS_OSD_HARDWARE_MAX_7456;
            if (displayIsReady) {
                osdFlags |= OSD_FLAGS_OSD_DEVICE_DETECTED;
            }

            break;
        case OSD_DISPLAYPORT_DEVICE_FRSKYOSD:
            osdFlags |= OSD_FLAGS_OSD_HARDWARE_FRSKYOSD;
            if (displayIsReady) {
                osdFlags |= OSD_FLAGS_OSD_DEVICE_DETECTED;
            }

            break;
        case OSD_DISPLAYPORT_DEVICE_MSP:
            osdFlags |= OSD_FLAGS_OSD_MSP_DEVICE
#ifdef USE_MSP_DISPLAYPORT_FONT
                        | OSD_FLAGS_OSD_HARDWARE_AIRBOT_THEIA_OSD
#endif
            ;
            if (displayIsReady) {
                osdFlags |= OSD_FLAGS_OSD_DEVICE_DETECTED;
            }

            break;
#if ENABLE_FB_OSD
        case OSD_DISPLAYPORT_DEVICE_FBOSD:
            osdFlags |= OSD_FLAGS_OSD_HARDWARE_FB_OSD;
            if (displayIsReady) {
                osdFlags |= OSD_FLAGS_OSD_DEVICE_DETECTED;
            }

            break;
#endif
        default:
            break;
        }

        sbufWriteU8(dst, osdFlags);

#ifdef USE_OSD_SD
        // send video system (AUTO/PAL/NTSC/HD)
        sbufWriteU8(dst, vcdProfile()->video_system);
#else
        sbufWriteU8(dst, VIDEO_SYSTEM_HD);
#endif // USE_OSD_SD

        // OSD specific, not applicable to OSD slaves.

        // Configuration
        sbufWriteU8(dst, osdConfig()->units);

        // Alarms
        sbufWriteU8(dst, osdConfig()->rssi_alarm);
        sbufWriteU16(dst, osdConfig()->cap_alarm);

        // Reuse old timer alarm (U16) as OSD_ITEM_COUNT
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, itemCount);

        sbufWriteU16(dst, osdConfig()->alt_alarm);

        // Element position and visibility
        for (int i = 0; i < itemCount; i++) {
            sbufWriteU16(dst, osdElementConfig()->item_pos[i]);
        }

        // Post flight statistics
        sbufWriteU8(dst, OSD_STAT_COUNT);
        for (int i = 0; i < OSD_STAT_COUNT; i++ ) {
            sbufWriteU8(dst, osdStatGetState(i));
        }

        // Timers
        sbufWriteU8(dst, OSD_TIMER_COUNT);
        for (int i = 0; i < OSD_TIMER_COUNT; i++) {
            sbufWriteU16(dst, osdConfig()->timers[i]);
        }

        // Enabled warnings
        // Send low word first for backwards compatibility (API < 1.41)
        sbufWriteU16(dst, (uint16_t)(osdConfig()->enabledWarnings & 0xFFFF));
        // API >= 1.41
        // Send the warnings count and 32bit enabled warnings flags.
        // Add currently active OSD profile (0 indicates OSD profiles not available).
        // Add OSD stick overlay mode (0 indicates OSD stick overlay not available).
        sbufWriteU8(dst, OSD_WARNING_COUNT);
        sbufWriteU32(dst, osdConfig()->enabledWarnings);

#ifdef USE_OSD_PROFILES
        sbufWriteU8(dst, OSD_PROFILE_COUNT);            // available profiles
        sbufWriteU8(dst, osdConfig()->osdProfileIndex); // selected profile
#else
        // If the feature is not available there is only 1 profile and it's always selected
        sbufWriteU8(dst, 1);
        sbufWriteU8(dst, 1);
#endif // USE_OSD_PROFILES

#ifdef USE_OSD_STICK_OVERLAY
        sbufWriteU8(dst, osdConfig()->overlay_radio_mode);
#else
        sbufWriteU8(dst, 0);
#endif // USE_OSD_STICK_OVERLAY

        // API >= 1.43
        // Add the camera frame element width/height
        sbufWriteU8(dst, osdConfig()->camera_frame_width);
        sbufWriteU8(dst, osdConfig()->camera_frame_height);

        // API >= 1.46
        sbufWriteU16(dst, osdConfig()->link_quality_alarm);

        if (!legacyLayout) {
            // API >= 1.47
            sbufWriteU16(dst, osdConfig()->rssi_dbm_alarm);
        }

        break;
    }
#endif // USE_OSD

    case MSP_OSD_CANVAS: {
#ifdef USE_OSD
        sbufWriteU8(dst, osdConfig()->canvas_cols);
        sbufWriteU8(dst, osdConfig()->canvas_rows);
#endif
        break;
    }

    default:
        return false;
    }
    return true;
}

RAM_CODE static bool mspProcessOutCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *dst)
{
    bool unsupportedCommand = false;

#if !defined(USE_VTX_COMMON) || !defined(USE_VTX_MSP)
    UNUSED(srcDesc);
#endif

    switch (cmdMSP) {
    case MSP_STATUS_EX:
    case MSP_STATUS: {
        boxBitmask_t flightModeFlags;
        const int flagBits = packFlightModeFlags(&flightModeFlags);

        sbufWriteU16(dst, getTaskDeltaTimeUs(TASK_PID));
#ifdef USE_I2C
        sbufWriteU16(dst, i2cGetErrorCounter());
#else
        sbufWriteU16(dst, 0);
#endif
        sbufWriteU16(dst, sensors(SENSOR_ACC) | sensors(SENSOR_BARO) << 1 | sensors(SENSOR_MAG) << 2 | sensors(SENSOR_GPS) << 3 | sensors(SENSOR_RANGEFINDER) << 4 | sensors(SENSOR_GYRO) << 5 | sensors(SENSOR_OPTICALFLOW) << 6 | sensors(SENSOR_PITOT) << 7);
        sbufWriteData(dst, &flightModeFlags, 4);        // unconditional part of flags, first 32 bits
        sbufWriteU8(dst, getCurrentPidProfileIndex());
        sbufWriteU16(dst, constrain(getAverageSystemLoadPercent(), 0, LOAD_PERCENTAGE_ONE));
        if (cmdMSP == MSP_STATUS_EX) {
            sbufWriteU8(dst, PID_PROFILE_COUNT);
            sbufWriteU8(dst, getCurrentControlRateProfileIndex());
        } else {  // MSP_STATUS
            sbufWriteU16(dst, 0); // gyro cycle time
        }

        // write flightModeFlags header. Lowest 4 bits contain number of bytes that follow
        // header is emited even when all bits fit into 32 bits to allow future extension
        int byteCount = (flagBits - 32 + 7) / 8;        // 32 already stored, round up
        byteCount = constrain(byteCount, 0, 15);        // limit to 16 bytes (128 bits)
        sbufWriteU8(dst, byteCount);
        sbufWriteData(dst, ((uint8_t*)&flightModeFlags) + 4, byteCount);

        // Write arming disable flags
        // 1 byte, flag count
        sbufWriteU8(dst, ARMING_DISABLE_FLAGS_COUNT);
        // 4 bytes, flags
        const uint32_t armingDisableFlags = getArmingDisableFlags();
        sbufWriteU32(dst, armingDisableFlags);

        // config state flags - bits to indicate the state of the configuration, reboot required, etc.
        // other flags can be added as needed
        sbufWriteU8(dst, (getRebootRequired() << 0));

        // Added in API version 1.46
        // Write CPU temp
#ifdef USE_ADC_INTERNAL
        sbufWriteU16(dst, getCoreTemperatureCelsius());
#else
        sbufWriteU16(dst, 0);
#endif
        sbufWriteU8(dst, CONTROL_RATE_PROFILE_COUNT);

        // Added in API version 1.48
        sbufWriteU8(dst, BATTERY_PROFILE_COUNT);
        sbufWriteU8(dst, getCurrentBatteryProfileIndex());

        // PSAS
#if ENABLE_PSAS
        sbufWriteU8(dst, PSAS_PROFILE_COUNT);
        sbufWriteU8(dst, getCurrentPsasProfileIndex());
#endif
        break;
    }

    case MSP_RAW_IMU: {
        for (int i = 0; i < 3; i++) {
#if defined(USE_ACC)
            sbufWriteU16(dst, lrintf(acc.accADC.v[i]));
#else
            sbufWriteU16(dst, 0);
#endif
        }
        for (int i = 0; i < 3; i++) {
            sbufWriteU16(dst, gyroRateDps(i));
        }
        for (int i = 0; i < 3; i++) {
#if defined(USE_MAG)
            sbufWriteU16(dst, lrintf(mag.magADC.v[i]));
#else
            sbufWriteU16(dst, 0);
#endif
        }
        break;
    }

case MSP_NAME:
        sbufWriteString(dst, pilotConfig()->craftName);
        break;

#ifdef USE_SERVOS
    case MSP_SERVO:
        sbufWriteData(dst, &servo, MAX_SUPPORTED_SERVOS * 2);
        break;
    case MSP_SERVO_CONFIGURATIONS:
        for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            sbufWriteU16(dst, servoParams(i)->min);
            sbufWriteU16(dst, servoParams(i)->max);
            sbufWriteU16(dst, servoParams(i)->middle);
            sbufWriteU8(dst, servoParams(i)->rate);
            sbufWriteU8(dst, servoParams(i)->forwardFromChannel);
            sbufWriteU32(dst, servoParams(i)->reversedSources);
        }
        break;

    case MSP_SERVO_MIX_RULES:
        for (int i = 0; i < MAX_SERVO_RULES; i++) {
            sbufWriteU8(dst, customServoMixers(i)->targetChannel);
            sbufWriteU8(dst, customServoMixers(i)->inputSource);
            sbufWriteU8(dst, customServoMixers(i)->rate);
            sbufWriteU8(dst, customServoMixers(i)->speed);
            sbufWriteU8(dst, customServoMixers(i)->min);
            sbufWriteU8(dst, customServoMixers(i)->max);
            sbufWriteU8(dst, customServoMixers(i)->box);
        }
        break;
#endif

    case MSP_MOTOR:
        for (unsigned i = 0; i < 8; i++) {
#ifdef USE_MOTOR
            if (!motorIsEnabled() || i >= MAX_SUPPORTED_MOTORS || !motorIsMotorEnabled(i)) {
                sbufWriteU16(dst, 0);
                continue;
            }

            sbufWriteU16(dst, motorConvertToExternal(motor[i]));
#else
            sbufWriteU16(dst, 0);
#endif
        }
        break;

    // Added in API version 1.42
    case MSP_MOTOR_TELEMETRY:
        sbufWriteU8(dst, getMotorCount());
        for (unsigned i = 0; i < getMotorCount(); i++) {
            int rpm = 0;
            uint16_t invalidPct = 0;
            uint8_t escTemperature = 0;  // degrees celcius
            uint16_t escVoltage = 0;     // 0.01V per unit
            uint16_t escCurrent = 0;     // 0.01A per unit
            uint16_t escConsumption = 0; // mAh

            bool rpmDataAvailable = false;

#ifdef USE_DSHOT_TELEMETRY
            if (useDshotTelemetry) {
                rpm = lrintf(getDshotRpm(i));
                rpmDataAvailable = true;
                invalidPct = 10000; // 100.00%

#ifdef USE_DSHOT_TELEMETRY_STATS
                if (isDshotMotorTelemetryActive(i)) {
                    invalidPct = getDshotTelemetryMotorInvalidPercent(i);
                }
#endif

                // Provide extended dshot telemetry
                if ((dshotTelemetryState.motorState[i].telemetryTypes & DSHOT_EXTENDED_TELEMETRY_MASK) != 0) {
                    // Temperature Celsius [0, 1, ..., 255] in degree Celsius, just like Blheli_32 and KISS
                    if ((dshotTelemetryState.motorState[i].telemetryTypes & (1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE)) != 0) {
                        escTemperature = dshotTelemetryState.motorState[i].telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE];
                    }

                    // Current -> 0-255A step 1A
                    if ((dshotTelemetryState.motorState[i].telemetryTypes & (1 << DSHOT_TELEMETRY_TYPE_CURRENT)) != 0) {
                        escCurrent = dshotTelemetryState.motorState[i].telemetryData[DSHOT_TELEMETRY_TYPE_CURRENT];
                    }

                    // Voltage -> 0-63,75V step 0,25V
                    if ((dshotTelemetryState.motorState[i].telemetryTypes & (1 << DSHOT_TELEMETRY_TYPE_VOLTAGE)) != 0) {
                        escVoltage = dshotTelemetryState.motorState[i].telemetryData[DSHOT_TELEMETRY_TYPE_VOLTAGE] >> 2;
                    }
                }
            }
#endif

#ifdef USE_ESC_SENSOR
            if (featureIsEnabled(FEATURE_ESC_SENSOR)) {
                escSensorData_t *escData = getEscSensorData(i);
                if (!rpmDataAvailable) {  // We want DSHOT telemetry RPM data (if available) to have precedence
                    rpm = lrintf(erpmToRpm(escData->rpm));
                    rpmDataAvailable = true;
                }
                escTemperature = escData->temperature;
                escVoltage = escData->voltage;
                escCurrent = escData->current;
                escConsumption = escData->consumption;
            }
#endif

            sbufWriteU32(dst, (rpmDataAvailable ? rpm : 0));
            sbufWriteU16(dst, invalidPct);
            sbufWriteU8(dst, escTemperature);
            sbufWriteU16(dst, escVoltage);
            sbufWriteU16(dst, escCurrent);
            sbufWriteU16(dst, escConsumption);
        }
        break;

    case MSP2_MOTOR_OUTPUT_REORDERING:
        {
            sbufWriteU8(dst, MAX_SUPPORTED_MOTORS);

            for (unsigned i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
                sbufWriteU8(dst, motorConfig()->dev.motorOutputReordering[i]);
            }
        }
        break;

#ifdef USE_VTX_COMMON
    case MSP2_GET_VTX_DEVICE_STATUS: {
        const vtxDevice_t *vtxDevice = vtxCommonDevice();
        vtxCommonSerializeDeviceStatus(vtxDevice, dst);
        break;
    }
#endif

#ifdef USE_OSD
    case MSP2_GET_OSD_WARNINGS: {
        bool isBlinking;
        uint8_t displayAttr;
        char warningsBuffer[OSD_WARNINGS_MAX_SIZE + 1];

        renderOsdWarning(warningsBuffer, &isBlinking, &displayAttr);

        if (isBlinking) {
            displayAttr |= DISPLAYPORT_BLINK;
        }
        sbufWriteU8(dst, displayAttr);  // see displayPortSeverity_e
        sbufWritePString(dst, warningsBuffer);

        break;
    }
#endif

    case MSP_RC:
        for (int i = 0; i < rxRuntimeState.channelCount; i++) {
            sbufWriteU16(dst, rcNormToUs(rcGetChannel(i)));
        }
        break;

    case MSP_ATTITUDE:
        sbufWriteU16(dst, attitude.values.roll);
        sbufWriteU16(dst, attitude.values.pitch);
        sbufWriteU16(dst, DECIDEGREES_TO_DEGREES(attitude.values.yaw));
        break;

    case MSP_ATTITUDE_QUATERNION: {
        const float q_scale = 0x7FFF;
        // Create temporary int16_t variables
        int16_t w = lrintf(imuAttitudeQuaternion.w * q_scale);
        int16_t x = lrintf(imuAttitudeQuaternion.x * q_scale);
        int16_t y = lrintf(imuAttitudeQuaternion.y * q_scale);
        int16_t z = lrintf(imuAttitudeQuaternion.z * q_scale);
        // Write their bit representation as uint16_t
        sbufWriteU16(dst, *(uint16_t*)&w);
        sbufWriteU16(dst, *(uint16_t*)&x);
        sbufWriteU16(dst, *(uint16_t*)&y);
        sbufWriteU16(dst, *(uint16_t*)&z);
        break;
    }
#if ENABLE_PSAS
    case MSP_PSAS_CONFIG:
        sbufWriteU8(dst, currentPsasProfile->psas_stick_gain[0]);
        sbufWriteU8(dst, currentPsasProfile->psas_stick_gain[1]);
        sbufWriteU8(dst, currentPsasProfile->psas_stick_gain[2]);
        sbufWriteU16(dst, currentPsasProfile->psas_damping_gain[0]);
        sbufWriteU16(dst, currentPsasProfile->psas_damping_gain[1]);
        sbufWriteU16(dst, currentPsasProfile->psas_damping_gain[2]);
        sbufWriteU16(dst, currentPsasProfile->psas_pitch_damping_filter_freq);
        sbufWriteU8(dst, currentPsasProfile->psas_accel_z_filter_freq);
        sbufWriteU16(dst, currentPsasProfile->psas_pitch_stability_gain);
        sbufWriteU16(dst, currentPsasProfile->psas_pitch_accel_p_gain);
        sbufWriteU8(dst, currentPsasProfile->psas_pitch_accel_i_gain);
        sbufWriteU8(dst, currentPsasProfile->psas_pitch_accel_max);
        sbufWriteU8(dst, currentPsasProfile->psas_pitch_accel_min);
        sbufWriteU16(dst, currentPsasProfile->psas_yaw_damping_filter_freq);
        sbufWriteU8(dst, currentPsasProfile->psas_accel_y_filter_freq);
        sbufWriteU16(dst, currentPsasProfile->psas_yaw_stability_gain);
        sbufWriteU16(dst, currentPsasProfile->psas_wing_load);
        sbufWriteU16(dst, currentPsasProfile->psas_air_density);
        sbufWriteU8(dst, currentPsasProfile->psas_lift_c_limit);
        sbufWriteU8(dst, currentPsasProfile->psas_aoa_limiter_gain);
        sbufWriteU8(dst, currentPsasProfile->psas_lift_coef_filter_freq);
        sbufWriteU8(dst, currentPsasProfile->psas_aoa_limiter_forecast_time);
        sbufWriteU8(dst, currentPsasProfile->psas_aoa_limiter_tau_return);
        sbufWriteU16(dst, currentPsasProfile->psas_servo_time);
        sbufWriteU8(dst, currentPsasProfile->psas_roll_yaw_clift_start);
        sbufWriteU8(dst, currentPsasProfile->psas_roll_yaw_clift_stop);
        sbufWriteU8(dst, currentPsasProfile->psas_roll_to_yaw_link);
        sbufWriteU8(dst, currentPsasProfile->psas_speed_curve_enabled_mask);
        sbufWriteU8(dst, currentPsasProfile->psas_speed_optimum_vref);
        sbufWriteU8(dst, currentPsasProfile->psas_speed_main_curve_power);
        sbufWriteU8(dst, currentPsasProfile->psas_speed_roll_stick_curve_power);
        sbufWriteU16(dst, currentPsasProfile->psas_speed_main_curve_min);
        sbufWriteU16(dst, currentPsasProfile->psas_speed_main_curve_max);
        sbufWriteU16(dst, currentPsasProfile->psas_speed_stick_curve_min);
        sbufWriteU16(dst, currentPsasProfile->psas_speed_stick_curve_max);
        sbufWriteU8(dst, currentPsasProfile->psas_speed_curve_mode);
        sbufWriteU8(dst, currentPsasProfile->psas_trim_enabled_mask);
        sbufWriteU8(dst, currentPsasProfile->psas_trim_deadband);
        sbufWriteU16(dst, currentPsasProfile->psas_trim_lowpass_time);
        sbufWriteU8(dst, currentPsasProfile->psas_trim_rate);
        sbufWriteU8(dst, currentPsasProfile->psas_trim_limit);
        sbufWriteU16(dst, currentPsasProfile->psas_trim_tau_reset);
        sbufWriteU8(dst, (uint8_t)currentPsasProfile->psas_trim_neutral[0]);
        sbufWriteU8(dst, (uint8_t)currentPsasProfile->psas_trim_neutral[1]);
        sbufWriteU8(dst, (uint8_t)currentPsasProfile->psas_trim_neutral[2]);
        sbufWriteU8(dst, (uint8_t)currentPsasProfile->psas_trim_entry_mode);
        break;
#endif
    case MSP_ALTITUDE:
        sbufWriteU32(dst, getEstimatedAltitudeCm());
#ifdef USE_VARIO
        sbufWriteU16(dst, getEstimatedVario());
#else
        sbufWriteU16(dst, 0);
#endif
        break;

    case MSP_SONAR_ALTITUDE:
#if defined(USE_RANGEFINDER)
        sbufWriteU32(dst, rangefinderGetLatestAltitude());
#else
        sbufWriteU32(dst, 0);
#endif
        break;

    case MSP_BOARD_ALIGNMENT_CONFIG:
        sbufWriteU16(dst, boardAlignment()->rollDegrees);
        sbufWriteU16(dst, boardAlignment()->pitchDegrees);
        sbufWriteU16(dst, boardAlignment()->yawDegrees);
        break;

    case MSP_ARMING_CONFIG:
        sbufWriteU8(dst, armingConfig()->auto_disarm_delay);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, imuConfig()->small_angle);
        sbufWriteU8(dst, armingConfig()->gyro_cal_on_first_arm);
        break;

    case MSP_RC_TUNING:
        sbufWriteU8(dst, currentControlRateProfile->rcRates[FD_ROLL]);
        sbufWriteU8(dst, currentControlRateProfile->rcExpo[FD_ROLL]);
        for (int i = 0 ; i < 3; i++) {
            sbufWriteU8(dst, currentControlRateProfile->rates[i]); // R,P,Y see flight_dynamics_index_t
        }
        sbufWriteU8(dst, 0);   // was currentControlRateProfile->tpa_rate
        sbufWriteU8(dst, currentControlRateProfile->thrMid8);
        sbufWriteU8(dst, currentControlRateProfile->thrExpo8);
        sbufWriteU16(dst, 0);   // was currentControlRateProfile->tpa_breakpoint
        sbufWriteU8(dst, currentControlRateProfile->rcExpo[FD_YAW]);
        sbufWriteU8(dst, currentControlRateProfile->rcRates[FD_YAW]);
        sbufWriteU8(dst, currentControlRateProfile->rcRates[FD_PITCH]);
        sbufWriteU8(dst, currentControlRateProfile->rcExpo[FD_PITCH]);

        // added in 1.41
        sbufWriteU8(dst, currentControlRateProfile->throttle_limit_type);
        sbufWriteU8(dst, currentControlRateProfile->throttle_limit_percent);

        // added in 1.42
        sbufWriteU16(dst, currentControlRateProfile->rate_limit[FD_ROLL]);
        sbufWriteU16(dst, currentControlRateProfile->rate_limit[FD_PITCH]);
        sbufWriteU16(dst, currentControlRateProfile->rate_limit[FD_YAW]);

        // added in 1.43
        sbufWriteU8(dst, currentControlRateProfile->rates_type);

        // added in 1.47
        sbufWriteU8(dst, currentControlRateProfile->thrHover8);

        break;

    case MSP_PID:
        for (int i = 0; i < PID_ITEM_COUNT; i++) {
            sbufWriteU8(dst, currentPidProfile->pid[i].P);
            sbufWriteU8(dst, currentPidProfile->pid[i].I);
            sbufWriteU8(dst, currentPidProfile->pid[i].D);
        }
        break;

    case MSP_PIDNAMES:
        for (const char *c = pidNames; *c; c++) {
            sbufWriteU8(dst, *c);
        }
        break;

    case MSP_PID_CONTROLLER:
        sbufWriteU8(dst, PID_CONTROLLER_BETAFLIGHT);
        break;

    case MSP_MODE_RANGES:
        for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            const modeActivationCondition_t *mac = modeActivationConditions(i);
            const box_t *box = findBoxByBoxId(mac->modeId);
            sbufWriteU8(dst, box->permanentId);
            sbufWriteU8(dst, mac->auxChannelIndex);
            sbufWriteU8(dst, mac->range.startStep);
            sbufWriteU8(dst, mac->range.endStep);
        }
        break;

    case MSP_MODE_RANGES_EXTRA:
        sbufWriteU8(dst, MAX_MODE_ACTIVATION_CONDITION_COUNT);          // prepend number of EXTRAs array elements

        for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            const modeActivationCondition_t *mac = modeActivationConditions(i);
            const box_t *box = findBoxByBoxId(mac->modeId);
            const box_t *linkedBox = findBoxByBoxId(mac->linkedTo);
            sbufWriteU8(dst, box->permanentId);     // each element is aligned with MODE_RANGES by the permanentId
            sbufWriteU8(dst, mac->modeLogic);
            sbufWriteU8(dst, linkedBox->permanentId);
        }
        break;

    case MSP_ADJUSTMENT_RANGES:
        for (int i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
            const adjustmentRange_t *adjRange = adjustmentRanges(i);
            sbufWriteU8(dst, 0); // was adjRange->adjustmentIndex
            sbufWriteU8(dst, adjRange->auxChannelIndex);
            sbufWriteU8(dst, adjRange->range.startStep);
            sbufWriteU8(dst, adjRange->range.endStep);
            sbufWriteU8(dst, adjRange->adjustmentConfig);
            sbufWriteU8(dst, adjRange->auxSwitchChannelIndex);
            sbufWriteU16(dst, adjRange->adjustmentCenter);
            sbufWriteU16(dst, adjRange->adjustmentScale);
        }
        break;

    case MSP_MOTOR_CONFIG:
        sbufWriteU16(dst, 0); // was minthrottle until after 4.5
        sbufWriteU16(dst, motorConfig()->maxthrottle);
        sbufWriteU16(dst, motorConfig()->mincommand);

        // API 1.42
        sbufWriteU8(dst, getMotorCount());
        sbufWriteU8(dst, motorConfig()->motorPoleCount);
#ifdef USE_DSHOT_TELEMETRY
        sbufWriteU8(dst, isDshotTelemetryConfigured());
#else
        sbufWriteU8(dst, 0);
#endif

#ifdef USE_ESC_SENSOR
        sbufWriteU8(dst, featureIsEnabled(FEATURE_ESC_SENSOR)); // ESC sensor available
#else
        sbufWriteU8(dst, 0);
#endif

        // API 1.49
        sbufWriteU16(dst, motorConfig()->kv);
        break;

#ifdef USE_MAG
    case MSP_COMPASS_CONFIG:
        sbufWriteU16(dst, imuConfig()->mag_declination);
        break;
#endif
    // Deprecated in favor of MSP_MOTOR_TELEMETY as of API version 1.42
    // Used by DJI FPV
    case MSP_ESC_SENSOR_DATA:
#if defined(USE_ESC_SENSOR)
        if (featureIsEnabled(FEATURE_ESC_SENSOR)) {
            sbufWriteU8(dst, getMotorCount());
            for (int i = 0; i < getMotorCount(); i++) {
                const escSensorData_t *escData = getEscSensorData(i);
                sbufWriteU8(dst, escData->temperature);
                sbufWriteU16(dst, escData->rpm);
            }
        } else
#endif
#if defined(USE_DSHOT_TELEMETRY)
        if (useDshotTelemetry) {
            sbufWriteU8(dst, getMotorCount());
            for (int i = 0; i < getMotorCount(); i++) {
                sbufWriteU8(dst, dshotTelemetryState.motorState[i].telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE]);
                sbufWriteU16(dst, lrintf(getDshotRpm(i)));
            }
        }
        else
#endif
        {
            unsupportedCommand = true;
        }

        break;

#ifdef USE_GPS
    case MSP_GPS_CONFIG:
        sbufWriteU8(dst, gpsConfig()->provider);
        sbufWriteU8(dst, gpsConfig()->sbasMode);
        sbufWriteU8(dst, gpsConfig()->autoConfig);
        sbufWriteU8(dst, gpsConfig()->autoBaud);
        // Added in API version 1.43
        sbufWriteU8(dst, gpsConfig()->gps_set_home_point_once);
        sbufWriteU8(dst, gpsConfig()->gps_ublox_use_galileo);
        break;

    case MSP_RAW_GPS:
        sbufWriteU8(dst, STATE(GPS_FIX));
        sbufWriteU8(dst, gpsSol.numSat);
        sbufWriteU32(dst, gpsSol.llh.lat);
        sbufWriteU32(dst, gpsSol.llh.lon);
        sbufWriteU16(dst, (uint16_t)constrain(gpsSol.llh.altCm / 100, 0, UINT16_MAX)); // alt changed from 1m to 0.01m per lsb since MSP API 1.39 by RTH. To maintain backwards compatibility compensate to 1m per lsb in MSP again.
        sbufWriteU16(dst, gpsSol.groundSpeed);
        sbufWriteU16(dst, gpsSol.groundCourse);
        // Added in API version 1.44
        sbufWriteU16(dst, gpsSol.dop.pdop);
        // Added in API version 1.49
        sbufWriteU16(dst, gpsSol.dop.hdop);
        sbufWriteU16(dst, gpsSol.dop.vdop);
        sbufWriteU8(dst, gpsSol.numSatInView);
        break;

    case MSP_COMP_GPS:
        sbufWriteU16(dst, GPS_distanceToHome);
        sbufWriteU16(dst, GPS_directionToHome / 10); // resolution increased in Betaflight 4.4 by factor of 10, this maintains backwards compatibility for DJI OSD
        sbufWriteU8(dst, GPS_update & 1);
        break;

    case MSP_GPSSVINFO:
        sbufWriteU8(dst, GPS_numCh);
        for (int i = 0; i < GPS_numCh; i++) {
           sbufWriteU8(dst, GPS_svinfo[i].chn);
           sbufWriteU8(dst, GPS_svinfo[i].svid);
           sbufWriteU8(dst, GPS_svinfo[i].quality);
           sbufWriteU8(dst, GPS_svinfo[i].cno);
        }
        break;

#ifdef USE_GPS_RESCUE
#ifndef USE_WING
    case MSP_GPS_RESCUE:
        sbufWriteU16(dst, autopilotConfig()->maxAngle);
        sbufWriteU16(dst, gpsRescueConfig()->returnAltitudeM);
        sbufWriteU16(dst, gpsRescueConfig()->descentDistanceM);
        sbufWriteU16(dst, gpsRescueConfig()->groundSpeedCmS);
        sbufWriteU16(dst, autopilotConfig()->throttleMin);
        sbufWriteU16(dst, autopilotConfig()->throttleMax);
        sbufWriteU16(dst, autopilotConfig()->hoverThrottle);
        sbufWriteU8(dst,  gpsRescueConfig()->sanityChecks);
        sbufWriteU8(dst,  gpsRescueConfig()->minSats);

        // Added in API version 1.43
        sbufWriteU16(dst, gpsRescueConfig()->ascendRate);
        sbufWriteU16(dst, gpsRescueConfig()->descendRate);
        sbufWriteU8(dst, gpsRescueConfig()->allowArmingWithoutFix);
        sbufWriteU8(dst, gpsRescueConfig()->altitudeMode);
        // Added in API version 1.44
        sbufWriteU16(dst, gpsRescueConfig()->minStartDistM);
        // Added in API version 1.46
        sbufWriteU16(dst, gpsRescueConfig()->initialClimbM);
        break;

    case MSP_GPS_RESCUE_PIDS:
        sbufWriteU16(dst, autopilotConfig()->altitudeP);
        sbufWriteU16(dst, autopilotConfig()->altitudeI);
        sbufWriteU16(dst, autopilotConfig()->altitudeD);
        // altitude_F not implemented yet
        sbufWriteU16(dst, autopilotConfig()->positionP);
        sbufWriteU16(dst, autopilotConfig()->positionI);
        sbufWriteU16(dst, autopilotConfig()->positionD);
        sbufWriteU16(dst, 0); // was gps_rescue_yaw_p
        break;
#endif // !USE_WING
#endif
#endif

#if defined(USE_ACC)
    case MSP_ACC_TRIM:
        sbufWriteU16(dst, accelerometerConfig()->accelerometerTrims.values.pitch);
        sbufWriteU16(dst, accelerometerConfig()->accelerometerTrims.values.roll);

        break;
#endif
    case MSP_MIXER_CONFIG:
        sbufWriteU8(dst, mixerConfig()->mixerMode);
        sbufWriteU8(dst, mixerConfig()->yaw_motors_reversed);
        break;

    case MSP_RX_CONFIG:
        sbufWriteU8(dst, rxConfig()->serialrx_provider);
        sbufWriteU16(dst, rxConfig()->maxcheck);
        sbufWriteU16(dst, rxConfig()->midrc);
        sbufWriteU16(dst, rxConfig()->mincheck);
        sbufWriteU8(dst, rxConfig()->spektrum_sat_bind);
        sbufWriteU16(dst, rxConfig()->rx_min_usec);
        sbufWriteU16(dst, rxConfig()->rx_max_usec);
        sbufWriteU8(dst, 0); // not required in API 1.44, was rxConfig()->rcInterpolation
        sbufWriteU8(dst, 0); // not required in API 1.44, was rxConfig()->rcInterpolationInterval
        sbufWriteU16(dst, rxConfig()->airModeActivateThreshold * 10 + 1000);
#ifdef USE_RX_SPI
        sbufWriteU8(dst, rxSpiConfig()->rx_spi_protocol);
        sbufWriteU32(dst, rxSpiConfig()->rx_spi_id);
        sbufWriteU8(dst, rxSpiConfig()->rx_spi_rf_channel_count);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, rxConfig()->fpvCamAngleDegrees);
        sbufWriteU8(dst, 0); // not required in API 1.44, was rxConfig()->rcSmoothingChannels
#if defined(USE_RC_SMOOTHING_FILTER)
        sbufWriteU8(dst, 0); // not required in API 1.44, was rxConfig()->rc_smoothing_type
        sbufWriteU8(dst, rxConfig()->rc_smoothing_setpoint_cutoff);
        sbufWriteU8(dst, rxConfig()->rc_smoothing_throttle_cutoff); // was rc_smoothing_feedforward_cutoff
        sbufWriteU8(dst, rxConfig()->rc_smoothing_auto_factor_throttle); //, was rxConfig()->rc_smoothing_input_type
        sbufWriteU8(dst, 0); // not required in API 1.44, was rxConfig()->rc_smoothing_derivative_type
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_USB_CDC_HID)
        sbufWriteU8(dst, usbDevConfig()->type);
#else
        sbufWriteU8(dst, 0);
#endif
        // Added in MSP API 1.42
#if defined(USE_RC_SMOOTHING_FILTER)
        sbufWriteU8(dst, rxConfig()->rc_smoothing_auto_factor_rpy);
#else
        sbufWriteU8(dst, 0);
#endif
        // Added in MSP API 1.44
#if defined(USE_RC_SMOOTHING_FILTER)
        sbufWriteU8(dst, rxConfig()->rc_smoothing);
#else
        sbufWriteU8(dst, 0);
#endif

        // Added in MSP API 1.45
#ifdef USE_RX_EXPRESSLRS
        sbufWriteData(dst, rxExpressLrsSpiConfig()->UID, sizeof(rxExpressLrsSpiConfig()->UID));
#else
        uint8_t emptyUid[6];
        memset(emptyUid, 0, sizeof(emptyUid));
        sbufWriteData(dst, &emptyUid, sizeof(emptyUid));
#endif
        // Added in MSP API 1.47
#ifdef USE_RX_EXPRESSLRS
        sbufWriteU8(dst, rxExpressLrsSpiConfig()->modelId);
#else
        sbufWriteU8(dst, 0);
#endif
        break;
    case MSP_FAILSAFE_CONFIG:
        sbufWriteU8(dst, failsafeConfig()->failsafe_delay);
        sbufWriteU8(dst, failsafeConfig()->failsafe_landing_time);
        sbufWriteU16(dst, failsafeConfig()->failsafe_throttle);
        sbufWriteU8(dst, failsafeConfig()->failsafe_switch_mode);
        sbufWriteU16(dst, failsafeConfig()->failsafe_throttle_low_delay);
        sbufWriteU8(dst, failsafeConfig()->failsafe_procedure);
        break;

    case MSP_RXFAIL_CONFIG:
        for (int i = 0; i < rxRuntimeState.channelCount; i++) {
            sbufWriteU8(dst, rxFailsafeChannelConfigs(i)->mode);
            sbufWriteU16(dst, RXFAIL_STEP_TO_CHANNEL_VALUE(rxFailsafeChannelConfigs(i)->step));
        }
        break;

    case MSP_RSSI_CONFIG:
        sbufWriteU8(dst, rxConfig()->rssi_channel);
        break;

    case MSP_RX_MAP:
        sbufWriteData(dst, rxConfig()->rcmap, RX_MAPPABLE_CHANNEL_COUNT);
        break;

    case MSP_CF_SERIAL_CONFIG:
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            const serialPortIdentifier_e identifier = serialPortIdentifiers[i];
            if (!serialIsPortAvailable(identifier)) {
                continue;
            };
            sbufWriteU8(dst, identifier);
            // Assignments live on the feature PGs and are surfaced over the
            // CLI; a zero mask here reads as unassigned on old configurators
            // rather than a view they would try to edit.
            sbufWriteU16(dst, 0);
            mspWritePortBaudRates(dst, identifier);
        }
        break;

    case MSP2_COMMON_SERIAL_CONFIG: {
        uint8_t count = 0;
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            if (serialIsPortAvailable(serialPortIdentifiers[i])) {
                count++;
            }
        }
        sbufWriteU8(dst, count);
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            const serialPortIdentifier_e identifier = serialPortIdentifiers[i];
            if (!serialIsPortAvailable(identifier)) {
                continue;
            };
            sbufWriteU8(dst, identifier);
            sbufWriteU32(dst, 0);
            mspWritePortBaudRates(dst, identifier);
        }
        break;
    }

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_LED_COLORS:
        for (int i = 0; i < LED_CONFIGURABLE_COLOR_COUNT; i++) {
            const hsvColor_t *color = &ledStripStatusModeConfig()->colors[i];
            sbufWriteU16(dst, color->h);
            sbufWriteU8(dst, color->s);
            sbufWriteU8(dst, color->v);
        }
        break;
#endif

#ifdef USE_LED_STRIP
    case MSP_LED_STRIP_CONFIG:
        for (int i = 0; i < LED_STRIP_MAX_LENGTH; i++) {
#ifdef USE_LED_STRIP_STATUS_MODE
            const ledConfig_t *ledConfig = &ledStripStatusModeConfig()->ledConfigs[i];
            sbufWriteU32(dst, *ledConfig);
#else
            sbufWriteU32(dst, 0);
#endif
        }

        // API 1.41 - add indicator for advanced profile support and the current profile selection
        // 0 = basic ledstrip available
        // 1 = advanced ledstrip available
#ifdef USE_LED_STRIP_STATUS_MODE
        sbufWriteU8(dst, 1);   // advanced ledstrip available
#else
        sbufWriteU8(dst, 0);   // only simple ledstrip available
#endif
        sbufWriteU8(dst, ledStripConfig()->ledstrip_profile);
        break;
#endif

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_LED_STRIP_MODECOLOR:
        for (int i = 0; i < LED_MODE_COUNT; i++) {
            for (int j = 0; j < LED_DIRECTION_COUNT; j++) {
                sbufWriteU8(dst, i);
                sbufWriteU8(dst, j);
                sbufWriteU8(dst, ledStripStatusModeConfig()->modeColors[i].color[j]);
            }
        }

        for (int j = 0; j < LED_SPECIAL_COLOR_COUNT; j++) {
            sbufWriteU8(dst, LED_MODE_COUNT);
            sbufWriteU8(dst, j);
            sbufWriteU8(dst, ledStripStatusModeConfig()->specialColors.color[j]);
        }

        sbufWriteU8(dst, LED_AUX_CHANNEL);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, ledStripStatusModeConfig()->ledstrip_aux_channel);
        break;
#endif

    case MSP_DATAFLASH_SUMMARY:
        serializeDataflashSummaryReply(dst);
        break;

    case MSP_BLACKBOX_CONFIG:
#ifdef USE_BLACKBOX
        sbufWriteU8(dst, 1); //Blackbox supported
        sbufWriteU8(dst, blackboxConfig()->device);
        sbufWriteU8(dst, 1); // Rate numerator, not used anymore
        sbufWriteU8(dst, blackboxGetRateDenom());
        sbufWriteU16(dst, blackboxGetPRatio());
        sbufWriteU8(dst, blackboxConfig()->sample_rate);
        // Added in MSP API 1.45
        sbufWriteU32(dst, blackboxConfig()->fields_disabled_mask);
#else
        sbufWriteU8(dst, 0); // Blackbox not supported
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU8(dst, 0);
        // Added in MSP API 1.45
        sbufWriteU32(dst, 0);
#endif
        break;

    case MSP_SDCARD_SUMMARY:
        serializeSDCardSummaryReply(dst);
        break;

    case MSP_MOTOR_3D_CONFIG:
        sbufWriteU16(dst, flight3DConfig()->deadband3d_low);
        sbufWriteU16(dst, flight3DConfig()->deadband3d_high);
        sbufWriteU16(dst, flight3DConfig()->neutral3d);
        break;

    case MSP_RC_DEADBAND:
        sbufWriteU8(dst, rcControlsConfig()->deadband);
        sbufWriteU8(dst, rcControlsConfig()->yaw_deadband);
#ifdef USE_POSITION_HOLD
        sbufWriteU8(dst, posHoldConfig()->deadband);
#else
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU16(dst, flight3DConfig()->deadband3d_throttle);
        break;

    case MSP_SENSOR_ALIGNMENT: {
        uint8_t gyroAlignment = gyroDeviceConfig(firstEnabledGyro())->alignment;
        sbufWriteU8(dst, gyroAlignment);
        sbufWriteU8(dst, gyroAlignment);  // Starting with 4.0 gyro and acc alignment are the same
#if defined(USE_MAG)
        sbufWriteU8(dst, compassConfig()->mag_alignment);
#else
        sbufWriteU8(dst, 0);
#endif

        // API 1.41 - Add multi-gyro indicator, selected gyro, and support for separate gyro 1 & 2 alignment
        sbufWriteU8(dst, getGyroDetectedFlags());
        sbufWriteU8(dst, gyroConfig()->gyro_enabled_bitmask); // deprecates gyro_to_use

#ifdef USE_MAG
        sbufWriteU16(dst, compassConfig()->mag_customAlignment.roll);
        sbufWriteU16(dst, compassConfig()->mag_customAlignment.pitch);
        sbufWriteU16(dst, compassConfig()->mag_customAlignment.yaw);
#else
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
        break;
    }

    case MSP_ADVANCED_CONFIG:
        sbufWriteU8(dst, 1);  // was gyroConfig()->gyro_sync_denom - removed in API 1.43
        sbufWriteU8(dst, pidConfig()->pid_process_denom);
        sbufWriteU8(dst, motorConfig()->dev.useContinuousUpdate);
        sbufWriteU8(dst, motorConfig()->dev.motorProtocol);
        sbufWriteU16(dst, motorConfig()->dev.motorPwmRate);
        sbufWriteU16(dst, motorConfig()->motorIdle);
        sbufWriteU8(dst, 0); // DEPRECATED: gyro_use_32kHz
        sbufWriteU8(dst, motorConfig()->dev.motorInversion);
        sbufWriteU8(dst, 0); // deprecated gyro_to_use
        sbufWriteU8(dst, gyroConfig()->gyro_high_fsr);
        sbufWriteU8(dst, gyroConfig()->gyroMovementCalibrationThreshold);
        sbufWriteU16(dst, gyroConfig()->gyroCalibrationDuration);
        sbufWriteU16(dst, gyroConfig()->gyro_offset_yaw);
        sbufWriteU8(dst, gyroConfig()->checkOverflow);
        //Added in MSP API 1.42
        sbufWriteU8(dst, systemConfig()->debug_mode);
        sbufWriteU8(dst, DEBUG_COUNT);
        break;

    case MSP_FILTER_CONFIG:
        sbufWriteU8(dst, gyroConfig()->gyro_lpf1_static_hz);
        sbufWriteU16(dst, currentPidProfile->dterm_lpf1_static_hz);
        sbufWriteU16(dst, currentPidProfile->yaw_lowpass_hz);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_hz_1);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_cutoff_1);
        sbufWriteU16(dst, currentPidProfile->dterm_notch_hz);
        sbufWriteU16(dst, currentPidProfile->dterm_notch_cutoff);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_hz_2);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_cutoff_2);
        sbufWriteU8(dst, currentPidProfile->dterm_lpf1_type);
        sbufWriteU8(dst, gyroConfig()->gyro_hardware_lpf);
        sbufWriteU8(dst, 0); // DEPRECATED: gyro_32khz_hardware_lpf
        sbufWriteU16(dst, gyroConfig()->gyro_lpf1_static_hz);
        sbufWriteU16(dst, gyroConfig()->gyro_lpf2_static_hz);
        sbufWriteU8(dst, gyroConfig()->gyro_lpf1_type);
        sbufWriteU8(dst, gyroConfig()->gyro_lpf2_type);
        sbufWriteU16(dst, currentPidProfile->dterm_lpf2_static_hz);
        // Added in MSP API 1.41
        sbufWriteU8(dst, currentPidProfile->dterm_lpf2_type);
#if defined(USE_DYN_LPF)
        sbufWriteU16(dst, gyroConfig()->gyro_lpf1_dyn_min_hz);
        sbufWriteU16(dst, gyroConfig()->gyro_lpf1_dyn_max_hz);
        sbufWriteU16(dst, currentPidProfile->dterm_lpf1_dyn_min_hz);
        sbufWriteU16(dst, currentPidProfile->dterm_lpf1_dyn_max_hz);
#else
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
        // Added in MSP API 1.42
#if defined(USE_DYN_NOTCH_FILTER)
        sbufWriteU8(dst, 0);  // DEPRECATED 1.43: dyn_notch_range
        sbufWriteU8(dst, 0);  // DEPRECATED 1.44: dyn_notch_width_percent
        sbufWriteU16(dst, dynNotchConfig()->dyn_notch_q);
        sbufWriteU16(dst, dynNotchConfig()->dyn_notch_min_hz);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
#if defined(USE_RPM_FILTER)
        sbufWriteU8(dst, rpmFilterConfig()->rpm_filter_harmonics);
        sbufWriteU8(dst, rpmFilterConfig()->rpm_filter_min_hz);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_DYN_NOTCH_FILTER)
        // Added in MSP API 1.43
        sbufWriteU16(dst, dynNotchConfig()->dyn_notch_max_hz);
#else
        sbufWriteU16(dst, 0);
#endif
#if defined(USE_DYN_LPF)
        // Added in MSP API 1.44
        sbufWriteU8(dst, currentPidProfile->dterm_lpf1_dyn_expo);
#else
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_DYN_NOTCH_FILTER)
        sbufWriteU8(dst, dynNotchConfig()->dyn_notch_count);
#else
        sbufWriteU8(dst, 0);
#endif
        // Added in MSP API 1.48
#if defined(USE_RPM_FILTER)
        sbufWriteU16(dst, rpmFilterConfig()->rpm_filter_fade_range_hz);
        sbufWriteU16(dst, rpmFilterConfig()->rpm_filter_q);
        for (int i = 0; i < RPM_FILTER_HARMONICS_MAX; i++) {
            sbufWriteU8(dst, rpmFilterConfig()->rpm_filter_weights[i]);
        }
#else
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        for (int i = 0; i < RPM_FILTER_HARMONICS_MAX; i++) {
            sbufWriteU8(dst, 0);
        }
#endif
        break;

    case MSP_PID_ADVANCED:
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0); // was pidProfile.yaw_p_limit
        sbufWriteU8(dst, 0); // reserved
        sbufWriteU8(dst, 0); // was vbatPidCompensation
#if defined(USE_FEEDFORWARD)
        sbufWriteU8(dst, currentPidProfile->feedforward_transition);
#else
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, 0); // was low byte of currentPidProfile->dtermSetpointWeight
        sbufWriteU8(dst, 0); // reserved
        sbufWriteU8(dst, 0); // reserved
        sbufWriteU8(dst, 0); // reserved
        sbufWriteU16(dst, currentPidProfile->rateAccelLimit);
        sbufWriteU16(dst, currentPidProfile->yawRateAccelLimit);
        sbufWriteU8(dst, currentPidProfile->angle_limit);
        sbufWriteU8(dst, 0); // was pidProfile.levelSensitivity
        sbufWriteU16(dst, 0); // was currentPidProfile->itermThrottleThreshold
        sbufWriteU16(dst, currentPidProfile->anti_gravity_gain);
        sbufWriteU16(dst, 0); // was currentPidProfile->dtermSetpointWeight
        sbufWriteU8(dst, currentPidProfile->iterm_rotation);
        sbufWriteU8(dst, 0); // was currentPidProfile->smart_feedforward
#if defined(USE_ITERM_RELAX)
        sbufWriteU8(dst, currentPidProfile->iterm_relax);
        sbufWriteU8(dst, currentPidProfile->iterm_relax_type);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, 0); // was abs_control_gain
#if defined(USE_THROTTLE_BOOST)
        sbufWriteU8(dst, currentPidProfile->throttle_boost);
#else
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_ACRO_TRAINER)
        sbufWriteU8(dst, currentPidProfile->acro_trainer_angle_limit);
#else
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU16(dst, currentPidProfile->pid[PID_ROLL].F);
        sbufWriteU16(dst, currentPidProfile->pid[PID_PITCH].F);
        sbufWriteU16(dst, currentPidProfile->pid[PID_YAW].F);
        sbufWriteU8(dst, 0); // was currentPidProfile->antiGravityMode
#ifdef USE_D_MAX
        sbufWriteU8(dst, currentPidProfile->d_max[PID_ROLL]);
        sbufWriteU8(dst, currentPidProfile->d_max[PID_PITCH]);
        sbufWriteU8(dst, currentPidProfile->d_max[PID_YAW]);
        sbufWriteU8(dst, currentPidProfile->d_max_gain);
        sbufWriteU8(dst, currentPidProfile->d_max_advance);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, 0); // was use_integrated_yaw
        sbufWriteU8(dst, 0); // was integrated_yaw_relax
#if defined(USE_ITERM_RELAX)
        // Added in MSP API 1.42
        sbufWriteU8(dst, currentPidProfile->iterm_relax_cutoff);
#else
        sbufWriteU8(dst, 0);
#endif
        // Added in MSP API 1.43
        sbufWriteU8(dst, currentPidProfile->motor_output_limit);
        sbufWriteU8(dst, currentPidProfile->auto_profile_cell_count);
#if defined(USE_DYN_IDLE)
        sbufWriteU8(dst, currentPidProfile->dyn_idle_min_rpm);
#else
        sbufWriteU8(dst, 0);
#endif
        // Added in MSP API 1.44
#if defined(USE_FEEDFORWARD)
        sbufWriteU8(dst, currentPidProfile->feedforward_averaging);
        sbufWriteU8(dst, currentPidProfile->feedforward_smooth_factor);
        sbufWriteU8(dst, currentPidProfile->feedforward_boost);
        sbufWriteU8(dst, currentPidProfile->feedforward_max_rate_limit);
        sbufWriteU8(dst, currentPidProfile->feedforward_jitter_factor);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_BATTERY_VOLTAGE_SAG_COMPENSATION)
        sbufWriteU8(dst, currentPidProfile->vbat_sag_compensation);
#else
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_THRUST_LINEARIZATION)
        sbufWriteU8(dst, currentPidProfile->thrustLinearization);
#else
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, currentPidProfile->tpa_mode);
        sbufWriteU8(dst, currentPidProfile->tpa_rate);
        sbufWriteU16(dst, currentPidProfile->tpa_breakpoint);   // was currentControlRateProfile->tpa_breakpoint
        break;

    case MSP_SENSOR_CONFIG:
        // use sensorIndex_e index: 0:GyroHardware, 1:AccHardware, 2:BaroHardware, 3:MagHardware, 4:RangefinderHardware 5:OpticalflowHardware
#if defined(USE_ACC)
        sbufWriteU8(dst, accelerometerConfig()->acc_hardware);
#else
        sbufWriteU8(dst, ACC_NONE);
#endif
#ifdef USE_BARO
        sbufWriteU8(dst, barometerConfig()->baro_hardware);
#else
        sbufWriteU8(dst, BARO_NONE);
#endif
#ifdef USE_MAG
        sbufWriteU8(dst, compassConfig()->mag_hardware);
#else
        sbufWriteU8(dst, MAG_NONE);
#endif
        // Added in MSP API 1.46
#ifdef USE_RANGEFINDER
        sbufWriteU8(dst, rangefinderConfig()->rangefinder_hardware);    // no RANGEFINDER_DEFAULT value
#else
        sbufWriteU8(dst, RANGEFINDER_NONE);
#endif

#ifdef USE_OPTICALFLOW
        sbufWriteU8(dst, opticalflowConfig()->opticalflow_hardware);
#else
        sbufWriteU8(dst, OPTICALFLOW_NONE);
#endif
        // Added in MSP API 1.49
#ifdef USE_PITOT
        sbufWriteU8(dst, pitotConfig()->pitot_hardware);
#else
        sbufWriteU8(dst, PITOT_NONE);
#endif
        break;

    // Added in MSP API 1.46
    case MSP2_SENSOR_CONFIG_ACTIVE:

#define SENSOR_NOT_AVAILABLE 0xFF

#if defined(USE_GYRO)
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_GYRO]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
#if defined(USE_ACC)
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_ACC]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
#ifdef USE_BARO
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_BARO]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
#ifdef USE_MAG
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_MAG]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
#ifdef USE_RANGEFINDER
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_RANGEFINDER]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
#ifdef USE_OPTICALFLOW
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_OPTICALFLOW]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
#ifdef USE_PITOT
        sbufWriteU8(dst, detectedSensors[SENSOR_INDEX_PITOT]);
#else
        sbufWriteU8(dst, SENSOR_NOT_AVAILABLE);
#endif
        break;

    case MSP2_GYRO_SENSOR_ACTIVE:
#ifdef USE_GYRO
        sbufWriteU8(dst, GYRO_COUNT);
        for (unsigned i = 0; i < GYRO_COUNT; i++) {
            sbufWriteU8(dst, detectedGyros[i]);
        }
#endif
        break;

#if defined(USE_VTX_COMMON)
    case MSP_VTX_CONFIG: {
        const vtxDevice_t *vtxDevice = vtxCommonDevice();
        unsigned vtxStatus = 0;
        vtxDevType_e vtxType = VTXDEV_UNKNOWN;
        uint8_t deviceIsReady = 0;
        if (vtxDevice) {
            vtxCommonGetStatus(vtxDevice, &vtxStatus);
            vtxType = vtxCommonGetDeviceType(vtxDevice);
            deviceIsReady = vtxCommonDeviceIsReady(vtxDevice) ? 1 : 0;
        }
        sbufWriteU8(dst, vtxType);
        sbufWriteU8(dst, vtxSettingsConfig()->band);
        sbufWriteU8(dst, vtxSettingsConfig()->channel);
        sbufWriteU8(dst, vtxSettingsConfig()->power);
        sbufWriteU8(dst, (vtxStatus & VTX_STATUS_PIT_MODE) ? 1 : 0);
        sbufWriteU16(dst, vtxSettingsConfig()->freq);
        sbufWriteU8(dst, deviceIsReady);
        sbufWriteU8(dst, vtxSettingsConfig()->lowPowerDisarm);

        // API version 1.42
        sbufWriteU16(dst, vtxSettingsConfig()->pitModeFreq);
#ifdef USE_VTX_TABLE
        sbufWriteU8(dst, 1);   // vtxtable is available
        sbufWriteU8(dst, vtxTableConfig()->bands);
        sbufWriteU8(dst, vtxTableConfig()->channels);
        sbufWriteU8(dst, vtxTableConfig()->powerLevels);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
#ifdef USE_VTX_MSP
        setMspVtxDeviceStatusReady(srcDesc);
#endif
        break;
    }
#endif

    case MSP_TX_INFO:
        sbufWriteU8(dst, rssiSource);
        uint8_t rtcDateTimeIsSet = 0;
#ifdef USE_RTC_TIME
        dateTime_t dt;
        if (rtcGetDateTime(&dt)) {
            rtcDateTimeIsSet = 1;
        }
#else
        rtcDateTimeIsSet = RTC_NOT_SUPPORTED;
#endif
        sbufWriteU8(dst, rtcDateTimeIsSet);
        break;

#ifdef USE_RTC_TIME
    case MSP_RTC: {
        dateTime_t dt;
        if (rtcGetDateTime(&dt)) {
            sbufWriteU16(dst, dt.year);
            sbufWriteU8(dst, dt.month);
            sbufWriteU8(dst, dt.day);
            sbufWriteU8(dst, dt.hours);
            sbufWriteU8(dst, dt.minutes);
            sbufWriteU8(dst, dt.seconds);
            sbufWriteU16(dst, dt.millis);
        }
        break;
    }
#endif

    case MSP_WING: {
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            sbufWriteU8(dst, currentPidProfile->pid[i].S);
        }
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            sbufWriteU16(dst, currentPidProfile->spa_center[i]);
        }
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            sbufWriteU16(dst, currentPidProfile->spa_width[i]);
        }
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            sbufWriteU8(dst, currentPidProfile->spa_mode[i]);
        }
        sbufWriteU8(dst, currentPidProfile->tpa_curve_type);
        sbufWriteU8(dst, currentPidProfile->tpa_curve_stall_throttle);
        sbufWriteU16(dst, currentPidProfile->tpa_curve_pid_thr0);
        sbufWriteU16(dst, currentPidProfile->tpa_curve_pid_thr100);
        sbufWriteU8(dst, (uint8_t)currentPidProfile->tpa_curve_expo);
        sbufWriteU8(dst, currentPidProfile->tpa_speed_type);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_basic_delay);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_basic_gravity);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_adv_prop_pitch);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_adv_mass);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_adv_drag_k);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_adv_thrust);
        sbufWriteU16(dst, currentPidProfile->tpa_speed_max_voltage);
        sbufWriteU16(dst, (uint16_t)currentPidProfile->tpa_speed_pitch_offset);
        sbufWriteU8(dst, currentPidProfile->yaw_type);
        sbufWriteU16(dst, (uint16_t)currentPidProfile->angle_pitch_offset);
        sbufWriteU8(dst, currentPidProfile->speed_curve_vref);
        sbufWriteU8(dst, currentPidProfile->speed_curve_power);
        sbufWriteU16(dst, currentPidProfile->speed_curve_min);
        sbufWriteU16(dst, currentPidProfile->speed_curve_max);
        sbufWriteU8(dst, currentPidProfile->tpa_max_pitot_speed);
        break;
    }

    case MSP_PITOT:
#if defined(USE_PITOT)
        sbufWriteU32(dst, (uint32_t)(int32_t)pitot.airspeed);
        sbufWriteU32(dst, (uint32_t)(int32_t)pitot.diffPressure);
#else
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
#endif
        break;

    default:
        unsupportedCommand = true;
    }
    return !unsupportedCommand;
}

#ifdef USE_SIMPLIFIED_TUNING
// Reads simplified PID tuning values from MSP buffer
RAM_CODE static void readSimplifiedPids(pidProfile_t* pidProfile, sbuf_t *src)
{
    pidProfile->simplified_pids_mode = sbufReadLookupIndex(src, TABLE_SIMPLIFIED_TUNING_PIDS_MODE);
    pidProfile->simplified_master_multiplier = sbufReadU8(src);
    pidProfile->simplified_roll_pitch_ratio = sbufReadU8(src);
    pidProfile->simplified_i_gain = sbufReadU8(src);
    pidProfile->simplified_d_gain = sbufReadU8(src);
    pidProfile->simplified_pi_gain = sbufReadU8(src);
#ifdef USE_D_MAX
    pidProfile->simplified_d_max_gain = sbufReadU8(src);
#else
    sbufReadU8(src);
#endif
    pidProfile->simplified_feedforward_gain = sbufReadU8(src);
    pidProfile->simplified_pitch_pi_gain = sbufReadU8(src);
    sbufReadU32(src); // reserved for future use
    sbufReadU32(src); // reserved for future use
}

// Writes simplified PID tuning values to MSP buffer
RAM_CODE static void writeSimplifiedPids(const pidProfile_t *pidProfile, sbuf_t *dst)
{
    sbufWriteU8(dst, pidProfile->simplified_pids_mode);
    sbufWriteU8(dst, pidProfile->simplified_master_multiplier);
    sbufWriteU8(dst, pidProfile->simplified_roll_pitch_ratio);
    sbufWriteU8(dst, pidProfile->simplified_i_gain);
    sbufWriteU8(dst, pidProfile->simplified_d_gain);
    sbufWriteU8(dst, pidProfile->simplified_pi_gain);
#ifdef USE_D_MAX
    sbufWriteU8(dst, pidProfile->simplified_d_max_gain);
#else
    sbufWriteU8(dst, 0);
#endif
    sbufWriteU8(dst, pidProfile->simplified_feedforward_gain);
    sbufWriteU8(dst, pidProfile->simplified_pitch_pi_gain);
    sbufWriteU32(dst, 0); // reserved for future use
    sbufWriteU32(dst, 0); // reserved for future use
}

// Reads simplified Dterm Filter values from MSP buffer
RAM_CODE static void readSimplifiedDtermFilters(pidProfile_t* pidProfile, sbuf_t *src)
{
    pidProfile->simplified_dterm_filter = sbufReadU8(src);
    pidProfile->simplified_dterm_filter_multiplier = sbufReadU8Constrained(src, SIMPLIFIED_TUNING_FILTERS_MIN, SIMPLIFIED_TUNING_MAX);
    pidProfile->dterm_lpf1_static_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
    pidProfile->dterm_lpf2_static_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
#if defined(USE_DYN_LPF)
    pidProfile->dterm_lpf1_dyn_min_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
    pidProfile->dterm_lpf1_dyn_max_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
#else
    sbufReadU16(src);
    sbufReadU16(src);
#endif
    sbufReadU32(src); // reserved for future use
    sbufReadU32(src); // reserved for future use
}

// Writes simplified Dterm Filter values into MSP buffer
RAM_CODE static void writeSimplifiedDtermFilters(const pidProfile_t* pidProfile, sbuf_t *dst)
{
    sbufWriteU8(dst, pidProfile->simplified_dterm_filter);
    sbufWriteU8(dst, pidProfile->simplified_dterm_filter_multiplier);
    sbufWriteU16(dst, pidProfile->dterm_lpf1_static_hz);
    sbufWriteU16(dst, pidProfile->dterm_lpf2_static_hz);
#if defined(USE_DYN_LPF)
    sbufWriteU16(dst, pidProfile->dterm_lpf1_dyn_min_hz);
    sbufWriteU16(dst, pidProfile->dterm_lpf1_dyn_max_hz);
#else
    sbufWriteU16(dst, 0);
    sbufWriteU16(dst, 0);
#endif
    sbufWriteU32(dst, 0); // reserved for future use
    sbufWriteU32(dst, 0); // reserved for future use
}

// Writes simplified Gyro Filter values from MSP buffer
RAM_CODE static void readSimplifiedGyroFilters(gyroConfig_t *gyroConfig, sbuf_t *src)
{
    gyroConfig->simplified_gyro_filter = sbufReadU8(src);
    gyroConfig->simplified_gyro_filter_multiplier = sbufReadU8Constrained(src, SIMPLIFIED_TUNING_FILTERS_MIN, SIMPLIFIED_TUNING_MAX);
    gyroConfig->gyro_lpf1_static_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
    gyroConfig->gyro_lpf2_static_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
#if defined(USE_DYN_LPF)
    gyroConfig->gyro_lpf1_dyn_min_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
    gyroConfig->gyro_lpf1_dyn_max_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
#else
    sbufReadU16(src);
    sbufReadU16(src);
#endif
    sbufReadU32(src); // reserved for future use
    sbufReadU32(src); // reserved for future use
}

// Writes simplified Gyro Filter values into MSP buffer
RAM_CODE static void writeSimplifiedGyroFilters(const gyroConfig_t *gyroConfig, sbuf_t *dst)
{
    sbufWriteU8(dst, gyroConfig->simplified_gyro_filter);
    sbufWriteU8(dst, gyroConfig->simplified_gyro_filter_multiplier);
    sbufWriteU16(dst, gyroConfig->gyro_lpf1_static_hz);
    sbufWriteU16(dst, gyroConfig->gyro_lpf2_static_hz);
#if defined(USE_DYN_LPF)
    sbufWriteU16(dst, gyroConfig->gyro_lpf1_dyn_min_hz);
    sbufWriteU16(dst, gyroConfig->gyro_lpf1_dyn_max_hz);
#else
    sbufWriteU16(dst, 0);
    sbufWriteU16(dst, 0);
#endif
    sbufWriteU32(dst, 0); // reserved for future use
    sbufWriteU32(dst, 0); // reserved for future use
}

// writes results of simplified PID tuning values to MSP buffer
RAM_CODE static void writePidfs(pidProfile_t* pidProfile, sbuf_t *dst)
{
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        sbufWriteU8(dst, pidProfile->pid[i].P);
        sbufWriteU8(dst, pidProfile->pid[i].I);
        sbufWriteU8(dst, pidProfile->pid[i].D);
        sbufWriteU8(dst, pidProfile->d_max[i]);
        sbufWriteU16(dst, pidProfile->pid[i].F);
    }
}
#endif // USE_SIMPLIFIED_TUNING

static mspResult_e mspFcProcessOutCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn);

RAM_CODE static mspResult_e mspFcProcessOutCommandWithArg(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *src, sbuf_t *dst, mspPostProcessFnPtr *mspPostProcessFn)
{

    switch (cmdMSP) {
    case MSP_BOXNAMES:
        {
            const int page = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            serializeBoxReply(dst, page, &serializeBoxNameFn);
        }
        break;
    case MSP_BOXIDS:
        {
            const int page = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            serializeBoxReply(dst, page, &serializeBoxPermanentIdFn);
        }
        break;
    case MSP_REBOOT: {
        if (!mspRebootIsAllowed()) {
            return MSP_RESULT_ERROR;
        }

        const uint8_t requestedRebootMode = sbufBytesRemaining(src) ? sbufReadU8(src) : MSP_REBOOT_FIRMWARE;
        if (requestedRebootMode >= MSP_REBOOT_COUNT
#if !defined(USE_USB_MSC)
            || requestedRebootMode == MSP_REBOOT_MSC || requestedRebootMode == MSP_REBOOT_MSC_UTC
#endif
#if !defined(USE_FLASH_BOOT_LOADER)
            || requestedRebootMode == MSP_REBOOT_BOOTLOADER_FLASH
#endif
#if !PLATFORM_SUPPORTS_SOFTWARE_BOOTLOADER
            || requestedRebootMode == MSP_REBOOT_BOOTLOADER_ROM || requestedRebootMode == MSP_REBOOT_BOOTLOADER_FLASH
#endif
            ) {
            return MSP_RESULT_ERROR;
        }

        // An invalid request must not overwrite an already scheduled reboot.
        rebootMode = requestedRebootMode;
        sbufWriteU8(dst, rebootMode);

#if defined(USE_USB_MSC)
        if (rebootMode == MSP_REBOOT_MSC) {
            if (mscCheckFilesystemReady()) {
                sbufWriteU8(dst, 1);
            } else {
                sbufWriteU8(dst, 0);

                return MSP_RESULT_ACK;
            }
        }
#endif

#if defined(USE_MSP_OVER_TELEMETRY)
        if (featureIsEnabled(FEATURE_RX_SPI) && srcDesc == getMspTelemetryDescriptor()) {
            dispatchAdd(&mspRebootEntry, MSP_DISPATCH_DELAY_US);
        } else
#endif
        if (mspPostProcessFn) {
            *mspPostProcessFn = mspRebootFn;
        }

        break;
    }
    case MSP_MULTIPLE_MSP:
        {
            uint8_t maxMSPs = 0;
            if (sbufBytesRemaining(src) == 0) {
                return MSP_RESULT_ERROR;
            }
            int bytesRemaining = sbufBytesRemaining(dst);
            mspPacket_t packetOut;
            uint8_t* initialInputPtr = src->ptr;
            while (sbufBytesRemaining(src) && bytesRemaining > 0) {
                uint8_t newMSP = sbufReadU8(src);
                sbufInit(&packetOut.buf, dst->ptr + 1, dst->end); // reserve 1 byte for length
                if (mspFcProcessOutCommand(srcDesc, newMSP, &packetOut, NULL) != MSP_RESULT_ACK) {
                    return MSP_RESULT_ERROR;
                }
                uint8_t mspSize = sbufPtr(&packetOut.buf) - dst->ptr; // length included
                bytesRemaining -= mspSize;
                if (bytesRemaining >= 0) {
                    maxMSPs++;
                }
            }
            src->ptr = initialInputPtr;
            sbufInit(&packetOut.buf, dst->ptr, dst->end);
            for (int i = 0; i < maxMSPs; i++) {
                uint8_t* sizePtr = sbufPtr(&packetOut.buf);
                sbufWriteU8(&packetOut.buf, 0); // placeholder for reply size
                uint8_t newMSP = sbufReadU8(src);
                // No need to check again
                mspFcProcessOutCommand(srcDesc, newMSP, &packetOut, NULL);
                *sizePtr = sbufPtr(&packetOut.buf) - (sizePtr + 1);
            }
            dst->ptr = packetOut.buf.ptr;
        }
        break;

#ifdef USE_VTX_TABLE
    case MSP_VTXTABLE_BAND:
        {
            const uint8_t band = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            if (band > 0 && band <= VTX_TABLE_MAX_BANDS) {
                sbufWriteU8(dst, band);  // band number (same as request)
                sbufWriteU8(dst, VTX_TABLE_BAND_NAME_LENGTH); // band name length
                for (int i = 0; i < VTX_TABLE_BAND_NAME_LENGTH; i++) { // band name bytes
                    sbufWriteU8(dst, vtxTableConfig()->bandNames[band - 1][i]);
                }
                sbufWriteU8(dst, vtxTableConfig()->bandLetters[band - 1]); // band letter
                sbufWriteU8(dst, vtxTableConfig()->isFactoryBand[band - 1]); // CUSTOM = 0; FACTORY = 1
                sbufWriteU8(dst, vtxTableConfig()->channels); // number of channel frequencies to follow
                for (int i = 0; i < vtxTableConfig()->channels; i++) { // the frequency for each channel
                    sbufWriteU16(dst, vtxTableConfig()->frequency[band - 1][i]);
                }
            } else {
                return MSP_RESULT_ERROR;
            }
#ifdef USE_VTX_MSP
            setMspVtxDeviceStatusReady(srcDesc);
#endif
        }
        break;

    case MSP_VTXTABLE_POWERLEVEL:
        {
            const uint8_t powerLevel = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            if (powerLevel > 0 && powerLevel <= VTX_TABLE_MAX_POWER_LEVELS) {
                sbufWriteU8(dst, powerLevel);  // powerLevel number (same as request)
                sbufWriteU16(dst, vtxTableConfig()->powerValues[powerLevel - 1]);
                sbufWriteU8(dst, VTX_TABLE_POWER_LABEL_LENGTH); // powerLevel label length
                for (int i = 0; i < VTX_TABLE_POWER_LABEL_LENGTH; i++) { // powerlevel label bytes
                    sbufWriteU8(dst, vtxTableConfig()->powerLabels[powerLevel - 1][i]);
                }
            } else {
                return MSP_RESULT_ERROR;
            }
#ifdef USE_VTX_MSP
            setMspVtxDeviceStatusReady(srcDesc);
#endif
        }
        break;
#endif // USE_VTX_TABLE

#ifdef USE_SIMPLIFIED_TUNING
    // Added in MSP API 1.44
    case MSP_SIMPLIFIED_TUNING:
        {
            writeSimplifiedPids(currentPidProfile, dst);
            writeSimplifiedDtermFilters(currentPidProfile, dst);
            writeSimplifiedGyroFilters(gyroConfig(), dst);
        }
        break;

    case MSP_CALCULATE_SIMPLIFIED_PID:
        {
            pidProfile_t tempPidProfile = *currentPidProfile;
            readSimplifiedPids(&tempPidProfile, src);
            applySimplifiedTuningPids(&tempPidProfile);
            writePidfs(&tempPidProfile, dst);
        }
        break;

    case MSP_CALCULATE_SIMPLIFIED_DTERM:
        {
            pidProfile_t tempPidProfile = *currentPidProfile;
            readSimplifiedDtermFilters(&tempPidProfile, src);
            applySimplifiedTuningDtermFilters(&tempPidProfile);
            writeSimplifiedDtermFilters(&tempPidProfile, dst);
        }
        break;

    case MSP_CALCULATE_SIMPLIFIED_GYRO:
        {
            gyroConfig_t tempGyroConfig = *gyroConfig();
            readSimplifiedGyroFilters(&tempGyroConfig, src);
            applySimplifiedTuningGyroFilters(&tempGyroConfig);
            writeSimplifiedGyroFilters(&tempGyroConfig, dst);
        }
        break;

    case MSP_VALIDATE_SIMPLIFIED_TUNING:
        {
            pidProfile_t tempPidProfile = *currentPidProfile;
            applySimplifiedTuningPids(&tempPidProfile);
            bool result = true;

            for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
                result = result &&
                    tempPidProfile.pid[i].P == currentPidProfile->pid[i].P &&
                    tempPidProfile.pid[i].I == currentPidProfile->pid[i].I &&
                    tempPidProfile.pid[i].D == currentPidProfile->pid[i].D &&
                    tempPidProfile.d_max[i] == currentPidProfile->d_max[i] &&
                    tempPidProfile.pid[i].F == currentPidProfile->pid[i].F;
            }

            sbufWriteU8(dst, result);

            gyroConfig_t tempGyroConfig = *gyroConfig();
            applySimplifiedTuningGyroFilters(&tempGyroConfig);
            result =
                tempGyroConfig.gyro_lpf1_static_hz == gyroConfig()->gyro_lpf1_static_hz &&
                tempGyroConfig.gyro_lpf2_static_hz == gyroConfig()->gyro_lpf2_static_hz;

#if defined(USE_DYN_LPF)
            result = result &&
                tempGyroConfig.gyro_lpf1_dyn_min_hz == gyroConfig()->gyro_lpf1_dyn_min_hz &&
                tempGyroConfig.gyro_lpf1_dyn_max_hz == gyroConfig()->gyro_lpf1_dyn_max_hz;
#endif

            sbufWriteU8(dst, result);

            applySimplifiedTuningDtermFilters(&tempPidProfile);
            result =
                tempPidProfile.dterm_lpf1_static_hz == currentPidProfile->dterm_lpf1_static_hz &&
                tempPidProfile.dterm_lpf2_static_hz == currentPidProfile->dterm_lpf2_static_hz;

#if defined(USE_DYN_LPF)
            result = result &&
                tempPidProfile.dterm_lpf1_dyn_min_hz == currentPidProfile->dterm_lpf1_dyn_min_hz &&
                tempPidProfile.dterm_lpf1_dyn_max_hz == currentPidProfile->dterm_lpf1_dyn_max_hz;
#endif

            sbufWriteU8(dst, result);
        }
        break;
#endif

    case MSP_RESET_CONF:
        {
            if (sbufBytesRemaining(src) >= 1) {
                // Added in MSP API 1.42
                sbufReadU8(src);
            }

            bool success = false;
            if (!ARMING_FLAG(ARMED)) {
                success = resetEEPROM(CONFIG_RESET_MSP, 0);

                if (success && mspPostProcessFn) {
                    rebootMode = MSP_REBOOT_FIRMWARE;
                    *mspPostProcessFn = mspRebootFn;
                }
            }

            // Added in API version 1.42
            sbufWriteU8(dst, success);
        }

        break;

    case MSP2_GET_TEXT:
        {
            // type byte, then length byte followed by the actual characters
            const uint8_t textType = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;

            const char *textVar;

            switch (textType) {
                case MSP2TEXT_PILOT_NAME:
                    textVar = pilotConfigMutable()->pilotName;
                    break;

                case MSP2TEXT_CRAFT_NAME:
                    textVar = pilotConfigMutable()->craftName;
                    break;

                case MSP2TEXT_PID_PROFILE_NAME:
                    textVar = currentPidProfile->profileName;
                    break;

                case MSP2TEXT_RATE_PROFILE_NAME:
                    textVar = currentControlRateProfile->profileName;
                    break;

                case MSP2TEXT_BUILDKEY:
                    textVar = buildKey;
                    break;

                case MSP2TEXT_RELEASENAME:
                    textVar = releaseName;
                    break;

                case MSP2TEXT_BATTERY_PROFILE_NAME:
                    textVar = currentBatteryProfile->profileName;
                    break;
#if ENABLE_PSAS
                case MSP2TEXT_PSAS_PROFILE_NAME:
                    textVar = currentPsasProfile->profileName;
                    break;
#endif

                default:
                    return MSP_RESULT_ERROR;
            }

            if (!textVar) return MSP_RESULT_ERROR;

            //  type byte, then length byte followed by the actual characters
            sbufWriteU8(dst, textType);
            sbufWritePString(dst, textVar);
        }
        break;
#ifdef USE_LED_STRIP
    case MSP2_GET_LED_STRIP_CONFIG_VALUES:
        sbufWriteU8(dst, ledStripConfig()->ledstrip_brightness);
        sbufWriteU16(dst, ledStripConfig()->ledstrip_rainbow_delta);
        sbufWriteU16(dst, ledStripConfig()->ledstrip_rainbow_freq);
        break;
#endif

    case MSP2_BATTERY_PROFILE: {
        const uint8_t profileIndex = sbufBytesRemaining(src) ? sbufReadU8(src) : systemConfig()->activeBatteryProfile;
        if (profileIndex >= BATTERY_PROFILE_COUNT) {
            return MSP_RESULT_ERROR;
        }
        const batteryProfile_t *profile = batteryProfiles(profileIndex);
        sbufWriteU8(dst, profileIndex);
        sbufWriteU16(dst, profile->vbatmincellvoltage);
        sbufWriteU16(dst, profile->vbatmaxcellvoltage);
        sbufWriteU16(dst, profile->vbatwarningcellvoltage);
        sbufWriteU16(dst, profile->vbatfullcellvoltage);
        sbufWriteU16(dst, profile->batteryCapacity);
        sbufWriteU8(dst, profile->forceBatteryCellCount);
        sbufWriteU8(dst, profile->consumptionWarningPercentage);
        break;
    }

#ifdef USE_CLI
    case MSP2_CLI_SETTING:
        {
            _Static_assert(MSP_PORT_INBUF_SIZE < CLI_IN_BUFFER_SIZE,
                           "MSP input buffer must be smaller than CLI input buffer");
            const int len = sbufBytesRemaining(src);
            if (len == 0) {
                return MSP_RESULT_ERROR;
            }
            char cmdline[len + 1];
            sbufReadData(src, cmdline, len);
            cmdline[len] = '\0';

            char *eq = strstr(cmdline, "=");
            if (eq) {
                // set mode: "name = value"
                if (!cliSetSettingByName(cmdline)) {
                    return MSP_RESULT_ERROR;
                }
            }

            // get/response: return "name = value"
            // for set, this confirms the new value; for get, this returns the current value
            // extract just the name (before '=' if present)
            if (eq) {
                // trim trailing spaces from name
                char *nameEnd = eq;
                while (nameEnd > cmdline && *(nameEnd - 1) == ' ') {
                    nameEnd--;
                }
                *nameEnd = '\0';
            }
            // Format straight into the response buffer, sized by what the response
            // can actually hold. This previously used a scratch buffer sized from
            // the REQUEST length, which is never enough for a read: the reply is
            // "name = value" and the request is only "name", so cliGetSettingByName
            // always ran out of room and returned -1, and every get answered
            // MSP_RESULT_ERROR. Writes happened to fit only because there the
            // request carries the value too.
            const int written = cliGetSettingByName(cmdline, (char *)sbufPtr(dst), (int)sbufBytesRemaining(dst));
            if (written < 0) {
                if (!eq) {
                    return MSP_RESULT_ERROR;
                }
                // set succeeded but echo failed; acknowledge the set
            } else {
                sbufAdvance(dst, written);
            }
        }
        break;
#endif

#ifdef USE_CLI
    case MSP2_CLI_SETTING_INFO:
        {
            const int len = sbufBytesRemaining(src);
            if (len == 0 || len > 128) {
                return MSP_RESULT_ERROR;
            }

            // parse request: name\0<offset_u16>  (offset is optional, defaults to 0)
            char payload[129];
            sbufReadData(src, payload, len);
            payload[len] = '\0';

            // find null terminator within payload to separate name from offset
            const char *name = payload;
            uint16_t offset = 0;
            const void *nul = memchr(payload, '\0', len);
            int nameLen;
            if (nul) {
                nameLen = (const char *)nul - payload;
                const int afterNul = len - nameLen - 1;
                if (afterNul >= 2) {
                    offset = (uint8_t)payload[nameLen + 1] | ((uint8_t)payload[nameLen + 2] << 8);
                }
            } else {
                nameLen = len;
            }

            // reserve space for the total size header
            const int remaining = sbufBytesRemaining(dst);
            if (remaining < (int)sizeof(uint16_t)) {
                return MSP_RESULT_ERROR;
            }
            sbufWriteU16(dst, 0); // placeholder, filled below

            // write directly into the sbuf output, windowed by offset
            int totalLen = 0;
            const int written = cliGetSettingInfoByName(name, offset, (char *)sbufPtr(dst), sbufBytesRemaining(dst), &totalLen);
            if (written < 0) {
                return MSP_RESULT_ERROR;
            }

            // patch the total size header (2 bytes immediately before current position)
            uint8_t *hdr = sbufPtr(dst) - sizeof(uint16_t);
            hdr[0] = totalLen & 0xFF;
            hdr[1] = (totalLen >> 8) & 0xFF;

            sbufAdvance(dst, written);
        }
        break;
#endif

#ifdef USE_MSP_CLI_COMMAND
    case MSP2_CLI_COMMAND:
        {
            // request: <cmdline>[\0<offset_u16>]  (offset optional, defaults to 0)
            // response: <total_len_u16><flags_u8><output window from [offset, ...]>
            static char cliCmdBuffer[MSP_CLI_COMMAND_BUFFER_SIZE];
            static char cliCmdName[128];
            static int cliCmdTotalLen = 0;
            static bool cliCmdTruncated = false;

            // A line the CLI input buffer cannot hold would be silently truncated by
            // processCharacter() and then executed as a different command.
            _Static_assert(sizeof(cliCmdName) < CLI_IN_BUFFER_SIZE,
                           "MSP CLI command line must fit the CLI input buffer");

            // <cmdline> + NUL + optional u16 offset
            char req[sizeof(cliCmdName) + 3];
            const int len = sbufBytesRemaining(src);
            if (len == 0 || len >= (int)sizeof(req)) {
                return MSP_RESULT_ERROR;
            }
            sbufReadData(src, req, len);
            req[len] = '\0';

            uint16_t offset = 0;
            int nameLen = len;
            const void *nul = memchr(req, '\0', len);
            if (nul) {
                nameLen = (const char *)nul - req;
                if (len - nameLen - 1 >= 2) {
                    offset = (uint8_t)req[nameLen + 1] | ((uint8_t)req[nameLen + 2] << 8);
                }
            }
            req[nameLen] = '\0';

            if (nameLen >= (int)sizeof(cliCmdName) || sbufBytesRemaining(dst) < 3) {
                return MSP_RESULT_ERROR;
            }

            uint8_t flags = 0;
            if (offset == 0) {
                // 'dump', 'diff' and 'save' can run long; don't bill it to the MSP task
                schedulerIgnoreTaskStateTime();
                const int produced = cliExecuteCommand(req, cliCmdBuffer, sizeof(cliCmdBuffer));
                if (produced == CLI_COMMAND_REFUSED) {
                    cliCmdName[0] = '\0';
                    cliCmdTotalLen = 0;
                    cliCmdTruncated = false;
                    sbufWriteU16(dst, 0);
                    sbufWriteU8(dst, MSP2_CLI_COMMAND_FLAG_REFUSED);
                    break;
                }
                cliCmdTruncated = produced > (int)sizeof(cliCmdBuffer);
                cliCmdTotalLen = cliCmdTruncated ? (int)sizeof(cliCmdBuffer) : produced;
                strcpy(cliCmdName, req);
            } else {
                // continuation: the client resends the same command line to page further
                if (cliCmdName[0] == '\0' || strcmp(cliCmdName, req) != 0) {
                    sbufWriteU16(dst, 0);
                    sbufWriteU8(dst, MSP2_CLI_COMMAND_FLAG_REFUSED);
                    break;
                }
            }
            if (cliCmdTruncated) {
                flags |= MSP2_CLI_COMMAND_FLAG_TRUNCATED;
            }

            sbufWriteU16(dst, (uint16_t)cliCmdTotalLen);
            sbufWriteU8(dst, flags);

            if (offset < cliCmdTotalLen) {
                int window = cliCmdTotalLen - offset;
                const int room = sbufBytesRemaining(dst);
                if (window > room) {
                    window = room;
                }
                sbufWriteData(dst, cliCmdBuffer + offset, window);
            }
        }
        break;
#endif

    default:
        return MSP_RESULT_CMD_UNKNOWN;
    }
    return MSP_RESULT_ACK;
}

#ifdef USE_FLASHFS
RAM_CODE static void mspFcDataFlashReadCommand(sbuf_t *dst, sbuf_t *src)
{
    const unsigned int dataSize = sbufBytesRemaining(src);
    const uint32_t readAddress = sbufReadU32(src);
    uint16_t readLength;
    bool allowCompression = false;
    bool useLegacyFormat;
    if (dataSize >= sizeof(uint32_t) + sizeof(uint16_t)) {
        readLength = sbufReadU16(src);
        if (sbufBytesRemaining(src)) {
            allowCompression = sbufReadU8(src);
        }
        useLegacyFormat = false;
    } else {
        readLength = 128;
        useLegacyFormat = true;
    }

    serializeDataflashReadReply(dst, readAddress, readLength, useLegacyFormat, allowCompression);
}
#endif

RAM_CODE static mspResult_e mspProcessInCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *src)
{
    uint32_t i;
    uint8_t value;
    const unsigned int dataSize = sbufBytesRemaining(src);
    switch (cmdMSP) {
    case MSP_SELECT_SETTING:
        value = sbufReadU8(src);
        if (value & BATTERYPROFILE_MASK) {
            value = value & ~BATTERYPROFILE_MASK;
            if (value >= BATTERY_PROFILE_COUNT) {
                value = 0;
            }
            changeBatteryProfile(value);
        } else if (value & RATEPROFILE_MASK) {
            value = value & ~RATEPROFILE_MASK;

            if (value >= CONTROL_RATE_PROFILE_COUNT) {
                value = 0;
            }
            changeControlRateProfile(value);
        } else if (value & PSASPROFILE_MASK) {
#if ENABLE_PSAS
            value = value & ~PSASPROFILE_MASK;

            if (!ARMING_FLAG(ARMED)) {
                if (value >= PSAS_PROFILE_COUNT) {
                    value = 0;
                }
                changePsasProfile(value);
            }
#endif
        } else {
            if (!ARMING_FLAG(ARMED)) {
                if (value >= PID_PROFILE_COUNT) {
                    value = 0;
                }
                changePidProfile(value);
            }
        }
        break;

    case MSP_COPY_PROFILE:
        if (sbufBytesRemaining(src) < 3) {
            return MSP_RESULT_ERROR;
        }
        value = sbufReadU8(src);        // 0 = pid profile, 1 = control rate profile
        uint8_t dstProfileIndex = sbufReadU8(src);
        uint8_t srcProfileIndex = sbufReadU8(src);
        if (value == 0) {
            pidCopyProfile(dstProfileIndex, srcProfileIndex);
        }
        else if (value == 1) {
            copyControlRateProfile(dstProfileIndex, srcProfileIndex);
        }
#if ENABLE_PSAS
        else if (value == 2) {
            if (ARMING_FLAG(ARMED)) {
                return MSP_RESULT_ERROR;
            }
            psasCopyProfile(dstProfileIndex, srcProfileIndex);
        }
#endif
        break;

    case MSP_SET_RAW_RC:
#ifdef USE_RX_MSP
        {
            uint8_t channelCount = dataSize / sizeof(uint16_t);
            if (channelCount > MAX_SUPPORTED_RC_CHANNEL_COUNT) {
                return MSP_RESULT_ERROR;
            } else {
                uint16_t frame[MAX_SUPPORTED_RC_CHANNEL_COUNT];
                for (int i = 0; i < channelCount; i++) {
                    frame[i] = sbufReadU16(src);
                }
                rxMspFrameReceive(frame, channelCount);
            }
        }
#endif
        break;
#if defined(USE_ACC)
    case MSP_SET_ACC_TRIM:
        accelerometerConfigMutable()->accelerometerTrims.values.pitch = sbufReadS16Constrained(src, -ACC_TRIM_MAX, ACC_TRIM_MAX);
        accelerometerConfigMutable()->accelerometerTrims.values.roll  = sbufReadS16Constrained(src, -ACC_TRIM_MAX, ACC_TRIM_MAX);

        break;
#endif
    case MSP_SET_ARMING_CONFIG:
        armingConfigMutable()->auto_disarm_delay = sbufReadU8Constrained(src, 0, AUTO_DISARM_DELAY_MAX);
        sbufReadU8(src); // reserved. disarm_kill_switch was removed in #5073
        if (sbufBytesRemaining(src)) {
          imuConfigMutable()->small_angle = sbufReadU8Constrained(src, 0, IMU_SMALL_ANGLE_MAX);
        }
        if (sbufBytesRemaining(src)) {
            armingConfigMutable()->gyro_cal_on_first_arm = !!sbufReadU8(src);
        }
        break;

    case MSP_SET_PID_CONTROLLER:
        break;

    case MSP_SET_PID:
        for (int i = 0; i < PID_ITEM_COUNT; i++) {
            const uint8_t pGain = sbufReadU8(src);
            const uint8_t iGain = sbufReadU8(src);
            const uint8_t dGain = sbufReadU8(src);
            if (i == PID_LEVEL) {
                currentPidProfile->pid[i].P = MIN(pGain, ANGLE_P_GAIN_MAX);
                currentPidProfile->pid[i].I = MIN(iGain, HORIZON_LEVEL_STRENGTH_MAX);
                currentPidProfile->pid[i].D = constrain(dGain, HORIZON_LIMIT_STICKS_MIN, HORIZON_LIMIT_STICKS_MAX);
            } else {
                currentPidProfile->pid[i].P = MIN(pGain, PID_GAIN_MAX);
                currentPidProfile->pid[i].I = MIN(iGain, PID_GAIN_MAX);
                currentPidProfile->pid[i].D = MIN(dGain, PID_GAIN_MAX);
            }
        }
        pidInitConfig(currentPidProfile);
        break;

    case MSP_SET_MODE_RANGE:
        i = sbufReadU8(src);
        if (i < MAX_MODE_ACTIVATION_CONDITION_COUNT) {
            modeActivationCondition_t *mac = modeActivationConditionsMutable(i);
            i = sbufReadU8(src);
            const box_t *box = findBoxByPermanentId(i);
            const uint8_t auxChannelIndex = sbufReadU8(src);
            if (box && auxChannelIndex < MAX_AUX_CHANNEL_COUNT) {
                mac->modeId = box->boxId;
                mac->auxChannelIndex = auxChannelIndex;
                mac->range.startStep = sbufReadU8Constrained(src, 0, MAX_MODE_RANGE_STEP);
                mac->range.endStep = sbufReadU8Constrained(src, 0, MAX_MODE_RANGE_STEP);
                if (sbufBytesRemaining(src) != 0) {
                    mac->modeLogic = sbufReadU8Constrained(src, 0, MODELOGIC_AND);

                    i = sbufReadU8(src);
                    const box_t *linkedToBox = findBoxByPermanentId(i);
                    if (!linkedToBox) {
                        return MSP_RESULT_ERROR;
                    }
                    mac->linkedTo = linkedToBox->boxId;
                }
                rcControlsInit();
            } else {
                return MSP_RESULT_ERROR;
            }
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_ADJUSTMENT_RANGE:
        i = sbufReadU8(src);
        if (i < MAX_ADJUSTMENT_RANGE_COUNT) {
            adjustmentRange_t *adjRange = adjustmentRangesMutable(i);
            sbufReadU8(src); // was adjRange->adjustmentIndex
            const uint8_t auxChannelIndex = sbufReadU8(src);
            const uint8_t startStep = sbufReadU8Constrained(src, 0, MAX_MODE_RANGE_STEP);
            const uint8_t endStep = sbufReadU8Constrained(src, 0, MAX_MODE_RANGE_STEP);
            const uint8_t adjustmentConfig = sbufReadU8(src);
            const uint8_t auxSwitchChannelIndex = sbufReadU8(src);
            if (auxChannelIndex >= MAX_AUX_CHANNEL_COUNT || adjustmentConfig >= ADJUSTMENT_FUNCTION_COUNT || auxSwitchChannelIndex >= MAX_AUX_CHANNEL_COUNT) {
                return MSP_RESULT_ERROR;
            }
            adjRange->auxChannelIndex = auxChannelIndex;
            adjRange->range.startStep = startStep;
            adjRange->range.endStep = endStep;
            adjRange->adjustmentConfig = adjustmentConfig;
            adjRange->auxSwitchChannelIndex = auxSwitchChannelIndex;
            if (sbufBytesRemaining(src) >= 4) {
                adjRange->adjustmentCenter = sbufReadU16(src);
                adjRange->adjustmentScale = sbufReadU16(src);
            }

            activeAdjustmentRangeReset();
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_RC_TUNING:
        if (sbufBytesRemaining(src) >= 10) {
            value = sbufReadU8Constrained(src, CONTROL_RATE_CONFIG_RC_RATES_MIN, UINT8_MAX);
            if (currentControlRateProfile->rcRates[FD_PITCH] == currentControlRateProfile->rcRates[FD_ROLL]) {
                currentControlRateProfile->rcRates[FD_PITCH] = value;
            }
            currentControlRateProfile->rcRates[FD_ROLL] = value;

            value = sbufReadU8Constrained(src, 0, CONTROL_RATE_CONFIG_RC_EXPO_MAX);
            if (currentControlRateProfile->rcExpo[FD_PITCH] == currentControlRateProfile->rcExpo[FD_ROLL]) {
                currentControlRateProfile->rcExpo[FD_PITCH] = value;
            }
            currentControlRateProfile->rcExpo[FD_ROLL] = value;

            for (int i = 0; i < 3; i++) {
                currentControlRateProfile->rates[i] = sbufReadU8(src);
            }

            sbufReadU8(src);    // tpa_rate is moved to PID profile
            currentControlRateProfile->thrMid8 = sbufReadU8Constrained(src, 0, CONTROL_RATE_CONFIG_THR_MID_MAX);
            currentControlRateProfile->thrExpo8 = sbufReadU8Constrained(src, 0, CONTROL_RATE_CONFIG_THR_EXPO_MAX);
            sbufReadU16(src);   // tpa_breakpoint is moved to PID profile

            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcExpo[FD_YAW] = sbufReadU8Constrained(src, 0, CONTROL_RATE_CONFIG_RC_EXPO_MAX);
            }

            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcRates[FD_YAW] = sbufReadU8Constrained(src, CONTROL_RATE_CONFIG_RC_RATES_MIN, UINT8_MAX);
            }

            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcRates[FD_PITCH] = sbufReadU8Constrained(src, CONTROL_RATE_CONFIG_RC_RATES_MIN, UINT8_MAX);
            }

            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcExpo[FD_PITCH] = sbufReadU8Constrained(src, 0, CONTROL_RATE_CONFIG_RC_EXPO_MAX);
            }

            // version 1.41
            if (sbufBytesRemaining(src) >= 2) {
                currentControlRateProfile->throttle_limit_type = sbufReadU8(src);
                currentControlRateProfile->throttle_limit_percent = sbufReadU8Constrained(src, CONTROL_RATE_CONFIG_THROTTLE_LIMIT_PERCENT_MIN, CONTROL_RATE_CONFIG_THROTTLE_LIMIT_PERCENT_MAX);
            }

            // version 1.42
            if (sbufBytesRemaining(src) >= 6) {
                currentControlRateProfile->rate_limit[FD_ROLL] = sbufReadU16Constrained(src, CONTROL_RATE_CONFIG_RATE_LIMIT_MIN, CONTROL_RATE_CONFIG_RATE_LIMIT_MAX);
                currentControlRateProfile->rate_limit[FD_PITCH] = sbufReadU16Constrained(src, CONTROL_RATE_CONFIG_RATE_LIMIT_MIN, CONTROL_RATE_CONFIG_RATE_LIMIT_MAX);
                currentControlRateProfile->rate_limit[FD_YAW] = sbufReadU16Constrained(src, CONTROL_RATE_CONFIG_RATE_LIMIT_MIN, CONTROL_RATE_CONFIG_RATE_LIMIT_MAX);
            }

            // version 1.43
            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rates_type = sbufReadLookupIndex(src, TABLE_RATES_TYPE);
            }

            // version 1.47
            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->thrHover8 = sbufReadU8Constrained(src, 0, CONTROL_RATE_CONFIG_THR_HOVER_MAX);
            }

            initRcProcessing();
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_MOTOR_CONFIG:
        sbufReadU16(src);   // minthrottle deprecated in 4.6
        motorConfigMutable()->maxthrottle = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);
        motorConfigMutable()->mincommand = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);

        // version 1.42
        if (sbufBytesRemaining(src) >= 2) {
            motorConfigMutable()->motorPoleCount = sbufReadU8Constrained(src, MOTOR_POLE_COUNT_MIN, UINT8_MAX);
#if defined(USE_DSHOT_TELEMETRY)
            motorConfigMutable()->dev.useDshotTelemetry = sbufReadU8(src);
#else
            sbufReadU8(src);
#endif
        }

        // version 1.49
        if (sbufBytesRemaining(src) >= 2) {
            motorConfigMutable()->kv = sbufReadU16(src);
        }
        break;

#ifdef USE_GPS
    case MSP_SET_GPS_CONFIG:
        gpsConfigMutable()->provider = sbufReadLookupIndex(src, TABLE_GPS_PROVIDER);
        gpsConfigMutable()->sbasMode = sbufReadLookupIndex(src, TABLE_GPS_SBAS_MODE);
        gpsConfigMutable()->autoConfig = !!sbufReadU8(src);
        gpsConfigMutable()->autoBaud = !!sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 2) {
            // Added in API version 1.43
            gpsConfigMutable()->gps_set_home_point_once = !!sbufReadU8(src);
            gpsConfigMutable()->gps_ublox_use_galileo = !!sbufReadU8(src);
        }
        break;
#endif

#ifdef USE_MAG
    case MSP_SET_COMPASS_CONFIG:
        imuConfigMutable()->mag_declination = sbufReadS16Constrained(src, -IMU_MAG_DECLINATION_MAX, IMU_MAG_DECLINATION_MAX);
        break;
#endif

#ifdef USE_GPS
#ifdef USE_GPS_RESCUE
#ifndef USE_WING
    case MSP_SET_GPS_RESCUE:
        autopilotConfigMutable()->maxAngle = sbufReadU16Constrained(src, AUTOPILOT_MAX_ANGLE_MIN, AUTOPILOT_MAX_ANGLE_MAX);
        gpsRescueConfigMutable()->returnAltitudeM = sbufReadU16Constrained(src, GPS_RESCUE_RETURN_ALT_MIN_M, GPS_RESCUE_RETURN_ALT_MAX_M);
        gpsRescueConfigMutable()->descentDistanceM = sbufReadU16Constrained(src, GPS_RESCUE_DESCENT_DIST_MIN_M, GPS_RESCUE_DESCENT_DIST_MAX_M); // 0 makes RESCUE_DESCENT unreachable
        gpsRescueConfigMutable()->groundSpeedCmS = sbufReadU16Constrained(src, 200, GPS_RESCUE_GROUND_SPEED_MAX);
        autopilotConfigMutable()->throttleMin = sbufReadU16Constrained(src, AUTOPILOT_THROTTLE_MIN_MIN, AUTOPILOT_THROTTLE_MIN_MAX);
        autopilotConfigMutable()->throttleMax = sbufReadU16Constrained(src, AUTOPILOT_THROTTLE_MAX_MIN, AUTOPILOT_THROTTLE_MAX_MAX);
        autopilotConfigMutable()->hoverThrottle = sbufReadU16Constrained(src, 2, AUTOPILOT_HOVER_THROTTLE_MAX);
        gpsRescueConfigMutable()->sanityChecks = sbufReadLookupIndex(src, TABLE_GPS_RESCUE_SANITY_CHECK);
        gpsRescueConfigMutable()->minSats = sbufReadU8Constrained(src, GPS_RESCUE_MIN_SATS_MIN, GPS_RESCUE_MIN_SATS_MAX);
        if (sbufBytesRemaining(src) >= 6) {
            // Added in API version 1.43
            gpsRescueConfigMutable()->ascendRate = sbufReadU16Constrained(src, GPS_RESCUE_ASCEND_RATE_MIN, GPS_RESCUE_ASCEND_RATE_MAX);
            gpsRescueConfigMutable()->descendRate = sbufReadU16Constrained(src, GPS_RESCUE_DESCEND_RATE_MIN, GPS_RESCUE_DESCEND_RATE_MAX);
            gpsRescueConfigMutable()->allowArmingWithoutFix = !!sbufReadU8(src);
            gpsRescueConfigMutable()->altitudeMode = sbufReadLookupIndex(src, TABLE_GPS_RESCUE_ALT_MODE);
        }
        if (sbufBytesRemaining(src) >= 2) {
            // Added in API version 1.44
            gpsRescueConfigMutable()->minStartDistM = sbufReadU16Constrained(src, GPS_RESCUE_MIN_START_DIST_MIN_M, GPS_RESCUE_MIN_START_DIST_MAX_M);
        }
        if (sbufBytesRemaining(src) >= 2) {
            // Added in API version 1.46
            gpsRescueConfigMutable()->initialClimbM = sbufReadU16Constrained(src, 0, GPS_RESCUE_INITIAL_CLIMB_MAX_M);
        }
        break;

    case MSP_SET_GPS_RESCUE_PIDS:
        autopilotConfigMutable()->altitudeP = sbufReadU16Constrained(src, 0, AUTOPILOT_PID_GAIN_MAX);
        autopilotConfigMutable()->altitudeI = sbufReadU16Constrained(src, 0, AUTOPILOT_PID_GAIN_MAX);
        autopilotConfigMutable()->altitudeD = sbufReadU16Constrained(src, 0, AUTOPILOT_PID_GAIN_MAX);
        // altitude_F not included in msp yet
        autopilotConfigMutable()->positionP = sbufReadU16Constrained(src, 0, AUTOPILOT_PID_GAIN_MAX);
        autopilotConfigMutable()->positionI = sbufReadU16Constrained(src, 0, AUTOPILOT_PID_GAIN_MAX);
        autopilotConfigMutable()->positionD = sbufReadU16Constrained(src, 0, AUTOPILOT_PID_GAIN_MAX);
        sbufReadU16(src); // was gps_rescue_yaw_p
        break;
#endif // !USE_WING
#endif
#endif

    case MSP_SET_MOTOR:
        if (dataSize < getMotorCount() * sizeof(uint16_t)) {
            return MSP_RESULT_ERROR;
        }
        for (int i = 0; i < getMotorCount(); i++) {
            motor_disarmed[i] = motorConvertFromExternal(sbufReadU16(src));
        }
        break;

    case MSP_SET_SERVO_CONFIGURATION:
#ifdef USE_SERVOS
        if (dataSize != 1 + 12) {
            return MSP_RESULT_ERROR;
        }
        i = sbufReadU8(src);
        if (i >= MAX_SUPPORTED_SERVOS) {
            return MSP_RESULT_ERROR;
        } else {
            const uint16_t servoMin = sbufReadU16(src);
            const uint16_t servoMax = sbufReadU16(src);
            const uint16_t servoMiddle = sbufReadU16(src);
            const int8_t servoRate = sbufReadU8(src);
            if (servoMin < PWM_SERVO_MIN || servoMax > PWM_SERVO_MAX || servoMiddle < servoMin || servoMiddle > servoMax
                || servoRate < -SERVO_RATE_MAX || servoRate > SERVO_RATE_MAX) {
                return MSP_RESULT_ERROR;
            }
            servoParamsMutable(i)->min = servoMin;
            servoParamsMutable(i)->max = servoMax;
            servoParamsMutable(i)->middle = servoMiddle;
            servoParamsMutable(i)->rate = servoRate;
            servoParamsMutable(i)->forwardFromChannel = sbufReadU8(src);
            servoParamsMutable(i)->reversedSources = sbufReadU32(src);
        }
#endif
        break;

    case MSP_SET_SERVO_MIX_RULE:
#ifdef USE_SERVOS
        i = sbufReadU8(src);
        if (i >= MAX_SERVO_RULES) {
            return MSP_RESULT_ERROR;
        } else {
            const uint8_t targetChannel = sbufReadU8(src);
            const uint8_t inputSource = sbufReadU8(src);
            const int8_t rate = sbufReadU8(src);
            const uint8_t speed = sbufReadU8(src);
            const int8_t min = sbufReadU8(src);
            const int8_t max = sbufReadU8(src);
            const uint8_t box = sbufReadU8(src);
            if (targetChannel >= MAX_SUPPORTED_SERVOS || inputSource >= INPUT_SOURCE_COUNT
                || rate < -SERVO_RATE_MAX || rate > SERVO_RATE_MAX
                || (rate != 0 && (min < 0 || max > SERVO_MIX_RANGE_MAX || min >= max))
                || box > MAX_SERVO_BOXES) {
                return MSP_RESULT_ERROR;
            }
            customServoMixersMutable(i)->targetChannel = targetChannel;
            customServoMixersMutable(i)->inputSource = inputSource;
            customServoMixersMutable(i)->rate = rate;
            customServoMixersMutable(i)->speed = speed;
            customServoMixersMutable(i)->min = min;
            customServoMixersMutable(i)->max = max;
            customServoMixersMutable(i)->box = box;
            loadCustomServoMixer();
        }
#endif
        break;

    case MSP_SET_MOTOR_3D_CONFIG:
        flight3DConfigMutable()->deadband3d_low = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_RANGE_MIDDLE);
        flight3DConfigMutable()->deadband3d_high = sbufReadU16Constrained(src, PWM_RANGE_MIDDLE, PWM_PULSE_MAX);
        flight3DConfigMutable()->neutral3d = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);
        break;

    case MSP_SET_RC_DEADBAND:
        rcControlsConfigMutable()->deadband = sbufReadU8Constrained(src, 0, RC_DEADBAND_MAX);
        rcControlsConfigMutable()->yaw_deadband = sbufReadU8Constrained(src, 0, RC_YAW_DEADBAND_MAX);
#ifdef USE_POSITION_HOLD
        posHoldConfigMutable()->deadband = sbufReadU8Constrained(src, 0, POSHOLD_DEADBAND_MAX);
#else
        sbufReadU8(src);
#endif
        flight3DConfigMutable()->deadband3d_throttle = sbufReadU16Constrained(src, DEADBAND3D_THROTTLE_MIN, DEADBAND3D_THROTTLE_MAX);
        break;

    case MSP_SET_RESET_CURR_PID:
        resetPidProfile(currentPidProfile);
        break;

    case MSP_SET_SENSOR_ALIGNMENT: {
        sbufReadU8(src);
        sbufReadU8(src);  // discard deprecated acc_align
#if defined(USE_MAG)
        compassConfigMutable()->mag_alignment = sbufReadLookupIndex(src, TABLE_ALIGNMENT);
#else
        sbufReadU8(src);
#endif

        gyroConfigMutable()->gyro_enabled_bitmask = sbufReadU8(src);

        if (sbufBytesRemaining(src) >= 6) {
#ifdef USE_MAG
            compassConfigMutable()->mag_customAlignment.roll = sbufReadS16Constrained(src, -SENSOR_CUSTOM_ALIGN_MAX, SENSOR_CUSTOM_ALIGN_MAX);
            compassConfigMutable()->mag_customAlignment.pitch = sbufReadS16Constrained(src, -SENSOR_CUSTOM_ALIGN_MAX, SENSOR_CUSTOM_ALIGN_MAX);
            compassConfigMutable()->mag_customAlignment.yaw = sbufReadS16Constrained(src, -SENSOR_CUSTOM_ALIGN_MAX, SENSOR_CUSTOM_ALIGN_MAX);
#else
            sbufReadU16(src);
            sbufReadU16(src);
            sbufReadU16(src);
#endif
        }

        break;
    }

    case MSP_SET_ADVANCED_CONFIG:
        sbufReadU8(src); // was gyroConfigMutable()->gyro_sync_denom - removed in API 1.43
        pidConfigMutable()->pid_process_denom = sbufReadU8Constrained(src, 1, MAX_PID_PROCESS_DENOM);
        motorConfigMutable()->dev.useContinuousUpdate = sbufReadU8(src);
        motorConfigMutable()->dev.motorProtocol = sbufReadLookupIndex(src, TABLE_MOTOR_PWM_PROTOCOL);
        motorConfigMutable()->dev.motorPwmRate = sbufReadU16Constrained(src, MOTOR_PWM_RATE_MIN, MOTOR_PWM_RATE_MAX);
        if (sbufBytesRemaining(src) >= 2) {
            motorConfigMutable()->motorIdle = sbufReadU16Constrained(src, 0, MOTOR_IDLE_MAX);
        }
        if (sbufBytesRemaining(src)) {
            sbufReadU8(src); // DEPRECATED: gyro_use_32khz
        }
        if (sbufBytesRemaining(src)) {
            motorConfigMutable()->dev.motorInversion = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 8) {
            sbufReadU8(src); // deprecated gyro_to_use
            gyroConfigMutable()->gyro_high_fsr = sbufReadU8(src);
            gyroConfigMutable()->gyroMovementCalibrationThreshold = sbufReadU8Constrained(src, 0, GYRO_CALIB_NOISE_LIMIT_MAX);
            gyroConfigMutable()->gyroCalibrationDuration = sbufReadU16Constrained(src, GYRO_CALIB_DURATION_MIN, GYRO_CALIB_DURATION_MAX);
            gyroConfigMutable()->gyro_offset_yaw = sbufReadS16Constrained(src, -GYRO_OFFSET_YAW_MAX, GYRO_OFFSET_YAW_MAX);
#ifdef USE_GYRO_OVERFLOW_CHECK
            gyroConfigMutable()->checkOverflow = sbufReadLookupIndex(src, TABLE_GYRO_OVERFLOW_CHECK);
#else
            gyroConfigMutable()->checkOverflow = sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
            //Added in MSP API 1.42
            systemConfigMutable()->debug_mode = sbufReadLookupIndex(src, TABLE_DEBUG);
        }

        validateAndFixGyroConfig();

        break;
    case MSP_SET_FILTER_CONFIG:
        gyroConfigMutable()->gyro_lpf1_static_hz = sbufReadU8(src);
        currentPidProfile->dterm_lpf1_static_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
        currentPidProfile->yaw_lowpass_hz = sbufReadU16Constrained(src, 0, YAW_LOWPASS_HZ_MAX);
        if (sbufBytesRemaining(src) >= 8) {
            gyroConfigMutable()->gyro_soft_notch_hz_1 = sbufReadU16(src);
            gyroConfigMutable()->gyro_soft_notch_cutoff_1 = sbufReadU16(src);
            currentPidProfile->dterm_notch_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
            currentPidProfile->dterm_notch_cutoff = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
        }
        if (sbufBytesRemaining(src) >= 4) {
            gyroConfigMutable()->gyro_soft_notch_hz_2 = sbufReadU16(src);
            gyroConfigMutable()->gyro_soft_notch_cutoff_2 = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 1) {
            currentPidProfile->dterm_lpf1_type = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 10) {
            gyroConfigMutable()->gyro_hardware_lpf = sbufReadU8(src);
            sbufReadU8(src); // DEPRECATED: gyro_32khz_hardware_lpf
            gyroConfigMutable()->gyro_lpf1_static_hz = sbufReadU16(src);
            gyroConfigMutable()->gyro_lpf2_static_hz = sbufReadU16(src);
            gyroConfigMutable()->gyro_lpf1_type = sbufReadU8(src);
            gyroConfigMutable()->gyro_lpf2_type = sbufReadU8(src);
            currentPidProfile->dterm_lpf2_static_hz = sbufReadU16Constrained(src, 0, LPF_MAX_HZ);
        }
        if (sbufBytesRemaining(src) >= 9) {
            // Added in MSP API 1.41
            currentPidProfile->dterm_lpf2_type = sbufReadU8(src);
#if defined(USE_DYN_LPF)
            gyroConfigMutable()->gyro_lpf1_dyn_min_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
            gyroConfigMutable()->gyro_lpf1_dyn_max_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
            currentPidProfile->dterm_lpf1_dyn_min_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
            currentPidProfile->dterm_lpf1_dyn_max_hz = sbufReadU16Constrained(src, 0, DYN_LPF_MAX_HZ);
#else
            sbufReadU16(src);
            sbufReadU16(src);
            sbufReadU16(src);
            sbufReadU16(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 8) {
            // Added in MSP API 1.42
#if defined(USE_DYN_NOTCH_FILTER)
            sbufReadU8(src); // DEPRECATED 1.43: dyn_notch_range
            sbufReadU8(src); // DEPRECATED 1.44: dyn_notch_width_percent
            dynNotchConfigMutable()->dyn_notch_q = sbufReadU16Constrained(src, DYN_NOTCH_Q_MIN, DYN_NOTCH_Q_MAX);
            dynNotchConfigMutable()->dyn_notch_min_hz = sbufReadU16Constrained(src, DYN_NOTCH_MIN_HZ_MIN, DYN_NOTCH_MIN_HZ_MAX);
#else
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU16(src);
            sbufReadU16(src);
#endif
#if defined(USE_RPM_FILTER)
            rpmFilterConfigMutable()->rpm_filter_harmonics = sbufReadU8Constrained(src, 0, RPM_FILTER_HARMONICS_MAX);
            rpmFilterConfigMutable()->rpm_filter_min_hz = sbufReadU8Constrained(src, RPM_FILTER_MIN_HZ_MIN, RPM_FILTER_MIN_HZ_MAX);
#else
            sbufReadU8(src);
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 2) {
#if defined(USE_DYN_NOTCH_FILTER)
            // Added in MSP API 1.43
            dynNotchConfigMutable()->dyn_notch_max_hz = sbufReadU16Constrained(src, DYN_NOTCH_MAX_HZ_MIN, DYN_NOTCH_MAX_HZ_MAX);
#else
            sbufReadU16(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 2) {
            // Added in MSP API 1.44
#if defined(USE_DYN_LPF)
            currentPidProfile->dterm_lpf1_dyn_expo = sbufReadU8Constrained(src, 0, DTERM_LPF1_DYN_EXPO_MAX);
#else
            sbufReadU8(src);
#endif
#if defined(USE_DYN_NOTCH_FILTER)
            i = sbufReadU8(src);
            // verify dyn notch count
            if (i > DYN_NOTCH_COUNT_MAX) {
                return MSP_RESULT_ERROR;
            }
            dynNotchConfigMutable()->dyn_notch_count = i;
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 7) {
            // Added in MSP API 1.48
#if defined(USE_RPM_FILTER)
            {
                const uint16_t fadeRangeHz = sbufReadU16(src);
                const uint16_t q = sbufReadU16(src);
                uint8_t weights[RPM_FILTER_HARMONICS_MAX];
                for (int j = 0; j < RPM_FILTER_HARMONICS_MAX; j++) {
                    weights[j] = sbufReadU8(src);
                }
                if (q < RPM_FILTER_Q_MIN || q > RPM_FILTER_Q_MAX || fadeRangeHz > RPM_FILTER_FADE_RANGE_HZ_MAX) {
                    return MSP_RESULT_ERROR;
                }
                for (int j = 0; j < RPM_FILTER_HARMONICS_MAX; j++) {
                    if (weights[j] > RPM_FILTER_WEIGHT_MAX) {
                        return MSP_RESULT_ERROR;
                    }
                }
                rpmFilterConfigMutable()->rpm_filter_fade_range_hz = fadeRangeHz;
                rpmFilterConfigMutable()->rpm_filter_q = q;
                for (int j = 0; j < RPM_FILTER_HARMONICS_MAX; j++) {
                    rpmFilterConfigMutable()->rpm_filter_weights[j] = weights[j];
                }
            }
#else
            sbufReadU16(src);
            sbufReadU16(src);
            for (int j = 0; j < RPM_FILTER_HARMONICS_MAX; j++) {
                sbufReadU8(src);
            }
#endif
        }

        // reinitialize the gyro filters with the new values
        validateAndFixGyroConfig();
        gyroInitFilters();
        // reinitialize the PID filters with the new values
        pidInitFilters(currentPidProfile);

        break;
    case MSP_SET_PID_ADVANCED:
        sbufReadU16(src);
        sbufReadU16(src);
        sbufReadU16(src); // was pidProfile.yaw_p_limit
        sbufReadU8(src); // reserved
        sbufReadU8(src); // was vbatPidCompensation
#if defined(USE_FEEDFORWARD)
        currentPidProfile->feedforward_transition = sbufReadU8Constrained(src, 0, FEEDFORWARD_TRANSITION_MAX);
#else
        sbufReadU8(src);
#endif
        sbufReadU8(src); // was low byte of currentPidProfile->dtermSetpointWeight
        sbufReadU8(src); // reserved
        sbufReadU8(src); // reserved
        sbufReadU8(src); // reserved
        currentPidProfile->rateAccelLimit = sbufReadU16Constrained(src, 0, RATE_ACCEL_LIMIT_MAX);
        currentPidProfile->yawRateAccelLimit = sbufReadU16Constrained(src, 0, RATE_ACCEL_LIMIT_MAX);
        if (sbufBytesRemaining(src) >= 2) {
            currentPidProfile->angle_limit = sbufReadU8Constrained(src, ANGLE_LIMIT_MIN, ANGLE_LIMIT_MAX);
            sbufReadU8(src); // was pidProfile.levelSensitivity
        }
        if (sbufBytesRemaining(src) >= 4) {
            sbufReadU16(src); // was currentPidProfile->itermThrottleThreshold
            currentPidProfile->anti_gravity_gain = sbufReadU16Constrained(src, ANTI_GRAVITY_GAIN_OFF, ANTI_GRAVITY_GAIN_MAX);
        }
        if (sbufBytesRemaining(src) >= 2) {
            sbufReadU16(src); // was currentPidProfile->dtermSetpointWeight
        }
        if (sbufBytesRemaining(src) >= 14) {
            // Added in MSP API 1.40
            currentPidProfile->iterm_rotation = !!sbufReadU8(src);
            sbufReadU8(src); // was currentPidProfile->smart_feedforward
#if defined(USE_ITERM_RELAX)
            currentPidProfile->iterm_relax = sbufReadLookupIndex(src, TABLE_ITERM_RELAX);
            currentPidProfile->iterm_relax_type = sbufReadLookupIndex(src, TABLE_ITERM_RELAX_TYPE);
#else
            sbufReadU8(src);
            sbufReadU8(src);
#endif
            sbufReadU8(src); // was abs_control_gain
#if defined(USE_THROTTLE_BOOST)
            currentPidProfile->throttle_boost = sbufReadU8Constrained(src, 0, THROTTLE_BOOST_MAX);
#else
            sbufReadU8(src);
#endif
#if defined(USE_ACRO_TRAINER)
            currentPidProfile->acro_trainer_angle_limit = sbufReadU8Constrained(src, ACRO_TRAINER_ANGLE_LIMIT_MIN, ACRO_TRAINER_ANGLE_LIMIT_MAX);
#else
            sbufReadU8(src);
#endif
            // PID controller feedforward terms
            currentPidProfile->pid[PID_ROLL].F = sbufReadU16Constrained(src, 0, F_GAIN_MAX);
            currentPidProfile->pid[PID_PITCH].F = sbufReadU16Constrained(src, 0, F_GAIN_MAX);
            currentPidProfile->pid[PID_YAW].F = sbufReadU16Constrained(src, 0, F_GAIN_MAX);
            sbufReadU8(src); // was currentPidProfile->antiGravityMode
        }
        if (sbufBytesRemaining(src) >= 7) {
            // Added in MSP API 1.41
#ifdef USE_D_MAX
            currentPidProfile->d_max[PID_ROLL] = sbufReadU8Constrained(src, 0, PID_GAIN_MAX);
            currentPidProfile->d_max[PID_PITCH] = sbufReadU8Constrained(src, 0, PID_GAIN_MAX);
            currentPidProfile->d_max[PID_YAW] = sbufReadU8Constrained(src, 0, PID_GAIN_MAX);
            currentPidProfile->d_max_gain = sbufReadU8Constrained(src, 0, D_MAX_GAIN_MAX);
            currentPidProfile->d_max_advance = sbufReadU8Constrained(src, 0, D_MAX_ADVANCE_MAX);
#else
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
#endif
            sbufReadU8(src); // was use_integrated_yaw
            sbufReadU8(src); // was integrated_yaw_relax
        }
        if(sbufBytesRemaining(src) >= 1) {
            // Added in MSP API 1.42
#if defined(USE_ITERM_RELAX)
            currentPidProfile->iterm_relax_cutoff = sbufReadU8Constrained(src, ITERM_RELAX_CUTOFF_MIN, ITERM_RELAX_CUTOFF_MAX);
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 3) {
            // Added in MSP API 1.43
            currentPidProfile->motor_output_limit = sbufReadU8Constrained(src, MOTOR_OUTPUT_LIMIT_PERCENT_MIN, MOTOR_OUTPUT_LIMIT_PERCENT_MAX);
            currentPidProfile->auto_profile_cell_count = sbufReadS8Constrained(src, AUTO_PROFILE_CELL_COUNT_CHANGE, MAX_AUTO_DETECT_CELL_COUNT);
#if defined(USE_DYN_IDLE)
            currentPidProfile->dyn_idle_min_rpm = sbufReadU8Constrained(src, 0, DYN_IDLE_MIN_RPM_MAX);
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 7) {
            // Added in MSP API 1.44
#if defined(USE_FEEDFORWARD)
            i = sbufReadU8(src);
            if (i >= lookupTables[TABLE_FEEDFORWARD_AVERAGING].valueCount) {
                return MSP_RESULT_ERROR;
            }
            currentPidProfile->feedforward_averaging = i;
            currentPidProfile->feedforward_smooth_factor = sbufReadU8Constrained(src, 0, FEEDFORWARD_SMOOTH_FACTOR_MAX);
            currentPidProfile->feedforward_boost = sbufReadU8Constrained(src, 0, FEEDFORWARD_BOOST_MAX);
            currentPidProfile->feedforward_max_rate_limit = sbufReadU8Constrained(src, 0, FEEDFORWARD_MAX_RATE_LIMIT_MAX);
            currentPidProfile->feedforward_jitter_factor = sbufReadU8Constrained(src, 0, FEEDFORWARD_JITTER_FACTOR_MAX);
#else
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
#endif

#if defined(USE_BATTERY_VOLTAGE_SAG_COMPENSATION)
            currentPidProfile->vbat_sag_compensation = sbufReadU8Constrained(src, 0, VBAT_SAG_COMPENSATION_MAX);
#else
            sbufReadU8(src);
#endif
#if defined(USE_THRUST_LINEARIZATION)
            currentPidProfile->thrustLinearization = sbufReadU8Constrained(src, 0, THRUST_LINEARIZATION_MAX);
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 4) {
            // Added in API 1.45
            currentPidProfile->tpa_mode = sbufReadLookupIndex(src, TABLE_TPA_MODE);
            currentPidProfile->tpa_rate = sbufReadU8Constrained(src, 0, TPA_MAX);
            currentPidProfile->tpa_breakpoint = sbufReadU16(src);
        }

        pidInitConfig(currentPidProfile);
        initEscEndpoints();
        mixerInitProfile();

        break;
    case MSP_SET_SENSOR_CONFIG:
#if defined(USE_ACC)
        accelerometerConfigMutable()->acc_hardware = sbufReadLookupIndex(src, TABLE_ACC_HARDWARE);
#else
        sbufReadU8(src);
#endif
#if defined(USE_BARO)
        barometerConfigMutable()->baro_hardware = sbufReadLookupIndex(src, TABLE_BARO_HARDWARE);
#else
        sbufReadU8(src);
#endif
#if defined(USE_MAG)
        compassConfigMutable()->mag_hardware = sbufReadLookupIndex(src, TABLE_MAG_HARDWARE);
#else
        sbufReadU8(src);
#endif

        if (sbufBytesRemaining(src) >= 1) {
#ifdef USE_RANGEFINDER
            rangefinderConfigMutable()->rangefinder_hardware = sbufReadLookupIndex(src, TABLE_RANGEFINDER_HARDWARE);
#else
            sbufReadU8(src);
#endif
        }

        if (sbufBytesRemaining(src) >= 1) {
#ifdef USE_OPTICALFLOW
            opticalflowConfigMutable()->opticalflow_hardware = sbufReadLookupIndex(src, TABLE_OPTICALFLOW_HARDWARE);
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
#ifdef USE_PITOT
            pitotConfigMutable()->pitot_hardware = sbufReadLookupIndex(src, TABLE_PITOT_HARDWARE);
#else
            sbufReadU8(src);
#endif
        }
        break;

#ifdef USE_ACC
    case MSP_ACC_CALIBRATION:
        if (!ARMING_FLAG(ARMED))
            accStartCalibration();
        break;
#endif

#if defined(USE_MAG)
    case MSP_MAG_CALIBRATION:
        if (!ARMING_FLAG(ARMED)) {
            compassStartCalibration();
        }
#endif

        break;
    case MSP_EEPROM_WRITE:
        if (ARMING_FLAG(ARMED)) {
            return MSP_RESULT_ERROR;
        }

        // This is going to take some time and won't be done where real-time performance is needed so
        // ignore how long it takes to avoid confusing the scheduler
        schedulerIgnoreTaskStateTime();

#if defined(USE_MSP_OVER_TELEMETRY)
        if (featureIsEnabled(FEATURE_RX_SPI) && srcDesc == getMspTelemetryDescriptor()) {
            dispatchAdd(&writeReadEepromEntry, MSP_DISPATCH_DELAY_US);
        } else
#endif
        {
            writeReadEeprom(NULL);
        }

        break;

#ifdef USE_BLACKBOX
    case MSP_SET_BLACKBOX_CONFIG:
        // Don't allow config to be updated while Blackbox is logging
        if (blackboxMayEditConfig()) {
            blackboxConfigMutable()->device = sbufReadLookupIndex(src, TABLE_BLACKBOX_DEVICE);
            const int rateNum = sbufReadU8(src); // was rate_num
            const int rateDenom = sbufReadU8(src); // was rate_denom
            uint16_t pRatio = 0;
            if (sbufBytesRemaining(src) >= 2) {
                // p_ratio specified, so use it directly
                pRatio = sbufReadU16(src);
            } else {
                // p_ratio not specified in MSP, so calculate it from old rateNum and rateDenom
                pRatio = blackboxCalculatePDenom(rateNum, rateDenom);
            }

            if (sbufBytesRemaining(src) >= 1) {
                // sample_rate specified, so use it directly
                const uint8_t sampleRate = sbufReadU8(src);
                blackboxConfigMutable()->sample_rate = MIN(sampleRate, (uint8_t)BLACKBOX_SAMPLE_RATE_MAX);
            } else {
                // sample_rate not specified in MSP, so calculate it from old p_ratio
                blackboxConfigMutable()->sample_rate = blackboxCalculateSampleRate(pRatio);
            }

            // Added in MSP API 1.45
            if (sbufBytesRemaining(src) >= 4) {
                blackboxConfigMutable()->fields_disabled_mask = sbufReadU32(src);
            }
        }
        break;
#endif

#ifdef USE_VTX_COMMON
    case MSP_SET_VTX_CONFIG:
        {
            vtxDevice_t *vtxDevice = vtxCommonDevice();
            vtxDevType_e vtxType = VTXDEV_UNKNOWN;
            if (vtxDevice) {
                vtxType = vtxCommonGetDeviceType(vtxDevice);
            }
            uint16_t newFrequency = sbufReadU16(src);
            if (newFrequency <= VTXCOMMON_MSP_BANDCHAN_CHKVAL) {  // Value is band and channel
                const uint8_t newBand = (newFrequency / 8) + 1;
                const uint8_t newChannel = (newFrequency % 8) + 1;
                vtxSettingsConfigMutable()->band = newBand;
                vtxSettingsConfigMutable()->channel = newChannel;
                vtxSettingsConfigMutable()->freq = vtxCommonLookupFrequency(vtxDevice, newBand, newChannel);
            } else if (newFrequency <= VTX_SETTINGS_MAX_FREQUENCY_MHZ) { // Value is frequency in MHz
                vtxSettingsConfigMutable()->band = 0;
                vtxSettingsConfigMutable()->freq = newFrequency;
            }

            if (sbufBytesRemaining(src) >= 2) {
                vtxSettingsConfigMutable()->power = sbufReadU8Constrained(src, 0, VTX_TABLE_MAX_POWER_LEVELS);
                const uint8_t newPitmode = sbufReadU8(src);
                if (vtxType != VTXDEV_UNKNOWN) {
                    // Delegate pitmode to vtx directly
                    unsigned vtxCurrentStatus;
                    vtxCommonGetStatus(vtxDevice, &vtxCurrentStatus);
                    if ((bool)(vtxCurrentStatus & VTX_STATUS_PIT_MODE) != (bool)newPitmode) {
                        vtxCommonSetPitMode(vtxDevice, newPitmode);
                    }
                }
            }

            if (sbufBytesRemaining(src)) {
                    vtxSettingsConfigMutable()->lowPowerDisarm = sbufReadLookupIndex(src, TABLE_VTX_LOW_POWER_DISARM);
            }

            // API version 1.42 - this parameter kept separate since clients may already be supplying
            if (sbufBytesRemaining(src) >= 2) {
                vtxSettingsConfigMutable()->pitModeFreq = sbufReadU16Constrained(src, 0, VTX_SETTINGS_MAX_FREQUENCY_MHZ);
            }

            // API version 1.42 - extensions for non-encoded versions of the band, channel or frequency
            if (sbufBytesRemaining(src) >= 4) {
                // Added standalone values for band, channel and frequency to move
                // away from the flawed encoded combined method originally implemented.
                uint8_t newBand = sbufReadU8Constrained(src, 0, VTX_TABLE_MAX_BANDS);
                const uint8_t newChannel = sbufReadU8Constrained(src, 0, VTX_TABLE_MAX_CHANNELS);
                uint16_t newFreq = sbufReadU16Constrained(src, 0, VTX_SETTINGS_MAX_FREQUENCY_MHZ);
                if (newBand) {
                    newFreq = vtxCommonLookupFrequency(vtxDevice, newBand, newChannel);
                }
                vtxSettingsConfigMutable()->band = newBand;
                vtxSettingsConfigMutable()->channel = newChannel;
                vtxSettingsConfigMutable()->freq = newFreq;
            }

            // API version 1.42 - extensions for vtxtable support
            if (sbufBytesRemaining(src) >= 4) {
#ifdef USE_VTX_TABLE
                const uint8_t newBandCount = sbufReadU8(src);
                const uint8_t newChannelCount = sbufReadU8(src);
                const uint8_t newPowerCount = sbufReadU8(src);

                if ((newBandCount > VTX_TABLE_MAX_BANDS) ||
                    (newChannelCount > VTX_TABLE_MAX_CHANNELS) ||
                    (newPowerCount > VTX_TABLE_MAX_POWER_LEVELS)) {
                    return MSP_RESULT_ERROR;
                }
                vtxTableConfigMutable()->bands = newBandCount;
                vtxTableConfigMutable()->channels = newChannelCount;
                vtxTableConfigMutable()->powerLevels = newPowerCount;

                // boolean to determine whether the vtxtable should be cleared in
                // expectation that the detailed band/channel and power level messages
                // will follow to repopulate the tables
                if (sbufReadU8(src)) {
                    for (int i = 0; i < VTX_TABLE_MAX_BANDS; i++) {
                        vtxTableConfigClearBand(vtxTableConfigMutable(), i);
                        vtxTableConfigClearChannels(vtxTableConfigMutable(), i, 0);
                    }
                    vtxTableConfigClearPowerLabels(vtxTableConfigMutable(), 0);
                    vtxTableConfigClearPowerValues(vtxTableConfigMutable(), 0);
                }
#else
                sbufReadU8(src);
                sbufReadU8(src);
                sbufReadU8(src);
                sbufReadU8(src);
#endif
            }
#ifdef USE_VTX_MSP
            setMspVtxDeviceStatusReady(srcDesc);
#endif
        }
        break;
#endif

#ifdef USE_VTX_TABLE
    case MSP_SET_VTXTABLE_BAND:
        {
            char bandName[VTX_TABLE_BAND_NAME_LENGTH + 1];
            memset(bandName, 0, VTX_TABLE_BAND_NAME_LENGTH + 1);
            uint16_t frequencies[VTX_TABLE_MAX_CHANNELS];
            memset(frequencies, 0, sizeof(frequencies));
            const uint8_t band = sbufReadU8(src);
            const uint8_t bandNameLength = sbufReadU8(src);
            if (sbufBytesRemaining(src) < bandNameLength) {
                return MSP_RESULT_ERROR;
            }
            for (int i = 0; i < bandNameLength; i++) {
                const char nameChar = sbufReadU8(src);
                if (i < VTX_TABLE_BAND_NAME_LENGTH) {
                    bandName[i] = toupper(nameChar);
                }
            }
            if (sbufBytesRemaining(src) < 3) {
                return MSP_RESULT_ERROR;
            }
            const char bandLetter = toupper(sbufReadU8(src));
            const bool isFactoryBand = (bool)sbufReadU8(src);
            const uint8_t channelCount = sbufReadU8(src);
            if (sbufBytesRemaining(src) < channelCount * (int)sizeof(uint16_t)) {
                return MSP_RESULT_ERROR;
            }
            for (int i = 0; i < channelCount; i++) {
                const uint16_t frequency = sbufReadU16(src);
                if (i < vtxTableConfig()->channels) {
                    frequencies[i] = frequency;
                }
            }

            if (band > 0 && band <= vtxTableConfig()->bands) {
                vtxTableStrncpyWithPad(vtxTableConfigMutable()->bandNames[band - 1], bandName, VTX_TABLE_BAND_NAME_LENGTH);
                vtxTableConfigMutable()->bandLetters[band - 1] = bandLetter;
                vtxTableConfigMutable()->isFactoryBand[band - 1] = isFactoryBand;
                for (int i = 0; i < vtxTableConfig()->channels; i++) {
                    vtxTableConfigMutable()->frequency[band - 1][i] = frequencies[i];
                }
                // If this is the currently selected band then reset the frequency
                if (band == vtxSettingsConfig()->band) {
                    uint16_t newFreq = 0;
                    if (vtxSettingsConfig()->channel > 0 && vtxSettingsConfig()->channel <= vtxTableConfig()->channels) {
                        newFreq = frequencies[vtxSettingsConfig()->channel - 1];
                    }
                    vtxSettingsConfigMutable()->freq = newFreq;
                }
                vtxTableNeedsInit = true;  // reinintialize vtxtable after eeprom write
            } else {
                return MSP_RESULT_ERROR;
            }
#ifdef USE_VTX_MSP
            setMspVtxDeviceStatusReady(srcDesc);
#endif
        }
        break;

    case MSP_SET_VTXTABLE_POWERLEVEL:
        {
            char powerLevelLabel[VTX_TABLE_POWER_LABEL_LENGTH + 1];
            memset(powerLevelLabel, 0, VTX_TABLE_POWER_LABEL_LENGTH + 1);
            const uint8_t powerLevel = sbufReadU8(src);
            const uint16_t powerValue = sbufReadU16(src);
            const uint8_t powerLevelLabelLength = sbufReadU8(src);
            if (sbufBytesRemaining(src) < powerLevelLabelLength) {
                return MSP_RESULT_ERROR;
            }
            for (int i = 0; i < powerLevelLabelLength; i++) {
                const char labelChar = sbufReadU8(src);
                if (i < VTX_TABLE_POWER_LABEL_LENGTH) {
                    powerLevelLabel[i] = toupper(labelChar);
                }
            }

            if (powerLevel > 0 && powerLevel <= vtxTableConfig()->powerLevels) {
                vtxTableConfigMutable()->powerValues[powerLevel - 1] = powerValue;
                vtxTableStrncpyWithPad(vtxTableConfigMutable()->powerLabels[powerLevel - 1], powerLevelLabel, VTX_TABLE_POWER_LABEL_LENGTH);
                vtxTableNeedsInit = true;  // reinintialize vtxtable after eeprom write
            } else {
                return MSP_RESULT_ERROR;
            }
#ifdef USE_VTX_MSP
            setMspVtxDeviceStatusReady(srcDesc);
#endif
        }
        break;
#endif

    case MSP2_SET_MOTOR_OUTPUT_REORDERING:
        {
            if (dataSize < 1) {
                return MSP_RESULT_ERROR;
            }
            const uint8_t arraySize = sbufReadU8(src);
            if (sbufBytesRemaining(src) < MIN(arraySize, MAX_SUPPORTED_MOTORS)) {
                return MSP_RESULT_ERROR;
            }

            for (unsigned i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
                uint8_t value = i;

                if (i < arraySize) {
                    value = sbufReadU8(src);
                }

                motorConfigMutable()->dev.motorOutputReordering[i] = value;
            }
        }
        break;

#ifdef USE_DSHOT
    case MSP2_SEND_DSHOT_COMMAND:
        {
            const bool armed = ARMING_FLAG(ARMED);

            if (!armed) {
                if (sbufBytesRemaining(src) < 3) {
                    return MSP_RESULT_ERROR;
                }
                const uint8_t commandType = sbufReadU8(src);
                const uint8_t motorIndex = sbufReadU8(src);
                const uint8_t commandCount = sbufReadU8(src);
                if (sbufBytesRemaining(src) < commandCount) {
                    return MSP_RESULT_ERROR;
                }

                if (DSHOT_CMD_TYPE_BLOCKING == commandType) {
                    motorDisable();
                }

                for (uint8_t i = 0; i < commandCount; i++) {
                    const uint8_t commandIndex = sbufReadU8(src);
                    dshotCommandWrite(motorIndex, getMotorCount(), commandIndex, commandType);
                }

                if (DSHOT_CMD_TYPE_BLOCKING == commandType) {
                    motorEnable();
                }
            }
        }
        break;
#endif

#ifdef USE_SIMPLIFIED_TUNING
    // Added in MSP API 1.44
    case MSP_SET_SIMPLIFIED_TUNING:
        {
            readSimplifiedPids(currentPidProfile, src);
            readSimplifiedDtermFilters(currentPidProfile, src);
            readSimplifiedGyroFilters(gyroConfigMutable(), src);
            applySimplifiedTuning(currentPidProfile, gyroConfigMutable());
        }
        break;
#endif

#ifdef USE_CAMERA_CONTROL
    case MSP_CAMERA_CONTROL:
        {
            if (ARMING_FLAG(ARMED)) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t key = sbufReadU8(src);
            cameraControlKeyPress(key, 0);
        }
        break;
#endif

    case MSP_SET_ARMING_DISABLED:
        {
            const uint8_t command = sbufReadU8(src);
            uint8_t disableRunawayTakeoff = 0;
#ifndef USE_RUNAWAY_TAKEOFF
            UNUSED(disableRunawayTakeoff);
#endif
            if (sbufBytesRemaining(src)) {
                disableRunawayTakeoff = sbufReadU8(src);
            }
            if (command) {
#if ENABLE_MSP_ARMING_DISABLE
                mspArmingDisableByDescriptor(srcDesc);
                setArmingDisabled(ARMING_DISABLED_MSP);
                if (ARMING_FLAG(ARMED)) {
                    disarm(DISARM_REASON_ARMING_DISABLED);
                }
#endif
#ifdef USE_RUNAWAY_TAKEOFF
                runawayTakeoffTemporaryDisable(false);
#endif
            } else {
                mspArmingEnableByDescriptor(srcDesc);
                if (mspIsMspArmingEnabled()) {
                    unsetArmingDisabled(ARMING_DISABLED_MSP);
#ifdef USE_RUNAWAY_TAKEOFF
                    runawayTakeoffTemporaryDisable(disableRunawayTakeoff);
#endif
                }
            }
        }
        break;

#if defined(USE_FLASHFS) && defined(USE_BLACKBOX)
    case MSP_DATAFLASH_ERASE:
        blackboxEraseAll();

        break;
#endif


#ifdef USE_GPS
    case MSP2_SENSOR_GPS:
        if (sbufBytesRemaining(src) < MSP2_SENSOR_GPS_PAYLOAD_SIZE) {
            return MSP_RESULT_ERROR;
        }
        (void)sbufReadU8(src);              // instance
        (void)sbufReadU16(src);             // gps_week
        gpsSol.time = sbufReadU32(src);     // ms_tow
        gpsSetFixState(sbufReadU8(src) != 0); // fix_type
        gpsSol.numSat = sbufReadU8(src);    // satellites_in_view
        gpsSol.acc.hAcc = sbufReadU16(src) * 10; // horizontal_pos_accuracy - convert cm to mm
        gpsSol.acc.vAcc = sbufReadU16(src) * 10; // vertical_pos_accuracy - convert cm to mm
        gpsSol.acc.sAcc = sbufReadU16(src) * 10; // horizontal_vel_accuracy - convert cm to mm
        gpsSol.dop.pdop = sbufReadU16(src); // hdop in 4.4 and earlier, pdop in 4.5 and above
        gpsSol.llh.lon = sbufReadU32(src);
        gpsSol.llh.lat = sbufReadU32(src);
        gpsSol.llh.altCm = sbufReadU32(src); // alt
        int32_t ned_vel_north = constrain((int32_t)sbufReadU32(src), INT16_MIN, INT16_MAX); // ned_vel_north, cm/s
        int32_t ned_vel_east = constrain((int32_t)sbufReadU32(src), INT16_MIN, INT16_MAX);   // ned_vel_east, cm/s
        gpsSol.velned.velN = ned_vel_north;
        gpsSol.velned.velE = ned_vel_east;
        gpsSol.groundSpeed = (uint16_t)sqrtf(((float)ned_vel_north * ned_vel_north) + ((float)ned_vel_east * ned_vel_east));
        gpsSol.velned.velD = constrain((int32_t)sbufReadU32(src), INT16_MIN, INT16_MAX); // ned_vel_down, cm/s
        gpsSol.speed3d = (uint16_t)sqrtf(((float)gpsSol.groundSpeed * gpsSol.groundSpeed) + ((float)gpsSol.velned.velD * gpsSol.velned.velD)); // cm/s
        gpsSol.groundCourse = ((uint16_t)sbufReadU16(src) % 36000) / 10; // incoming value expected to be in centidegrees, output value in decidegrees
        (void)sbufReadU16(src);             // true_yaw
        (void)sbufReadU16(src);             // year
        (void)sbufReadU8(src);              // month
        (void)sbufReadU8(src);              // day
        (void)sbufReadU8(src);              // hour
        (void)sbufReadU8(src);              // min
        (void)sbufReadU8(src);              // sec
        GPS_update |= GPS_MSP_UPDATE;        // MSP data signalisation to GPS functions
        break;

    case MSP_SET_RAW_GPS:
        gpsSetFixState(sbufReadU8(src));
        gpsSol.numSat = sbufReadU8(src);
        gpsSol.llh.lat = sbufReadU32(src);
        gpsSol.llh.lon = sbufReadU32(src);
        gpsSol.llh.altCm = sbufReadU16(src) * 100; // alt changed from 1m to 0.01m per lsb since MSP API 1.39 by RTH. Received MSP altitudes in 1m per lsb have to upscaled.
        gpsSol.groundSpeed = sbufReadU16(src);
        GPS_update |= GPS_MSP_UPDATE;        // MSP data signalisation to GPS functions
        break;
#endif // USE_GPS
    case MSP_SET_FEATURE_CONFIG:
        featureConfigReplace(sbufReadU32(src));
        break;

#ifdef USE_BEEPER
    case MSP_SET_BEEPER_CONFIG:
        beeperConfigMutable()->beeper_off_flags = sbufReadU32(src) & BEEPER_ALLOWED_MODES;
        if (sbufBytesRemaining(src) >= 1) {
#ifdef USE_DSHOT
            beeperConfigMutable()->dshotBeaconTone = sbufReadU8Constrained(src, DSHOT_CMD_BEACON1, DSHOT_CMD_BEACON5);
#else
            beeperConfigMutable()->dshotBeaconTone = sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 4) {
            beeperConfigMutable()->dshotBeaconOffFlags = sbufReadU32(src) & DSHOT_BEACON_ALLOWED_MODES;
        }
        break;
#endif

    case MSP_SET_BOARD_ALIGNMENT_CONFIG:
        boardAlignmentMutable()->rollDegrees = sbufReadS16Constrained(src, BOARD_ALIGNMENT_MIN, BOARD_ALIGNMENT_MAX);
        boardAlignmentMutable()->pitchDegrees = sbufReadS16Constrained(src, BOARD_ALIGNMENT_MIN, BOARD_ALIGNMENT_MAX);
        boardAlignmentMutable()->yawDegrees = sbufReadS16Constrained(src, BOARD_ALIGNMENT_MIN, BOARD_ALIGNMENT_MAX);
        break;

    case MSP_SET_MIXER_CONFIG:
#ifndef USE_QUAD_MIXER_ONLY
        {
            const uint8_t mixerMode = sbufReadU8(src);
            if (mixerMode < MIXER_TRI || mixerMode > MIXER_OCTOX8P) {
                return MSP_RESULT_ERROR;
            }
            mixerConfigMutable()->mixerMode = mixerMode;
        }
#else
        sbufReadU8(src);
#endif
        if (sbufBytesRemaining(src) >= 1) {
            mixerConfigMutable()->yaw_motors_reversed = sbufReadU8(src);
        }
        break;

    case MSP_SET_RX_CONFIG: {
        // Read and validate everything up to the rx min/max pair before changing the config
#ifdef USE_SERIALRX
        const uint8_t serialrxProvider = sbufReadLookupIndex(src, TABLE_SERIAL_RX);
#else
        const uint8_t serialrxProvider = sbufReadU8(src);
#endif
        const uint16_t maxcheck = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);
        const uint16_t midrc = sbufReadU16Constrained(src, RX_MIDRC_MIN, RX_MIDRC_MAX);
        const uint16_t mincheck = sbufReadU16Constrained(src, PWM_PULSE_MIN, RX_MIN_CHECK_MAX);
        const uint8_t spektrumSatBind = sbufReadU8Constrained(src, 0, SPEKTRUM_SAT_BIND_MAX);
        if (mincheck >= maxcheck) {
            return MSP_RESULT_ERROR;
        }
        const bool hasRxUsec = sbufBytesRemaining(src) >= 4;
        uint16_t rxMinUsec = 0;
        uint16_t rxMaxUsec = 0;
        if (hasRxUsec) {
            rxMinUsec = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);
            rxMaxUsec = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);
            if (rxMinUsec >= rxMaxUsec) {
                return MSP_RESULT_ERROR;
            }
        }
        rxConfigMutable()->serialrx_provider = serialrxProvider;
        rxConfigMutable()->maxcheck = maxcheck;
        rxConfigMutable()->midrc = midrc;
        rxConfigMutable()->mincheck = mincheck;
        rxConfigMutable()->spektrum_sat_bind = spektrumSatBind;
        if (hasRxUsec) {
            rxConfigMutable()->rx_min_usec = rxMinUsec;
            rxConfigMutable()->rx_max_usec = rxMaxUsec;
        }
        if (sbufBytesRemaining(src) >= 4) {
            sbufReadU8(src); // not required in API 1.44, was rxConfigMutable()->rcInterpolation
            sbufReadU8(src); // not required in API 1.44, was rxConfigMutable()->rcInterpolationInterval
            rxConfigMutable()->airModeActivateThreshold = (sbufReadU16Constrained(src, PWM_RANGE_MIN, PWM_RANGE_MAX) - PWM_RANGE_MIN) / 10;
        }
        if (sbufBytesRemaining(src) >= 6) {
#ifdef USE_RX_SPI
            rxSpiConfigMutable()->rx_spi_protocol = sbufReadLookupIndex(src, TABLE_RX_SPI);
            rxSpiConfigMutable()->rx_spi_id = sbufReadU32(src);
            rxSpiConfigMutable()->rx_spi_rf_channel_count = sbufReadU8(src);
#else
            sbufReadU8(src);
            sbufReadU32(src);
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
            rxConfigMutable()->fpvCamAngleDegrees = sbufReadU8Constrained(src, 0, RX_FPV_CAM_ANGLE_MAX);
        }
        if (sbufBytesRemaining(src) >= 6) {
            // Added in MSP API 1.40
            sbufReadU8(src); // not required in API 1.44, was rxConfigMutable()->rcSmoothingChannels
#if defined(USE_RC_SMOOTHING_FILTER)
            sbufReadU8(src); // not required in API 1.44, was rc_smoothing_type
            configRebootUpdateCheckU8(&rxConfigMutable()->rc_smoothing_setpoint_cutoff, sbufReadU8(src));
            configRebootUpdateCheckU8(&rxConfigMutable()->rc_smoothing_throttle_cutoff, sbufReadU8(src)); // was rc_smoothing_feedforward_cutoff
            configRebootUpdateCheckU8(&rxConfigMutable()->rc_smoothing_auto_factor_throttle, sbufReadU8Constrained(src, RC_SMOOTHING_AUTO_FACTOR_MIN, RC_SMOOTHING_AUTO_FACTOR_MAX)); // was rc_smoothing_input_type
            sbufReadU8(src); // not required in API 1.44, was rc_smoothing_derivative_type
#else
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
            // Added in MSP API 1.40
            // Kept separate from the section above to work around missing Configurator support in version < 10.4.2
#if defined(USE_USB_CDC_HID)
            usbDevConfigMutable()->type = !!sbufReadU8(src);
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
            // Added in MSP API 1.42
#if defined(USE_RC_SMOOTHING_FILTER)
            // Added extra validation/range constraint for rc_smoothing_auto_factor as a workaround for a bug in
            // the 10.6 configurator where it was possible to submit an invalid out-of-range value. We might be
            // able to remove the constraint at some point in the future once the affected versions are deprecated
            // enough that the risk is low.
            configRebootUpdateCheckU8(&rxConfigMutable()->rc_smoothing_auto_factor_rpy, sbufReadU8Constrained(src, RC_SMOOTHING_AUTO_FACTOR_MIN, RC_SMOOTHING_AUTO_FACTOR_MAX));
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
            // Added in MSP API 1.44
#if defined(USE_RC_SMOOTHING_FILTER)
            configRebootUpdateCheckU8(&rxConfigMutable()->rc_smoothing, !!sbufReadU8(src));
#else
            sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 6) {
            // Added in MSP API 1.45
#ifdef USE_RX_EXPRESSLRS
            sbufReadData(src, rxExpressLrsSpiConfigMutable()->UID, 6);
#else
            uint8_t emptyUid[6];
            sbufReadData(src, emptyUid, 6);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
#ifdef USE_RX_EXPRESSLRS
            // Added in MSP API 1.47
            rxExpressLrsSpiConfigMutable()->modelId = sbufReadU8(src);
#else
            sbufReadU8(src);
#endif
        }
        break;
    }
    case MSP_SET_FAILSAFE_CONFIG:
        failsafeConfigMutable()->failsafe_delay = sbufReadU8Constrained(src, FAILSAFE_DELAY_MIN, FAILSAFE_DELAY_MAX);
        failsafeConfigMutable()->failsafe_landing_time = sbufReadU8Constrained(src, 0, FAILSAFE_LANDING_TIME_MAX);
        failsafeConfigMutable()->failsafe_throttle = sbufReadU16Constrained(src, PWM_PULSE_MIN, PWM_PULSE_MAX);
        failsafeConfigMutable()->failsafe_switch_mode = sbufReadLookupIndex(src, TABLE_FAILSAFE_SWITCH_MODE);
        failsafeConfigMutable()->failsafe_throttle_low_delay = sbufReadU16Constrained(src, 0, FAILSAFE_THROTTLE_LOW_DELAY_MAX);
        failsafeConfigMutable()->failsafe_procedure = sbufReadLookupIndex(src, TABLE_FAILSAFE);
        break;

    case MSP_SET_RXFAIL_CONFIG:
        i = sbufReadU8(src);
        if (i < MAX_SUPPORTED_RC_CHANNEL_COUNT) {
            rxFailsafeChannelConfigsMutable(i)->mode = sbufReadU8(src);
            rxFailsafeChannelConfigsMutable(i)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(sbufReadU16(src));
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_RSSI_CONFIG:
        rxConfigMutable()->rssi_channel = sbufReadU8Constrained(src, 0, MAX_SUPPORTED_RC_CHANNEL_COUNT);
        break;

    case MSP_SET_RX_MAP: {
        uint8_t rcmap[RX_MAPPABLE_CHANNEL_COUNT];
        for (int i = 0; i < RX_MAPPABLE_CHANNEL_COUNT; i++) {
            rcmap[i] = sbufReadU8(src);
            if (rcmap[i] >= RX_MAPPABLE_CHANNEL_COUNT) {
                return MSP_RESULT_ERROR;
            }
        }
        memcpy(rxConfigMutable()->rcmap, rcmap, sizeof(rcmap));
        break;
    }

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_SET_LED_COLORS:
        for (int i = 0; i < LED_CONFIGURABLE_COLOR_COUNT; i++) {
            hsvColor_t *color = &ledStripStatusModeConfigMutable()->colors[i];
            color->h = sbufReadU16Constrained(src, 0, HSV_HUE_MAX);
            color->s = sbufReadU8(src);
            color->v = sbufReadU8(src);
        }
        break;
#endif

#ifdef USE_LED_STRIP
    case MSP_SET_LED_STRIP_CONFIG:
        {
            i = sbufReadU8(src);
            if (i >= LED_STRIP_MAX_LENGTH || dataSize != (1 + 4)) {
                return MSP_RESULT_ERROR;
            }
#ifdef USE_LED_STRIP_STATUS_MODE
            ledConfig_t *ledConfig = &ledStripStatusModeConfigMutable()->ledConfigs[i];
            *ledConfig = sbufReadU32(src);
            reevaluateLedConfig();
#else
            sbufReadU32(src);
#endif
            // API 1.41 - selected ledstrip_profile
            if (sbufBytesRemaining(src) >= 1) {
                ledStripConfigMutable()->ledstrip_profile = sbufReadLookupIndex(src, TABLE_LED_PROFILE);
            }
        }
        break;
#endif

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_SET_LED_STRIP_MODECOLOR:
        {
            ledModeIndex_e modeIdx = sbufReadU8(src);
            int funIdx = sbufReadU8(src);
            int color = sbufReadU8(src);

            if (!setModeColor(modeIdx, funIdx, color)) {
                return MSP_RESULT_ERROR;
            }
        }
        break;
#endif

    case MSP_SET_NAME:
        memset(pilotConfigMutable()->craftName, 0, sizeof(pilotConfigMutable()->craftName));
        sbufReadData(src, pilotConfigMutable()->craftName, MIN(ARRAYLEN(pilotConfigMutable()->craftName) - 1, dataSize));
#ifdef USE_OSD
        osdAnalyzeActiveElements();
#endif
        break;

#ifdef USE_RTC_TIME
    case MSP_SET_RTC:
        {
            // Use seconds and milliseconds to make senders
            // easier to implement. Generating a 64 bit value
            // might not be trivial in some platforms.
            const uint32_t secs = sbufReadU32(src); // unsigned on the wire, so good until 2106
            const uint16_t millis = sbufReadU16(src);
            rtcTime_t t = rtcTimeMake(secs, millis);
            rtcSet(&t);
        }

        break;
#endif

    case MSP_SET_TX_INFO:
        setRssiMsp(sbufReadU8(src));

        break;

#if defined(USE_BOARD_INFO)
    case MSP_SET_BOARD_INFO:
        if (!boardInformationIsSet()) {
            if (sbufBytesRemaining(src) < 1) {
                return MSP_RESULT_ERROR;
            }
            uint8_t length = sbufReadU8(src);
            if (sbufBytesRemaining(src) < length) {
                return MSP_RESULT_ERROR;
            }
            char boardName[MAX_BOARD_NAME_LENGTH + 1];
            sbufReadData(src, boardName, MIN(length, MAX_BOARD_NAME_LENGTH));
            if (length > MAX_BOARD_NAME_LENGTH) {
                sbufAdvance(src, length - MAX_BOARD_NAME_LENGTH);
                length = MAX_BOARD_NAME_LENGTH;
            }
            boardName[length] = '\0';
            if (sbufBytesRemaining(src) < 1) {
                return MSP_RESULT_ERROR;
            }
            length = sbufReadU8(src);
            if (sbufBytesRemaining(src) < length) {
                return MSP_RESULT_ERROR;
            }
            char manufacturerId[MAX_MANUFACTURER_ID_LENGTH + 1];
            sbufReadData(src, manufacturerId, MIN(length, MAX_MANUFACTURER_ID_LENGTH));
            if (length > MAX_MANUFACTURER_ID_LENGTH) {
                sbufAdvance(src, length - MAX_MANUFACTURER_ID_LENGTH);
                length = MAX_MANUFACTURER_ID_LENGTH;
            }
            manufacturerId[length] = '\0';

            setBoardName(boardName);
            setManufacturerId(manufacturerId);
            persistBoardInformation();
        } else {
            return MSP_RESULT_ERROR;
        }

        break;
#if defined(USE_SIGNATURE)
    case MSP_SET_SIGNATURE:
        if (!signatureIsSet()) {
            uint8_t signature[SIGNATURE_LENGTH];
            sbufReadData(src, signature, SIGNATURE_LENGTH);
            setSignature(signature);
            persistSignature();
        } else {
            return MSP_RESULT_ERROR;
        }

        break;
#endif
#endif // USE_BOARD_INFO
#if defined(USE_RX_BIND)
    case MSP2_BETAFLIGHT_BIND:
        if (!startRxBind()) {
            return MSP_RESULT_ERROR;
        }

        break;
#endif

    case MSP2_SET_TEXT:
        {
            // type byte, then length byte followed by the actual characters
            const unsigned textType = sbufReadU8(src);

            char* textVar;
            unsigned textSpace;
            switch (textType) {
                case MSP2TEXT_PILOT_NAME:
                    textVar = pilotConfigMutable()->pilotName;
                    textSpace = sizeof(pilotConfigMutable()->pilotName) - 1;
                    break;

                case MSP2TEXT_CRAFT_NAME:
                    textVar = pilotConfigMutable()->craftName;
                    textSpace = sizeof(pilotConfigMutable()->craftName) - 1;
                    break;

                case MSP2TEXT_PID_PROFILE_NAME:
                    textVar = currentPidProfile->profileName;
                    textSpace = sizeof(currentPidProfile->profileName) - 1;
                    break;

                case MSP2TEXT_RATE_PROFILE_NAME:
                    textVar = currentControlRateProfile->profileName;
                    textSpace = sizeof(currentControlRateProfile->profileName) - 1;
                    break;

                case MSP2TEXT_BATTERY_PROFILE_NAME:
                    textVar = batteryProfilesMutable(systemConfig()->activeBatteryProfile)->profileName;
                    textSpace = MAX_BATTERY_PROFILE_NAME_LENGTH;
                    break;
#if ENABLE_PSAS
                case MSP2TEXT_PSAS_PROFILE_NAME:
                    textVar = currentPsasProfile->profileName;
                    textSpace = sizeof(currentPsasProfile->profileName) - 1;
                    break;
#endif
                case MSP2TEXT_CUSTOM_MSG_0:
                case MSP2TEXT_CUSTOM_MSG_0 + 1:
                case MSP2TEXT_CUSTOM_MSG_0 + 2:
                case MSP2TEXT_CUSTOM_MSG_0 + 3: {
                    unsigned msgIdx = textType - MSP2TEXT_CUSTOM_MSG_0;
                    if (msgIdx < OSD_CUSTOM_MSG_COUNT) {
                        textVar = pilotConfigMutable()->message[msgIdx];
                        textSpace = sizeof(pilotConfigMutable()->message[msgIdx]) - 1;
                    } else {
                        return MSP_RESULT_ERROR;
                    }
                    break;
                }
                default:
                    return MSP_RESULT_ERROR;
            }

            const unsigned declaredLength = sbufReadU8(src);
            if (sbufBytesRemaining(src) < (int)declaredLength) {
                return MSP_RESULT_ERROR;
            }
            const unsigned textLength = MIN(textSpace, declaredLength);
            textVar[textLength] = '\0';
            sbufReadData(src, textVar, textLength);

#ifdef USE_OSD
            if (textType == MSP2TEXT_PILOT_NAME || textType == MSP2TEXT_CRAFT_NAME) {
                osdAnalyzeActiveElements();
            }
#endif
        }
        break;

#ifdef USE_LED_STRIP
    case MSP2_SET_LED_STRIP_CONFIG_VALUES:
        ledStripConfigMutable()->ledstrip_brightness = sbufReadU8Constrained(src, LED_STRIP_BRIGHTNESS_MIN, LED_STRIP_BRIGHTNESS_MAX);
        ledStripConfigMutable()->ledstrip_rainbow_delta = sbufReadU16Constrained(src, 0, HSV_HUE_MAX);
        ledStripConfigMutable()->ledstrip_rainbow_freq = sbufReadU16Constrained(src, LED_STRIP_RAINBOW_FREQ_MIN, LED_STRIP_RAINBOW_FREQ_MAX);
        break;
#endif

    case MSP2_SET_BATTERY_PROFILE: {
        const unsigned expectedSize =
            sizeof(uint8_t) +        // profileIndex
            (sizeof(uint16_t) * 5) + // vbat min/max/warn/full + capacity
            (sizeof(uint8_t) * 2);   // forceBatteryCellCount + consumptionWarningPercentage
        if (sbufBytesRemaining(src) < (int)expectedSize) {
            return MSP_RESULT_ERROR;
        }

        const uint8_t profileIndex = sbufReadU8(src);
        if (profileIndex >= BATTERY_PROFILE_COUNT) {
            return MSP_RESULT_ERROR;
        }
        const uint16_t vbatMin = sbufReadU16(src);
        const uint16_t vbatMax = sbufReadU16(src);
        const uint16_t vbatWarn = sbufReadU16(src);
        const uint16_t vbatFull = sbufReadU16(src);
        const uint16_t capacity = sbufReadU16(src);
        const uint8_t forceCellCount = sbufReadU8(src);
        const uint8_t consumptionWarnPct = sbufReadU8(src);
        if (vbatMin < VBAT_CELL_VOTAGE_RANGE_MIN || vbatMax > VBAT_CELL_VOTAGE_RANGE_MAX || vbatMin > vbatWarn || vbatWarn > vbatFull || vbatFull > vbatMax) {
            return MSP_RESULT_ERROR;
        }
        if (forceCellCount > BATTERY_FORCE_CELL_COUNT_MAX || consumptionWarnPct > BATTERY_CONSUMPTION_WARNING_PERCENT_MAX) {
            return MSP_RESULT_ERROR;
        }
        batteryProfile_t *profile = batteryProfilesMutable(profileIndex);
        profile->vbatmincellvoltage = vbatMin;
        profile->vbatmaxcellvoltage = vbatMax;
        profile->vbatwarningcellvoltage = vbatWarn;
        profile->vbatfullcellvoltage = vbatFull;
        profile->batteryCapacity = capacity;
        profile->forceBatteryCellCount = forceCellCount;
        profile->consumptionWarningPercentage = consumptionWarnPct;
        break;
    }

#if ENABLE_PSAS
    case MSP_SET_PSAS_CONFIG: {
        if (ARMING_FLAG(ARMED)) {
            return MSP_RESULT_ERROR;
        }
        const uint32_t expectedSize = 63;
        if (dataSize < expectedSize) {
            return MSP_RESULT_ERROR;
        }
        // Parse into a temporary copy so a rejected request leaves the live
        // profile untouched.
        psasProfile_t tempProfile = *currentPsasProfile;

        tempProfile.psas_stick_gain[0] = sbufReadU8Constrained(src, PSAS_STICK_GAIN_MIN, PSAS_STICK_GAIN_MAX);
        tempProfile.psas_stick_gain[1] = sbufReadU8Constrained(src, PSAS_STICK_GAIN_MIN, PSAS_STICK_GAIN_MAX);
        tempProfile.psas_stick_gain[2] = MIN(sbufReadU8(src), PSAS_STICK_GAIN_MAX);
        tempProfile.psas_damping_gain[0] = MIN(sbufReadU16(src), PSAS_DAMPING_GAIN_MAX);
        tempProfile.psas_damping_gain[1] = MIN(sbufReadU16(src), PSAS_DAMPING_GAIN_MAX);
        tempProfile.psas_damping_gain[2] = MIN(sbufReadU16(src), PSAS_DAMPING_GAIN_MAX);
        tempProfile.psas_pitch_damping_filter_freq = MIN(sbufReadU16(src), PSAS_DAMPING_FILTER_FREQ_MAX);
        tempProfile.psas_accel_z_filter_freq = MIN(sbufReadU8(src), PSAS_ACCEL_FILTER_FREQ_MAX);
        tempProfile.psas_pitch_stability_gain = MIN(sbufReadU16(src), PSAS_STABILITY_GAIN_MAX);
        tempProfile.psas_pitch_accel_p_gain = MIN(sbufReadU16(src), PSAS_PITCH_ACCEL_P_GAIN_MAX);
        tempProfile.psas_pitch_accel_i_gain = MIN(sbufReadU8(src), PSAS_PITCH_ACCEL_I_GAIN_MAX);
        tempProfile.psas_pitch_accel_max = sbufReadU8Constrained(src, PSAS_PITCH_POSITIVE_ACCEL_MIN, PSAS_PITCH_POSITIVE_ACCEL_MAX);
        tempProfile.psas_pitch_accel_min = sbufReadU8Constrained(src, PSAS_PITCH_NEGATIVE_ACCEL_MIN, PSAS_PITCH_NEGATIVE_ACCEL_MAX);
        tempProfile.psas_yaw_damping_filter_freq = MIN(sbufReadU16(src), PSAS_DAMPING_FILTER_FREQ_MAX);
        tempProfile.psas_accel_y_filter_freq = MIN(sbufReadU8(src), PSAS_ACCEL_FILTER_FREQ_MAX);
        tempProfile.psas_yaw_stability_gain = MIN(sbufReadU16(src), PSAS_STABILITY_GAIN_MAX);
        tempProfile.psas_wing_load = MIN(sbufReadU16(src), PSAS_WING_LOAD_MAX);
        tempProfile.psas_air_density = sbufReadU16Constrained(src, PSAS_AIR_DENSITY_MIN, PSAS_AIR_DENSITY_MAX);
        tempProfile.psas_lift_c_limit = sbufReadU8Constrained(src, PSAS_LIFT_C_LIMIT_MIN, PSAS_LIFT_C_LIMIT_MAX);
        tempProfile.psas_aoa_limiter_gain = MIN(sbufReadU8(src), PSAS_AOA_LIMITER_GAIN_MAX);
        tempProfile.psas_lift_coef_filter_freq = sbufReadU8Constrained(src, PSAS_LIFT_COEF_FILTER_FREQ_MIN, PSAS_LIFT_COEF_FILTER_FREQ_MAX);
        tempProfile.psas_aoa_limiter_forecast_time = MIN(sbufReadU8(src), PSAS_AOA_LIMITER_FORECAST_TIME_MAX);
        tempProfile.psas_aoa_limiter_tau_return = sbufReadU8Constrained(src, PSAS_AOA_LIMITER_TAU_RETURN_MIN, PSAS_AOA_LIMITER_TAU_RETURN_MAX);
        tempProfile.psas_servo_time = sbufReadU16Constrained(src, PSAS_SERVO_TIME_MIN, PSAS_SERVO_TIME_MAX);
        tempProfile.psas_roll_yaw_clift_start = MIN(sbufReadU8(src), PSAS_LIFT_C_LIMIT_MAX);
        tempProfile.psas_roll_yaw_clift_stop = MIN(sbufReadU8(src), PSAS_LIFT_C_LIMIT_MAX);
        tempProfile.psas_roll_to_yaw_link = MIN(sbufReadU8(src), PSAS_ROLL_TO_YAW_LINK_MAX);
        tempProfile.psas_speed_curve_enabled_mask = sbufReadU8(src) & PSAS_SPEED_CURVE_ENABLED_MASK_MAX;
        tempProfile.psas_speed_optimum_vref = sbufReadU8Constrained(src, PSAS_SPEED_OPTIMUM_VREF_MIN, PSAS_SPEED_OPTIMUM_VREF_MAX);
        tempProfile.psas_speed_main_curve_power =  sbufReadU8Constrained(src, PSAS_SPEED_CURVE_POWER_MIN, PSAS_SPEED_CURVE_POWER_MAX);
        tempProfile.psas_speed_roll_stick_curve_power = sbufReadU8Constrained(src, PSAS_SPEED_CURVE_POWER_MIN, PSAS_SPEED_CURVE_POWER_MAX);
        tempProfile.psas_speed_main_curve_min = sbufReadU16Constrained(src, PSAS_SPEED_CURVE_MINIMUM_MIN, PSAS_SPEED_CURVE_MINIMUM_MAX);
        tempProfile.psas_speed_main_curve_max = sbufReadU16Constrained(src, PSAS_SPEED_CURVE_MAXIMUM_MIN, PSAS_SPEED_CURVE_MAXIMUM_MAX);
        tempProfile.psas_speed_stick_curve_min = sbufReadU16Constrained(src, PSAS_SPEED_CURVE_MINIMUM_MIN, PSAS_SPEED_CURVE_MINIMUM_MAX);
        tempProfile.psas_speed_stick_curve_max = sbufReadU16Constrained(src, PSAS_SPEED_CURVE_MAXIMUM_MIN, PSAS_SPEED_CURVE_MAXIMUM_MAX);
        tempProfile.psas_speed_curve_mode = sbufReadLookupIndex(src, TABLE_PSAS_SPEED_CURVE_MODE);
#ifndef USE_GPS
        if (tempProfile.psas_speed_curve_mode == SPEED_CURVE_MODE_SPEED_GPS) {
            return MSP_RESULT_ERROR;
        }
#endif
#ifndef USE_PITOT
        if (tempProfile.psas_speed_curve_mode == SPEED_CURVE_MODE_AIRSPEED_PITOT) {
            return MSP_RESULT_ERROR;
        }
#endif
        tempProfile.psas_trim_enabled_mask = sbufReadU8(src) & PSAS_TRIMMING_ENABLED_MASK_MAX;
        tempProfile.psas_trim_deadband = sbufReadU8Constrained(src, PSAS_TRIM_DEADBAND_MIN, PSAS_TRIM_DEADBAND_MAX);
        tempProfile.psas_trim_lowpass_time = sbufReadU16Constrained(src, PSAS_TRIM_LOWPASS_TIME_MIN, PSAS_TRIM_LOWPASS_TIME_MAX);
        tempProfile.psas_trim_rate = sbufReadU8Constrained(src, PSAS_TRIM_RATE_MIN, PSAS_TRIM_RATE_MAX);
        tempProfile.psas_trim_limit = sbufReadU8Constrained(src, PSAS_TRIMMING_OUTPUT_RANGE_MIN, PSAS_TRIMMING_OUTPUT_RANGE);
        tempProfile.psas_trim_tau_reset = sbufReadU16Constrained(src, PSAS_TRIM_TAU_RESET_MIN, PSAS_TRIM_TAU_RESET_MAX);
        tempProfile.psas_trim_neutral[0] = sbufReadS8Constrained(src, -PSAS_TRIMMING_OUTPUT_RANGE, PSAS_TRIMMING_OUTPUT_RANGE);
        tempProfile.psas_trim_neutral[1] = sbufReadS8Constrained(src, -PSAS_TRIMMING_OUTPUT_RANGE, PSAS_TRIMMING_OUTPUT_RANGE);
        tempProfile.psas_trim_neutral[2] = sbufReadS8Constrained(src, -PSAS_TRIMMING_OUTPUT_RANGE, PSAS_TRIMMING_OUTPUT_RANGE);
        tempProfile.psas_trim_entry_mode = sbufReadLookupIndex(src, TABLE_PSAS_TRIM_ENTRY_MODE);
        // Commit only after validation succeeded.
        *currentPsasProfile = tempProfile;
        psasInit(currentPsasProfile);
        break;
    }

    case MSP_SET_RESET_CURR_PSAS:
        if (ARMING_FLAG(ARMED)) {
            return MSP_RESULT_ERROR;
        }
        resetPsasProfile(currentPsasProfile);
        psasInit(currentPsasProfile);
        break;
#endif

    case MSP_SET_WING: {
        const unsigned expectedSize =
            (sizeof(uint8_t) * (2 * XYZ_AXIS_COUNT + 5)) +
            (sizeof(uint16_t) * (2 * XYZ_AXIS_COUNT + 11));
        if (sbufBytesRemaining(src) < (int)expectedSize) {
            return MSP_RESULT_ERROR;
        }

        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            currentPidProfile->pid[i].S = sbufReadU8Constrained(src, 0, PID_GAIN_MAX);
        }
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            currentPidProfile->spa_center[i] = sbufReadU16(src);
        }
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            currentPidProfile->spa_width[i] = sbufReadU16(src);
        }
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            currentPidProfile->spa_mode[i] = sbufReadLookupIndex(src, TABLE_SPA_MODE);
        }
#ifdef USE_ADVANCED_TPA
        currentPidProfile->tpa_curve_type = sbufReadLookupIndex(src, TABLE_TPA_CURVE_TYPE);
#else
        currentPidProfile->tpa_curve_type = sbufReadU8(src);
#endif
        currentPidProfile->tpa_curve_stall_throttle = sbufReadU8Constrained(src, 0, TPA_CURVE_STALL_THROTTLE_MAX);
        currentPidProfile->tpa_curve_pid_thr0 = sbufReadU16Constrained(src, 0, TPA_CURVE_PID_MAX);
        currentPidProfile->tpa_curve_pid_thr100 = sbufReadU16Constrained(src, 0, TPA_CURVE_PID_MAX);
        currentPidProfile->tpa_curve_expo = sbufReadS8Constrained(src, TPA_CURVE_EXPO_MIN, TPA_CURVE_EXPO_MAX);
#ifdef USE_WING
        currentPidProfile->tpa_speed_type = sbufReadLookupIndex(src, TABLE_TPA_SPEED_TYPE);
#else
        currentPidProfile->tpa_speed_type = sbufReadU8(src);
#endif
        currentPidProfile->tpa_speed_basic_delay = sbufReadU16Constrained(src, TPA_SPEED_PARAM_MIN, UINT16_MAX);
        currentPidProfile->tpa_speed_basic_gravity = sbufReadU16Constrained(src, TPA_SPEED_PARAM_MIN, UINT16_MAX);
        currentPidProfile->tpa_speed_adv_prop_pitch = sbufReadU16(src);
        currentPidProfile->tpa_speed_adv_mass = sbufReadU16Constrained(src, TPA_SPEED_PARAM_MIN, UINT16_MAX);
        currentPidProfile->tpa_speed_adv_drag_k = sbufReadU16Constrained(src, TPA_SPEED_PARAM_MIN, UINT16_MAX);
        currentPidProfile->tpa_speed_adv_thrust = sbufReadU16Constrained(src, TPA_SPEED_PARAM_MIN, UINT16_MAX);
        currentPidProfile->tpa_speed_max_voltage = sbufReadU16(src);
        currentPidProfile->tpa_speed_pitch_offset = (int16_t)sbufReadU16(src);
#ifdef USE_WING
        currentPidProfile->yaw_type = sbufReadLookupIndex(src, TABLE_YAW_TYPE);
#else
        currentPidProfile->yaw_type = sbufReadU8(src);
#endif
        currentPidProfile->angle_pitch_offset = sbufReadS16Constrained(src, -ANGLE_PITCH_OFFSET_MAX, ANGLE_PITCH_OFFSET_MAX);
        const bool hasSpeedCurve = sbufBytesRemaining(src) >= 6;
        if (hasSpeedCurve) {
            currentPidProfile->speed_curve_vref = sbufReadU8Constrained(src, 1, 85);
            currentPidProfile->speed_curve_power = sbufReadU8Constrained(src, 5, 30);
            currentPidProfile->speed_curve_min = sbufReadU16Constrained(src, 5, 99);
            currentPidProfile->speed_curve_max = sbufReadU16Constrained(src, 100, 1000);
        }
        if (hasSpeedCurve && sbufBytesRemaining(src) >= 1) {
            currentPidProfile->tpa_max_pitot_speed = sbufReadU8Constrained(src, 1, 85);
        }
        pidInitConfig(currentPidProfile);
        break;
    }

    default:
        // we do not know how to handle the (valid) message, indicate error MSP $M!
        return MSP_RESULT_ERROR;
    }
    return MSP_RESULT_ACK;
}

RAM_CODE static mspResult_e mspCommonProcessInCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *src, mspPostProcessFnPtr *mspPostProcessFn)
{
    UNUSED(mspPostProcessFn);
    const unsigned int dataSize = sbufBytesRemaining(src);
    UNUSED(dataSize); // maybe unused due to compiler options

    switch (cmdMSP) {
#ifdef USE_TRANSPONDER
    case MSP_SET_TRANSPONDER_CONFIG: {
        // Backward compatibility to BFC 3.1.1 is lost for this message type

        if (dataSize < 1) {
            return MSP_RESULT_ERROR;
        }
        uint8_t provider = sbufReadU8(src);
        uint8_t bytesRemaining = dataSize - 1;

        if (provider > TRANSPONDER_PROVIDER_COUNT) {
            return MSP_RESULT_ERROR;
        }

        transponderConfigMutable()->provider = provider;

        if (provider == TRANSPONDER_NONE) {
            break;
        }

        const uint8_t requirementIndex = provider - 1;
        const uint8_t transponderDataSize = transponderRequirements[requirementIndex].dataLength;

        if (bytesRemaining != transponderDataSize) {
            return MSP_RESULT_ERROR;
        }

        if (provider != transponderConfig()->provider) {
            transponderStopRepeating();
        }

        memset(transponderConfigMutable()->data, 0, sizeof(transponderConfig()->data));

        for (unsigned int i = 0; i < transponderDataSize; i++) {
            transponderConfigMutable()->data[i] = sbufReadU8(src);
        }
        transponderUpdateData();
        break;
    }
#endif

    case MSP_SET_VOLTAGE_METER_CONFIG: {
        int8_t id = sbufReadU8(src);

        //
        // find and configure an ADC voltage sensor
        //
        int8_t voltageSensorADCIndex;
        for (voltageSensorADCIndex = 0; voltageSensorADCIndex < MAX_VOLTAGE_SENSOR_ADC; voltageSensorADCIndex++) {
            if (id == voltageMeterADCtoIDMap[voltageSensorADCIndex]) {
                break;
            }
        }

        if (voltageSensorADCIndex < MAX_VOLTAGE_SENSOR_ADC) {
            voltageSensorADCConfigMutable(voltageSensorADCIndex)->vbatscale = sbufReadU8(src);
            voltageSensorADCConfigMutable(voltageSensorADCIndex)->vbatresdivval = sbufReadU8Constrained(src, VBAT_DIVIDER_MIN, UINT8_MAX);
            voltageSensorADCConfigMutable(voltageSensorADCIndex)->vbatresdivmultiplier = sbufReadU8Constrained(src, VBAT_MULTIPLIER_MIN, UINT8_MAX);
        } else {
            // if we had any other types of voltage sensor to configure, this is where we'd do it.
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
        }
        break;
    }

    case MSP_SET_CURRENT_METER_CONFIG: {
        int id = sbufReadU8(src);

        switch (id) {
            case CURRENT_METER_ID_BATTERY_1:
                currentSensorADCConfigMutable()->scale = sbufReadS16Constrained(src, -CURRENT_METER_SCALE_MAX, CURRENT_METER_SCALE_MAX);
                currentSensorADCConfigMutable()->offset = sbufReadS16Constrained(src, -CURRENT_METER_ADC_OFFSET_MAX, CURRENT_METER_ADC_OFFSET_MAX);
                break;
#ifdef USE_VIRTUAL_CURRENT_METER
            case CURRENT_METER_ID_VIRTUAL_1:
                currentSensorVirtualConfigMutable()->scale = sbufReadS16Constrained(src, -CURRENT_METER_SCALE_MAX, CURRENT_METER_SCALE_MAX);
                currentSensorVirtualConfigMutable()->offset = sbufReadU16Constrained(src, 0, CURRENT_METER_VIRTUAL_OFFSET_MAX);
                break;
#endif
            default:
                sbufReadU16(src);
                sbufReadU16(src);
                break;
        }
        break;
    }

    case MSP_SET_BATTERY_CONFIG: {
        if (sbufBytesRemaining(src) < 7) {
            return MSP_RESULT_ERROR;
        }
        uint16_t vbatMin = sbufReadU8(src) * 10;      // vbatlevel_warn1 in MWC2.3 GUI
        uint16_t vbatMax = sbufReadU8(src) * 10;      // vbatlevel_warn2 in MWC2.3 GUI
        uint16_t vbatWarn = sbufReadU8(src) * 10;      // vbatlevel when buzzer starts to alert
        const uint16_t capacity = sbufReadU16(src);
        const uint8_t voltageMeterSource = sbufReadLookupIndex(src, TABLE_VOLTAGE_METER);
        const uint8_t currentMeterSource = sbufReadLookupIndex(src, TABLE_CURRENT_METER);
        if (sbufBytesRemaining(src) >= 6) {
            vbatMin = sbufReadU16(src);
            vbatMax = sbufReadU16(src);
            vbatWarn = sbufReadU16(src);
        }
        if (vbatMin < VBAT_CELL_VOTAGE_RANGE_MIN || vbatMax > VBAT_CELL_VOTAGE_RANGE_MAX || vbatMin > vbatWarn || vbatWarn > vbatMax) {
            return MSP_RESULT_ERROR;
        }
        batteryConfigMutable()->voltageMeterSource = voltageMeterSource;
        batteryConfigMutable()->currentMeterSource = currentMeterSource;
        batteryProfile_t *profile = batteryProfilesMutable(systemConfig()->activeBatteryProfile);
        profile->vbatmincellvoltage = vbatMin;
        profile->vbatmaxcellvoltage = vbatMax;
        profile->vbatwarningcellvoltage = vbatWarn;
        profile->batteryCapacity = capacity;
        break;
    }

#if defined(USE_OSD)
    case MSP_SET_OSD_CONFIG:
        {
            const uint8_t addr = sbufReadU8(src);

            if ((int8_t)addr == -1) {
                /* Set general OSD settings */
#ifdef USE_VIDEO_SYSTEM
                videoSystem_e video_system = sbufReadLookupIndex(src, TABLE_VIDEO_SYSTEM);
#else
                videoSystem_e video_system = sbufReadU8(src);
#endif

                if ((video_system == VIDEO_SYSTEM_HD) && (vcdProfile()->video_system != VIDEO_SYSTEM_HD)) {
                    // If switching to HD, don't wait for the VTX to communicate the correct resolution, just
#ifdef USE_OSD_HD
                    // If an HD build, increase the canvas size to the HD default as that is what the user will expect
                    osdConfigMutable()->canvas_cols = OSD_HD_COLS;
                    osdConfigMutable()->canvas_rows = OSD_HD_ROWS;
                    // Also force use of MSP displayport
                    osdConfigMutable()->displayPortDevice = OSD_DISPLAYPORT_DEVICE_MSP;
#else
                    // must have an SD build option, keep existing SD video_system, do not change canvas size
                    video_system = vcdProfile()->video_system;
#endif
                } else if ((video_system != VIDEO_SYSTEM_HD) && (vcdProfile()->video_system == VIDEO_SYSTEM_HD)) {
                    // Switching away from HD to SD
#ifdef USE_OSD_SD
                    // SD is in the build; set canvas size to SD and displayport device to auto
                    osdConfigMutable()->canvas_cols = OSD_SD_COLS;
                    osdConfigMutable()->canvas_rows = (video_system == VIDEO_SYSTEM_NTSC) ? VIDEO_LINES_NTSC : VIDEO_LINES_PAL;
                    osdConfigMutable()->displayPortDevice = OSD_DISPLAYPORT_DEVICE_AUTO;
#else
                    // must have an HD build option, keep existing HD video_system, do not change canvas size
                    video_system = VIDEO_SYSTEM_HD;
#endif
                }

                vcdProfileMutable()->video_system = video_system;

                osdConfigMutable()->units = sbufReadLookupIndex(src, TABLE_UNIT);

                // Alarms
                osdConfigMutable()->rssi_alarm = sbufReadU8Constrained(src, 0, OSD_RSSI_ALARM_MAX);
                osdConfigMutable()->cap_alarm = sbufReadU16Constrained(src, 0, OSD_CAP_ALARM_MAX);
                sbufReadU16(src); // Skip unused (previously fly timer)
                osdConfigMutable()->alt_alarm = sbufReadU16Constrained(src, 0, OSD_ALT_ALARM_MAX);

                if (sbufBytesRemaining(src) >= 2) {
                    /* Enabled warnings */
                    // API < 1.41 supports only the low 16 bits
                    osdConfigMutable()->enabledWarnings = sbufReadU16(src);
                }

                if (sbufBytesRemaining(src) >= 4) {
                    // 32bit version of enabled warnings (API >= 1.41)
                    osdConfigMutable()->enabledWarnings = sbufReadU32(src);
                }

                if (sbufBytesRemaining(src) >= 1) {
                    // API >= 1.41
                    // selected OSD profile
#ifdef USE_OSD_PROFILES
                    changeOsdProfileIndex(sbufReadU8(src));
#else
                    sbufReadU8(src);
#endif // USE_OSD_PROFILES
                }

                if (sbufBytesRemaining(src) >= 1) {
                    // API >= 1.41
                    // OSD stick overlay mode

#ifdef USE_OSD_STICK_OVERLAY
                    osdConfigMutable()->overlay_radio_mode = sbufReadU8Constrained(src, OSD_STICK_OVERLAY_RADIO_MODE_MIN, OSD_STICK_OVERLAY_RADIO_MODE_MAX);
#else
                    sbufReadU8(src);
#endif // USE_OSD_STICK_OVERLAY

                }

                if (sbufBytesRemaining(src) >= 2) {
                    // API >= 1.43
                    // OSD camera frame element width/height
                    osdConfigMutable()->camera_frame_width = sbufReadU8(src);
                    osdConfigMutable()->camera_frame_height = sbufReadU8(src);
                }

                if (sbufBytesRemaining(src) >= 2) {
                    // API >= 1.46
                    osdConfigMutable()->link_quality_alarm = sbufReadU16Constrained(src, 0, OSD_LINK_QUALITY_ALARM_MAX);
                }

                if (sbufBytesRemaining(src) >= 2) {
                    // API >= 1.47
                    osdConfigMutable()->rssi_dbm_alarm = sbufReadS16Constrained(src, CRSF_RSSI_MIN, CRSF_RSSI_MAX);
                }

            } else if ((int8_t)addr == -2) {
                // Timers
                uint8_t index = sbufReadU8(src);
                if (index >= OSD_TIMER_COUNT) {
                    return MSP_RESULT_ERROR;
                }
                osdConfigMutable()->timers[index] = sbufReadU16(src);
            } else {
                const uint16_t value = sbufReadU16(src);

                /* Get screen index, 0 is post flight statistics, 1 and above are in flight OSD screens */
                const uint8_t screen = (sbufBytesRemaining(src) >= 1) ? sbufReadU8(src) : 1;

                if (screen == 0 && addr < OSD_STAT_COUNT) {
                    /* Set statistic item enable */
                    osdStatSetState(addr, (value != 0));
                } else if (addr < OSD_ITEM_COUNT) {
                    /* Set element positions */
                    osdElementConfigMutable()->item_pos[addr] = value;
                    osdAnalyzeActiveElements();
                } else {
                    return MSP_RESULT_ERROR;
                }
            }
        }
        break;

    case MSP_OSD_CHAR_WRITE:
        {
            osdCharacter_t chr;
            size_t osdCharacterBytes;
            uint16_t addr;
            if (dataSize >= OSD_CHAR_VISIBLE_BYTES + 2) {
                if (dataSize >= OSD_CHAR_BYTES + 2) {
                    // 16 bit address, full char with metadata
                    addr = sbufReadU16(src);
                    osdCharacterBytes = OSD_CHAR_BYTES;
                } else if (dataSize >= OSD_CHAR_BYTES + 1) {
                    // 8 bit address, full char with metadata
                    addr = sbufReadU8(src);
                    osdCharacterBytes = OSD_CHAR_BYTES;
                } else {
                    // 16 bit character address, only visible char bytes
                    addr = sbufReadU16(src);
                    osdCharacterBytes = OSD_CHAR_VISIBLE_BYTES;
                }
            } else {
                // 8 bit character address, only visible char bytes
                addr = sbufReadU8(src);
                osdCharacterBytes = OSD_CHAR_VISIBLE_BYTES;
            }
            for (unsigned ii = 0; ii < MIN(osdCharacterBytes, sizeof(chr.data)); ii++) {
                chr.data[ii] = sbufReadU8(src);
            }
            displayPort_t *osdDisplayPort = osdGetDisplayPort(NULL);
            if (!osdDisplayPort) {
                return MSP_RESULT_ERROR;
            }

            if (!displayWriteFontCharacter(osdDisplayPort, addr, &chr)) {
                return MSP_RESULT_ERROR;
            }

            fontHasBeenUpdated = true;
        }
        break;

#ifdef USE_OSD_HD
    case MSP_SET_OSD_CANVAS:
        {
            osdConfigMutable()->canvas_cols = sbufReadU8Constrained(src, 0, OSD_CANVAS_COLS_MAX);
            osdConfigMutable()->canvas_rows = sbufReadU8Constrained(src, 0, OSD_CANVAS_ROWS_MAX);

            if ((vcdProfile()->video_system != VIDEO_SYSTEM_HD) ||
                (osdConfig()->displayPortDevice != OSD_DISPLAYPORT_DEVICE_MSP)) {
                // An HD VTX has communicated it's canvas size, so we must be in HD mode
                vcdProfileMutable()->video_system = VIDEO_SYSTEM_HD;
                // And using MSP displayport
                osdConfigMutable()->displayPortDevice = OSD_DISPLAYPORT_DEVICE_MSP;

                // Save settings and reboot or the user won't see the effect and will have to manually save
                writeEEPROM();
                systemReset();
            }
        }
        break;
#endif //USE_OSD_HD
#endif // OSD

    default:
        return mspProcessInCommand(srcDesc, cmdMSP, src);
    }
    return MSP_RESULT_ACK;
}

/*
 * Returns MSP_RESULT_ACK, MSP_RESULT_ERROR or MSP_RESULT_NO_REPLY
 */
RAM_CODE mspResult_e mspFcProcessCommand(mspDescriptor_t srcDesc, mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn)
{
    int ret = MSP_RESULT_ACK;
    sbuf_t *dst = &reply->buf;
    sbuf_t *src = &cmd->buf;
    const int16_t cmdMSP = cmd->cmd;
    // initialize reply by default
    reply->cmd = cmd->cmd;

#ifdef USE_MSP_DISPLAYPORT
    displayPortMspPolled(srcDesc, cmdMSP);
#endif

    if (mspCommonProcessOutCommand(srcDesc, cmdMSP, dst, mspPostProcessFn)) {
        ret = MSP_RESULT_ACK;
    } else if (mspProcessOutCommand(srcDesc, cmdMSP, dst)) {
        ret = MSP_RESULT_ACK;
    } else if ((ret = mspFcProcessOutCommandWithArg(srcDesc, cmdMSP, src, dst, mspPostProcessFn)) != MSP_RESULT_CMD_UNKNOWN) {
        /* ret */;
    } else if (cmdMSP == MSP_SET_PASSTHROUGH) {
        mspFcSetPassthroughCommand(dst, src, mspPostProcessFn);
        ret = MSP_RESULT_ACK;
#ifdef USE_FLASHFS
    } else if (cmdMSP == MSP_DATAFLASH_READ) {
        mspFcDataFlashReadCommand(dst, src);
        ret = MSP_RESULT_ACK;
#endif
    } else {
        ret = mspCommonProcessInCommand(srcDesc, cmdMSP, src, mspPostProcessFn);
    }
    reply->result = ret;
    return ret;
}

RAM_CODE static mspResult_e mspFcProcessOutCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn)
{
    int ret = MSP_RESULT_CMD_UNKNOWN;
    sbuf_t *dst = &reply->buf;
    // initialize reply by default
    reply->cmd = cmdMSP;

    if (mspCommonProcessOutCommand(srcDesc, cmdMSP, dst, mspPostProcessFn)) {
        ret = MSP_RESULT_ACK;
    } else if (mspProcessOutCommand(srcDesc, cmdMSP, dst)) {
        ret = MSP_RESULT_ACK;
    }
    reply->result = ret;
    return ret;
}

RAM_CODE void mspFcProcessReply(mspPacket_t *reply)
{
    sbuf_t *src = &reply->buf;
    UNUSED(src); // potentially unused depending on compile options.

    switch (reply->cmd) {
    case MSP_ANALOG:
        {
            uint8_t batteryVoltage = sbufReadU8(src);
            uint16_t mAhDrawn = sbufReadU16(src);
            uint16_t rssi = sbufReadU16(src);
            uint16_t amperage = sbufReadU16(src);

            UNUSED(rssi);
            UNUSED(batteryVoltage);
            UNUSED(amperage);
            UNUSED(mAhDrawn);

#ifdef USE_MSP_CURRENT_METER
            currentMeterMSPSet(amperage, mAhDrawn);
#endif
        }
        break;
    }
}

RAM_CODE void mspInit(void)
{
    initActiveBoxIds();
}
