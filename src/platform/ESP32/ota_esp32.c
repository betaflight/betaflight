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
#include <stdbool.h>
#include <string.h>

#include "platform.h"
#include "common/maths.h"
#include "common/utils.h"

#include "platform/flash_rom.h"
#include "platform/ota.h"

#if ENABLE_OTA

#include "esp_rom_crc.h"
#include "esp32s3/rom/sha.h"

#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_flash_partitions.h"
#include "soc/ext_mem_defs.h"
#include "soc/soc.h"

// ESP32-S3 OTA support for the dual-slot partition table (partitions.csv).
//
// A new image is written into the inactive app slot and the ESP-IDF bootloader
// picks the slot from the otadata partition. The app has no partition table
// parser of its own: the table is read back from flash (it is written at 0x8000
// by esptool alongside the bootloader), and the written image is validated the
// same way the bootloader would (image header, segment layout, XOR checksum)
// before otadata is switched. A second upload without a reboot overwrites the
// slot that otadata already selects; if it fails, the bootloader falls back to
// the running slot.
//
// Reading the partition table and the written image uses a spare flash MMU
// entry: the bootloader only maps the running app's pages, so the spare entry
// is pointed at the flash page to read and the bytes are then accessed through
// the DROM window like the running app's own rodata.

// Scratch MMU entry used to read flash pages outside the running app (partition
// table, otadata, image written to the inactive slot). The running app maps its
// IROM/DROM at entries 0..~32 (its size is far below one slot), entry 33 is the
// memory-mapped config partition and the bootloader reserves entry 511 to point
// at the booted partition, so entry 255 (0x3CFF0000) is free.
#define OTA_SCRATCH_ENTRY       255u
#define OTA_SCRATCH_VADDR       (SOC_MMU_DBUS_VADDR_BASE | (OTA_SCRATCH_ENTRY << 16))

#define PARTITION_TABLE_OFFSET    0x8000u
#define PARTITION_TABLE_MAGIC_END 0xFFFFu   // erased flash entry terminating the table

#define OTA_MAX_SLOTS           8

#define ESP_APP_DESC_OFFSET        0x20u   // after image header + first segment header
#define ESP_IMAGE_CHECKSUM_INITIAL 0xEFu
#define ESP_IMAGE_SHA256_LEN       32u

typedef struct {
    bool present;
    uint32_t offset;
    uint32_t size;
} otaSlot_t;

static struct {
    bool loaded;
    bool valid;
    otaSlot_t slots[OTA_MAX_SLOTS];
    uint8_t slotCount;
    uint32_t otadataOffset;
    uint32_t otadataSize;
} partitions;

// The sector buffer must stay in DRAM: the flash ROM routines run with the
// caches suspended. It is written as 32-bit words, so align it.
static uint8_t otaSector[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));

static struct {
    bool active;
    int8_t target;
    uint32_t written;       // bytes appended to the slot, including the buffer
    uint32_t sectorOffset;  // slot offset of the buffered sector
    uint32_t buffered;      // bytes currently in otaSector
} update;

// Point the scratch MMU entry at a flash page and drop any cached lines for the
// window: the page contents may have been reprogrammed while it was mapped.
static void scratchMapPage(uint32_t page)
{
    esp32FlashRomMapPage(OTA_SCRATCH_VADDR, page);
}

// Copy bytes from an arbitrary flash offset through the scratch mapping.
static void readFlash(uint32_t offset, void *dst, uint32_t len)
{
    uint8_t *out = (uint8_t *)dst;
    while (len) {
        const uint32_t page = offset >> 16;
        scratchMapPage(page);
        const uint32_t inPage = offset & (FLASH_MMU_PAGE_SIZE - 1u);
        const uint32_t chunk = MIN(len, FLASH_MMU_PAGE_SIZE - inPage);
        memcpy(out, (const void *)(OTA_SCRATCH_VADDR + inPage), chunk);
        offset += chunk;
        out += chunk;
        len -= chunk;
    }
}

static void loadPartitions(void)
{
    if (partitions.loaded) {
        return;
    }
    partitions.loaded = true;
    partitions.valid = false;
    partitions.slotCount = 0;

    for (uint32_t i = 0; i < ESP_PARTITION_TABLE_MAX_ENTRIES; i++) {
        esp_partition_info_t entry;
        readFlash(PARTITION_TABLE_OFFSET + i * sizeof(entry), &entry, sizeof(entry));
        if (entry.magic == PARTITION_TABLE_MAGIC_END) {
            break;
        }
        if (entry.magic == ESP_PARTITION_MAGIC_MD5) {
            continue;
        }
        if (entry.magic != ESP_PARTITION_MAGIC) {
            return;
        }
        if (entry.type == PART_TYPE_DATA && entry.subtype == PART_SUBTYPE_DATA_OTA) {
            partitions.otadataOffset = entry.pos.offset;
            partitions.otadataSize = entry.pos.size;
        } else if (entry.type == PART_TYPE_APP && entry.subtype >= PART_SUBTYPE_OTA_FLAG &&
                   entry.subtype <= (PART_SUBTYPE_OTA_FLAG | PART_SUBTYPE_OTA_MASK)) {
            // The bootloader indexes OTA slots by subtype (ota_0 -> 0, ota_1 -> 1,
            // ...) and uses the number of OTA partitions as the slot count for
            // ota_seq modulo. Keep the same identity regardless of table order.
            const uint8_t index = entry.subtype & PART_SUBTYPE_OTA_MASK;
            if (index >= OTA_MAX_SLOTS || partitions.slots[index].present) {
                return;
            }
            otaSlot_t *slot = &partitions.slots[index];
            slot->present = true;
            slot->offset = entry.pos.offset;
            slot->size = entry.pos.size;
        }
    }

    // The ota_seq modulo maps to the number of OTA partitions, not to subtype
    // gaps, so only a contiguous set starting at ota_0 can be represented.
    bool foundMissing = false;
    for (uint8_t i = 0; i < OTA_MAX_SLOTS; i++) {
        if (partitions.slots[i].present) {
            if (foundMissing) {
                return;
            }
            partitions.slotCount++;
        } else {
            foundMissing = true;
        }
    }

    partitions.valid = partitions.slotCount >= 2 && partitions.otadataSize >= 2u * FLASH_SECTOR_SIZE;
}

// The running app's flash pages are mapped in the shared flash MMU table: its
// IROM/DROM pages, plus the last entry the bootloader points at the start of the
// booted partition. Find which slot those mapped pages fall into.
static int8_t runningSlot(void)
{
    uint8_t hits[OTA_MAX_SLOTS] = { 0 };
    for (uint32_t entry = 0; entry < SOC_MMU_ENTRY_NUM; entry++) {
        if (entry == OTA_SCRATCH_ENTRY) {
            continue;
        }
        const uint32_t value = *(volatile uint32_t *)(DR_REG_MMU_TABLE + entry * 4u);
        if (value & SOC_MMU_INVALID) {            // entry invalid
            continue;
        }
        if (value & SOC_MMU_TYPE) {               // mapped to PSRAM, not flash
            continue;
        }
        const uint32_t page = value & SOC_MMU_VALID_VAL_MASK;
        for (uint8_t i = 0; i < partitions.slotCount; i++) {
            const uint32_t firstPage = partitions.slots[i].offset >> 16;
            if (page >= firstPage && page < firstPage + (partitions.slots[i].size >> 16)) {
                hits[i]++;
            }
        }
    }
    int8_t best = OTA_SLOT_NONE;
    for (uint8_t i = 0; i < partitions.slotCount; i++) {
        if (hits[i] && (best == OTA_SLOT_NONE || hits[i] > hits[best])) {
            best = i;
        }
    }
    return best;
}

// The bootloader checks the CRC over ota_seq only (4 bytes), see
// bootloader_common_ota_select_crc() in ESP-IDF.
static uint32_t selectEntryCrc(const esp_ota_select_entry_t *entry)
{
    return esp_rom_crc32_le(UINT32_MAX, (const uint8_t *)&entry->ota_seq, sizeof(entry->ota_seq));
}

static bool selectEntryValid(const esp_ota_select_entry_t *entry)
{
    if (entry->ota_seq == 0 || entry->ota_seq == UINT32_MAX) {
        return false;
    }
    return entry->crc == selectEntryCrc(entry);
}

// Write an otadata record selecting the given slot. otadata holds two copies in
// its first two sectors; the new record replaces the older one so a reset during
// the write still finds the previous record intact.
static bool setBootSlot(int8_t slot)
{
    esp_ota_select_entry_t entries[2];
    uint32_t bestSeq = 0;
    int8_t bestSector = -1;
    for (uint32_t sector = 0; sector < 2; sector++) {
        readFlash(partitions.otadataOffset + sector * FLASH_SECTOR_SIZE, &entries[sector], sizeof(entries[sector]));
        if (selectEntryValid(&entries[sector]) && entries[sector].ota_seq > bestSeq) {
            bestSeq = entries[sector].ota_seq;
            bestSector = sector;
        }
    }

    // The bootloader boots slot (ota_seq - 1) % slotCount; bump the sequence
    // until it selects the target slot.
    uint32_t newSeq = bestSeq ? bestSeq + 1u : 1u;
    while (((newSeq - 1u) % partitions.slotCount) != (uint32_t)slot) {
        if (newSeq >= UINT32_MAX - 1u) {
            return false;
        }
        newSeq++;
    }

    const uint8_t sector = (bestSector == 0) ? 1 : 0;
    esp_ota_select_entry_t entry;
    memset(&entry, 0xFF, sizeof(entry));
    entry.ota_seq = newSeq;
    entry.ota_state = ESP_OTA_IMG_VALID;
    entry.crc = selectEntryCrc(&entry);

    const uint32_t addr = partitions.otadataOffset + sector * FLASH_SECTOR_SIZE;
    if (!esp32FlashRomEraseSector(addr / FLASH_SECTOR_SIZE)) {
        return false;
    }
    return esp32FlashRomWrite(addr, &entry, sizeof(entry));
}

// Check the image written into the target slot the way the bootloader does:
// header, segment layout, chip id, app descriptor, the XOR checksum over the
// segment data, and the SHA-256 appended after it when hash_appended is set.
// Returns OTA_RESULT_OK when the image can be booted.
static otaResult_t validateImage(uint32_t slotOffset, uint32_t slotSize, uint32_t written)
{
    esp_image_header_t header;
    if (written < sizeof(header)) {
        return OTA_RESULT_SIZE;
    }
    readFlash(slotOffset, &header, sizeof(header));
    if (header.magic != ESP_IMAGE_HEADER_MAGIC || header.segment_count == 0 || header.segment_count > ESP_IMAGE_MAX_SEGMENTS) {
        return OTA_RESULT_IMAGE_HEADER;
    }
    if (header.chip_id != ESP_CHIP_ID_ESP32S3) {
        return OTA_RESULT_IMAGE_HEADER;
    }

    // The XOR checksum covers the segment data only (not the image or segment
    // headers) and sits in the last byte of the 16-byte aligned block after the
    // last segment, the same layout as esp_image_format.c's process_checksum().
    uint8_t checksum = ESP_IMAGE_CHECKSUM_INITIAL;
    uint8_t buffer[256];
    uint32_t pos = sizeof(header);
    for (uint8_t i = 0; i < header.segment_count; i++) {
        esp_image_segment_header_t segment;
        if (pos + sizeof(segment) > slotSize) {
            return OTA_RESULT_IMAGE_HEADER;
        }
        readFlash(slotOffset + pos, &segment, sizeof(segment));
        pos += sizeof(segment);
        if (segment.data_len & 3u) {
            return OTA_RESULT_IMAGE_HEADER;
        }
        if (segment.data_len > slotSize - pos) {
            return OTA_RESULT_IMAGE_HEADER;
        }
        for (uint32_t offset = 0; offset < segment.data_len;) {
            const uint32_t chunk = MIN(segment.data_len - offset, (uint32_t)sizeof(buffer));
            readFlash(slotOffset + pos + offset, buffer, chunk);
            for (uint32_t j = 0; j < chunk; j++) {
                checksum ^= buffer[j];
            }
            offset += chunk;
        }
        pos += segment.data_len;
    }

    const uint32_t checksumOffset = ((pos + 1u + 15u) & ~15u) - 1u;
    const uint32_t imageLen = checksumOffset + 1u;
    const uint32_t hashLen = header.hash_appended ? ESP_IMAGE_SHA256_LEN : 0u;
    if (imageLen > slotSize || hashLen > slotSize - imageLen) {
        return OTA_RESULT_IMAGE_HEADER;
    }
    const uint32_t imageEnd = imageLen + hashLen;
    if (imageEnd > written) {
        return OTA_RESULT_SIZE;
    }

    uint32_t descMagic;
    readFlash(slotOffset + ESP_APP_DESC_OFFSET, &descMagic, sizeof(descMagic));
    if (descMagic != ESP_APP_DESC_MAGIC_WORD) {
        return OTA_RESULT_IMAGE_HEADER;
    }

    uint8_t expected;
    readFlash(slotOffset + checksumOffset, &expected, 1);
    if (checksum != expected) {
        return OTA_RESULT_IMAGE_CHECKSUM;
    }

    if (header.hash_appended) {
        SHA_CTX sha;
        uint8_t digest[ESP_IMAGE_SHA256_LEN];
        ets_sha_enable();
        ets_sha_init(&sha, SHA2_256);
        for (uint32_t offset = 0; offset < imageLen;) {
            const uint32_t chunk = MIN(imageLen - offset, (uint32_t)sizeof(buffer));
            readFlash(slotOffset + offset, buffer, chunk);
            ets_sha_update(&sha, buffer, chunk, false);
            offset += chunk;
        }
        ets_sha_finish(&sha, digest);
        uint8_t stored[ESP_IMAGE_SHA256_LEN];
        readFlash(slotOffset + imageLen, stored, sizeof(stored));
        if (memcmp(digest, stored, sizeof(digest)) != 0) {
            return OTA_RESULT_IMAGE_CHECKSUM;
        }
    }
    return OTA_RESULT_OK;
}

bool otaPlatformGetSlotInfo(otaSlotInfo_t *info)
{
    info->runningSlot = OTA_SLOT_NONE;
    info->nextSlot = OTA_SLOT_NONE;
    info->slotSize = 0;

    loadPartitions();
    if (!partitions.valid) {
        return false;
    }
    const int8_t running = runningSlot();
    if (running == OTA_SLOT_NONE) {
        return false;
    }
    const int8_t next = (int8_t)((running + 1) % partitions.slotCount);
    info->runningSlot = running;
    info->nextSlot = next;
    info->slotSize = partitions.slots[next].size;
    return true;
}

otaResult_t otaPlatformBegin(otaSlotInfo_t *info)
{
    if (!otaPlatformGetSlotInfo(info)) {
        return partitions.valid ? OTA_RESULT_NO_SLOT : OTA_RESULT_UNSUPPORTED;
    }

    update.active = true;
    update.target = info->nextSlot;
    update.written = 0;
    update.sectorOffset = 0;
    update.buffered = 0;
    return OTA_RESULT_OK;
}

static otaResult_t otaWriteSector(void)
{
    const otaSlot_t *slot = &partitions.slots[update.target];
    if (update.sectorOffset > slot->size || slot->size - update.sectorOffset < FLASH_SECTOR_SIZE) {
        return OTA_RESULT_SIZE;
    }
    const uint32_t flashOffset = slot->offset + update.sectorOffset;
    if (!esp32FlashRomEraseSector(flashOffset / FLASH_SECTOR_SIZE)) {
        return OTA_RESULT_FLASH;
    }
    if (!esp32FlashRomWrite(flashOffset, otaSector, FLASH_SECTOR_SIZE)) {
        return OTA_RESULT_FLASH;
    }
    update.sectorOffset += FLASH_SECTOR_SIZE;
    update.buffered = 0;
    return OTA_RESULT_OK;
}

otaResult_t otaPlatformWrite(const void *data, uint32_t len)
{
    if (!update.active) {
        return OTA_RESULT_NO_SLOT;
    }
    const otaSlot_t *slot = &partitions.slots[update.target];
    if (update.written > slot->size || len > slot->size - update.written) {
        return OTA_RESULT_SIZE;
    }
    const uint8_t *src = (const uint8_t *)data;
    while (len) {
        const uint32_t chunk = MIN(len, FLASH_SECTOR_SIZE - update.buffered);
        memcpy(otaSector + update.buffered, src, chunk);
        update.buffered += chunk;
        update.written += chunk;
        src += chunk;
        len -= chunk;
        if (update.buffered == FLASH_SECTOR_SIZE) {
            const otaResult_t result = otaWriteSector();
            if (result != OTA_RESULT_OK) {
                return result;
            }
        }
    }
    return OTA_RESULT_OK;
}

otaResult_t otaPlatformFinish(void)
{
    if (!update.active) {
        return OTA_RESULT_NO_SLOT;
    }
    if (update.buffered) {
        // Pad the last partial sector with 0xFF (the erased flash value) so it
        // can be programmed as one sector; the image length comes from the
        // image itself during validation.
        memset(otaSector + update.buffered, 0xFF, FLASH_SECTOR_SIZE - update.buffered);
        const otaResult_t result = otaWriteSector();
        if (result != OTA_RESULT_OK) {
            return result;
        }
    }
    const otaSlot_t *slot = &partitions.slots[update.target];
    if (update.written > slot->size) {
        return OTA_RESULT_SIZE;
    }
    const otaResult_t result = validateImage(slot->offset, slot->size, update.written);
    if (result != OTA_RESULT_OK) {
        return result;
    }
    if (!setBootSlot(update.target)) {
        return OTA_RESULT_BOOT_PARTITION;
    }
    update.active = false;
    return OTA_RESULT_OK;
}

void otaPlatformAbort(void)
{
    update.active = false;
    update.written = 0;
    update.sectorOffset = 0;
    update.buffered = 0;
}

#endif
