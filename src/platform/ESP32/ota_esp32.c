/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify it under the terms of the GNU General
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

#if defined(ESP32S3)

#include "esp_rom_crc.h"

// ESP32-S3 OTA support for the dual-slot partition table (partitions.csv).
//
// A new image is written into the inactive app slot and the ESP-IDF bootloader
// picks the slot from the otadata partition. The app has no partition table
// parser of its own: the table is read back from flash (it is written at 0x8000
// by esptool alongside the bootloader), and the written image is validated the
// same way the bootloader would (image header, segment layout, XOR checksum)
// before otadata is switched, so a truncated or wrong image never replaces a
// working slot.
//
// Reading the partition table and the written image uses a spare flash MMU
// entry: the bootloader only maps the running app's pages, so the spare entry
// is pointed at the flash page to read and the bytes are then accessed through
// the DROM window like the running app's own rodata.

// S3 data bus (byte-accessible) window and its flash MMU table. Both the DROM
// (0x3C000000) and IROM (0x42000000) windows use the same 512-entry table:
// entry = (vaddr & 0x1FFFFFF) >> 16.
#define DROM_WINDOW_BASE        0x3C000000u
#define MMU_TABLE_BASE          0x600C5000u
#define MMU_ENTRY_COUNT         512u

// Scratch MMU entry used to read flash pages outside the running app (partition
// table, otadata, image written to the inactive slot). The running app maps its
// IROM/DROM at entries 0..~32 (its size is far below one slot), entry 33 is the
// memory-mapped config partition and the bootloader reserves entry 511 to point
// at the booted partition, so entry 255 (0x3CFF0000) is free.
#define OTA_SCRATCH_ENTRY       255u
#define OTA_SCRATCH_VADDR       (DROM_WINDOW_BASE | (OTA_SCRATCH_ENTRY << 16))

#define FLASH_PAGE_SIZE         0x10000u
#define FLASH_SECTOR_SIZE       0x1000u

#define PARTITION_TABLE_OFFSET  0x8000u
#define PARTITION_TABLE_MAGIC   0x50AAu
#define PARTITION_TABLE_END     0xEBEBu
#define PARTITION_TABLE_ENTRIES 95

#define PARTITION_TYPE_APP      0x00u
#define PARTITION_TYPE_DATA     0x01u
#define APP_SUBTYPE_OTA_FIRST   0x10u
#define APP_SUBTYPE_OTA_LAST    0x1Fu
#define DATA_SUBTYPE_OTA        0x00u

#define OTA_MAX_SLOTS           8

// esp_image_header_t / esp_image_segment_header_t, reproduced from ESP-IDF
// (components/bootloader_support/include/esp_app_format.h) so the build stays
// independent of the IDF application framework, like app_desc_esp32.c.
#define ESP_IMAGE_HEADER_MAGIC  0xE9u
#define ESP_IMAGE_MAX_SEGMENTS  16
#define ESP_CHIP_ID_ESP32S3     0x0009u
#define ESP_APP_DESC_MAGIC      0xABCD5432u
#define ESP_APP_DESC_OFFSET     0x20u

typedef struct {
    uint8_t magic;
    uint8_t segment_count;
    uint8_t spi_mode;
    uint8_t spi_speed_size;
    uint32_t entry_addr;
    uint8_t wp_pin;
    uint8_t spi_pin_drv[3];
    uint16_t chip_id;
    uint8_t min_chip_rev;
    uint16_t min_chip_rev_full;
    uint16_t max_chip_rev_full;
    uint8_t reserved[4];
    uint8_t hash_appended;
} __attribute__((packed)) espImageHeader_t;

typedef struct {
    uint32_t load_addr;
    uint32_t data_len;
} __attribute__((packed)) espImageSegmentHeader_t;

// esp_partition_info_t: 32-byte partition table entry.
typedef struct {
    uint16_t magic;
    uint8_t type;
    uint8_t subtype;
    uint32_t offset;
    uint32_t size;
    char label[16];
    uint32_t flags;
} __attribute__((packed)) espPartitionEntry_t;

// esp_ota_select_entry_t: one 32-byte record in an otadata sector.
#define OTA_IMG_STATE_VALID     2u    // esp_ota_img_states_t: ESP_OTA_IMG_VALID

typedef struct {
    uint32_t ota_seq;
    uint8_t seq_label[20];
    uint32_t ota_state;
    uint32_t crc;
} __attribute__((packed)) espOtaSelectEntry_t;

STATIC_ASSERT(sizeof(espImageHeader_t) == 24, "esp image header size");
STATIC_ASSERT(sizeof(espImageSegmentHeader_t) == 8, "esp image segment header size");
STATIC_ASSERT(sizeof(espPartitionEntry_t) == 32, "esp partition entry size");
STATIC_ASSERT(sizeof(espOtaSelectEntry_t) == 32, "esp ota select entry size");

typedef struct {
    uint32_t offset;
    uint32_t size;
    uint8_t subtype;
    char label[17];
} otaSlot_t;

static struct {
    bool loaded;
    bool valid;
    otaSlot_t slots[OTA_MAX_SLOTS];
    uint8_t slotCount;
    uint32_t otadataOffset;
    uint32_t otadataSize;
} partitions;

static struct {
    bool active;
    int8_t target;
    uint32_t written;
    uint32_t lastErasedSector;
} update;

// Point the scratch MMU entry at a flash page and drop any cached lines for the
// window: the page contents may have been reprogrammed while it was mapped.
static void scratchMapPage(uint32_t page)
{
    *(volatile uint32_t *)(MMU_TABLE_BASE + OTA_SCRATCH_ENTRY * 4u) = page;
    __asm__ volatile ("memw" ::: "memory");
    esp32FlashRomCacheInvalidate(OTA_SCRATCH_VADDR, FLASH_PAGE_SIZE);
}

// Copy bytes from an arbitrary flash offset through the scratch mapping.
static void readFlash(uint32_t offset, void *dst, uint32_t len)
{
    uint8_t *out = (uint8_t *)dst;
    while (len) {
        const uint32_t page = offset >> 16;
        scratchMapPage(page);
        const uint32_t inPage = offset & (FLASH_PAGE_SIZE - 1u);
        const uint32_t chunk = MIN(len, FLASH_PAGE_SIZE - inPage);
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

    for (uint32_t i = 0; i < PARTITION_TABLE_ENTRIES; i++) {
        espPartitionEntry_t entry;
        readFlash(PARTITION_TABLE_OFFSET + i * sizeof(entry), &entry, sizeof(entry));
        if (entry.magic == PARTITION_TABLE_END) {
            break;
        }
        if (entry.magic != PARTITION_TABLE_MAGIC) {
            return;
        }
        if (entry.type == PARTITION_TYPE_DATA && entry.subtype == DATA_SUBTYPE_OTA) {
            partitions.otadataOffset = entry.offset;
            partitions.otadataSize = entry.size;
        } else if (entry.type == PARTITION_TYPE_APP && entry.subtype >= APP_SUBTYPE_OTA_FIRST && entry.subtype <= APP_SUBTYPE_OTA_LAST) {
            if (partitions.slotCount >= OTA_MAX_SLOTS) {
                return;
            }
            otaSlot_t *slot = &partitions.slots[partitions.slotCount++];
            slot->offset = entry.offset;
            slot->size = entry.size;
            slot->subtype = entry.subtype;
            memcpy(slot->label, entry.label, 16);
            slot->label[16] = '\0';
        }
    }

    // The bootloader numbers OTA slots in partition table order; keep the same
    // order (by offset) so the ota_seq written below selects the right slot.
    for (uint8_t i = 1; i < partitions.slotCount; i++) {
        for (uint8_t j = i; j > 0 && partitions.slots[j - 1].offset > partitions.slots[j].offset; j--) {
            const otaSlot_t tmp = partitions.slots[j - 1];
            partitions.slots[j - 1] = partitions.slots[j];
            partitions.slots[j] = tmp;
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
    for (uint32_t entry = 0; entry < MMU_ENTRY_COUNT; entry++) {
        if (entry == OTA_SCRATCH_ENTRY) {
            continue;
        }
        const uint32_t value = *(volatile uint32_t *)(MMU_TABLE_BASE + entry * 4u);
        if (value & (1u << 14)) {           // entry invalid
            continue;
        }
        if (value & (1u << 15)) {           // mapped to PSRAM, not flash
            continue;
        }
        const uint32_t page = value & 0x3FFFu;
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
static uint32_t selectEntryCrc(const espOtaSelectEntry_t *entry)
{
    return esp_rom_crc32_le(UINT32_MAX, (const uint8_t *)&entry->ota_seq, sizeof(entry->ota_seq));
}

static bool selectEntryValid(const espOtaSelectEntry_t *entry)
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
    espOtaSelectEntry_t entries[2];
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
    espOtaSelectEntry_t entry;
    memset(&entry, 0xFF, sizeof(entry));
    entry.ota_seq = newSeq;
    entry.ota_state = OTA_IMG_STATE_VALID;
    const size_t labelLen = MIN(strlen(partitions.slots[slot].label), sizeof(entry.seq_label));
    memcpy(entry.seq_label, partitions.slots[slot].label, labelLen);
    entry.crc = selectEntryCrc(&entry);

    const uint32_t addr = partitions.otadataOffset + sector * FLASH_SECTOR_SIZE;
    if (!esp32FlashRomEraseSector(addr / FLASH_SECTOR_SIZE)) {
        return false;
    }
    return esp32FlashRomWrite(addr, &entry, sizeof(entry));
}

// Check the image written into the target slot: header, segment layout, chip id,
// app descriptor and the XOR checksum the bootloader checks (over everything up
// to the checksum byte). Returns OTA_RESULT_OK when the image can be booted.
static otaResult_t validateImage(uint32_t slotOffset, uint32_t slotSize, uint32_t written)
{
    espImageHeader_t header;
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

    uint32_t pos = sizeof(header);
    for (uint8_t i = 0; i < header.segment_count; i++) {
        espImageSegmentHeader_t segment;
        if (pos + sizeof(segment) > slotSize) {
            return OTA_RESULT_IMAGE_HEADER;
        }
        readFlash(slotOffset + pos, &segment, sizeof(segment));
        pos += sizeof(segment);
        if (segment.data_len > slotSize - pos) {
            return OTA_RESULT_IMAGE_HEADER;
        }
        pos += segment.data_len;
    }

    const uint32_t imageEnd = pos + 1u + (header.hash_appended ? 32u : 0u);
    if (pos + 1u > written || imageEnd > slotSize) {
        return OTA_RESULT_SIZE;
    }

    uint32_t descMagic;
    readFlash(slotOffset + ESP_APP_DESC_OFFSET, &descMagic, sizeof(descMagic));
    if (descMagic != ESP_APP_DESC_MAGIC) {
        return OTA_RESULT_IMAGE_HEADER;
    }

    uint8_t expected;
    readFlash(slotOffset + pos, &expected, 1);
    uint8_t checksum = 0xEF;
    uint8_t buffer[256];
    for (uint32_t offset = 0; offset < pos;) {
        const uint32_t chunk = MIN(pos - offset, (uint32_t)sizeof(buffer));
        readFlash(slotOffset + offset, buffer, chunk);
        for (uint32_t i = 0; i < chunk; i++) {
            checksum ^= buffer[i];
        }
        offset += chunk;
    }
    if (checksum != expected) {
        return OTA_RESULT_IMAGE_CHECKSUM;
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

otaResult_t otaPlatformBegin(void)
{
    loadPartitions();
    if (!partitions.valid) {
        return OTA_RESULT_UNSUPPORTED;
    }
    const int8_t running = runningSlot();
    if (running == OTA_SLOT_NONE) {
        return OTA_RESULT_NO_SLOT;
    }
    update.active = true;
    update.target = (int8_t)((running + 1) % partitions.slotCount);
    update.written = 0;
    update.lastErasedSector = UINT32_MAX;
    return OTA_RESULT_OK;
}

otaResult_t otaPlatformWrite(uint32_t offset, const void *data, uint32_t len)
{
    if (!update.active) {
        return OTA_RESULT_NO_SLOT;
    }
    if (offset != update.written) {
        return OTA_RESULT_SEQUENCE;
    }
    if (len == 0 || (offset & 3u) || (len & 3u)) {
        return OTA_RESULT_SIZE;
    }
    const otaSlot_t *slot = &partitions.slots[update.target];
    if (len > slot->size - offset) {
        return OTA_RESULT_SIZE;
    }
    const uint32_t flashOffset = slot->offset + offset;
    const uint32_t sector = flashOffset / FLASH_SECTOR_SIZE;
    if ((flashOffset & (FLASH_SECTOR_SIZE - 1u)) + len > FLASH_SECTOR_SIZE) {
        return OTA_RESULT_SIZE;
    }
    if (sector != update.lastErasedSector) {
        if (!esp32FlashRomEraseSector(sector)) {
            return OTA_RESULT_FLASH;
        }
        update.lastErasedSector = sector;
    }
    if (!esp32FlashRomWrite(flashOffset, data, len)) {
        return OTA_RESULT_FLASH;
    }
    update.written += len;
    return OTA_RESULT_OK;
}

otaResult_t otaPlatformFinish(uint32_t size)
{
    if (!update.active) {
        return OTA_RESULT_NO_SLOT;
    }
    const otaSlot_t *slot = &partitions.slots[update.target];
    if (size > update.written || size > slot->size) {
        return OTA_RESULT_SIZE;
    }
    const otaResult_t result = validateImage(slot->offset, slot->size, size);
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
}

#else

bool otaPlatformGetSlotInfo(otaSlotInfo_t *info)
{
    info->runningSlot = OTA_SLOT_NONE;
    info->nextSlot = OTA_SLOT_NONE;
    info->slotSize = 0;
    return false;
}

otaResult_t otaPlatformBegin(void)
{
    return OTA_RESULT_UNSUPPORTED;
}

otaResult_t otaPlatformWrite(uint32_t offset, const void *data, uint32_t len)
{
    (void)offset;
    (void)data;
    (void)len;
    return OTA_RESULT_UNSUPPORTED;
}

otaResult_t otaPlatformFinish(uint32_t size)
{
    (void)size;
    return OTA_RESULT_UNSUPPORTED;
}

void otaPlatformAbort(void)
{
}

#endif
