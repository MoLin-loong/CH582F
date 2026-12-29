#include <stddef.h>
#include "CH58x_common.h"
#include "ota_layout.h"

_Static_assert(OTA_SECTOR_SIZE == EEPROM_BLOCK_SIZE, "Unexpected flash sector size");
_Static_assert(OTA_IMAGE_CAPACITY % OTA_SECTOR_SIZE == 0, "Slots must be sector aligned");
_Static_assert(OTA_METADATA_ADDRESS + OTA_SECTOR_SIZE <= FLASH_ROM_MAX_SIZE, "OTA exceeds Code Flash");

uint32_t OtaStorage_Crc(uint32_t address, uint32_t length)
{
    uint32_t buffer[64];
    uint32_t crc = 0;
    while (length) {
        const uint32_t count = length < sizeof(buffer) ? length : sizeof(buffer);
        FLASH_ROM_READ(address, buffer, count);
        crc = Ota_Crc32(crc, buffer, count);
        address += count;
        length -= count;
    }
    return crc;
}

uint8_t OtaStorage_WriteSector(uint32_t address, uint8_t *data, uint32_t length)
{
    const uint32_t padded_length = (length + 3u) & ~3u;
    for (uint32_t i = length; i < padded_length; ++i) {
        data[i] = 0xFF;
    }
    if (FLASH_ROM_ERASE(address, OTA_SECTOR_SIZE)) {
        return FALSE;
    }
    for (uint32_t offset = 0; offset < padded_length; offset += 1024u) {
        const uint32_t remaining = padded_length - offset;
        const uint32_t count = remaining < 1024u ? remaining : 1024u;
        if (FLASH_ROM_WRITE(address + offset, data + offset, count)) {
            return FALSE;
        }
    }
    return TRUE;
}

uint8_t OtaStorage_ReadMetadata(OtaMetadata *metadata)
{
    FLASH_ROM_READ(OTA_METADATA_ADDRESS, metadata, sizeof(*metadata));
    return metadata->committed == OTA_COMMIT_MAGIC && metadata->length >= 4u &&
           metadata->length <= OTA_IMAGE_CAPACITY &&
           metadata->guard == (metadata->length ^ metadata->crc ^ OTA_HEADER_GUARD);
}

uint8_t OtaStorage_Commit(uint32_t length, uint32_t crc)
{
    OtaMetadata metadata = {
        .length = length,
        .crc = crc,
        .guard = length ^ crc ^ OTA_HEADER_GUARD,
        .committed = OTA_COMMIT_MAGIC,
    };
    const uint32_t marker_offset = offsetof(OtaMetadata, committed);
    return !FLASH_ROM_ERASE(OTA_METADATA_ADDRESS, OTA_SECTOR_SIZE) &&
           !FLASH_ROM_WRITE(OTA_METADATA_ADDRESS, &metadata, marker_offset) &&
           !FLASH_ROM_VERIFY(OTA_METADATA_ADDRESS, &metadata, marker_offset) &&
           !FLASH_ROM_WRITE(OTA_METADATA_ADDRESS + marker_offset, &metadata.committed, 4) &&
           !FLASH_ROM_VERIFY(OTA_METADATA_ADDRESS + marker_offset, &metadata.committed, 4);
}

uint8_t OtaStorage_MarkInstalled(void)
{
    uint32_t done = 0;
    const uint32_t address = OTA_METADATA_ADDRESS + offsetof(OtaMetadata, installed);
    return !FLASH_ROM_WRITE(address, &done, sizeof(done)) && !FLASH_ROM_VERIFY(address, &done, sizeof(done));
}
