#ifndef OTA_LAYOUT_H
#define OTA_LAYOUT_H

#define OTA_APP_ADDRESS 0x00004000
#define OTA_IMAGE_CAPACITY 0x00034000
#define OTA_STAGE_ADDRESS (OTA_APP_ADDRESS + OTA_IMAGE_CAPACITY)
#define OTA_METADATA_ADDRESS (OTA_STAGE_ADDRESS + OTA_IMAGE_CAPACITY)
#define OTA_SECTOR_SIZE 4096u

#define OTA_COMMIT_MAGIC 0x43483235
#define OTA_HEADER_GUARD 0xA7540E19

#define OTA_LENGTH_OFFSET 0
#define OTA_CRC_OFFSET 4
#define OTA_GUARD_OFFSET 8
#define OTA_COMMIT_OFFSET 12
#define OTA_INSTALLED_OFFSET 16

#ifndef __ASSEMBLER__
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t length;
    uint32_t crc;
    uint32_t guard;
    uint32_t committed;
    uint32_t installed;
} OtaMetadata;

_Static_assert(offsetof(OtaMetadata, length) == OTA_LENGTH_OFFSET &&
               offsetof(OtaMetadata, crc) == OTA_CRC_OFFSET &&
               offsetof(OtaMetadata, guard) == OTA_GUARD_OFFSET &&
               offsetof(OtaMetadata, committed) == OTA_COMMIT_OFFSET &&
               offsetof(OtaMetadata, installed) == OTA_INSTALLED_OFFSET,
               "Reset entry and installer must use the same OTA metadata layout");

uint32_t Ota_Crc32(uint32_t crc, const void *data, uint32_t length);
uint32_t OtaStorage_Crc(uint32_t address, uint32_t length);
uint8_t OtaStorage_WriteSector(uint32_t address, uint8_t *data, uint32_t length);
uint8_t OtaStorage_ReadMetadata(OtaMetadata *metadata);
uint8_t OtaStorage_Commit(uint32_t length, uint32_t crc);
uint8_t OtaStorage_MarkInstalled(void);

#endif
#endif
