#include "CH58x_common.h"
#include "ota_layout.h"

static _Alignas(4) uint8_t sector[OTA_SECTOR_SIZE];

static uint8_t install_image(const OtaMetadata *metadata)
{
    if (OtaStorage_Crc(OTA_APP_ADDRESS, metadata->length) == metadata->crc) {
        return OtaStorage_MarkInstalled();
    }
    /* Keep the backup untouched until the active image is complete. */
    if (OtaStorage_Crc(OTA_STAGE_ADDRESS, metadata->length) != metadata->crc) {
        return FALSE;
    }
    for (uint32_t offset = 0; offset < metadata->length; offset += OTA_SECTOR_SIZE) {
        const uint32_t remaining = metadata->length - offset;
        const uint32_t length = remaining < OTA_SECTOR_SIZE ? remaining : OTA_SECTOR_SIZE;
        FLASH_ROM_READ(OTA_STAGE_ADDRESS + offset, sector, length);
        if (!OtaStorage_WriteSector(OTA_APP_ADDRESS + offset, sector, length)) {
            return FALSE;
        }
    }
    return OtaStorage_Crc(OTA_APP_ADDRESS, metadata->length) == metadata->crc &&
           OtaStorage_MarkInstalled();
}

int main(void)
{
    OtaMetadata metadata;
    if (OtaStorage_ReadMetadata(&metadata) && metadata.installed != 0) {
        SetSysClock(CLK_SOURCE_PLL_60MHz);
        if (!install_image(&metadata)) {
            /* A reset retries from the intact staged image. */
            while (1) {
                __WFI();
            }
        }
    }
    SYS_ResetExecute();
    while (1) {
        __WFI();
    }
}
