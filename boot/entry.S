#include "ota_layout.h"

    .section .init,"ax",@progbits
    .global _start
    .type _start, @function
    .align 1
    .option push
    .option norvc
_start:
    j .Lcheck_pending
.Lcheck_pending:
    /* Cold boot must not initialize the installer's RAM or interrupt state. */
    li t0, OTA_METADATA_ADDRESS
    lw t1, OTA_COMMIT_OFFSET(t0)
    li t2, OTA_COMMIT_MAGIC
    bne t1, t2, .Lapp
    lw t1, OTA_INSTALLED_OFFSET(t0)
    beqz t1, .Lapp

    lw t1, OTA_LENGTH_OFFSET(t0)
    li t2, 4
    bltu t1, t2, .Lapp
    li t2, OTA_IMAGE_CAPACITY
    bltu t2, t1, .Lapp
    lw t2, OTA_CRC_OFFSET(t0)
    xor t1, t1, t2
    li t2, OTA_HEADER_GUARD
    xor t1, t1, t2
    lw t2, OTA_GUARD_OFFSET(t0)
    bne t1, t2, .Lapp
    j installer_start

.Lapp:
    li t0, OTA_APP_ADDRESS
    jr t0
    .size _start, .-_start
    .option pop
