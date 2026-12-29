#include <stddef.h>
#include "main.h"
#include "bsp_settings.h"

#define SETTINGS_BASE         0x0801F000u
#define SETTINGS_PAGE_BYTES   0x800u
#define SETTINGS_RECORD_BYTES 16u
#define SETTINGS_MAGIC        0x53504431u

typedef struct {
    uint8_t valid;
    uint16_t speed;
    uint32_t sequence;
    uint32_t page;
    uint32_t next_address;
} settings_scan_t;

static int geometry_valid(void)
{
    return FLASH_SIZE == 0x20000u && FLASH_PAGE_SIZE == SETTINGS_PAGE_BYTES;
}

static void scan_settings(settings_scan_t *scan)
{
    uint32_t page;
    uint32_t address;
    uint32_t next_address[2] = { SETTINGS_BASE, SETTINGS_BASE + SETTINGS_PAGE_BYTES };
    scan->valid = 0u;
    scan->sequence = 0u;
    scan->page = 0u;
    for (page = 0u; page < 2u; page++) {
        for (address = SETTINGS_BASE + page * SETTINGS_PAGE_BYTES;
             address < SETTINGS_BASE + (page + 1u) * SETTINGS_PAGE_BYTES;
             address += SETTINGS_RECORD_BYTES) {
            volatile const uint32_t *record = (volatile const uint32_t *)address;
            uint32_t sequence = record[0];
            uint32_t packed = record[1];
            uint32_t checksum = record[2];
            uint32_t magic = record[3];
            uint16_t speed = (uint16_t)packed;
            if (sequence != 0xFFFFFFFFu || packed != 0xFFFFFFFFu ||
                checksum != 0xFFFFFFFFu || magic != 0xFFFFFFFFu) {
                next_address[page] = address + SETTINGS_RECORD_BYTES;
            }
            if (magic == SETTINGS_MAGIC && checksum == (sequence ^ packed ^ SETTINGS_MAGIC) &&
                speed > 0u && speed <= 500u && (uint16_t)(packed >> 16) == (uint16_t)~speed &&
                (!scan->valid || (int32_t)(sequence - scan->sequence) > 0)) {
                scan->valid = 1u;
                scan->speed = speed;
                scan->sequence = sequence;
                scan->page = page;
            }
        }
    }
    scan->next_address = next_address[scan->page];
}

int bsp_settings_load_speed(uint16_t *speed)
{
    settings_scan_t scan;
    if (speed == NULL) {
        return BSP_EINVAL;
    }
    if (!geometry_valid()) {
        return BSP_ENOTSUP;
    }
    scan_settings(&scan);
    if (!scan.valid) {
        return BSP_ENODEV;
    }
    *speed = scan.speed;
    return BSP_OK;
}

int bsp_settings_save_speed(uint16_t speed)
{
    settings_scan_t scan;
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error;
    uint32_t packed;
    uint32_t sequence;
    uint32_t address;
    uint64_t payload;
    uint64_t commit;
    int result = BSP_EBUS;
    if (speed == 0u || speed > 500u) {
        return BSP_EINVAL;
    }
    if (!geometry_valid()) {
        return BSP_ENOTSUP;
    }
    scan_settings(&scan);
    if (scan.valid && scan.speed == speed) {
        return BSP_OK;
    }
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return BSP_EBUS;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    address = scan.next_address;
    if (!scan.valid || address >= SETTINGS_BASE + (scan.page + 1u) * SETTINGS_PAGE_BYTES) {
        uint32_t page = scan.valid ? 1u - scan.page : 0u;
        address = SETTINGS_BASE + page * SETTINGS_PAGE_BYTES;
        erase.TypeErase = FLASH_TYPEERASE_PAGES;
        erase.Banks = FLASH_BANK_1;
        erase.Page = (address - FLASH_BASE) / SETTINGS_PAGE_BYTES;
        erase.NbPages = 1u;
        if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
            (void)HAL_FLASH_Lock();
            return BSP_EBUS;
        }
    }
    sequence = scan.sequence + 1u;
    packed = (uint32_t)speed | ((uint32_t)(uint16_t)~speed << 16);
    payload = (uint64_t)sequence | ((uint64_t)packed << 32);
    commit = (uint64_t)(sequence ^ packed ^ SETTINGS_MAGIC) | ((uint64_t)SETTINGS_MAGIC << 32);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address, payload) == HAL_OK &&
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + 8u, commit) == HAL_OK &&
        *(volatile const uint64_t *)address == payload &&
        *(volatile const uint64_t *)(address + 8u) == commit) {
        result = BSP_OK;
    }
    if (HAL_FLASH_Lock() != HAL_OK) {
        result = BSP_EBUS;
    }
    return result;
}
