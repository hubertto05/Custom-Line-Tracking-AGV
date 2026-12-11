/**
 * @file bsp_flash.c
 * @brief Erase/program of the 1 KB parameter page at PARAM_FLASH_ADDR.
 */
#include "bsp/bsp_flash.h"

#include <string.h>

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

/* Linker symbols (ST / PlatformIO linker scripts). */
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;

const void *bsp_flash_param_ptr(void)
{
    return (const void *)(uintptr_t)PARAM_FLASH_ADDR;
}

bool bsp_flash_param_page_free(void)
{
    const uint32_t image_end = (uint32_t)(uintptr_t)&_sidata +
                               ((uint32_t)(uintptr_t)&_edata - (uint32_t)(uintptr_t)&_sdata);
    return image_end <= PARAM_FLASH_ADDR;
}

bool bsp_flash_param_write(const void *data, size_t len)
{
    if ((data == NULL) || (len > PARAM_FLASH_PAGE_SIZE) || !bsp_flash_param_page_free()) {
        return false;
    }
    bool ok = (HAL_FLASH_Unlock() == HAL_OK);
    if (ok) {
        FLASH_EraseInitTypeDef erase = {0};
        uint32_t page_error = 0u;
        erase.TypeErase = FLASH_TYPEERASE_PAGES;
        erase.PageAddress = PARAM_FLASH_ADDR;
        erase.NbPages = 1u;
        ok = (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK);
    }
    const uint8_t *src = (const uint8_t *)data;
    for (size_t i = 0u; ok && (i < len); i += 2u) {
        uint16_t half = src[i];
        if ((i + 1u) < len) {
            half = (uint16_t)(half | ((uint16_t)src[i + 1u] << 8));
        } else {
            half = (uint16_t)(half | 0xFF00u);
        }
        ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, PARAM_FLASH_ADDR + (uint32_t)i,
                                half) == HAL_OK);
    }
    (void)HAL_FLASH_Lock();
    return ok && (memcmp(data, bsp_flash_param_ptr(), len) == 0);
}
