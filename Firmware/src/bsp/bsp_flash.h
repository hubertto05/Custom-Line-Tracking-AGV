/**
 * @file bsp_flash.h
 * @brief Parameter page in internal Flash (erase + half-word program).
 *        CPU stalls during erase (~20 ms): only call with motors braked.
 */
#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Pointer to the memory-mapped parameter page. */
const void *bsp_flash_param_ptr(void);

/** Erase the parameter page and program @p len bytes (len <= page size). */
bool bsp_flash_param_write(const void *data, size_t len);

/** True if the firmware image does not overlap the parameter page. */
bool bsp_flash_param_page_free(void);

#endif /* BSP_FLASH_H */
