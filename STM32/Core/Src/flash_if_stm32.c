/*
 * flash_if_stm32.c - internal flash backend (sector 7, 128 KB).
 *
 * WARNING: the F411 has a single flash bank. While programming or
 * erasing, ANY flash fetch (code AND interrupt vectors) stalls until
 * the operation ends: ~16-100 us per word, up to ~2 s per sector erase.
 * Callers (settings_store) therefore only run this from the background
 * task, with the radio paused for erases.
 */
#include <stdint.h>
#include "flash_if.h"
#include "main.h"
#include "board_config.h"
#include "watchdog.h"
#include <string.h>

void FlashIf_Read(uint32_t offset, void *dst, uint32_t len)
{
    (void)memcpy(dst, (const void *)(BOARD_STORE_BASE + offset), len);
}

bool FlashIf_ProgramWord(uint32_t offset, uint32_t word)
{
    bool ok;

    if (HAL_FLASH_Unlock() != HAL_OK) { return false; }
    ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                            BOARD_STORE_BASE + offset, word) == HAL_OK);
    (void)HAL_FLASH_Lock();
    return ok;
}

/*
 * Safety net for a regenerated linker script: CubeMX rewrites
 * STM32F411CEUX_FLASH.ld on every "Generate Code" and the 384 KB FLASH limit
 * that keeps the program out of the settings sector (sector 7) is lost.
 * Never erase that sector if the program image reaches into it - doing so
 * would erase the firmware itself.
 */
extern uint8_t _sidata;     /* load address of .data (end of .text/.rodata) */
extern uint8_t _sdata;
extern uint8_t _edata;

static bool ImageOverlapsStore(void)
{
    uint32_t image_end = (uint32_t)(uintptr_t)&_sidata + (uint32_t)(&_edata - &_sdata);
    return image_end > BOARD_STORE_BASE;
}

bool FlashIf_EraseAll(void)
{
    FLASH_EraseInitTypeDef e;
    uint32_t err = 0U;
    bool ok;

    if (ImageOverlapsStore()) { return false; }

    /* The erase stalls the CPU for up to ~2 s and nothing can feed the
     * watchdog meanwhile: start it with a full counter. */
    Watchdog_Feed();

    e.TypeErase    = FLASH_TYPEERASE_SECTORS;
    e.Sector       = BOARD_STORE_SECTOR;
    e.NbSectors    = 1U;
    e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    e.Banks        = 0U;

    if (HAL_FLASH_Unlock() != HAL_OK) { return false; }
    ok = (HAL_FLASHEx_Erase(&e, &err) == HAL_OK);
    (void)HAL_FLASH_Lock();
    return ok;
}
