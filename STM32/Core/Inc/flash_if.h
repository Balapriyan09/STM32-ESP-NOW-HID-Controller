/*
 * flash_if.h - minimal NOR-flash interface used by the settings log.
 * Target: STM32 internal flash sector 7. Host tests: RAM simulation.
 */
#ifndef FLASH_IF_H
#define FLASH_IF_H

#include <stdint.h>
#include <stdbool.h>

#define FLASH_IF_SIZE   0x00020000UL      /* 128 KB */

/* Offsets are relative to the start of the storage area. */
void FlashIf_Read(uint32_t offset, void *dst, uint32_t len);
bool FlashIf_ProgramWord(uint32_t offset, uint32_t word);   /* 4-byte aligned */
bool FlashIf_EraseAll(void);                                /* blocks long    */

#endif
