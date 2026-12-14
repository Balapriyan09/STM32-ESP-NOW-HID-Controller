/*
 * settings_store.h - RAM copies of the system/model configuration and
 * a power-fail-safe append-only log in flash (128-byte slots).
 *
 * Record = 16-byte header + <=112-byte payload.
 *   header: seq, type, idx, len, crc32, magic (programmed LAST).
 * A slot is valid only if magic and CRC match; a power loss while
 * writing leaves an invalid slot which is skipped. The newest valid
 * record per (type, idx) wins. The sector is erased only when the log
 * is full ("compaction": erase, then rewrite all 9 records).
 *
 * Flash writes stall the CPU (single bank): Settings_Commit() must be
 * called from the background task only (see app_tasks.c).
 */
#ifndef SETTINGS_STORE_H
#define SETTINGS_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include "model_config.h"

typedef enum
{
    STORE_OK = 0,
    STORE_NOTHING,          /* nothing dirty                          */
    STORE_NEEDS_ERASE,      /* log full; call again with allow_erase  */
    STORE_FAIL
} Store_Result;

void Settings_Init(void);                  /* load flash or defaults   */
bool Settings_LoadedFromFlash(void);

const System_Config *Settings_System(void);
System_Config       *Settings_SystemMut(void);
const Model_Config  *Settings_Model(uint8_t idx);
Model_Config        *Settings_ModelMut(uint8_t idx);
uint8_t              Settings_ActiveModel(void);
void                 Settings_SetActiveModel(uint8_t idx);

void Settings_DefaultSystem(System_Config *s);
void Settings_DefaultModel(Model_Config *m, uint8_t idx);
void Settings_ResetModel(uint8_t idx);
void Settings_ResetAll(void);

/* Dirty tracking (called by UI after edits). */
void     Settings_MarkSystemDirty(uint32_t now_ms);
void     Settings_MarkModelDirty(uint8_t idx, uint32_t now_ms);
bool     Settings_IsDirty(void);
uint32_t Settings_LastChangeMs(void);

/* Flash write. allow_erase must only be true when the radio is paused
 * and the transmitter is disarmed. */
Store_Result Settings_Commit(bool allow_erase);
bool         Settings_NeedsErase(void);

/* diagnostics */
uint32_t Settings_UsedSlots(void);
uint32_t Settings_TotalSlots(void);
uint32_t Settings_WriteCount(void);

#endif
