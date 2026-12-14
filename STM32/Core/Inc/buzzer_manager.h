/*
 * buzzer_manager.h
 *
 *  Created on: Oct 15, 2026
 *      Author: Balapriyan
 *
 * Queue-driven, non-blocking buzzer. Producers (any task) only enqueue;
 * the Buzzer task owns the TIM1 PWM and the pattern state machine, so
 * no mutex exists and sounds from different tasks cannot corrupt each
 * other. Event values 0..6 are unchanged from the original firmware.
 */
#ifndef BUZZER_MANAGER_H
#define BUZZER_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BUZZER_EVENT_BOOT = 0,
    BUZZER_EVENT_NAVIGATION,
    BUZZER_EVENT_SELECT,
    BUZZER_EVENT_WARNING,
    BUZZER_EVENT_FAILSAFE,
    BUZZER_EVENT_LINK_CONNECTED,
    BUZZER_EVENT_LINK_LOST,
    /* appended */
    BUZZER_EVENT_KEY,
    BUZZER_EVENT_LOW_BATTERY,
    BUZZER_EVENT_ERROR,
    BUZZER_EVENT_SUCCESS,

    BUZZER_EVENT_COUNT
} Buzzer_Event;

bool BuzzerManager_Init(void);

/* Non-blocking enqueue; now_ms is ignored (kept for compatibility). */
void BuzzerManager_Play(Buzzer_Event event, uint32_t now_ms);

/* Persistent, repeating alert (low battery, link lost, failsafe). */
void BuzzerManager_SetAlert(Buzzer_Event event, bool active);

/* Mute navigation/select/key sounds. Safety alerts always sound. */
void BuzzerManager_SetUiSounds(bool enabled);

/* Task-context state machine step. Returns ms until the next required
 * call (0xFFFFFFFF = idle, wait for the queue). */
uint32_t BuzzerManager_Service(uint32_t now_ms);

/* Task entry (xTaskCreateStatic compatible). */
void BuzzerManager_Task(void *argument);

void BuzzerManager_Update(uint32_t now_ms);   /* legacy: Service() */
void BuzzerManager_Stop(void);
bool BuzzerManager_IsBusy(void);

#endif
