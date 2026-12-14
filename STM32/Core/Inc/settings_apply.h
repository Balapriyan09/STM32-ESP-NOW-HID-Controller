/*
 * settings_apply.h - push stored configuration into the live subsystems
 * (and pull live state back into a model record before saving).
 */
#ifndef SETTINGS_APPLY_H
#define SETTINGS_APPLY_H

#include <stdint.h>

void Settings_ApplySystem(void);
void Settings_ApplyModel(uint8_t idx);      /* also makes idx the active model */
void Settings_CaptureModel(uint8_t idx);    /* live Control/Button state -> RAM */
void Settings_CaptureSystemCalibration(void);

#endif
