/*
 * ui_config.h - UI timing and layout constants
 */
#ifndef UI_CONFIG_H
#define UI_CONFIG_H

#define UI_RENDER_PERIOD_MS      50U      /* 20 fps live refresh            */
#define UI_POPUP_MS              1200U    /* trim popup                     */
#define UI_CONFIRM_MS            3000U    /* second OK window for actions   */
#define UI_BLINK_MS              500U
#define UI_TITLE_H               9
#define UI_ROW_Y0                11
#define UI_ROW_H                 8
#define UI_ROWS_VISIBLE          6U
#define UI_ENC_FAST_MS           40U      /* faster than this => x4 steps   */
#define UI_ENC_TURBO_MS          15U      /* faster than this => x10 steps  */

/* Live-refresh choices (System_Config.refresh_idx): 0 = 20 fps (default,
 * also what old saved settings decode to), 1 = 10 fps, 2 = 5 fps. A lower
 * rate means fewer OLED transfers; dirty frames (key presses) still draw at once. */
#define UI_REFRESH_COUNT         3U
#define UI_BT_RENDER_MS          66U   /* redraw period while a Bluetooth screen/overlay is active (~15 fps) */

/* Screen-off timeout choices (ms, 0 = never) */
#define UI_TIMEOUT_COUNT         4U
#define UI_FW_VERSION            "RC-TX 2.0"

#endif
