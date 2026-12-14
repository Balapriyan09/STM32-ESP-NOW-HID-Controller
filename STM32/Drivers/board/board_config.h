#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "main.h"
#include "board_pins.h"

#define BOARD_MCU_NAME              "STM32F411CEUx"

/* ---- CubeMX style peripheral handles (defined in main.c) ---- */
extern ADC_HandleTypeDef  hadc1;
extern DMA_HandleTypeDef  hdma_adc1;
extern I2C_HandleTypeDef  hi2c1;
extern DMA_HandleTypeDef  hdma_i2c1_tx;
extern SPI_HandleTypeDef  hspi1;
extern TIM_HandleTypeDef  htim1;   /* buzzer PWM (PA8)                */
extern TIM_HandleTypeDef  htim2;   /* 32-bit 1 MHz free-running time  */
extern TIM_HandleTypeDef  htim3;   /* ADC trigger (TRGO)              */

/* ---- ADC ---- */
#define BOARD_ADC_HANDLE            hadc1
#define BOARD_ADC_CHANNEL_COUNT     7U
#define BOARD_ADC_TIMER_HANDLE      htim3
#define BOARD_TIMEBASE_HANDLE       htim2

/* ---- nRF24L01+ ---- */
#define BOARD_NRF24_SPI_HANDLE      hspi1
#define BOARD_NRF24_CE_PORT         NRF24_CE_GPIO_Port
#define BOARD_NRF24_CE_PIN          NRF24_CE_Pin
#define BOARD_NRF24_CSN_PORT        NRF24_CSN_GPIO_Port
#define BOARD_NRF24_CSN_PIN         NRF24_CSN_Pin
#define BOARD_NRF24_IRQ_PORT        NRF24_IRQ_GPIO_Port
#define BOARD_NRF24_IRQ_PIN         NRF24_IRQ_Pin

/* ---- SH1106 OLED (1.3", I2C1) ---- */
#define BOARD_OLED_I2C_HANDLE       hi2c1
#define BOARD_OLED_I2C_ADDR_7BIT    0x3CU   /* 0x3D is probed automatically as well */
#define BOARD_OLED_I2C_SPEED_HZ     400000UL /* enforced by the driver, whatever the .ioc says */
/* SH1106 RAM is 132 columns wide, most 1.3" modules show 2..129. */
#define BOARD_OLED_COLUMN_OFFSET    2U
/* Set to 1 if the picture is upside down on your module. */
#define BOARD_OLED_ROTATE_180       0

/* ---- Buzzer ---- */
#define BOARD_BUZZER_TIMER_HANDLE   htim1
#define BOARD_BUZZER_CHANNEL        TIM_CHANNEL_1

/* ---- Input counts ---- */
#define BOARD_MATRIX_KEYS           (MATRIX_ROWS * MATRIX_COLS)   /* 12 */
#define BOARD_BUTTON_COUNT          (2U + (BOARD_EXTRA_SWITCHES_PRESENT ? 2U : 0U))

/* ---- Battery divider: Vbat = Vpin * NUM / DEN. ASSUMPTION: 2:1 ---- */
#define BOARD_BATT_DIV_NUM          2U
#define BOARD_BATT_DIV_DEN          1U
#define BOARD_VDDA_MV               3500U

/* ---- Flash storage: last 128 KB sector (sector 7) ---- */
#define BOARD_STORE_BASE            0x08060000UL
#define BOARD_STORE_SIZE            0x00020000UL
#define BOARD_STORE_SECTOR          FLASH_SECTOR_7

#endif /* BOARD_CONFIG_H */
