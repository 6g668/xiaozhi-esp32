// ci: trigger jm-s3-diy build
#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

/* I2S：麦克风与功放分开两组（Simplex） */
#define AUDIO_I2S_METHOD_SIMPLEX

#define AUDIO_I2S_MIC_GPIO_WS    GPIO_NUM_6
#define AUDIO_I2S_MIC_GPIO_SCK   GPIO_NUM_5
#define AUDIO_I2S_MIC_GPIO_DIN   GPIO_NUM_4

#define AUDIO_I2S_SPK_GPIO_BCLK  GPIO_NUM_15
#define AUDIO_I2S_SPK_GPIO_LRCK  GPIO_NUM_16
#define AUDIO_I2S_SPK_GPIO_DOUT  GPIO_NUM_7

/* 显示：SH1106 128x64，4 线 SPI */
#define DISPLAY_SPI_SCLK_PIN     GPIO_NUM_14
#define DISPLAY_SPI_MOSI_PIN     GPIO_NUM_13
#define DISPLAY_SPI_RESET_PIN    GPIO_NUM_12
#define DISPLAY_DC_PIN           GPIO_NUM_11
#define DISPLAY_SPI_CS_PIN       GPIO_NUM_10

#define DISPLAY_WIDTH            128
#define DISPLAY_HEIGHT           64
#define DISPLAY_MIRROR_X         false
#define DISPLAY_MIRROR_Y         false

#define BOOT_BUTTON_GPIO         GPIO_NUM_0

#endif
