/*
 * ESP32-S3 I2S: a speaker nobody hears and a microphone in a silent room.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once

#include "hw/sysbus.h"
#include "hw/dma/esp_gdma.h"
#include "qemu/timer.h"

#define TYPE_ESP32S3_I2S "misc.esp32s3.i2s"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32S3I2sState, ESP32S3_I2S)

#define ESP32S3_I2S_SIZE 0x1000
#define ESP32S3_I2S_REGS (0x84 / 4)

typedef struct ESP32S3I2sWay {
    struct ESP32S3I2sState *s;
    int dir;                    /* ESP_GDMA_OUT_IDX plays, ESP_GDMA_IN_IDX records */
    QEMUTimer *timer;
    int64_t due;
    uint32_t bytes;             /* the buffer in hand, or 0 between buffers */
} ESP32S3I2sWay;

struct ESP32S3I2sState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    ESPGdmaState *gdma;
    GdmaPeripheral dma_peri;
    uint32_t regs[ESP32S3_I2S_REGS];
    ESP32S3I2sWay way[ESP_GDMA_CONF_COUNT];
};
