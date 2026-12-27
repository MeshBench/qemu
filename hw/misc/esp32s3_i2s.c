/*
 * ESP32-S3 I2S, as far as its clock and its DMA.
 *
 * A driver hands over a ring of sample buffers and waits for each to be
 * reported finished. With nothing here none ever was, and a firmware that
 * waits for a tune to end, as Meshtastic does at start-up on a T-Deck, stopped
 * there for good.
 *
 * So each buffer takes the time its samples take at the rate the firmware set,
 * and is then reported. What is played goes nowhere, and what is recorded is
 * silence. As a slave it has no clock, because no other part here makes one.
 * The PDM modes are paced by their bit clock at 64 bits a sample.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "hw/misc/esp32s3_i2s.h"

/* Offsets of the receive half; each has its transmit twin 4 above. */
#define CONF        0x20
#define CONF1       0x28
#define CLKM_CONF   0x30
#define CLKM_DIV    0x38
#define TDM_CTRL    0x50
#define STATE       0x6C

#define CONF_RESET        BIT(0)
#define CONF_FIFO_RESET   BIT(1)
#define CONF_START        BIT(2)
#define CONF_SLAVE        BIT(3)
#define CONF_MONO         BIT(5)
#define CONF_UPDATE       BIT(8)
#define CONF_PDM          BIT(20)
#define STATE_TX_IDLE     BIT(0)

/* How often a started side with no buffer looks for one. */
#define LOOK_NS (1 * SCALE_MS)

static uint32_t reg(ESP32S3I2sWay *w, unsigned offset)
{
    return w->s->regs[offset / 4 + (w->dir == ESP_GDMA_OUT_IDX)];
}

/* What the master clock divider holds: N + b/a, kept by the part as x, y, z. */
static double mclk_hz(ESP32S3I2sWay *w)
{
    static const double source[] = { 40e6, 240e6, 160e6, 0 };
    const uint32_t conf = reg(w, CLKM_CONF), div = reg(w, CLKM_DIV);
    const uint32_t x = extract32(div, 18, 9), y = extract32(div, 9, 9);
    const uint32_t z = extract32(div, 0, 9);
    double by = extract32(conf, 0, 8);

    if (z) {
        const double a = (x + 1) * z + y;
        by += (extract32(div, 27, 1) ? a - z : z) / a;
    }
    return by > 0 ? source[extract32(conf, 27, 2)] / by : 0;
}

/* How fast the DMA is drained or filled, and 0 where nothing clocks it. */
static double bytes_per_second(ESP32S3I2sWay *w)
{
    const uint32_t conf = reg(w, CONF), conf1 = reg(w, CONF1);
    const uint32_t tdm = reg(w, TDM_CTRL);
    const double bclk = mclk_hz(w) / (extract32(conf1, 7, 6) + 1);
    const unsigned slots = extract32(tdm, 16, 4) + 1;
    unsigned used = ctpop32(tdm & MAKE_64BIT_MASK(0, slots));
    unsigned slot_bits = extract32(conf1, 24, 5) + 1;

    if (conf & CONF_SLAVE) {
        return 0;
    }
    if (conf & CONF_PDM) {
        slot_bits = 64;
        return bclk / slot_bits * MAX(used, 1) * 2;
    }
    if (!used || (conf & CONF_MONO)) {
        used = 1;
    }
    return bclk / (slot_bits * slots) * used *
           DIV_ROUND_UP(extract32(conf1, 13, 5) + 1, 8);
}

static void take_buffer(ESP32S3I2sWay *w)
{
    const double rate = bytes_per_second(w);
    uint32_t chan;

    w->bytes = 0;
    if (rate > 0 &&
        esp_gdma_get_channel_periph(w->s->gdma, w->s->dma_peri, w->dir, &chan)) {
        w->bytes = esp_gdma_stream_bytes(w->s->gdma, chan, w->dir);
    }
    w->due += w->bytes ? MAX(1, (int64_t)(w->bytes / rate * 1e9)) : LOOK_NS;
    timer_mod(w->timer, w->due);
}

static void buffer_done(void *opaque)
{
    ESP32S3I2sWay *w = opaque;
    uint32_t chan;

    if (w->bytes &&
        esp_gdma_get_channel_periph(w->s->gdma, w->s->dma_peri, w->dir, &chan)) {
        esp_gdma_stream_done(w->s->gdma, chan, w->dir);
    }
    take_buffer(w);
}

static void conf_written(ESP32S3I2sWay *w, uint32_t was, uint32_t now)
{
    if (!(now & CONF_START)) {
        timer_del(w->timer);
        w->bytes = 0;
    } else if (!(was & CONF_START)) {
        w->due = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        take_buffer(w);
    }
}

static uint64_t i2s_read(void *opaque, hwaddr addr, unsigned size)
{
    ESP32S3I2sState *s = opaque;

    if (addr == STATE) {
        /* Idle is having nothing left to play, not being stopped: a driver
         * that plays a tone waits for this before it stops the transmitter. */
        return s->way[ESP_GDMA_OUT_IDX].bytes ? 0 : STATE_TX_IDLE;
    }
    return addr / 4 < ESP32S3_I2S_REGS ? s->regs[addr / 4] : 0;
}

static void i2s_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    ESP32S3I2sState *s = opaque;

    if (addr / 4 >= ESP32S3_I2S_REGS) {
        return;
    }
    if (addr == CONF || addr == CONF + 4) {
        const uint32_t was = s->regs[addr / 4];
        /* Done as soon as asked for, and a driver waits to see that. */
        s->regs[addr / 4] = value & ~(CONF_RESET | CONF_FIFO_RESET | CONF_UPDATE);
        conf_written(&s->way[addr == CONF ? ESP_GDMA_IN_IDX : ESP_GDMA_OUT_IDX],
                     was, value);
        return;
    }
    s->regs[addr / 4] = value;
}

static const MemoryRegionOps i2s_ops = {
    .read = i2s_read,
    .write = i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void i2s_reset_hold(Object *obj, ResetType type)
{
    ESP32S3I2sState *s = ESP32S3_I2S(obj);

    memset(s->regs, 0, sizeof(s->regs));
    for (int dir = 0; dir < ESP_GDMA_CONF_COUNT; dir++) {
        timer_del(s->way[dir].timer);
        s->way[dir].bytes = 0;
    }
}

static void i2s_init(Object *obj)
{
    ESP32S3I2sState *s = ESP32S3_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, TYPE_ESP32S3_I2S,
                          ESP32S3_I2S_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (int dir = 0; dir < ESP_GDMA_CONF_COUNT; dir++) {
        ESP32S3I2sWay *w = &s->way[dir];
        w->s = s;
        w->dir = dir;
        w->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, buffer_done, w);
    }
}

static void i2s_class_init(ObjectClass *klass, void *data)
{
    RESETTABLE_CLASS(klass)->phases.hold = i2s_reset_hold;
}

static const TypeInfo i2s_info = {
    .name = TYPE_ESP32S3_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32S3I2sState),
    .instance_init = i2s_init,
    .class_init = i2s_class_init,
};

static void i2s_register_types(void)
{
    type_register_static(&i2s_info);
}

type_init(i2s_register_types)
