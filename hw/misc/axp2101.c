/*
 * X-Powers AXP2101, the power-management chip on LilyGO's T-Beam from v1.2 on:
 * an I2C register file at 0x34 with the identity and status registers a driver
 * reads to find it, and the switches it writes to power the radio, display and
 * GPS. The older boards carry an AXP192 (axp192.c), which shares the address
 * and nothing else.
 *
 * The rails are not modelled as rails - everything on this board is powered
 * whatever is written - but what is written reads back, as it does on the
 * part. The interrupt status registers clear where a one is written.
 *
 * The board is reported as running from USB with no battery, until the
 * battery-mv property says otherwise: a reading made up here would be a number
 * nothing measured.
 *
 * Registers from the AXP2101 datasheet (X-Powers, v1.0): 0x00 status 1 (bit 5
 * VBUS good, bit 3 battery present), 0x03 chip identity, 0x34/0x35 battery
 * voltage at 1 mV a count, high five bits then low eight, 0x48-0x4A interrupt
 * status.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "qom/object.h"

#define TYPE_AXP2101 "axp2101"
OBJECT_DECLARE_SIMPLE_TYPE(Axp2101State, AXP2101)

#define AXP2101_STATUS1 0x00
#define AXP2101_CHIP_ID 0x03
#define AXP2101_VBAT_H 0x34
#define AXP2101_VBAT_L 0x35
#define AXP2101_IRQ_STATUS_FIRST 0x48
#define AXP2101_IRQ_STATUS_LAST 0x4A

#define AXP2101_VBUS_GOOD 0x20
#define AXP2101_BATTERY_PRESENT 0x08

struct Axp2101State {
    I2CSlave parent_obj;
    uint8_t reg[256];
    uint8_t ptr;
    bool have_ptr;
    uint32_t battery_mv;
};

/* The registers the chip fills in rather than the firmware. */
static void axp2101_measured(Axp2101State *s)
{
    s->reg[AXP2101_CHIP_ID] = 0x4A;
    s->reg[AXP2101_STATUS1] = AXP2101_VBUS_GOOD |
                              (s->battery_mv ? AXP2101_BATTERY_PRESENT : 0);
    s->reg[AXP2101_VBAT_H] = (s->battery_mv >> 8) & 0x1f;
    s->reg[AXP2101_VBAT_L] = s->battery_mv & 0xff;
}

static int axp2101_event(I2CSlave *i2c, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        AXP2101(i2c)->have_ptr = false;
    }
    return 0;
}

static uint8_t axp2101_recv(I2CSlave *i2c)
{
    Axp2101State *s = AXP2101(i2c);
    axp2101_measured(s);
    return s->reg[s->ptr++];
}

static int axp2101_send(I2CSlave *i2c, uint8_t data)
{
    Axp2101State *s = AXP2101(i2c);
    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    uint8_t at = s->ptr++;
    if (at >= AXP2101_IRQ_STATUS_FIRST && at <= AXP2101_IRQ_STATUS_LAST) {
        s->reg[at] &= ~data;
    } else {
        s->reg[at] = data;
    }
    return 0;
}

static void axp2101_reset(DeviceState *dev)
{
    Axp2101State *s = AXP2101(dev);
    memset(s->reg, 0, sizeof(s->reg));
    s->ptr = 0;
    s->have_ptr = false;
}

static Property axp2101_props[] = {
    DEFINE_PROP_UINT32("battery-mv", Axp2101State, battery_mv, 0),
    DEFINE_PROP_END_OF_LIST(),
};

static void axp2101_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    k->event = axp2101_event;
    k->recv = axp2101_recv;
    k->send = axp2101_send;
    device_class_set_legacy_reset(dc, axp2101_reset);
    device_class_set_props(dc, axp2101_props);
    dc->desc = "X-Powers AXP2101 power management";
}

static const TypeInfo axp2101_info = {
    .name = TYPE_AXP2101,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Axp2101State),
    .class_init = axp2101_class_init,
};

static void axp2101_register_types(void)
{
    type_register_static(&axp2101_info);
}

type_init(axp2101_register_types)
