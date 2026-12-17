/*
 * X-Powers AXP192, the power-management chip on LilyGO's T-Beam: an I2C
 * register file at 0x34 with the identity and status registers a driver reads
 * to find it, and the switches it writes to power the radio, display and GPS.
 *
 * Without it the T-Beam's firmware finds no PMU, gives up on its I2C bus as
 * it does so, and the display and clock that share the bus are never heard
 * from. The rails are not modelled as rails - everything on this board is
 * powered whatever is written - but what is written reads back, as it does on
 * the part.
 *
 * The battery is reported as absent, with the gauge's registers reading zero,
 * until the battery-mv property says otherwise: a reading made up here would
 * be a number nothing measured.
 *
 * Registers from the AXP192 datasheet (X-Powers, v1.13): 0x00 input status,
 * 0x01 charge status, 0x03 IC type, 0x78/0x79 battery voltage at 1.1 mV a
 * count, high eight bits then low four.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "qom/object.h"

#define TYPE_AXP192 "axp192"
OBJECT_DECLARE_SIMPLE_TYPE(Axp192State, AXP192)

#define AXP192_STATUS 0x00
#define AXP192_MODE_CHGSTATUS 0x01
#define AXP192_IC_TYPE 0x03
#define AXP192_BAT_VOLT_H 0x78
#define AXP192_BAT_VOLT_L 0x79

struct Axp192State {
    I2CSlave parent_obj;
    uint8_t reg[256];
    uint8_t ptr;
    bool have_ptr;
    uint32_t battery_mv;
};

static void axp192_identity(Axp192State *s)
{
    s->reg[AXP192_IC_TYPE] = 0x03;
    s->reg[AXP192_STATUS] = 0x00;
    s->reg[AXP192_MODE_CHGSTATUS] = 0x00;
    s->reg[AXP192_BAT_VOLT_H] = 0;
    s->reg[AXP192_BAT_VOLT_L] = 0;
    if (s->battery_mv) {
        uint32_t counts = s->battery_mv * 10 / 11;
        s->reg[AXP192_MODE_CHGSTATUS] = 0x20; /* battery connected */
        s->reg[AXP192_BAT_VOLT_H] = (counts >> 4) & 0xff;
        s->reg[AXP192_BAT_VOLT_L] = counts & 0x0f;
    }
}

static int axp192_event(I2CSlave *i2c, enum i2c_event event)
{
    Axp192State *s = AXP192(i2c);
    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static uint8_t axp192_recv(I2CSlave *i2c)
{
    Axp192State *s = AXP192(i2c);
    axp192_identity(s);
    return s->reg[s->ptr++];
}

static int axp192_send(I2CSlave *i2c, uint8_t data)
{
    Axp192State *s = AXP192(i2c);
    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    s->reg[s->ptr++] = data;
    return 0;
}

static void axp192_reset(DeviceState *dev)
{
    Axp192State *s = AXP192(dev);
    memset(s->reg, 0, sizeof(s->reg));
    s->ptr = 0;
    s->have_ptr = false;
    axp192_identity(s);
}

static Property axp192_props[] = {
    DEFINE_PROP_UINT32("battery-mv", Axp192State, battery_mv, 0),
    DEFINE_PROP_END_OF_LIST(),
};

static void axp192_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    k->event = axp192_event;
    k->recv = axp192_recv;
    k->send = axp192_send;
    device_class_set_legacy_reset(dc, axp192_reset);
    device_class_set_props(dc, axp192_props);
    dc->desc = "X-Powers AXP192 power management";
}

static const TypeInfo axp192_info = {
    .name = TYPE_AXP192,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Axp192State),
    .class_init = axp192_class_init,
};

static void axp192_register_types(void)
{
    type_register_static(&axp192_info);
}

type_init(axp192_register_types)
