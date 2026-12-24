/*
 * ESP32-S3 USB OTG controller in device mode, with a host on its cable.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once

#include "hw/sysbus.h"
#include "chardev/char-fe.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"

#define TYPE_ESP32S3_USB_OTG "misc.esp32s3.usb_otg"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32S3UsbOtgState, ESP32S3_USB_OTG)

/* The registers, then a 4 KiB window onto the FIFO for each endpoint. */
#define ESP32S3_USB_OTG_REGS_SIZE 0x1000
#define ESP32S3_USB_OTG_SIZE      0x11000
#define ESP32S3_USB_OTG_EPS       7
#define ESP32S3_USB_OTG_RXQ       32
#define ESP32S3_USB_OTG_PACKET    64

/* One entry of the receive FIFO: a status word and the packet behind it. */
typedef struct ESP32S3UsbOtgRx {
    uint32_t status;
    uint8_t data[ESP32S3_USB_OTG_PACKET];
    uint8_t len;
} ESP32S3UsbOtgRx;

typedef enum ESP32S3UsbOtgStage {
    OTG_CTRL_IDLE,
    OTG_CTRL_SETUP,
    OTG_CTRL_DATA_IN,
    OTG_CTRL_DATA_OUT,
    OTG_CTRL_STATUS_IN,
    OTG_CTRL_STATUS_OUT,
} ESP32S3UsbOtgStage;

struct ESP32S3UsbOtgState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;

    /* The cable: the serial port the USB Serial/JTAG also comes out of. */
    CharBackend *chr;
    bool phy;                               /* the pins are this controller's */

    uint32_t regs[ESP32S3_USB_OTG_REGS_SIZE / 4];
    uint32_t gintsts;                       /* the latched bits only */
    Fifo8 tx[ESP32S3_USB_OTG_EPS];

    ESP32S3UsbOtgRx rxq[ESP32S3_USB_OTG_RXQ];
    unsigned rx_head, rx_count;
    ESP32S3UsbOtgRx rx_cur;                 /* popped, its data being read */
    unsigned rx_pos;

    /* The host. */
    QEMUTimer *frame_timer;
    QEMUTimer *bus_timer;
    uint32_t frame;
    uint32_t step_at;                       /* the frame the next step is due */
    int step;
    ESP32S3UsbOtgStage stage;
    uint32_t stage_since;
    uint8_t setup[8];
    uint8_t ctrl[1024];
    unsigned ctrl_len, ctrl_pos;
    int cdc_interface, cdc_in, cdc_out;
    unsigned cdc_out_mps;
    Fifo8 to_device;
};

/* Whether the firmware has taken the port over from the USB Serial/JTAG. */
bool esp32s3_usb_otg_attached(ESP32S3UsbOtgState *s);
int esp32s3_usb_otg_can_receive(ESP32S3UsbOtgState *s);
void esp32s3_usb_otg_receive(ESP32S3UsbOtgState *s, const uint8_t *buf, int size);
