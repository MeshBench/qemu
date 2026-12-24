/*
 * ESP32-S3 USB OTG controller in device mode, with a host on its cable.
 *
 * The chip has two USB controllers behind one pair of pins: the fixed-function
 * USB Serial/JTAG, and this one, a Synopsys DWC2 the firmware drives itself.
 * Arduino uses it when a board is built with ARDUINO_USB_MODE=0, and Zephyr
 * for its CDC ACM console. With nothing here such a board booted, transmitted,
 * and answered nothing typed at it.
 *
 * A controller with no host is no use either, because a CDC driver discards
 * what is written until a host has configured it and opened the port. So the
 * far end is here too: it resets the bus, enumerates, finds the first CDC ACM
 * function, raises DTR and RTS, and carries its two bulk endpoints to the same
 * character device as the USB Serial/JTAG. It speaks to nothing else.
 *
 * Both ways the core moves data are here: through the FIFO, which TinyUSB
 * uses, and by its own DMA, which Zephyr may. Isochronous transfers, high
 * speed, host mode and suspend are not.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bitops.h"
#include "exec/address-spaces.h"
#include "hw/irq.h"
#include "hw/usb/dwc2-regs.h"
#include "hw/misc/esp32s3_usb_otg.h"

/* What this instance of the core was built with, read off the part. */
#define ID_GSNPSID 0x4F54400A
#define ID_GHWCFG2 0x224DD930
#define ID_GHWCFG3 0x00C804B5
#define ID_GHWCFG4 0xD3F0A030

#define R(s, offset) ((s)->regs[(offset) / 4])
#define EPS ESP32S3_USB_OTG_EPS
#define DIEPTXF(fifo) DPTXFSIZN(fifo)       /* fifo 0's is GNPTXFSIZ */

#define FRAME_NS   1000000              /* a full-speed frame */
#define PACKET_NS  50000                /* about one 64-byte packet's time */
#define ATTACH_MS  100                  /* how long a host debounces a plug */
#define RESET_MS   10
#define CTRL_TIMEOUT_MS 1000

#define DOEPINT_STUPPKTRCVD BIT(15)

/* Interrupts the core latches; the rest of GINTSTS is worked out when read. */
#define GINTSTS_LATCHED (GINTSTS_SOF | GINTSTS_USBRST | GINTSTS_ENUMDONE | \
                         GINTSTS_GOUTNAKEFF)

enum { STEP_ATTACH, STEP_RESET_DONE, STEP_DEVICE, STEP_ADDRESS, STEP_CONFIG_HEAD,
       STEP_CONFIG, STEP_SET_CONFIG, STEP_LINE_CODING, STEP_LINE_STATE, STEP_OPEN };

static bool otg_dma(ESP32S3UsbOtgState *s)
{
    return R(s, GAHBCFG) & GAHBCFG_DMA_EN;
}

static unsigned otg_mps(ESP32S3UsbOtgState *s, uint32_t ctl, int ep)
{
    unsigned mps = ep == 0 ? 64 >> (ctl & D0EPCTL_MPS_MASK) : ctl & DXEPCTL_MPS_MASK;
    return MIN(mps ? mps : ESP32S3_USB_OTG_PACKET, ESP32S3_USB_OTG_PACKET);
}

/* The transmit FIFO an endpoint has been given. */
static unsigned otg_tx_fifo(ESP32S3UsbOtgState *s, int ep)
{
    return (R(s, DIEPCTL(ep)) & DXEPCTL_TXFNUM_MASK) >> DXEPCTL_TXFNUM_SHIFT;
}

static uint32_t otg_diepint(ESP32S3UsbOtgState *s, int ep)
{
    uint32_t v = R(s, DIEPINT(ep));
    return fifo8_is_empty(&s->tx[ep]) ? v | DXEPINT_TXFEMP : v & ~DXEPINT_TXFEMP;
}

static uint32_t otg_daint(ESP32S3UsbOtgState *s)
{
    uint32_t v = 0;

    for (int ep = 0; ep < EPS; ep++) {
        /* The empty interrupt has a mask of its own, a bit to an endpoint. */
        uint32_t in = otg_diepint(s, ep);
        if ((in & ~DXEPINT_TXFEMP & R(s, DIEPMSK)) ||
            ((in & DXEPINT_TXFEMP) && (R(s, DIEPEMPMSK) & BIT(ep)))) {
            v |= DAINT_INEP(ep);
        }
        if (R(s, DOEPINT(ep)) & R(s, DOEPMSK)) {
            v |= DAINT_OUTEP(ep);
        }
    }
    return v;
}

static uint32_t otg_gintsts(ESP32S3UsbOtgState *s)
{
    uint32_t v = s->gintsts | GINTSTS_NPTXFEMP;
    uint32_t ep = otg_daint(s) & R(s, DAINTMSK);

    if (s->rx_count) {
        v |= GINTSTS_RXFLVL;
    }
    if (ep & 0xffff) {
        v |= GINTSTS_IEPINT;
    }
    if (ep >> 16) {
        v |= GINTSTS_OEPINT;
    }
    return v;
}

static void otg_update_irq(ESP32S3UsbOtgState *s)
{
    qemu_set_irq(s->irq, (R(s, GAHBCFG) & GAHBCFG_GLBL_INTR_EN) &&
                         (otg_gintsts(s) & R(s, GINTMSK)));
}

/* Something changed that the host may now act on: it gets there in a packet's
 * time, as it would, rather than inside the register write that allowed it. */
static void otg_kick(ESP32S3UsbOtgState *s)
{
    if (esp32s3_usb_otg_attached(s) && !timer_pending(s->bus_timer)) {
        timer_mod_ns(s->bus_timer,
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PACKET_NS);
    }
}

static void otg_rx_push(ESP32S3UsbOtgState *s, int ep, int kind,
                        const uint8_t *data, unsigned len)
{
    ESP32S3UsbOtgRx *rx = &s->rxq[(s->rx_head + s->rx_count) % ESP32S3_USB_OTG_RXQ];

    rx->status = (kind << GRXSTS_PKTSTS_SHIFT) | (len << GRXSTS_BYTECNT_SHIFT) | ep;
    rx->len = len;
    if (len) {
        memcpy(rx->data, data, len);
    }
    s->rx_count++;
}

static bool otg_rx_room(ESP32S3UsbOtgState *s)
{
    return s->rx_count + 2 <= ESP32S3_USB_OTG_RXQ;
}

static uint32_t otg_rx_pop(ESP32S3UsbOtgState *s)
{
    if (!s->rx_count) {
        return 0;
    }
    s->rx_cur = s->rxq[s->rx_head];
    s->rx_pos = 0;
    s->rx_head = (s->rx_head + 1) % ESP32S3_USB_OTG_RXQ;
    s->rx_count--;

    /* An endpoint's interrupt follows its done entry out of the FIFO, so a
     * driver has always read the packet before it hears the packet is in. */
    int ep = s->rx_cur.status & GRXSTS_EPNUM_MASK;
    switch ((s->rx_cur.status & GRXSTS_PKTSTS_MASK) >> GRXSTS_PKTSTS_SHIFT) {
    case GRXSTS_PKTSTS_SETUPDONE:
        R(s, DOEPINT(ep)) |= DXEPINT_SETUP;
        break;
    case GRXSTS_PKTSTS_OUTDONE:
        R(s, DOEPINT(ep)) |= DXEPINT_XFERCOMPL;
        break;
    }
    otg_kick(s);
    return s->rx_cur.status;
}

static uint32_t otg_rx_word(ESP32S3UsbOtgState *s)
{
    uint32_t v = 0;

    for (int i = 0; i < 4 && s->rx_pos < s->rx_cur.len; i++) {
        v |= (uint32_t)s->rx_cur.data[s->rx_pos++] << (8 * i);
    }
    return v;
}

static void otg_tx_word(ESP32S3UsbOtgState *s, int ep, uint32_t v)
{
    uint32_t *siz = &R(s, DIEPTSIZ(ep));
    unsigned n = MIN(4, DXEPTSIZ_XFERSIZE_GET(*siz));

    n = MIN(n, fifo8_num_free(&s->tx[ep]));
    for (int i = 0; i < n; i++) {
        fifo8_push(&s->tx[ep], v >> (8 * i));
    }
    /* Counted as it enters the FIFO, which is how a driver filling it a packet
     * at a time knows how far it has got. */
    *siz -= n;
    otg_kick(s);
}

/* --- What the host can do to an endpoint, one packet at a time. --- */

typedef enum { BUS_NAK, BUS_STALL, BUS_ACK } BusReply;

static bool otg_ready(uint32_t ctl)
{
    return (ctl & DXEPCTL_EPENA) && !(ctl & DXEPCTL_NAKSTS);
}

static BusReply otg_bus_in(ESP32S3UsbOtgState *s, int ep, uint8_t *data, unsigned *len)
{
    uint32_t *ctl = &R(s, DIEPCTL(ep)), *siz = &R(s, DIEPTSIZ(ep));
    unsigned mps = otg_mps(s, *ctl, ep), left = DXEPTSIZ_XFERSIZE_GET(*siz);

    if (*ctl & DXEPCTL_STALL) {
        return BUS_STALL;
    }
    if (!otg_ready(*ctl) || !DXEPTSIZ_PKTCNT_GET(*siz)) {
        return BUS_NAK;
    }
    if (otg_dma(s)) {
        *len = MIN(mps, left);
        address_space_read(&address_space_memory, R(s, DIEPDMA(ep)),
                           MEMTXATTRS_UNSPECIFIED, data, *len);
        R(s, DIEPDMA(ep)) += *len;
        *siz -= *len;
    } else {
        unsigned held = fifo8_num_used(&s->tx[ep]);
        if (held < mps && left) {
            return BUS_NAK;             /* the packet is still being written */
        }
        *len = MIN(mps, held);
        for (int i = 0; i < *len; i++) {
            data[i] = fifo8_pop(&s->tx[ep]);
        }
    }
    *siz -= DXEPTSIZ_PKTCNT(1);
    if (!DXEPTSIZ_PKTCNT_GET(*siz)) {
        *ctl &= ~DXEPCTL_EPENA;
        R(s, DIEPINT(ep)) |= DXEPINT_XFERCOMPL;
    }
    return BUS_ACK;
}

static BusReply otg_bus_out(ESP32S3UsbOtgState *s, int ep, const uint8_t *data,
                            unsigned len)
{
    uint32_t *ctl = &R(s, DOEPCTL(ep)), *siz = &R(s, DOEPTSIZ(ep));
    bool last;

    if (*ctl & DXEPCTL_STALL) {
        return BUS_STALL;
    }
    if (!otg_ready(*ctl) || !DXEPTSIZ_PKTCNT_GET(*siz) || !otg_rx_room(s)) {
        return BUS_NAK;
    }
    *siz -= DXEPTSIZ_PKTCNT(1);
    *siz -= MIN(len, DXEPTSIZ_XFERSIZE_GET(*siz));
    last = !DXEPTSIZ_PKTCNT_GET(*siz) || len < otg_mps(s, *ctl, ep);
    if (last) {
        *ctl &= ~DXEPCTL_EPENA;
    }
    if (otg_dma(s)) {
        address_space_write(&address_space_memory, R(s, DOEPDMA(ep)),
                            MEMTXATTRS_UNSPECIFIED, data, len);
        R(s, DOEPDMA(ep)) += len;
        if (last) {
            R(s, DOEPINT(ep)) |= DXEPINT_XFERCOMPL;
        }
        return BUS_ACK;
    }
    otg_rx_push(s, ep, GRXSTS_PKTSTS_OUTRX, data, len);
    if (last) {
        otg_rx_push(s, ep, GRXSTS_PKTSTS_OUTDONE, NULL, 0);
    }
    return BUS_ACK;
}

/* A SETUP is taken whatever state the endpoint is in, and stops both halves of
 * it until the driver has read it. With DMA it needs somewhere to go. */
static BusReply otg_bus_setup(ESP32S3UsbOtgState *s)
{
    uint32_t *in = &R(s, DIEPCTL(0)), *out = &R(s, DOEPCTL(0));

    if (otg_dma(s) ? !(*out & DXEPCTL_EPENA) : !otg_rx_room(s)) {
        return BUS_NAK;
    }
    *in = (*in & ~DXEPCTL_STALL) | DXEPCTL_NAKSTS;
    *out = (*out & ~DXEPCTL_STALL) | DXEPCTL_NAKSTS;
    if (otg_dma(s)) {
        address_space_write(&address_space_memory, R(s, DOEPDMA(0)),
                            MEMTXATTRS_UNSPECIFIED, s->setup, 8);
        /* Left pointing past it, which is how the driver finds it. */
        R(s, DOEPDMA(0)) += 8;
        *out &= ~DXEPCTL_EPENA;
        R(s, DOEPINT(0)) |= DXEPINT_SETUP | DXEPINT_XFERCOMPL | DOEPINT_STUPPKTRCVD;
        return BUS_ACK;
    }
    otg_rx_push(s, 0, GRXSTS_PKTSTS_SETUPRX, s->setup, 8);
    otg_rx_push(s, 0, GRXSTS_PKTSTS_SETUPDONE, NULL, 0);
    return BUS_ACK;
}

/* --- The host: enumeration, then the serial port. --- */

static void otg_stage(ESP32S3UsbOtgState *s, ESP32S3UsbOtgStage stage)
{
    s->stage = stage;
    s->stage_since = s->frame;
}

static void otg_step(ESP32S3UsbOtgState *s, int step, unsigned after_ms)
{
    s->step = step;
    s->step_at = s->frame + after_ms;
    otg_stage(s, OTG_CTRL_IDLE);
}

static void otg_control(ESP32S3UsbOtgState *s, uint8_t type, uint8_t request,
                        uint16_t value, uint16_t index, uint16_t length)
{
    s->setup[0] = type;
    s->setup[1] = request;
    stw_le_p(&s->setup[2], value);
    stw_le_p(&s->setup[4], index);
    stw_le_p(&s->setup[6], length);
    s->ctrl_len = length;
    s->ctrl_pos = 0;
    otg_stage(s, OTG_CTRL_SETUP);
}

/* Where the configuration puts its first CDC ACM function. */
static void otg_find_cdc(ESP32S3UsbOtgState *s, unsigned len)
{
    bool data = false;

    s->cdc_interface = s->cdc_in = s->cdc_out = -1;
    for (unsigned at = 0; at + 2 <= len && s->ctrl[at] >= 2 && at + s->ctrl[at] <= len;
         at += s->ctrl[at]) {
        const uint8_t *d = &s->ctrl[at];

        if (d[1] == 4 && d[0] >= 9) {                   /* an interface */
            if (d[5] == 2 && d[6] == 2 && s->cdc_interface < 0) {
                s->cdc_interface = d[2];
            }
            data = d[5] == 0x0a && s->cdc_interface >= 0;
        } else if (d[1] == 5 && d[0] >= 7 && data && (d[3] & 3) == 2) {
            int ep = d[2] & 0xf;                        /* a bulk endpoint */
            if (ep < EPS && (d[2] & 0x80) && s->cdc_in < 0) {
                s->cdc_in = ep;
            } else if (ep < EPS && !(d[2] & 0x80) && s->cdc_out < 0) {
                s->cdc_out = ep;
                s->cdc_out_mps = MIN(lduw_le_p(&d[4]), ESP32S3_USB_OTG_PACKET);
            }
        }
    }
}

/* What a finished request led to. */
static void otg_control_done(ESP32S3UsbOtgState *s, bool stalled)
{
    switch (s->step) {
    case STEP_CONFIG_HEAD:
        if (stalled || s->ctrl_pos < 9) {
            otg_step(s, STEP_ATTACH, ATTACH_MS);
            return;
        }
        s->ctrl_len = MIN(lduw_le_p(&s->ctrl[2]), sizeof(s->ctrl));
        break;
    case STEP_CONFIG:
        otg_find_cdc(s, s->ctrl_pos);
        break;
    case STEP_LINE_STATE:
        qemu_chr_fe_accept_input(s->chr);
        break;
    }
    otg_step(s, s->step + 1, s->step == STEP_ADDRESS ? 5 : 1);
}

static void otg_begin_step(ESP32S3UsbOtgState *s)
{
    static const uint8_t line_coding[7] = { 0x00, 0xc2, 0x01, 0x00, 0, 0, 8 };

    if (s->step > STEP_SET_CONFIG && (s->cdc_in < 0 || s->cdc_out < 0)) {
        s->step = STEP_OPEN;                    /* no serial port to open */
        return;
    }
    switch (s->step) {
    case STEP_ATTACH:
        s->rx_count = 0;
        R(s, DCFG) &= ~DCFG_DEVADDR_MASK;
        s->gintsts |= GINTSTS_USBRST;
        otg_step(s, STEP_RESET_DONE, RESET_MS);
        break;
    case STEP_RESET_DONE:
        R(s, DSTS) = DSTS_ENUMSPD_FS48 << DSTS_ENUMSPD_SHIFT;
        s->gintsts |= GINTSTS_ENUMDONE;
        otg_step(s, STEP_DEVICE, RESET_MS);
        break;
    case STEP_DEVICE:
        otg_control(s, 0x80, 6, 0x0100, 0, 18);
        break;
    case STEP_ADDRESS:
        otg_control(s, 0x00, 5, 1, 0, 0);
        break;
    case STEP_CONFIG_HEAD:
        otg_control(s, 0x80, 6, 0x0200, 0, 9);
        break;
    case STEP_CONFIG:
        otg_control(s, 0x80, 6, 0x0200, 0, s->ctrl_len);
        break;
    case STEP_SET_CONFIG:
        otg_control(s, 0x00, 9, s->ctrl[5], 0, 0);
        break;
    case STEP_LINE_CODING:
        otg_control(s, 0x21, 0x20, 0, s->cdc_interface, sizeof(line_coding));
        memcpy(s->ctrl, line_coding, sizeof(line_coding));
        break;
    case STEP_LINE_STATE:
        otg_control(s, 0x21, 0x22, 3, s->cdc_interface, 0);     /* DTR, RTS */
        break;
    }
}

static void otg_after_setup(ESP32S3UsbOtgState *s)
{
    if (s->setup[0] & 0x80) {
        otg_stage(s, OTG_CTRL_DATA_IN);
    } else {
        otg_stage(s, s->ctrl_len ? OTG_CTRL_DATA_OUT : OTG_CTRL_STATUS_IN);
    }
}

/* One packet of the control request in hand, or false if it has to wait. */
static bool otg_run_control(ESP32S3UsbOtgState *s)
{
    uint8_t packet[ESP32S3_USB_OTG_PACKET];
    unsigned len = 0;
    BusReply reply = BUS_NAK;

    switch (s->stage) {
    case OTG_CTRL_IDLE:
        return false;
    case OTG_CTRL_SETUP:
        reply = otg_bus_setup(s);
        if (reply == BUS_ACK) {
            otg_after_setup(s);
        }
        break;
    case OTG_CTRL_DATA_IN:
        reply = otg_bus_in(s, 0, packet, &len);
        if (reply == BUS_ACK) {
            len = MIN(len, s->ctrl_len - s->ctrl_pos);
            memcpy(&s->ctrl[s->ctrl_pos], packet, len);
            s->ctrl_pos += len;
            if (len < otg_mps(s, R(s, DIEPCTL(0)), 0) || s->ctrl_pos == s->ctrl_len) {
                otg_stage(s, OTG_CTRL_STATUS_OUT);
            }
        }
        break;
    case OTG_CTRL_DATA_OUT:
        /* Line coding is the only one, and fits in a packet. */
        reply = otg_bus_out(s, 0, s->ctrl, s->ctrl_len);
        if (reply == BUS_ACK) {
            if (otg_dma(s)) {
                R(s, DOEPINT(0)) |= DXEPINT_STSPHSERCVD;
            }
            otg_stage(s, OTG_CTRL_STATUS_IN);
        }
        break;
    case OTG_CTRL_STATUS_IN:
    case OTG_CTRL_STATUS_OUT:
        reply = s->stage == OTG_CTRL_STATUS_IN ? otg_bus_in(s, 0, packet, &len)
                                               : otg_bus_out(s, 0, NULL, 0);
        if (reply == BUS_ACK) {
            otg_control_done(s, false);
        }
        break;
    }
    if (reply == BUS_STALL) {
        otg_control_done(s, true);
    }
    return reply != BUS_NAK;
}

/* The serial port, once it is open: whatever either side has waiting. */
static bool otg_run_serial(ESP32S3UsbOtgState *s)
{
    uint8_t packet[ESP32S3_USB_OTG_PACKET];
    unsigned len;
    bool moved = false;

    if (s->step != STEP_OPEN || s->cdc_in < 0 || s->cdc_out < 0) {
        return false;
    }
    if (otg_bus_in(s, s->cdc_in, packet, &len) == BUS_ACK) {
        /* Best effort, as the USB Serial/JTAG is: nobody listening must not
         * stop the board. */
        qemu_chr_fe_write(s->chr, packet, len);
        moved = true;
    }
    len = MIN(fifo8_num_used(&s->to_device), s->cdc_out_mps);
    if (len) {
        fifo8_peek_buf(&s->to_device, packet, len);
        if (otg_bus_out(s, s->cdc_out, packet, len) == BUS_ACK) {
            fifo8_drop(&s->to_device, len);
            qemu_chr_fe_accept_input(s->chr);
            moved = true;
        }
    }
    return moved;
}

static void otg_bus(void *opaque)
{
    ESP32S3UsbOtgState *s = opaque;

    if (!esp32s3_usb_otg_attached(s)) {
        return;
    }
    bool moved = otg_run_control(s);
    moved |= otg_run_serial(s);
    if (moved) {
        otg_kick(s);
    }
    otg_update_irq(s);
}

/* The host's frame, every millisecond for as long as the board is attached. */
static void otg_frame(void *opaque)
{
    ESP32S3UsbOtgState *s = opaque;

    s->frame++;
    s->gintsts |= GINTSTS_SOF;
    R(s, DSTS) = (R(s, DSTS) & ~DSTS_SOFFN_MASK) | DSTS_SOFFN(s->frame & 0x7ff);
    if (s->stage == OTG_CTRL_IDLE) {
        if (s->step != STEP_OPEN && (int32_t)(s->frame - s->step_at) >= 0) {
            otg_begin_step(s);
        }
    } else if (s->frame - s->stage_since > CTRL_TIMEOUT_MS) {
        otg_step(s, STEP_ATTACH, 0);    /* reset the bus and start again */
    }
    otg_kick(s);
    otg_update_irq(s);
    timer_mod_ns(s->frame_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
}

static void otg_attach(ESP32S3UsbOtgState *s, bool attached)
{
    fifo8_reset(&s->to_device);
    if (!attached) {
        timer_del(s->frame_timer);
        timer_del(s->bus_timer);
        qemu_chr_fe_accept_input(s->chr);
        return;
    }
    otg_step(s, STEP_ATTACH, ATTACH_MS);
    timer_mod_ns(s->frame_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
}

bool esp32s3_usb_otg_attached(ESP32S3UsbOtgState *s)
{
    return s->phy && !(R(s, DCTL) & DCTL_SFTDISCON);
}

/*
 * The pins move between the two controllers on the RTC's say. The ROM's
 * download mode starts this one as well as the USB Serial/JTAG and leaves the
 * pins alone, so taking the cable on the soft connect alone cut a flasher off
 * from the controller that was answering it.
 */
static void otg_set_phy(void *opaque, int n, int level)
{
    ESP32S3UsbOtgState *s = opaque;
    bool was = esp32s3_usb_otg_attached(s);

    s->phy = level;
    if (was != esp32s3_usb_otg_attached(s)) {
        otg_attach(s, !was);
    }
}

int esp32s3_usb_otg_can_receive(ESP32S3UsbOtgState *s)
{
    /* Held by whoever is typing until there is a port to type at. */
    return s->step == STEP_OPEN ? fifo8_num_free(&s->to_device) : 0;
}

void esp32s3_usb_otg_receive(ESP32S3UsbOtgState *s, const uint8_t *buf, int size)
{
    fifo8_push_all(&s->to_device, buf, MIN(size, fifo8_num_free(&s->to_device)));
    otg_kick(s);
}

/* --- The registers. --- */

static void otg_core_reset(ESP32S3UsbOtgState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->gintsts = 0;
    s->rx_head = s->rx_count = s->rx_pos = 0;
    s->rx_cur.len = 0;
    for (int ep = 0; ep < EPS; ep++) {
        fifo8_reset(&s->tx[ep]);
    }
    for (int fifo = 1; fifo < EPS; fifo++) {
        R(s, DIEPTXF(fifo)) = 0x100 << FIFOSIZE_DEPTH_SHIFT;
    }
    R(s, GRXFSIZ) = 0x100;
    R(s, GNPTXFSIZ) = (0x100 << FIFOSIZE_DEPTH_SHIFT) | 0x100;
    R(s, DCTL) = DCTL_SFTDISCON;
}

static uint64_t otg_read(void *opaque, hwaddr addr, unsigned size)
{
    ESP32S3UsbOtgState *s = opaque;
    int ep = (addr & 0xff) / 0x20;
    uint32_t v;

    if (addr >= ESP32S3_USB_OTG_REGS_SIZE) {
        return otg_rx_word(s);
    }
    switch (addr) {
    case GOTGCTL:
        return R(s, GOTGCTL) | GOTGCTL_BSESVLD | GOTGCTL_CONID_B;
    case GRSTCTL:
        return GRSTCTL_AHBIDLE;
    case GINTSTS:
        return otg_gintsts(s);
    case GRXSTSR:
        return s->rx_count ? s->rxq[s->rx_head].status : 0;
    case GRXSTSP:
        v = otg_rx_pop(s);
        otg_update_irq(s);
        return v;
    case GNPTXSTS:
        return (8 << 16) | (R(s, GNPTXFSIZ) >> FIFOSIZE_DEPTH_SHIFT);
    case GSNPSID:
        return ID_GSNPSID;
    case GHWCFG2:
        return ID_GHWCFG2;
    case GHWCFG3:
        return ID_GHWCFG3;
    case GHWCFG4:
        return ID_GHWCFG4;
    case DAINT:
        return otg_daint(s);
    }
    if (addr >= DIEPCTL0 && addr < DIEPCTL(EPS)) {
        if (addr == DIEPINT(ep)) {
            return otg_diepint(s, ep);
        }
        if (addr == DTXFSTS(ep)) {
            v = otg_tx_fifo(s, ep);
            v = R(s, v ? DIEPTXF(v) : GNPTXFSIZ) >> FIFOSIZE_DEPTH_SHIFT;
            return v - MIN(v, DIV_ROUND_UP(fifo8_num_used(&s->tx[ep]), 4));
        }
    }
    return R(s, addr);
}

/* DIEPCTL and DOEPCTL: most of the word is set by command bits that read back
 * as nothing, and enabling and stopping an endpoint are requests. */
static void otg_write_ctl(ESP32S3UsbOtgState *s, hwaddr addr, uint32_t v, bool in)
{
    int ep = (addr & 0xff) / 0x20;
    uint32_t *intr = &R(s, in ? DIEPINT(ep) : DOEPINT(ep));
    uint32_t kept = R(s, addr) & (DXEPCTL_EPENA | DXEPCTL_NAKSTS | DXEPCTL_DPID);
    uint32_t next = kept | (v & ~(DXEPCTL_EPDIS | DXEPCTL_SETD1PID | DXEPCTL_SETD0PID |
                                  DXEPCTL_SNAK | DXEPCTL_CNAK | DXEPCTL_NAKSTS |
                                  DXEPCTL_DPID));

    if (v & DXEPCTL_CNAK) {
        next &= ~DXEPCTL_NAKSTS;
    }
    if (v & DXEPCTL_SNAK) {
        next |= DXEPCTL_NAKSTS;
        if (in) {
            *intr |= DXEPINT_INEPNAKEFF;
        }
    }
    if (v & DXEPCTL_SETD0PID) {
        next &= ~DXEPCTL_DPID;
    }
    if (v & DXEPCTL_SETD1PID) {
        next |= DXEPCTL_DPID;
    }
    if ((v & DXEPCTL_EPDIS) && (kept & DXEPCTL_EPENA)) {
        next &= ~DXEPCTL_EPENA;
        *intr |= DXEPINT_EPDISBLD;
    }
    if (ep == 0) {
        next |= DXEPCTL_USBACTEP;
    }
    R(s, addr) = next;
}

static void otg_write_reset(ESP32S3UsbOtgState *s, uint32_t v)
{
    unsigned fifo = (v & GRSTCTL_TXFNUM_MASK) >> GRSTCTL_TXFNUM_SHIFT;

    if (v & GRSTCTL_CSFTRST) {
        bool was = esp32s3_usb_otg_attached(s);
        otg_core_reset(s);
        if (was) {
            otg_attach(s, false);
        }
    }
    if (v & GRSTCTL_RXFFLSH) {
        s->rx_count = 0;
    }
    if (v & GRSTCTL_TXFFLSH) {
        for (int ep = 0; ep < EPS; ep++) {
            if (fifo == 0x10 || fifo == otg_tx_fifo(s, ep)) {
                fifo8_reset(&s->tx[ep]);
            }
        }
    }
}

static void otg_write_dctl(ESP32S3UsbOtgState *s, uint32_t v)
{
    bool was = esp32s3_usb_otg_attached(s);
    uint32_t status = R(s, DCTL) & (DCTL_GOUTNAKSTS | DCTL_GNPINNAKSTS);

    if (v & DCTL_SGOUTNAK) {
        status |= DCTL_GOUTNAKSTS;
        s->gintsts |= GINTSTS_GOUTNAKEFF;
    }
    if (v & DCTL_CGOUTNAK) {
        status &= ~DCTL_GOUTNAKSTS;
        s->gintsts &= ~GINTSTS_GOUTNAKEFF;
    }
    R(s, DCTL) = status | (v & (DCTL_SFTDISCON | DCTL_RMTWKUPSIG | DCTL_TSTCTL_MASK));
    if (was != esp32s3_usb_otg_attached(s)) {
        otg_attach(s, !was);
    }
}

static void otg_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    ESP32S3UsbOtgState *s = opaque;
    int ep = (addr & 0xff) / 0x20;

    if (addr >= ESP32S3_USB_OTG_REGS_SIZE) {
        ep = addr / 0x1000 - 1;
        if (ep < EPS) {
            otg_tx_word(s, ep, value);
        }
    } else if (addr == GRSTCTL) {
        otg_write_reset(s, value);
    } else if (addr == GINTSTS) {
        s->gintsts &= ~(value & GINTSTS_LATCHED);
    } else if (addr == DCTL) {
        otg_write_dctl(s, value);
    } else if (addr == GRXSTSR || addr == GRXSTSP || addr == DAINT || addr == DSTS) {
        /* read only */
    } else if (addr >= DIEPCTL0 && addr < DIEPCTL(EPS) && addr == DIEPINT(ep)) {
        R(s, addr) &= ~value;
    } else if (addr >= DOEPCTL0 && addr < DOEPCTL(EPS) && addr == DOEPINT(ep)) {
        R(s, addr) &= ~value;
    } else if (addr >= DIEPCTL0 && addr < DIEPCTL(EPS) && addr == DIEPCTL(ep)) {
        otg_write_ctl(s, addr, value, true);
    } else if (addr >= DOEPCTL0 && addr < DOEPCTL(EPS) && addr == DOEPCTL(ep)) {
        otg_write_ctl(s, addr, value, false);
    } else {
        R(s, addr) = value;
    }
    otg_kick(s);
    otg_update_irq(s);
}

static const MemoryRegionOps otg_ops = {
    .read = otg_read,
    .write = otg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void otg_reset_hold(Object *obj, ResetType type)
{
    ESP32S3UsbOtgState *s = ESP32S3_USB_OTG(obj);

    otg_core_reset(s);
    fifo8_reset(&s->to_device);
    timer_del(s->frame_timer);
    timer_del(s->bus_timer);
    qemu_set_irq(s->irq, 0);
}

static void otg_init(Object *obj)
{
    ESP32S3UsbOtgState *s = ESP32S3_USB_OTG(obj);

    memory_region_init_io(&s->iomem, obj, &otg_ops, s, TYPE_ESP32S3_USB_OTG,
                          ESP32S3_USB_OTG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    for (int ep = 0; ep < EPS; ep++) {
        fifo8_create(&s->tx[ep], 1024);
    }
    fifo8_create(&s->to_device, 512);
    qdev_init_gpio_in(DEVICE(obj), otg_set_phy, 1);
    s->frame_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, otg_frame, s);
    s->bus_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, otg_bus, s);
    otg_core_reset(s);
}

static void otg_class_init(ObjectClass *klass, void *data)
{
    RESETTABLE_CLASS(klass)->phases.hold = otg_reset_hold;
}

static const TypeInfo otg_info = {
    .name = TYPE_ESP32S3_USB_OTG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32S3UsbOtgState),
    .instance_init = otg_init,
    .class_init = otg_class_init,
};

static void otg_types(void)
{
    type_register_static(&otg_info);
}

type_init(otg_types)
