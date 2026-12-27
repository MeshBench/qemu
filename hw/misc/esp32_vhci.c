/*
 * The ESP32's Bluetooth controller, played at HCI.
 *
 * Espressif's controller is a binary blob driving radio hardware nobody has
 * documented, so it is not run at all. The board's calls into it - init,
 * enable, register a callback, send a packet - are redirected (see
 * xtensa_redirect) to the code in esp32_vhci/stub.S, which this device maps
 * at an address nothing else uses. That code reads and writes the registers
 * below, and this device carries the host's packets out over a socket in H4
 * framing and the other side's packets back in, so whatever is at the other
 * end of the socket is the controller.
 *
 * Where the controller's entry points are in a given image is the caller's
 * business: the "hooks" property names them, as name=address pairs.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qemu/sockets.h"
#include "qemu/main-loop.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "hw/misc/esp32_vhci.h"
#include "esp32_vhci/stub.h"

#define VHCI_BASE        0x40F00000
#define VHCI_RODATA      0x40F00C00
#define VHCI_REGS        0x40F01000
#define VHCI_RX_BUF      0x40F02000
#define VHCI_RX_SIZE     0x1000

enum {
    REG_STATUS = 0x00,
    REG_CB = 0x04,
    REG_TX_PTR = 0x08,
    REG_TX_LEN = 0x0c,
    REG_RX_LEN = 0x10,
    REG_RX_ACK = 0x14,
    REG_TASK_CREATE = 0x18,
    REG_TASK_DELAY = 0x1c,
    REG_RX_BUF = 0x20,
    REG_TASK_STARTED = 0x28,
    REG_TASK_STACK = 0x2c,
    REG_TASK_PRIO = 0x30,
    REG_TASK_WAIT = 0x34,
    REG_SENT = 0x38,
    REG_TX_POWER = 0x3c,
    REG_OSI = 0x40,
    REG_SEM = 0x44,
    REG_SEM_CREATE = 0x48,
    REG_SEM_TAKE = 0x4c,
};

/* Where the ESP32-S3 controller's table of operating system calls keeps the
 * ones its task needs. */
#define OSI_MAGIC         0xfadebead
#define OSI_SEMPHR_CREATE 0x24
#define OSI_SEMPHR_TAKE   0x34
#define OSI_TASK_CREATE   0x64

static void vhci_connect(Esp32VhciState *s);

/* vhci_load puts the next packet from the other side where the host's
 * callback will read it, once the last one has been taken. */
static void vhci_load(Esp32VhciState *s)
{
    if (s->rx_len || s->in_len < 1) {
        return;
    }
    uint32_t need;
    switch (s->in[0]) {
    case 0x04: /* event: code, length */
        need = s->in_len >= 3 ? 3 + s->in[2] : UINT32_MAX;
        break;
    case 0x02: /* ACL: handle, length */
        need = s->in_len >= 5 ? 5 + (s->in[3] | s->in[4] << 8) : UINT32_MAX;
        break;
    default:
        warn_report("esp32-vhci: dropping a stream that is not H4 (0x%02x)", s->in[0]);
        s->in_len = 0;
        return;
    }
    if (need == UINT32_MAX || s->in_len < need) {
        return;
    }
    if (need > VHCI_RX_SIZE) {
        warn_report("esp32-vhci: a packet of %u bytes is too long", need);
        s->in_len = 0;
        return;
    }
    memcpy(s->rx_buf, s->in, need);
    s->rx_len = need;
    memmove(s->in, s->in + need, s->in_len - need);
    s->in_len -= need;
}

static void vhci_readable(void *opaque)
{
    Esp32VhciState *s = opaque;
    ssize_t n = recv(s->fd, (char *)s->in + s->in_len, sizeof(s->in) - s->in_len, 0);

    if (n <= 0) {
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            return;
        }
        qemu_set_fd_handler(s->fd, NULL, NULL, NULL);
        close(s->fd);
        s->fd = -1;
        return;
    }
    s->in_len += n;
    vhci_load(s);
}

/* vhci_send hands one packet from the host to the other side. A socket that
 * is not there drops it, which the host takes as a controller gone quiet. */
static void vhci_send(Esp32VhciState *s, uint32_t ptr, uint32_t len)
{
    if (len == 0 || len > 1100) {
        return;
    }
    if (s->fd < 0) {
        vhci_connect(s);
    }
    if (s->fd < 0) {
        return;
    }
    g_autofree uint8_t *buf = g_malloc(len);
    address_space_read(&address_space_memory, ptr, MEMTXATTRS_UNSPECIFIED, buf, len);
    for (uint32_t done = 0; done < len;) {
        ssize_t n = send(s->fd, (const char *)buf + done, len - done, 0);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            continue;
        }
        if (n <= 0) {
            return;
        }
        done += n;
    }
}

static uint32_t vhci_guest_word(uint32_t at)
{
    uint8_t b[4] = { 0 };

    address_space_read(&address_space_memory, at, MEMTXATTRS_UNSPECIFIED, b, sizeof(b));
    return ldl_le_p(b);
}

/* vhci_osi takes the calls the controller's task is made and put to sleep
 * with from the table the firmware registers. */
static void vhci_osi(Esp32VhciState *s, uint32_t table)
{
    if (vhci_guest_word(table) != OSI_MAGIC) {
        warn_report("esp32-vhci: the table at 0x%08x is not the controller's", table);
        return;
    }
    s->osi = table;
    s->task_create = vhci_guest_word(table + OSI_TASK_CREATE);
    s->sem_create = vhci_guest_word(table + OSI_SEMPHR_CREATE);
    s->sem_take = vhci_guest_word(table + OSI_SEMPHR_TAKE);
    s->task_delay = ESP32_VHCI_SEM_DELAY;
}

static uint64_t vhci_read(void *opaque, hwaddr addr, unsigned size)
{
    Esp32VhciState *s = opaque;

    switch (addr) {
    case REG_STATUS:
        return s->status;
    case REG_CB:
        return s->cb;
    case REG_RX_LEN:
        vhci_load(s);
        return s->rx_len;
    case REG_TASK_CREATE:
        return s->task_create;
    case REG_TASK_DELAY:
        return s->task_delay;
    case REG_RX_BUF:
        return VHCI_RX_BUF;
    case REG_TASK_STARTED:
        return s->task_started;
    case REG_TASK_STACK:
        return s->task_stack;
    case REG_TASK_PRIO:
        return s->task_prio;
    case REG_TASK_WAIT:
        return s->task_wait;
    case REG_TX_POWER:
        return s->tx_power;
    case REG_OSI:
        return s->osi;
    case REG_SEM:
        return s->sem;
    case REG_SEM_CREATE:
        return s->sem_create;
    case REG_SEM_TAKE:
        return s->sem_take;
    case REG_SENT: {
        /* Read once: the host is told it may send again after each packet,
         * and Zephyr's holds its next one until it is. */
        bool sent = s->sent;
        s->sent = false;
        return sent;
    }
    }
    return 0;
}

static void vhci_write(void *opaque, hwaddr addr, uint64_t v, unsigned size)
{
    Esp32VhciState *s = opaque;

    switch (addr) {
    case REG_STATUS:
        s->status = v;
        break;
    case REG_CB:
        s->cb = v;
        break;
    case REG_TX_PTR:
        s->tx_ptr = v;
        break;
    case REG_TX_LEN:
        vhci_send(s, s->tx_ptr, v);
        s->sent = true;
        break;
    case REG_RX_ACK:
        s->rx_len = 0;
        vhci_load(s);
        break;
    case REG_TASK_STARTED:
        s->task_started = v;
        break;
    case REG_TX_POWER:
        s->tx_power = v;
        break;
    case REG_OSI:
        vhci_osi(s, v);
        break;
    case REG_SEM:
        s->sem = v;
        break;
    }
}

static const MemoryRegionOps vhci_ops = {
    .read = vhci_read,
    .write = vhci_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void vhci_connect(Esp32VhciState *s)
{
    struct sockaddr_un addr;

    if (!s->path || !*s->path || strlen(s->path) >= sizeof(addr.sun_path)) {
        return;
    }
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        return;
    }
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    pstrcpy(addr.sun_path, sizeof(addr.sun_path), s->path);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return;
    }
    qemu_socket_set_nonblock(fd);
    s->fd = fd;
    qemu_set_fd_handler(fd, vhci_readable, NULL, s);
}

/* The entry points the host calls, by the name the hooks property uses. */
static const struct {
    const char *name;
    uint32_t to;
} vhci_entries[] = {
    { "init", ESP32_VHCI_CONTROLLER_INIT },
    { "deinit", ESP32_VHCI_CONTROLLER_DEINIT },
    { "enable", ESP32_VHCI_CONTROLLER_ENABLE },
    { "disable", ESP32_VHCI_CONTROLLER_DISABLE },
    { "get_status", ESP32_VHCI_CONTROLLER_GET_STATUS },
    { "check_send_available", ESP32_VHCI_HOST_CHECK_SEND_AVAILABLE },
    { "send_packet", ESP32_VHCI_HOST_SEND_PACKET },
    { "register_callback", ESP32_VHCI_HOST_REGISTER_CALLBACK },
    { "tx_power_set", ESP32_VHCI_TX_POWER_SET },
    { "tx_power_get", ESP32_VHCI_TX_POWER_GET },
    { "osi_register", ESP32_VHCI_OSI_REGISTER },
    { "nothing", ESP32_VHCI_NOTHING },
    { "yes", ESP32_VHCI_YES },
};

static bool vhci_hooks(Esp32VhciState *s, Error **errp)
{
    /* The controller's task is made and put to sleep with the firmware's own
     * calls. Its stack, priority and wait are the framework's: ESP-IDF counts
     * the wait in 1 ms FreeRTOS ticks, Zephyr in ticks of its own. */
    const struct {
        const char *name;
        uint32_t *to;
    } fields[] = {
        { "task_create", &s->task_create },
        { "task_delay", &s->task_delay },
        { "task_stack", &s->task_stack },
        { "task_prio", &s->task_prio },
        { "task_wait", &s->task_wait },
    };
    s->task_stack = 3072;
    s->task_prio = 23;
    s->task_wait = 1;
    g_auto(GStrv) pairs = g_strsplit(s->hooks ? s->hooks : "", ";", -1);

    bool from_table = false;
    for (int i = 0; pairs[i]; i++) {
        if (!*pairs[i]) {
            continue;
        }
        g_auto(GStrv) kv = g_strsplit(pairs[i], "=", 2);
        uint64_t at;
        if (!kv[0] || !kv[1] || qemu_strtou64(kv[1], NULL, 0, &at) < 0) {
            error_setg(errp, "esp32-vhci: %s is not name=address", pairs[i]);
            return false;
        }
        bool task = false;
        for (int j = 0; j < ARRAY_SIZE(fields) && !task; j++) {
            if (!strcmp(kv[0], fields[j].name)) {
                *fields[j].to = at;
                task = true;
            }
        }
        if (task) {
            continue;
        }
        size_t k;
        for (k = 0; k < ARRAY_SIZE(vhci_entries); k++) {
            if (!strcmp(kv[0], vhci_entries[k].name)) {
                xtensa_redirect(at, vhci_entries[k].to);
                from_table |= vhci_entries[k].to == ESP32_VHCI_OSI_REGISTER;
                break;
            }
        }
        if (k == ARRAY_SIZE(vhci_entries)) {
            error_setg(errp, "esp32-vhci: no entry point called %s", kv[0]);
            return false;
        }
    }
    if (!from_table && (!s->task_create || !s->task_delay)) {
        error_setg(errp, "esp32-vhci: the controller's task needs task_create "
                   "and task_delay");
        return false;
    }
    return true;
}

static void vhci_realize(DeviceState *dev, Error **errp)
{
    Esp32VhciState *s = ESP32_VHCI(dev);
    MemoryRegion *sys = get_system_memory();

    s->fd = -1;
    if (!vhci_hooks(s, errp)) {
        return;
    }
    memory_region_init_ram(&s->code, OBJECT(dev), "esp32-vhci.code", 0x1000, errp);
    memory_region_add_subregion(sys, VHCI_BASE, &s->code);
    uint8_t *code = memory_region_get_ram_ptr(&s->code);
    memcpy(code, esp32_vhci_text, sizeof(esp32_vhci_text));
    memcpy(code + (VHCI_RODATA - VHCI_BASE), esp32_vhci_rodata, sizeof(esp32_vhci_rodata));

    memory_region_init_io(&s->regs, OBJECT(dev), &vhci_ops, s, "esp32-vhci.regs", 0x100);
    memory_region_add_subregion(sys, VHCI_REGS, &s->regs);

    memory_region_init_ram(&s->rx, OBJECT(dev), "esp32-vhci.rx", VHCI_RX_SIZE, errp);
    memory_region_add_subregion(sys, VHCI_RX_BUF, &s->rx);
    s->rx_buf = memory_region_get_ram_ptr(&s->rx);
    vhci_connect(s);
}

/* A board that restarts finds its controller as it first was: not started,
 * and with no task. Left as it was, the controller answered that it was
 * already enabled, nothing made its task again, and the host's first command
 * was never answered. */
static void vhci_reset(DeviceState *dev)
{
    Esp32VhciState *s = ESP32_VHCI(dev);

    s->status = 0;
    s->cb = 0;
    s->task_started = 0;
    s->sent = false;
    s->rx_len = 0;
    s->tx_power = 0;
    s->osi = 0;
    s->sem = 0;
}

static Property vhci_props[] = {
    DEFINE_PROP_STRING("path", Esp32VhciState, path),
    DEFINE_PROP_STRING("hooks", Esp32VhciState, hooks),
    DEFINE_PROP_END_OF_LIST(),
};

static void vhci_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = vhci_realize;
    device_class_set_legacy_reset(dc, vhci_reset);
    dc->user_creatable = true;
    device_class_set_props(dc, vhci_props);
}

static const TypeInfo vhci_info = {
    .name = TYPE_ESP32_VHCI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32VhciState),
    .class_init = vhci_class_init,
};

static void vhci_register_types(void)
{
    type_register_static(&vhci_info);
}

type_init(vhci_register_types)
