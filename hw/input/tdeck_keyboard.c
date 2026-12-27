/*
 * The T-Deck's keyboard, as an I2C slave.
 *
 * On this board the keyboard is a second microcontroller with its own firmware,
 * LilyGo's Keyboard_ESP32C3, and the application asks it over I2C. It answers
 * in one of two ways. In key mode, how it starts, a read is the character last
 * pressed, or zero. In raw mode, which command 3 asks for and command 4 leaves,
 * a read is five bytes, one a column of its key matrix, with a bit set for each
 * key that is down. A firmware asks for raw mode to see Shift and Symbol
 * themselves, and reading a character as columns turns Backspace into an A.
 *
 * What arrives here is always a character, so in raw mode the keys that make it
 * are pressed and let go in turn, as a hand would.
 *
 * Keys arrive on the same socket the board's buttons do, tagged so each
 * device can skip what is not its own.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"

/* qemu/osdep.h brings the socket headers on both platforms: sys/socket.h
 * and sys/un.h on POSIX, winsock2 and afunix.h on Windows, where QEMU also
 * wraps socket(), connect(), send(), recv() and close() so that errno says
 * what a Winsock error meant. Including <sys/socket.h> here directly is what
 * stopped this file cross-compiling for Windows at all. */
#include "qemu/sockets.h"

#define TYPE_TDECK_KEYBOARD "tdeck-keyboard"
OBJECT_DECLARE_SIMPLE_TYPE(TDeckKbdState, TDECK_KEYBOARD)

#define KBD_MSG 8
#define KBD_TAG 'K'

/* A short queue rather than one byte. Somebody typing into the interface can
 * outrun a firmware that polls every few hundred milliseconds, and dropping
 * the middle of a word is worse than making them wait for it. */
#define KBD_QUEUE 32

#define KBD_COLS 5
#define KBD_ROWS 7

/* Reads each stage of a key press lasts for: the modifier, the key with it, and
 * nothing down. Counted in reads and not time, so a firmware that looks seldom
 * misses nothing. */
#define KBD_READS 2

#define KBD_CMD_BRIGHTNESS 0x01
#define KBD_CMD_ALT_B_BRIGHTNESS 0x02
#define KBD_CMD_RAW 0x03
#define KBD_CMD_KEY 0x04

struct TDeckKbdState {
    I2CSlave parent_obj;

    char *path;
    int fd;

    uint8_t q[KBD_QUEUE];
    int head, count;

    uint8_t buf[KBD_MSG];
    int have;

    bool raw;
    /* Where this read has got to, and what is left of a command's own bytes. */
    int at, args;
    uint8_t frame[KBD_COLS];
    /* How many reads the key now down has been seen in. */
    int seen;
};

/* The matrix as LilyGo's firmware has it, a column a line and a row a letter,
 * with the keys that are not letters left out. */
static const char kbd_plain[KBD_COLS][KBD_ROWS + 1] = {
    "qw\1a\1 \1", "esdpxz\1", "rgt\1vcf", "uhy\rbnj", "oli\b$mk",
};
static const char kbd_symbol[KBD_COLS][KBD_ROWS + 1] = {
    "#1\1*\1\1" "0", "245@87\1", "3/(\1?96", "_:)\1!,;", "+\"-\1\1.'",
};

static bool kbd_find(const char table[KBD_COLS][KBD_ROWS + 1], char key,
                     uint8_t frame[KBD_COLS])
{
    for (int col = 0; col < KBD_COLS; col++) {
        for (int row = 0; row < KBD_ROWS; row++) {
            if (table[col][row] == key && key != 1) {
                frame[col] |= 1 << row;
                return true;
            }
        }
    }
    return false;
}

/* The keys to hold for one character: the modifier it needs, and its own key.
 * False for a character this keyboard has no key for. */
static bool kbd_keys(char key, uint8_t modifier[KBD_COLS], uint8_t own[KBD_COLS])
{
    if (kbd_find(kbd_plain, key, own)) {
        return true;
    }
    if (key >= 'A' && key <= 'Z') {
        modifier[1] |= 1 << 6; /* left Shift */
        return kbd_find(kbd_plain, key - 'A' + 'a', own);
    }
    if (kbd_find(kbd_symbol, key, own)) {
        modifier[0] |= 1 << 2; /* Symbol */
        return true;
    }
    return false;
}

static void tdeck_kbd_push(TDeckKbdState *s, uint8_t key)
{
    if (s->count == KBD_QUEUE) {
        /* Drop the oldest. A queue that refuses new keys once full stops
         * responding to the person typing, which is the wrong end to lose. */
        s->head = (s->head + 1) % KBD_QUEUE;
        s->count--;
    }
    s->q[(s->head + s->count) % KBD_QUEUE] = key;
    s->count++;
}

static void tdeck_kbd_read(void *opaque)
{
    TDeckKbdState *s = TDECK_KEYBOARD(opaque);

    for (;;) {
        ssize_t n = recv(s->fd, s->buf + s->have, KBD_MSG - s->have, 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return;
            }
            n = 0;
        }
        if (n == 0) {
            qemu_set_fd_handler(s->fd, NULL, NULL, NULL);
            close(s->fd);
            s->fd = -1;
            return;
        }
        s->have += (int)n;
        if (s->have < KBD_MSG) {
            return;
        }
        s->have = 0;
        if (s->buf[0] == KBD_TAG && s->buf[1] != 0) {
            tdeck_kbd_push(s, s->buf[1]);
        }
    }
}

static void tdeck_kbd_connect(TDeckKbdState *s)
{
    struct sockaddr_un addr;

    if (s->fd >= 0 || !s->path || !*s->path) {
        return;
    }
    if (strlen(s->path) >= sizeof(addr.sun_path)) {
        warn_report("tdeck-keyboard: socket path is too long");
        s->path = NULL;
        return;
    }
    /* SOCK_NONBLOCK is a Linux extension. qemu_socket_set_nonblock() is the
     * same thing said in a way the Windows build also understands. */
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        return;
    }
    qemu_socket_set_nonblock(fd);
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    pstrcpy(addr.sun_path, sizeof(addr.sun_path), s->path);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 &&
        errno != EINPROGRESS && errno != EWOULDBLOCK) {
        close(fd);
        return;
    }
    s->fd = fd;
    qemu_set_fd_handler(fd, tdeck_kbd_read, NULL, s);
}

static uint8_t tdeck_kbd_pop(TDeckKbdState *s)
{
    if (s->count == 0) {
        return 0;
    }
    uint8_t key = s->q[s->head];
    s->head = (s->head + 1) % KBD_QUEUE;
    s->count--;
    return key;
}

/* What the matrix shows for this read, and on to the next stage of the press. */
static void tdeck_kbd_scan(TDeckKbdState *s)
{
    uint8_t modifier[KBD_COLS] = {}, own[KBD_COLS] = {};

    memset(s->frame, 0, sizeof(s->frame));
    while (s->count > 0 && !kbd_keys(s->q[s->head], modifier, own)) {
        tdeck_kbd_pop(s);
    }
    if (s->count == 0) {
        return;
    }
    int stage = s->seen++ / KBD_READS;
    for (int col = 0; col < KBD_COLS && stage < 2; col++) {
        s->frame[col] = modifier[col] | (stage == 1 ? own[col] : 0);
    }
    if (s->seen == 3 * KBD_READS) {
        s->seen = 0;
        tdeck_kbd_pop(s);
    }
}

/* One read is one answer however many bytes are asked for: the columns, or a
 * character and nothing after it. A firmware polling an empty keyboard reads
 * zero for ever, which is what a real one does. */
static uint8_t tdeck_kbd_recv(I2CSlave *i2c)
{
    TDeckKbdState *s = TDECK_KEYBOARD(i2c);
    int at = s->at++;

    if (s->raw) {
        return at < KBD_COLS ? s->frame[at] : 0;
    }
    return at == 0 ? tdeck_kbd_pop(s) : 0;
}

static int tdeck_kbd_send(I2CSlave *i2c, uint8_t data)
{
    TDeckKbdState *s = TDECK_KEYBOARD(i2c);

    /* A brightness can be 3 or 4 too, and is not a change of mode. */
    if (s->args > 0) {
        s->args--;
        return 0;
    }
    switch (data) {
    case KBD_CMD_BRIGHTNESS:
        s->args = 2;
        break;
    case KBD_CMD_ALT_B_BRIGHTNESS:
        s->args = 1;
        break;
    case KBD_CMD_RAW:
    case KBD_CMD_KEY:
        if (s->raw != (data == KBD_CMD_RAW)) {
            s->raw = !s->raw;
            s->seen = 0;
        }
        break;
    default:
        /* A probe, or a command of a later keyboard. */
        break;
    }
    return 0;
}

static int tdeck_kbd_event(I2CSlave *i2c, enum i2c_event event)
{
    TDeckKbdState *s = TDECK_KEYBOARD(i2c);

    if (event == I2C_START_SEND) {
        s->args = 0;
    } else if (event == I2C_START_RECV) {
        s->at = 0;
        if (s->raw) {
            tdeck_kbd_scan(s);
        }
    }
    return 0;
}

static void tdeck_kbd_realize(DeviceState *dev, Error **errp)
{
    TDeckKbdState *s = TDECK_KEYBOARD(dev);

    s->fd = -1;
    s->head = s->count = s->have = 0;
    tdeck_kbd_connect(s);
}

static Property tdeck_kbd_props[] = {
    DEFINE_PROP_STRING("path", TDeckKbdState, path),
    DEFINE_PROP_END_OF_LIST(),
};

static void tdeck_kbd_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    dc->realize = tdeck_kbd_realize;
    device_class_set_props(dc, tdeck_kbd_props);
    sc->recv = tdeck_kbd_recv;
    sc->send = tdeck_kbd_send;
    sc->event = tdeck_kbd_event;
}

static const TypeInfo tdeck_kbd_info = {
    .name = TYPE_TDECK_KEYBOARD,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(TDeckKbdState),
    .class_init = tdeck_kbd_class_init,
};

static void tdeck_kbd_register_types(void)
{
    type_register_static(&tdeck_kbd_info);
}

type_init(tdeck_kbd_register_types)
