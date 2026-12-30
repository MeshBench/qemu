/*
 * SX1262 LoRa transceiver as a QEMU SSI peripheral.
 *
 * It models none of the radio itself. The chip is MeshBench's virtual-sx1262,
 * an MIT library loaded at runtime, and the physics, the channel and the
 * demodulator all live in the simulator this device connects to. Duplicating
 * any of that here would give us two models to keep in agreement.
 *
 * MeshCore's radio_init() drives this chip over GP-SPI. Without something
 * answering, RadioLib waits on a chip that never replies and the ESP32 task
 * watchdog resets the board, which is where the emulated backend stopped.
 *
 * Attach it the way the board already attaches flash:
 *
 *     -device sx1262,bus=spi2,cs=0,bridge=127.0.0.1:38217
 *
 * The library comes from MESHBENCH_RADIO_LIB and the receiver's noise seed from
 * MESHBENCH_NOISE_SEED, because both are decided by whoever started this
 * emulator rather than by the board being emulated. MESHBENCH_RADIO_LOCKSTEP=1
 * holds the board to the engine's clock, under -icount.
 *
 * There used to be a third process here. The chip lived in `radioserver`, and
 * this device forwarded every clocked byte to it over a socket and read the
 * answering byte back. That cost more than the round trips. It framed SPI a
 * byte at a time, which is how the model came to answer GetRssiInst correctly
 * on the native path and with zero on this one for months; it left DIO1 with no
 * way to be pushed, so this device sampled the pin on a millisecond timer, long
 * enough that a packet delivered and acknowledged inside one gap raised the pin
 * never; and it put three clocks in three processes in front of anyone asking
 * what happened when. So the chip is in here now, and the one socket that
 * remains carries what genuinely is somewhere else: the simulated air.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/ssi/ssi.h"
#include "hw/qdev-properties.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "qemu/main-loop.h"
#include "io/channel-socket.h"
#include "qemu/sockets.h"
#include "qemu/timer.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "sysemu/cpu-timers.h"

#include <gmodule.h>
#include "hw/char/esp32_uart.h"

#define TYPE_SX1262 "sx1262"
OBJECT_DECLARE_SIMPLE_TYPE(SX1262State, SX1262)

/*
 * The chip library's ABI, declared here rather than included.
 *
 * The header lives in MeshBench/virtual-sx1262 and this is a fork of QEMU: a
 * submodule would make every rebase of this branch carry one, and a chip fix
 * would then mean rebuilding the emulator instead of replacing one file.
 * Renode's peripheral declares the same surface by hand for the same reason,
 * which is why that repository treats the ABI as a contract: append only, never
 * reorder, and bump the minor when you add.
 *
 * ABI 1.3 is the floor. It is the version that added the byte-at-a-time path,
 * and an SSI peripheral has nothing else it can use: transfer_raw is called
 * once per clocked byte and must answer that byte before the next is clocked.
 */
#define SX1262_ABI_MAJOR 1
#define SX1262_ABI_MINOR 3

typedef struct vsx_chip vsx_chip;
typedef void (*vsx_dio1_fn)(void *user, int asserted);

typedef struct {
    uint32_t freq_hz;
    uint32_t bandwidth_hz;
    uint16_t preamble_syms;
    uint16_t irq_mask;
    uint16_t irq_flags;
    uint8_t spreading_factor;
    uint8_t coding_rate;
    uint8_t mode;
    int8_t tx_power_dbm;
    uint8_t rx_gain_reg;
    uint8_t fem_at_tx;
    uint16_t dio1_mask;
    uint8_t cad_symbol_num;
    uint8_t cad_det_peak;
    uint8_t cad_det_min;
    uint8_t cad_exit_mode;
    uint16_t sync_word;
    uint8_t low_data_rate_optimize;
    uint8_t packet_type;
    uint8_t fallback_mode;
    uint8_t regulator_mode;     /* 0 LDO, 1 DC-DC: receive costs nearly twice
                                 * as much on the first */
    uint8_t dio2_as_rf_switch;
    uint8_t dio3_as_tcxo;
    uint8_t pa_duty_cycle;
    uint8_t pa_hp_max;
    uint8_t pa_device_sel;
    uint8_t symb_num_timeout;
    uint8_t stop_timer_on_preamble;
    uint8_t tx_continuous_wave;
    uint8_t tx_infinite_preamble;
    uint8_t header_implicit;
    uint8_t crc_on;
    uint8_t invert_iq;          /* ABI 1.6 */
} vsx_state;

typedef struct {
    uint32_t irq_reads;
    uint32_t busy_reads;
    uint32_t busy_ms;
    uint32_t spurious_raises;
    uint32_t preamble_raises;
    uint32_t frames_dropped;
    uint32_t irq_suppressed;    /* ABI 1.4: what IrqMask kept out */
} vsx_counters;

/*
 * The part's time in each physical state, ABI 1.10: what the engine prices
 * into current for the board the chip sits on. Read through its own buffer
 * for the reason the two above are.
 */
typedef struct {
    uint64_t sleep_cold_us, sleep_warm_us, stby_rc_us, stby_xosc_us, fs_us;
    uint64_t rx_boosted_us, rx_saving_us, tx_us, cad_us;
    uint64_t tx_us_by_dbm[40];  /* index 0 at -17 dBm */
    uint32_t wakes_cold, wakes_warm, sniff_windows;
} vsx_power;

typedef union {
    vsx_power p;
    uint8_t pad[1024];
} SX1262PowerBuf;

/*
 * Both structs are append-only, and a library newer than this file writes as
 * many bytes as *it* knows about into the pointer it is given. Reading into a
 * bare vsx_state would then be a buffer overflow that only appears after
 * somebody upgrades the chip, which is the worst moment to find it. So every
 * read goes into one of these, and the fields past what is declared above are
 * ignored on purpose.
 */
typedef union {
    vsx_state s;
    uint8_t pad[128];
} SX1262StateBuf;

typedef union {
    vsx_counters c;
    uint8_t pad[128];
} SX1262CountersBuf;

typedef struct {
    GModule *module;

    void (*abi_version)(int *major, int *minor);
    vsx_chip *(*create)(void);
    void (*destroy)(vsx_chip *chip);
    void (*set_dio1_callback)(vsx_chip *chip, vsx_dio1_fn fn, void *user);
    void (*spi_begin)(vsx_chip *chip);
    uint8_t (*spi_byte)(vsx_chip *chip, uint8_t out);
    void (*spi_end)(vsx_chip *chip);
    int (*busy)(const vsx_chip *chip);
    void (*tick)(vsx_chip *chip, uint64_t now_ms);
    void (*set_channel_busy)(vsx_chip *chip, int busy);
    void (*set_channel_level)(vsx_chip *chip, float dbm);
    void (*frame_started)(vsx_chip *chip, const uint8_t *frame, size_t len);
    void (*set_strict_receive)(vsx_chip *chip, int on);
    void (*deliver_frame)(vsx_chip *chip, const uint8_t *frame, size_t len);
    void (*transmit_finished)(vsx_chip *chip);
    size_t (*take_tx)(vsx_chip *chip, uint8_t *dst, size_t cap);
    void (*set_last_signal)(vsx_chip *chip, float rssi_dbm, float snr_db);
    void (*deliver_frame_failed)(vsx_chip *chip, const uint8_t *frame,
                                 size_t len, uint8_t failure);
    void (*set_fem_enabled)(vsx_chip *chip, int enabled);
    void (*get_state)(const vsx_chip *chip, vsx_state *out);
    void (*get_counters)(const vsx_chip *chip, vsx_counters *out);
    void (*set_noise_seed)(vsx_chip *chip, uint64_t seed);
    /* Optional: absent from a chip older than ABI 1.10, and then the record
     * stops before the power tail rather than claiming a radio that drew
     * nothing. */
    void (*get_power)(vsx_chip *chip, vsx_power *out);
    int minor;
} SX1262Lib;

/*
 * The engine's wire protocol: [kind:1][length:2 big-endian][payload].
 *
 * Shared with the native firmware bridge and with the simulator's Go half, and
 * frozen by both. Only the kinds an emulated node can act on are named; the
 * rest are skipped rather than fatal, because the framing carries a length, so
 * an unrecognised kind costs nothing and cannot desynchronise the stream.
 */
enum {
    ENGINE_FRAME        = 0x01, /* a radio frame, either direction */
    ENGINE_TICK         = 0x02, /* engine to node: advance to this instant */
    ENGINE_ACK          = 0x03, /* node to engine: that tick is processed */
    ENGINE_TX_DONE      = 0x04, /* engine to node: your waveform has ended */
    ENGINE_CHANNEL_BUSY = 0x08, /* engine to node: somebody else is on the air */
    ENGINE_RADIO_STATS  = 0x09, /* node to engine: what the chip has been asked */
    ENGINE_FRAME_FAILED = 0x0A, /* engine to node: a frame it could not read */
    ENGINE_FRAME_STARTED = 0x0B, /* engine to node: a frame begins, and when */
    ENGINE_SIGNAL       = 0x0C, /* engine to node: what the next frame measured */
};

/* The stats record, whose layout the engine reads on length. */
#define ENGINE_STATS_LEN 43
/* Where the record goes on to, from a chip that counts suppressed interrupts:
 * that count, a capabilities byte, the CPU's clock and the chip's, whether the
 * two are held together, and then the power tail. The layout is Renode's
 * peripheral's, byte for byte, so the engine reads one shape. */
#define ENGINE_STATS_FULL 57
#define ENGINE_POWER_LEN (9 * 8 + 3 * 4 + 40 * 4 + 8 + 4 + 1)
#define SX1262_ABI_IRQ_SUPPRESSED 4
/* The record's last bytes, where the capabilities byte says so: the sync word,
 * then a byte of flags. From the lowest: inverted IQ, the rest are filled in,
 * no header, no CRC, low data rate optimisation. */
#define ENGINE_FRAMING_REPORTED 0x02
#define ENGINE_CAP_NETWORK 0x20
/* This device takes ENGINE_SIGNAL, and ENGINE_FRAME_FAILED with every reason
 * the chip has numbered since ABI 1.8. */
#define ENGINE_CAP_SIGNAL 0x10
#define ENGINE_CAP_FAILED 0x07
#define SX1262_ABI_RX_FAULTS 8
/* And ENGINE_FRAME_STARTED, in lockstep only: free running, the firmware is
 * not where the engine is when a frame begins. */
#define ENGINE_CAP_FRAME_STARTED 0x08
#define ENGINE_NETWORK_LEN 3
#define SX1262_ABI_INVERT_IQ 6

/* A frame whose carrier begins at a millisecond the chip has not reached. */
typedef struct SX1262Start {
    uint32_t at_ms;
    size_t len;
    uint8_t frame[];
} SX1262Start;

struct SX1262State {
    SSIPeripheral parent_obj;

    char *bridge;               /* host:port of the RF engine */

    SX1262Lib lib;
    vsx_chip *chip;

    QIOChannelSocket *sock;
    uint32_t sim_ms;            /* the last instant the engine ticked us to */

    /*
     * Lockstep, under -icount only. The chip is ticked in the guest's own
     * virtual time, a millisecond at a time, and the CPU is held at each
     * millisecond until the engine has granted it; the engine's tick is
     * acknowledged once the CPU has reached it. See sx1262_lockstep_ms.
     */
    bool lockstep;
    uint32_t ram_base;
    uint32_t ram_size;
    uint8_t *ram;
    uint32_t ram_used;
    uint32_t ram_counted_ms;
    QEMUTimer *ms_timer;
    int64_t start_ns;           /* the virtual clock when the chip started */
    uint32_t granted;           /* the furthest instant the engine allowed */
    bool ack_due;
    uint32_t ack_to;
    GQueue starts;              /* of SX1262Start, soonest first */

    bool cs_active;
    bool fem_level;

    /* The UART this board's console is on, where it is on one at all.
     *
     * Not a property of the radio, and reported by it for the same reason the
     * front-end module's line is: this device owns the link to the engine, and
     * the engine has no other way to be told what the node has been asked for.
     * A board whose console is the USB peripheral leaves this unset, and the
     * rate reported is then zero - which is the truth, because USB CDC has no
     * line rate to run at. */
    ESP32UARTState *console_uart;

    /* NSS in, BUSY and DIO1 out. All ordinary GPIOs on these boards rather
     * than the SPI controller's own lines, so the board wires them pin to
     * pin. */
    qemu_irq busy_out;
    qemu_irq dio1_out;

    /* Reported once. A radio that has lost its engine should say so on the
     * console rather than repeat itself on every tick. */
    bool warned;
};

/* ---- the chip library ---- */

static bool sx1262_bind(SX1262Lib *lib, const char *path, Error **errp)
{
    int major = 0, minor = 0;
    size_t i;
    const struct {
        const char *name;
        gpointer *slot;
    } syms[] = {
        { "vsx_abi_version",       (gpointer *)&lib->abi_version },
        { "vsx_create",            (gpointer *)&lib->create },
        { "vsx_destroy",           (gpointer *)&lib->destroy },
        { "vsx_set_dio1_callback", (gpointer *)&lib->set_dio1_callback },
        { "vsx_spi_begin",         (gpointer *)&lib->spi_begin },
        { "vsx_spi_byte",          (gpointer *)&lib->spi_byte },
        { "vsx_spi_end",           (gpointer *)&lib->spi_end },
        { "vsx_busy",              (gpointer *)&lib->busy },
        { "vsx_tick",              (gpointer *)&lib->tick },
        { "vsx_set_channel_busy",  (gpointer *)&lib->set_channel_busy },
        { "vsx_deliver_frame",     (gpointer *)&lib->deliver_frame },
        { "vsx_transmit_finished", (gpointer *)&lib->transmit_finished },
        { "vsx_take_tx",           (gpointer *)&lib->take_tx },
        { "vsx_set_last_signal",   (gpointer *)&lib->set_last_signal },
        { "vsx_deliver_frame_failed", (gpointer *)&lib->deliver_frame_failed },
        { "vsx_set_fem_enabled",   (gpointer *)&lib->set_fem_enabled },
        { "vsx_get_state",         (gpointer *)&lib->get_state },
        { "vsx_get_counters",      (gpointer *)&lib->get_counters },
        { "vsx_set_noise_seed",    (gpointer *)&lib->set_noise_seed },
    };

    /* Not lazy: every symbol is resolved below anyway, and a missing one should
     * be named here rather than crash the guest at the first SPI byte. */
    lib->module = g_module_open(path, 0);
    if (!lib->module) {
        error_setg(errp, "sx1262: cannot load the chip model at %s: %s",
                   path, g_module_error());
        return false;
    }
    for (i = 0; i < ARRAY_SIZE(syms); i++) {
        if (!g_module_symbol(lib->module, syms[i].name, syms[i].slot)) {
            error_setg(errp, "sx1262: %s has no %s: is it virtual-sx1262?",
                       path, syms[i].name);
            g_module_close(lib->module);
            lib->module = NULL;
            return false;
        }
    }

    lib->abi_version(&major, &minor);
    /* A major that does not match means every host has to be rebuilt, and the
     * library is saying so; a minor below the floor means an entry point this
     * device calls is simply not there. Refusing is the whole point of asking:
     * an unchecked mismatch is a chip that answers plausible nonsense. */
    if (major != SX1262_ABI_MAJOR || minor < SX1262_ABI_MINOR) {
        error_setg(errp, "sx1262: %s is ABI %d.%d, and this device needs %d.%d "
                   "or a later minor", path, major, minor,
                   SX1262_ABI_MAJOR, SX1262_ABI_MINOR);
        g_module_close(lib->module);
        lib->module = NULL;
        return false;
    }
    lib->minor = minor;
    if (minor < 10 ||
        !g_module_symbol(lib->module, "vsx_get_power", (gpointer *)&lib->get_power)) {
        lib->get_power = NULL;
    }
    if (minor < 11 ||
        !g_module_symbol(lib->module, "vsx_set_channel_level",
                         (gpointer *)&lib->set_channel_level)) {
        lib->set_channel_level = NULL;
    }
    if (minor < 9 ||
        !g_module_symbol(lib->module, "vsx_frame_started",
                         (gpointer *)&lib->frame_started) ||
        !g_module_symbol(lib->module, "vsx_set_strict_receive",
                         (gpointer *)&lib->set_strict_receive)) {
        lib->frame_started = NULL;
        lib->set_strict_receive = NULL;
    }
    return true;
}

/* ---- the engine ---- */

/* Whole messages, on a blocking channel, so a short read cannot leave the
 * stream half-consumed: the framing has no way to resynchronise, and a device
 * that answered from the middle of a frame would look like a chip returning
 * plausible nonsense. */
static bool sx1262_read_all(SX1262State *s, void *buf, size_t n)
{
    return s->sock &&
        qio_channel_read_all(QIO_CHANNEL(s->sock), buf, n, NULL) == 0;
}

static bool sx1262_send_msg(SX1262State *s, uint8_t kind,
                            const uint8_t *payload, size_t n)
{
    uint8_t hdr[3] = { kind, (uint8_t)(n >> 8), (uint8_t)n };
    QIOChannel *ioc;

    if (!s->sock) {
        return false;
    }
    ioc = QIO_CHANNEL(s->sock);
    if (qio_channel_write_all(ioc, (const char *)hdr, sizeof(hdr), NULL) < 0) {
        return false;
    }
    return n == 0 ||
        qio_channel_write_all(ioc, (const char *)payload, n, NULL) == 0;
}

static void sx1262_put32(uint8_t *p, uint32_t v)
{
    p[0] = v >> 24;
    p[1] = v >> 16;
    p[2] = v >> 8;
    p[3] = v;
}

static uint32_t sx1262_ram_used(SX1262State *s);

static void sx1262_put64(uint8_t *p, uint64_t v)
{
    sx1262_put32(p, (uint32_t)(v >> 32));
    sx1262_put32(p + 4, (uint32_t)v);
}

static void sx1262_put16(uint8_t *p, uint16_t v)
{
    p[0] = v >> 8;
    p[1] = v;
}

/*
 * Everything this radio has been configured to be, and what it has counted.
 *
 * It exists because a board profile is a datasheet claim about hardware and not
 * a claim about the firmware running on it: until the chip reported its own
 * state there was no way to tell a node configured correctly from one that was
 * not. The native bridge writes the same payload in the same order, because an
 * emulated node and a native one reporting different shapes would make every
 * comparison between them a comparison of our own code.
 */
/*
 * The power tail: the chip's time in each state, its wakes, transmit time by
 * output power, and what the CPU executed. Instructions are counted only under
 * -icount, where each one is a fixed slice of virtual time; without it the
 * count and the rate are zero, which the engine reads as "not said" and prices
 * the CPU as running throughout rather than guessing.
 */
static size_t sx1262_power_tail(SX1262State *s, uint8_t *b, uint8_t regulator)
{
    SX1262PowerBuf pw = { };
    const uint64_t *states[] = {
        &pw.p.sleep_cold_us, &pw.p.sleep_warm_us, &pw.p.stby_rc_us,
        &pw.p.stby_xosc_us, &pw.p.fs_us, &pw.p.rx_boosted_us,
        &pw.p.rx_saving_us, &pw.p.tx_us, &pw.p.cad_us,
    };
    uint64_t insns = 0;
    uint32_t mips = 0;
    size_t at = 0;
    int i;

    s->lib.get_power(s->chip, &pw.p);
    for (i = 0; i < ARRAY_SIZE(states); i++, at += 8) {
        sx1262_put64(&b[at], *states[i]);
    }
    sx1262_put32(&b[at], pw.p.wakes_cold);
    sx1262_put32(&b[at + 4], pw.p.wakes_warm);
    sx1262_put32(&b[at + 8], pw.p.sniff_windows);
    at += 12;
    for (i = 0; i < 40; i++, at += 4) {
        sx1262_put32(&b[at], (uint32_t)(pw.p.tx_us_by_dbm[i] / 1000));
    }
    if (icount_enabled()) {
        int64_t ns = icount_to_ns(1);

        insns = (uint64_t)icount_get_raw();
        mips = ns > 0 ? (uint32_t)(1000 / ns) : 0;
    }
    sx1262_put64(&b[at], insns);
    sx1262_put32(&b[at + 8], mips);
    b[at + 12] = regulator;
    return at + 13;
}

static void sx1262_send_stats(SX1262State *s)
{
    SX1262StateBuf st = { };
    SX1262CountersBuf ct = { };
    uint8_t sb[ENGINE_STATS_FULL + ENGINE_POWER_LEN + 8 +
               ENGINE_NETWORK_LEN] = { };
    size_t len = ENGINE_STATS_LEN;

    s->lib.get_state(s->chip, &st.s);
    s->lib.get_counters(s->chip, &ct.c);

    sx1262_put32(&sb[0], ct.c.irq_reads);
    sx1262_put32(&sb[4], ct.c.busy_reads);
    sx1262_put32(&sb[8], ct.c.busy_ms);
    sx1262_put32(&sb[12], ct.c.spurious_raises);

    sb[16] = st.s.rx_gain_reg;
    sb[17] = (uint8_t)st.s.tx_power_dbm;
    /* The line as it stands now, which this device knows because the board
     * wires it here: the module sits beside the chip, not inside it, so the
     * chip has no view of it and does not report one. */
    sb[18] = s->fem_level ? 1 : 0;
    sb[19] = st.s.mode;
    sb[20] = st.s.spreading_factor;
    sb[21] = st.s.coding_rate;
    sx1262_put32(&sb[22], st.s.freq_hz);
    sx1262_put32(&sb[26], st.s.bandwidth_hz);
    sx1262_put16(&sb[30], st.s.preamble_syms);
    sx1262_put16(&sb[32], st.s.irq_mask);
    sx1262_put16(&sb[34], st.s.irq_flags);
    /* Three states, because "has not transmitted" is not "transmitted with the
     * module out": 0 no transmission yet, 1 module out, 2 module in. */
    sb[36] = st.s.fem_at_tx;
    /* The DIO1 routing mask, which is not the enable mask above. Reported
     * separately because confusing the two is a fault that has already happened
     * here: HeaderValid raised DIO1 part-way through a carrier, the pin was
     * still high when RxDone arrived, and a driver that attaches on the rising
     * edge never learned the packet existed. */
    sx1262_put16(&sb[37], st.s.dio1_mask);
    /* What the firmware set the console's UART to, which it does by writing a
     * divider this machine turns back into a rate. Zero where the console is
     * not on a UART: on a board whose Serial is the USB peripheral there is no
     * line and no rate, and reporting the idle UART0 beside it would be a
     * number that means nothing. */
    sx1262_put32(&sb[39], s->console_uart ? s->console_uart->baud_rate : 0);

    if (s->lib.minor >= SX1262_ABI_IRQ_SUPPRESSED) {
        int64_t cpu_ms = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->start_ns) / SCALE_MS;

        sx1262_put32(&sb[43], ct.c.irq_suppressed);
        /* What this device takes before, and in place of, a good frame. */
        sb[47] = ENGINE_CAP_SIGNAL |
                 (s->lib.minor >= SX1262_ABI_RX_FAULTS ? ENGINE_CAP_FAILED : 0) |
                 (s->lockstep && s->lib.frame_started ?
                  ENGINE_CAP_FRAME_STARTED : 0);
        /* The two clocks. Running free, the chip is ticked on the engine's
         * time and the CPU on QEMU's virtual clock, which a busy host holds
         * back; in lockstep they are the same millisecond. */
        sx1262_put32(&sb[48], (uint32_t)MAX(0, MIN(cpu_ms, UINT32_MAX)));
        sx1262_put32(&sb[52], s->sim_ms);
        sb[56] = s->lockstep ? 1 : 0;
        len = ENGINE_STATS_FULL;
        if (s->lib.get_power) {
            len += sx1262_power_tail(s, &sb[len], st.s.regulator_mode);
            /* After the power tail: data RAM written, and how much there is. */
            sx1262_put32(&sb[len], sx1262_ram_used(s));
            sx1262_put32(&sb[len + 4], s->ram ? s->ram_size : 0);
            len += 8;
        }
        if (s->lib.minor >= SX1262_ABI_INVERT_IQ) {
            sb[47] |= ENGINE_CAP_NETWORK;
            sx1262_put16(&sb[len], st.s.sync_word);
            sb[len + 2] = (st.s.invert_iq ? 0x01 : 0) | ENGINE_FRAMING_REPORTED |
                          (st.s.header_implicit ? 0x04 : 0) |
                          (st.s.crc_on ? 0 : 0x08) |
                          (st.s.low_data_rate_optimize ? 0x10 : 0);
            len += ENGINE_NETWORK_LEN;
        }
    }

    sx1262_send_msg(s, ENGINE_RADIO_STATS, sb, len);
}

static void sx1262_engine_down(SX1262State *s, const char *why)
{
    if (!s->sock) {
        return;
    }
    qemu_set_fd_handler(s->sock->fd, NULL, NULL, NULL);
    qio_channel_close(QIO_CHANNEL(s->sock), NULL);
    object_unref(OBJECT(s->sock));
    s->sock = NULL;
    if (!s->warned) {
        warn_report("sx1262: %s; this node is now deaf and mute", why);
        s->warned = true;
    }
}

/* Anything the firmware handed its radio goes out to the engine now.
 *
 * A transmission reaches the channel immediately and is *not* immediately
 * complete: the chip stays in transmit until the engine sends TX_DONE, exactly
 * as a native node does, because that is what stops a node talking over
 * itself. */
static void sx1262_drain_tx(SX1262State *s)
{
    uint8_t frame[512];
    size_t n = s->lib.take_tx(s->chip, frame, sizeof(frame));

    if (n == 0) {
        return;
    }
    if (n > sizeof(frame)) {
        /* Truncated, and said out loud. A frame this long is not something
         * MeshCore sends, so it means the chip and this device disagree about
         * the buffer rather than that a node had a lot to say. */
        warn_report("sx1262: the chip offered a %zu byte frame", n);
        n = sizeof(frame);
    }
    sx1262_send_msg(s, ENGINE_FRAME, frame, n);
}

static void sx1262_tick(SX1262State *s, uint32_t to_ms)
{
    uint8_t ack[4];

    /* A millisecond at a time, as a native node is stepped. Stepping rather
     * than jumping is what keeps the chip's own timeouts behaving: a preamble
     * flag that should clear after 66 ms does not, if time arrives in 500 ms
     * lumps. */
    while (s->sim_ms < to_ms) {
        s->sim_ms++;
        s->lib.tick(s->chip, s->sim_ms);
        sx1262_drain_tx(s);
    }
    s->lib.tick(s->chip, s->sim_ms);
    sx1262_drain_tx(s);

    sx1262_send_stats(s);
    sx1262_put32(ack, to_ms);
    if (!sx1262_send_msg(s, ENGINE_ACK, ack, sizeof(ack))) {
        sx1262_engine_down(s, "the engine stopped listening");
    }
}

static void sx1262_grant(SX1262State *s, uint32_t to_ms);
static void sx1262_ack_if_reached(SX1262State *s);

/*
 * One message from the engine.
 *
 * Registered with the main loop rather than serviced on a thread of our own, so
 * this runs under the big QEMU lock and so does every SPI byte the guest clocks
 * out. That is why the chip needs no lock here: the two things that touch it
 * cannot run at once, and the DIO1 callback below can drive an interrupt line
 * directly instead of bouncing through a bottom half.
 */
static bool sx1262_engine_message(SX1262State *s)
{
    uint8_t hdr[3];
    g_autofree uint8_t *payload = NULL;
    size_t n;

    if (!sx1262_read_all(s, hdr, sizeof(hdr))) {
        sx1262_engine_down(s, "the engine went away");
        return false;
    }
    n = ((size_t)hdr[1] << 8) | hdr[2];
    if (n > 0) {
        payload = g_malloc(n);
        if (!sx1262_read_all(s, payload, n)) {
            sx1262_engine_down(s, "the engine went away mid-message");
            return false;
        }
    }

    switch (hdr[0]) {
    case ENGINE_FRAME:
        /* A packet the channel delivered. Only frames that passed CRC arrive
         * here, exactly as on hardware: everything else was recorded and
         * withheld. */
        if (n > 0) {
            s->lib.deliver_frame(s->chip, payload, n);
        }
        break;

    case ENGINE_FRAME_FAILED:
        /* Why it failed, as the chip numbers it, then the frame. */
        if (n > 1) {
            s->lib.deliver_frame_failed(s->chip, payload + 1, n - 1, payload[0]);
        }
        break;

    case ENGINE_FRAME_STARTED:
        /* The millisecond its carrier begins, big-endian, then the frame. */
        if (n > 4 && s->lockstep && s->lib.frame_started) {
            SX1262Start *f = g_malloc(sizeof(*f) + n - 4);

            f->at_ms = ldl_be_p(payload);
            f->len = n - 4;
            memcpy(f->frame, payload + 4, f->len);
            g_queue_push_tail(&s->starts, f);
        }
        break;

    case ENGINE_SIGNAL:
        /* RSSI then SNR, for the packet status the firmware reads back: int16,
         * big-endian, in quarters of a decibel. */
        if (n >= 4) {
            int16_t rssi = (int16_t)((payload[0] << 8) | payload[1]);
            int16_t snr = (int16_t)((payload[2] << 8) | payload[3]);

            s->lib.set_last_signal(s->chip, rssi / 4.0f, snr / 4.0f);
        }
        break;

    case ENGINE_TX_DONE:
        s->lib.transmit_finished(s->chip);
        break;

    case ENGINE_CHANNEL_BUSY:
        if (n >= 1) {
            /* The level follows as int16 quarter-dBm, if the engine sends it. */
            if (n >= 3 && s->lib.set_channel_level) {
                int16_t level = (int16_t)((payload[1] << 8) | payload[2]);
                s->lib.set_channel_level(s->chip, level / 4.0f);
            }
            s->lib.set_channel_busy(s->chip, payload[0] != 0);
        }
        break;

    case ENGINE_TICK:
        if (n == 4) {
            uint32_t to = ((uint32_t)payload[0] << 24) |
                          ((uint32_t)payload[1] << 16) |
                          ((uint32_t)payload[2] << 8) | payload[3];

            if (s->lockstep) {
                sx1262_grant(s, to);
            } else {
                sx1262_tick(s, to);
            }
        }
        break;

    default:
        /* Skipped, not fatal. Console traffic reaches an emulated node over the
         * emulator's own serial port, so the engine's console messages arrive
         * here and are meant to be ignored. Treating an unknown kind as fatal
         * once killed the radio the moment anybody typed at the fleet, and the
         * node then reported "radio init failed: -2", which points at wiring. */
        break;
    }
    return true;
}

static void sx1262_engine_readable(void *opaque)
{
    sx1262_engine_message(SX1262(opaque));
}

/* ---- RAM used ---- */

/*
 * The firmware's data RAM is filled with one byte before the CPU starts, and
 * what no longer holds it is RAM the firmware has written: its statics, the
 * heap it has handed out, the stack it has reached. A high-water mark, then,
 * not what is in use now: freed heap stays counted. 0xA5 because it is what
 * FreeRTOS fills a new task's stack with to find that stack's own high-water
 * mark, so a stack's unused depth reads as untouched here too rather than as
 * written by the fill.
 */
#define SX1262_RAM_FILL 0xA5

static uint8_t *sx1262_ram_ptr(SX1262State *s)
{
    MemoryRegionSection sec;
    uint8_t *p = NULL;

    if (!s->ram_size) {
        return NULL;
    }
    sec = memory_region_find(get_system_memory(), s->ram_base, s->ram_size);
    if (sec.mr && memory_region_is_ram(sec.mr) &&
        int128_get64(sec.size) >= s->ram_size) {
        p = (uint8_t *)memory_region_get_ram_ptr(sec.mr) +
            sec.offset_within_region;
    }
    if (sec.mr) {
        memory_region_unref(sec.mr);
    }
    return p;
}

static void sx1262_ram_fill(SX1262State *s)
{
    s->ram = sx1262_ram_ptr(s);
    if (s->ram) {
        memset(s->ram, SX1262_RAM_FILL, s->ram_size);
    }
}

/* Counted at most once a second of the chip's time: a scan of the ESP32-S3's
 * 1.4 MB at every acknowledged millisecond would cost more than the CPU. */
static uint32_t sx1262_ram_used(SX1262State *s)
{
    uint32_t i, n = 0;

    if (!s->ram) {
        return 0;
    }
    if (s->ram_counted_ms && s->sim_ms - s->ram_counted_ms < 1000) {
        return s->ram_used;
    }
    for (i = 0; i < s->ram_size; i++) {
        n += s->ram[i] != SX1262_RAM_FILL;
    }
    s->ram_used = n;
    s->ram_counted_ms = s->sim_ms ? s->sim_ms : 1;
    return n;
}

/* ---- lockstep ---- */

/* The engine and this board, both stopped holding each other: the engine has
 * gone, so the board runs free rather than waiting on it for ever. */
static void sx1262_release(SX1262State *s)
{
    s->lockstep = false;
    s->ack_due = false;
    g_queue_clear_full(&s->starts, g_free);
    if (s->chip && s->lib.set_strict_receive) {
        s->lib.set_strict_receive(s->chip, 0);
    }
}

/* Tells the chip of each frame whose carrier has begun by now. */
static void sx1262_start_frames(SX1262State *s)
{
    SX1262Start *f;

    while ((f = g_queue_peek_head(&s->starts)) && f->at_ms <= s->sim_ms) {
        g_queue_pop_head(&s->starts);
        s->lib.frame_started(s->chip, f->frame, f->len);
        g_free(f);
    }
}

/*
 * Wait up to wait_ms for the engine to have said something: above zero when it
 * has, zero when it has not, below zero when the socket is broken. Interrupted
 * counts as not yet, because the answer to both is to look again.
 *
 * Windows waits on the socket itself rather than on QEMU's file descriptor for
 * it, which only the C library understands, and g_poll there takes neither.
 */
static int sx1262_engine_wait(SX1262State *s, int wait_ms)
{
#ifdef _WIN32
    WSAPOLLFD p = { .fd = _get_osfhandle(s->sock->fd), .events = POLLRDNORM };

    return WSAPoll(&p, 1, wait_ms);
#else
    GPollFD p = { .fd = s->sock->fd, .events = G_IO_IN };
    int r = g_poll(&p, 1, wait_ms);

    return r < 0 && errno == EINTR ? 0 : r;
#endif
}

/*
 * One millisecond of the guest's virtual time.
 *
 * Runs under the big QEMU lock, from whichever thread found the deadline due,
 * and that lock is what holds the CPU: under -icount the vCPU stops at the
 * next timer deadline and cannot pass it without the lock, so the deadline is
 * re-armed before anything here waits. While the engine has not granted this
 * millisecond, this waits on the socket; every message read meanwhile is
 * handled in order, so frames and channel state arrive exactly as they would
 * running free.
 */
static void sx1262_lockstep_ms(void *opaque)
{
    SX1262State *s = SX1262(opaque);

    s->sim_ms++;
    s->lib.tick(s->chip, s->sim_ms);
    sx1262_start_frames(s);
    sx1262_drain_tx(s);
    timer_mod(s->ms_timer, s->start_ns + (int64_t)(s->sim_ms + 1) * SCALE_MS);
    sx1262_ack_if_reached(s);
    while (s->lockstep && s->sock) {
        /* Take what has arrived without waiting; wait only when the CPU has
         * caught up with what the engine allowed. */
        int wait = s->sim_ms >= s->granted ? 1000 : 0;
        int r = sx1262_engine_wait(s, wait);

        if (r == 0 && wait == 0) {
            break;
        }
        if (r == 0) {
            continue; /* still waiting on the engine's next tick */
        }
        if (r < 0 || !sx1262_engine_message(s)) {
            sx1262_release(s);
            break;
        }
    }
}

/* The engine allows the board up to this instant; it is told the board got
 * there once the CPU has. */
static void sx1262_grant(SX1262State *s, uint32_t to_ms)
{
    if (to_ms > s->granted) {
        s->granted = to_ms;
    }
    s->ack_due = true;
    s->ack_to = to_ms;
    sx1262_ack_if_reached(s);
}

static void sx1262_ack_if_reached(SX1262State *s)
{
    uint8_t ack[4];

    if (!s->ack_due || s->sim_ms < s->ack_to) {
        return;
    }
    s->ack_due = false;
    sx1262_send_stats(s);
    sx1262_put32(ack, s->ack_to);
    if (!sx1262_send_msg(s, ENGINE_ACK, ack, sizeof(ack))) {
        sx1262_engine_down(s, "the engine stopped listening");
        sx1262_release(s);
    }
}

static void sx1262_dio1(void *user, int asserted)
{
    SX1262State *s = SX1262(user);

    qemu_set_irq(s->dio1_out, asserted);
}

/* The driver toggling the chip select by hand. This is what frames a command:
 * the controller clocks bytes one transfer at a time, and an SX1262 command
 * carries no length, so without these edges the chip has no way to tell where
 * one command ends and the next begins. */
static void sx1262_nss(void *opaque, int n, int level)
{
    SX1262State *s = SX1262(opaque);

    if (s->cs_active == !level) {
        return;
    }
    s->cs_active = !level;                      /* active low */
    if (s->cs_active) {
        s->lib.spi_begin(s->chip);
    } else {
        s->lib.spi_end(s->chip);
    }
}

/* The board's front-end module enable line: an external amplifier and antenna
 * switch that the firmware drives as an ordinary GPIO. The radio cannot see it
 * over SPI - the module sits beside the chip, not inside it, and the chip has
 * no way to know whether its output reaches an antenna. But whether the line is
 * asserted decides how much power leaves the board, so the model needs it. */
static void sx1262_fem(void *opaque, int n, int level)
{
    SX1262State *s = SX1262(opaque);

    if (s->fem_level == !!level) {
        return;
    }
    s->fem_level = !!level;
    s->lib.set_fem_enabled(s->chip, s->fem_level);
}

static uint32_t sx1262_transfer(SSIPeripheral *dev, uint32_t val)
{
    SX1262State *s = SX1262(dev);

    /* Bytes on this bus are not necessarily ours. A board can hang a display
     * and a card reader off the same controller as the radio, told apart only
     * by which chip select is low, and a peripheral that answered while
     * another was addressed would corrupt both. */
    if (!s->cs_active) {
        return 0x00;
    }
    return s->lib.spi_byte(s->chip, (uint8_t)val);
}

/* ---- lifecycle ---- */

static bool sx1262_join_engine(SX1262State *s, Error **errp)
{
    SocketAddress *addr = socket_parse(s->bridge, errp);

    if (!addr) {
        error_prepend(errp, "sx1262: cannot make sense of bridge=%s: ",
                      s->bridge);
        return false;
    }
    s->sock = qio_channel_socket_new();
    if (qio_channel_socket_connect_sync(s->sock, addr, errp) < 0) {
        error_prepend(errp, "sx1262: cannot reach the engine at %s: ",
                      s->bridge);
        qapi_free_SocketAddress(addr);
        object_unref(OBJECT(s->sock));
        s->sock = NULL;
        return false;
    }
    qapi_free_SocketAddress(addr);
    /* Frames are small and latency is the whole game: a tick that waits on
     * Nagle is a node that answers late for no reason. */
    socket_set_nodelay(s->sock->fd);
    /* Blocking on purpose. A message is read whole once the socket has said one
     * arrived, and the guest is stopped meanwhile, which is what keeps the
     * emulated node in step with the engine rather than racing it. */
    qio_channel_set_blocking(QIO_CHANNEL(s->sock), true, NULL);
    /* On the main loop rather than on a thread of our own: see the note above
     * sx1262_engine_readable. In lockstep the millisecond timer reads the
     * engine instead, and a second reader would take messages from under it. */
    if (!s->lockstep) {
        qemu_set_fd_handler(s->sock->fd, sx1262_engine_readable, NULL, s);
    }
    return true;
}

static void sx1262_realize(SSIPeripheral *dev, Error **errp)
{
    SX1262State *s = SX1262(dev);
    const char *lib_path = getenv("MESHBENCH_RADIO_LIB");
    const char *seed = getenv("MESHBENCH_NOISE_SEED");
    const char *step = getenv("MESHBENCH_RADIO_LOCKSTEP");

    if (!lib_path || !*lib_path) {
        error_setg(errp, "sx1262: set MESHBENCH_RADIO_LIB to the "
                   "virtual-sx1262 shared library this node's chip comes from");
        return;
    }
    if (!sx1262_bind(&s->lib, lib_path, errp)) {
        return;
    }
    s->chip = s->lib.create();
    if (!s->chip) {
        error_setg(errp, "sx1262: the chip model would not start");
        g_module_close(s->lib.module);
        s->lib.module = NULL;
        return;
    }
    /* The seed for this node's receiver noise, which is where its firmware gets
     * its entropy: RadioLib reads the chip's instantaneous RSSI for random bits
     * and MeshCore derives its identity from them. Every node needs its own
     * stream or every node comes up with the same keypair, which is what
     * happened: two different boards reported the same public key. */
    if (seed && *seed) {
        s->lib.set_noise_seed(s->chip, g_ascii_strtoull(seed, NULL, 10));
    }
    s->lib.set_dio1_callback(s->chip, sx1262_dio1, s);

    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    sx1262_ram_fill(s);
    /* Decided by whoever started the emulator, as the library and the seed
     * are, so the boards need no machine option of their own. */
    if (step && strcmp(step, "1") == 0) {
        s->lockstep = true;
    }
    /* Lockstep needs instructions to be the clock: without -icount the
     * virtual clock follows the host, and holding it would hold nothing. */
    if (s->lockstep && !icount_enabled()) {
        warn_report("sx1262: lockstep needs -icount; this board runs free");
        s->lockstep = false;
    }
    if (s->lockstep && !(s->bridge && *s->bridge)) {
        s->lockstep = false;
    }

    if (s->bridge && *s->bridge) {
        if (!sx1262_join_engine(s, errp)) {
            s->lib.destroy(s->chip);
            s->chip = NULL;
            return;
        }
    } else {
        /* Worth saying. Without the engine this chip transmits into nowhere and
         * never receives, so the firmware comes up and then waits for ever on a
         * transmission that cannot complete, which looks like a hang rather
         * than like a missing argument. */
        warn_report("sx1262: no bridge=, so this node is deaf and mute");
    }

    qdev_init_gpio_in_named(DEVICE(dev), sx1262_nss, "sx1262-nss", 1);
    qdev_init_gpio_in_named(DEVICE(dev), sx1262_fem, "sx1262-fem", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->busy_out, "sx1262-busy", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->dio1_out, "sx1262-dio1", 1);
    /* Nothing to report until the chip says otherwise. BUSY is held low for the
     * life of the node: the model does not represent the time a real part
     * spends digesting a command, and answering differently here would give an
     * emulated node a different radio from a native one. */
    qemu_set_irq(s->busy_out, s->lib.busy(s->chip));
    qemu_set_irq(s->dio1_out, 0);

    if (s->lockstep) {
        /* One clock for the firmware and the engine, so a receiver that was
         * not listening for the whole of a frame has missed it. */
        if (s->lib.set_strict_receive) {
            s->lib.set_strict_receive(s->chip, 1);
        }
        s->ms_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sx1262_lockstep_ms, s);
        timer_mod(s->ms_timer, s->start_ns + SCALE_MS);
    }
}

static void sx1262_unrealize(DeviceState *dev)
{
    SX1262State *s = SX1262(dev);

    if (s->ms_timer) {
        timer_free(s->ms_timer);
        s->ms_timer = NULL;
    }
    sx1262_release(s);
    sx1262_engine_down(s, "the node is shutting down");
    if (s->chip) {
        s->lib.destroy(s->chip);
        s->chip = NULL;
    }
    if (s->lib.module) {
        g_module_close(s->lib.module);
        s->lib.module = NULL;
    }
}

/*
 * Not migratable, and this says so rather than pretending.
 *
 * The chip's state lives inside a library this device loaded, reachable only
 * through an ABI with no way to serialise it, and half of what decides this
 * node's behaviour is in the simulator at the other end of a socket. A snapshot
 * that restored the guest and not the radio would come back as a board whose
 * firmware believes it is mid-transaction with a chip that has never heard of
 * it. The device it replaces claimed to be migratable and was not.
 */
static const VMStateDescription vmstate_sx1262 = {
    .name = "sx1262",
    .unmigratable = 1,
};

static Property sx1262_properties[] = {
    DEFINE_PROP_STRING("bridge", SX1262State, bridge),
    /* Hold the board to the engine's clock; needs -icount. */
    DEFINE_PROP_BOOL("lockstep", SX1262State, lockstep, false),
    DEFINE_PROP_UINT32("ram-base", SX1262State, ram_base, 0),
    DEFINE_PROP_UINT32("ram-size", SX1262State, ram_size, 0),
    DEFINE_PROP_LINK("console-uart", SX1262State, console_uart,
                     TYPE_ESP32_UART, ESP32UARTState *),
    DEFINE_PROP_END_OF_LIST(),
};

static void sx1262_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = sx1262_realize;
    dc->unrealize = sx1262_unrealize;
    /* transfer_raw, not transfer: the chip select arrives on a GPIO line
     * rather than through the SSI bus, so qdev would never select this
     * device. Framing comes from the NSS handler above instead. */
    k->transfer_raw = sx1262_transfer;

    dc->desc = "SX1262 LoRa transceiver, MeshBench's virtual-sx1262";
    dc->vmsd = &vmstate_sx1262;
    device_class_set_props(dc, sx1262_properties);
}

static const TypeInfo sx1262_info = {
    .name          = TYPE_SX1262,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(SX1262State),
    .class_init    = sx1262_class_init,
};

static void sx1262_register_types(void)
{
    type_register_static(&sx1262_info);
}

type_init(sx1262_register_types)
