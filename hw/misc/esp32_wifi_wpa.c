/*
 * WPA2-Personal for the bench's access point: the authenticator's half of
 * the four-way handshake (IEEE 802.11-2016 12.7.6), so a station built to
 * join a protected network - every Arduino one given a password, which
 * refuses an open network outright - joins this one.
 *
 * Only the handshake is modelled. Encrypting the frames after it is the
 * MAC's own work on the part (the driver installs the keys into it and hands
 * it plaintext), so the model, which is that MAC, carries them as plaintext
 * and the keys are never used for anything but proving them.
 *
 * The passphrase is the one thing the access point has to be told, because
 * the station proves it knows it and nothing the station sends gives it
 * away. It is the psk property; failing that, the candidates in psk-file -
 * the strings in the board's own image or its live flash, in order, read
 * again at every join - are tried against the
 * station's proof, nearest the network's name first, since a build's name
 * and password are two literals side by side.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "crypto/aes.h"
#include "hw/misc/esp32_wifi.h"
#include "esp32_wlan.h"
#include "esp32_wlan_packet.h"
#include "esp32_wifi_wpa.h"

#define SHA1_LEN 20
#define NONCE_LEN 32
#define EAPOL_KEY 3
/* Key information bits. */
#define KI_VER_AES 0x0002 /* HMAC-SHA1 MIC, AES key wrap */
#define KI_PAIRWISE 0x0008
#define KI_INSTALL 0x0040
#define KI_ACK 0x0080
#define KI_MIC 0x0100
#define KI_SECURE 0x0200
#define KI_ENCRYPTED 0x1000
/* Where the fields are in an EAPOL-Key frame, from its version byte. */
#define EK_INFO 5
#define EK_REPLAY 9
#define EK_NONCE 17
#define EK_MIC 81
#define EK_DATALEN 97
#define EK_DATA 99

static const uint8_t rsn_ie[] = {
    0x30, 0x14, 0x01, 0x00,
    0x00, 0x0f, 0xac, 0x04,             /* group: CCMP */
    0x01, 0x00, 0x00, 0x0f, 0xac, 0x04, /* pairwise: CCMP */
    0x01, 0x00, 0x00, 0x0f, 0xac, 0x02, /* key management: PSK */
    0x00, 0x00,
};

static struct {
    char psk[64];
    char *psk_file;
    uint8_t pmk[32];
    char pmk_for[33]; /* the network name the PMK was derived under */
    bool pmk_set;
    uint8_t ap[6], sta[6];
    uint8_t anonce[NONCE_LEN];
    uint8_t ptk[48];
    uint8_t gtk[16];
    uint64_t replay;
    enum { WPA_IDLE, WPA_SENT_1, WPA_SENT_3, WPA_OPEN } state;
} wpa;

void esp32_wpa_set_psk(const char *psk)
{
    g_strlcpy(wpa.psk, psk, sizeof(wpa.psk));
    wpa.pmk_set = false;
}

char *esp32_wpa_get_psk(void)
{
    return g_strdup(wpa.psk);
}

void esp32_wpa_set_psk_file(const char *path)
{
    g_free(wpa.psk_file);
    wpa.psk_file = g_strdup(path);
    wpa.pmk_set = false;
}

char *esp32_wpa_get_psk_file(void)
{
    return g_strdup(wpa.psk_file ? wpa.psk_file : "");
}

bool esp32_wpa_enabled(void)
{
    return wpa.psk[0] || (wpa.psk_file && *wpa.psk_file);
}

bool esp32_wpa_open(void)
{
    return wpa.state == WPA_OPEN;
}

void esp32_wpa_add_rsn(struct mac80211_frame *frame, int cap)
{
    if (!esp32_wpa_enabled()) {
        return;
    }
    frame->data_and_fcs[cap] |= 0x10;
    memcpy(frame->data_and_fcs + frame->pos, rsn_ie, sizeof(rsn_ie));
    frame->pos += sizeof(rsn_ie);
    frame->frame_length += sizeof(rsn_ie);
}

static void hmac_sha1(const uint8_t *key, size_t klen, const uint8_t *a, size_t alen,
                      const uint8_t *b, size_t blen, uint8_t out[SHA1_LEN])
{
    GHmac *h = g_hmac_new(G_CHECKSUM_SHA1, key, klen);
    gsize n = SHA1_LEN;
    g_hmac_update(h, a, alen);
    if (blen) {
        g_hmac_update(h, b, blen);
    }
    g_hmac_get_digest(h, out, &n);
    g_hmac_unref(h);
}

/* PBKDF2-HMAC-SHA1, 4096 rounds, 32 bytes: the passphrase into the PMK. */
static void derive_pmk(const char *psk, const char *ssid, uint8_t pmk[32])
{
    size_t slen = strlen(ssid), plen = strlen(psk);
    for (int block = 1; block <= 2; block++) {
        uint8_t salt_tail[4] = { 0, 0, 0, block }, u[SHA1_LEN], t[SHA1_LEN];
        hmac_sha1((const uint8_t *)psk, plen, (const uint8_t *)ssid, slen, salt_tail, 4, u);
        memcpy(t, u, SHA1_LEN);
        for (int i = 1; i < 4096; i++) {
            hmac_sha1((const uint8_t *)psk, plen, u, SHA1_LEN, NULL, 0, u);
            for (int j = 0; j < SHA1_LEN; j++) {
                t[j] ^= u[j];
            }
        }
        memcpy(pmk + (block - 1) * SHA1_LEN, t, block == 1 ? SHA1_LEN : 32 - SHA1_LEN);
    }
}

static const uint8_t *lesser(const uint8_t *a, const uint8_t *b, size_t n)
{
    return memcmp(a, b, n) < 0 ? a : b;
}

/* PRF-384 over the two addresses and nonces: the pairwise key. */
static void derive_ptk(const uint8_t pmk[32], const uint8_t snonce[NONCE_LEN], uint8_t ptk[48])
{
    static const char label[] = "Pairwise key expansion";
    uint8_t data[sizeof(label) + 12 + 2 * NONCE_LEN + 1], out[3 * SHA1_LEN];
    size_t n = 0;
    memcpy(data, label, sizeof(label)); /* with its terminating zero */
    n = sizeof(label);
    const uint8_t *amin = lesser(wpa.ap, wpa.sta, 6);
    memcpy(data + n, amin, 6);
    memcpy(data + n + 6, amin == wpa.ap ? wpa.sta : wpa.ap, 6);
    n += 12;
    const uint8_t *nmin = lesser(wpa.anonce, snonce, NONCE_LEN);
    memcpy(data + n, nmin, NONCE_LEN);
    memcpy(data + n + NONCE_LEN, nmin == wpa.anonce ? snonce : wpa.anonce, NONCE_LEN);
    n += 2 * NONCE_LEN;
    for (int i = 0; i < 3; i++) {
        data[n] = i;
        hmac_sha1(pmk, 32, data, n + 1, NULL, 0, out + i * SHA1_LEN);
    }
    memcpy(ptk, out, 48);
}

static void eapol_mic(const uint8_t kck[16], uint8_t *eapol, size_t len)
{
    uint8_t mic[SHA1_LEN];
    memset(eapol + EK_MIC, 0, 16);
    hmac_sha1(kck, 16, eapol, len, NULL, 0, mic);
    memcpy(eapol + EK_MIC, mic, 16);
}

static bool eapol_mic_ok(const uint8_t kck[16], const uint8_t *eapol, size_t len)
{
    g_autofree uint8_t *copy = g_memdup2(eapol, len);
    eapol_mic(kck, copy, len);
    return !memcmp(copy + EK_MIC, eapol + EK_MIC, 16);
}

/* RFC 3394 AES key wrap, n 64-bit blocks of in into n+1 of out. */
static void aes_wrap(const uint8_t kek[16], const uint8_t *in, size_t n, uint8_t *out)
{
    AES_KEY key;
    uint8_t a[8], b[16];
    AES_set_encrypt_key(kek, 128, &key);
    memset(a, 0xa6, 8);
    memcpy(out + 8, in, n * 8);
    for (int j = 0; j < 6; j++) {
        for (size_t i = 1; i <= n; i++) {
            memcpy(b, a, 8);
            memcpy(b + 8, out + i * 8, 8);
            AES_encrypt(b, b, &key);
            uint64_t t = n * j + i;
            memcpy(a, b, 8);
            for (int k = 0; k < 8; k++) {
                a[7 - k] ^= (t >> (8 * k)) & 0xff;
            }
            memcpy(out + i * 8, b + 8, 8);
        }
    }
    memcpy(out, a, 8);
}

static void send_eapol(Esp32WifiState *s, uint8_t *eapol, size_t len)
{
    uint8_t eth[14 + 256];
    memcpy(eth, wpa.sta, 6);
    memcpy(eth + 6, wpa.ap, 6);
    eth[12] = 0x88;
    eth[13] = 0x8e;
    memcpy(eth + 14, eapol, len);
    Esp32_WLAN_to_station(s, eth, 14 + len);
}

/* An EAPOL-Key frame from the authenticator: info, then the key data. */
static size_t build_key(uint8_t *e, uint16_t info, const uint8_t *data, size_t dlen)
{
    size_t len = EK_DATA + dlen;
    memset(e, 0, len);
    e[0] = 2;           /* 802.1X-2004 */
    e[1] = EAPOL_KEY;
    stw_be_p(e + 2, len - 4);
    e[4] = 2;           /* RSN key descriptor */
    stw_be_p(e + EK_INFO, info);
    stw_be_p(e + 7, 16); /* CCMP's key length */
    stq_be_p(e + EK_REPLAY, ++wpa.replay);
    memcpy(e + EK_NONCE, wpa.anonce, NONCE_LEN);
    stw_be_p(e + EK_DATALEN, dlen);
    memcpy(e + EK_DATA, data, dlen);
    return len;
}

void esp32_wpa_start(Esp32WifiState *s, const uint8_t ap[6], const uint8_t sta[6])
{
    if (!esp32_wpa_enabled()) {
        return;
    }
    memcpy(wpa.ap, ap, 6);
    memcpy(wpa.sta, sta, 6);
    qemu_guest_getrandom_nofail(wpa.anonce, NONCE_LEN);
    qemu_guest_getrandom_nofail(wpa.gtk, sizeof(wpa.gtk));
    uint8_t e[EK_DATA];
    size_t len = build_key(e, KI_VER_AES | KI_PAIRWISE | KI_ACK, NULL, 0);
    wpa.state = WPA_SENT_1;
    send_eapol(s, e, len);
}

/* The PMK the station's proof was made with: the property's passphrase, or
 * the image's strings tried outward from the network's own name. */
static bool find_pmk(const char *ssid, const uint8_t snonce[NONCE_LEN],
                     const uint8_t *m2, size_t len)
{
    if (wpa.pmk_set && !strcmp(wpa.pmk_for, ssid)) {
        derive_ptk(wpa.pmk, snonce, wpa.ptk);
        if (eapol_mic_ok(wpa.ptk, m2, len)) {
            return true;
        }
        /* The password was changed from the console: look for it again. */
        wpa.pmk_set = false;
    }
    g_autofree char *text = NULL;
    gsize size = 0;
    g_auto(GStrv) lines = NULL;
    if (wpa.psk[0]) {
        lines = g_new0(char *, 2);
        lines[0] = g_strdup(wpa.psk);
    } else if (wpa.psk_file && g_file_get_contents(wpa.psk_file, &text, &size, NULL)) {
        /* A list of words, or the board's own flash: read again at every
         * join, so a network and password set from the board's console are
         * found as soon as it has written them. Every run of printable
         * characters is a candidate. */
        for (gsize i = 0; i < size; i++) {
            if (text[i] < 0x20 || text[i] >= 0x7f) {
                text[i] = '\n';
            }
        }
        lines = g_strsplit(text, "\n", -1);
    } else {
        return false;
    }
    int n = g_strv_length(lines), at = 0;
    for (int i = 0; i < n; i++) {
        if (!strcmp(lines[i], ssid)) {
            at = i;
            break;
        }
    }
    for (int d = 0; d < n; d++) {
        for (int side = 0; side < 2; side++) {
            int i = side ? at - d : at + d;
            if (i < 0 || i >= n || (side && d == 0)) {
                continue;
            }
            size_t l = strlen(lines[i]);
            if (l < 8 || l > 63) {
                continue;
            }
            derive_pmk(lines[i], ssid, wpa.pmk);
            derive_ptk(wpa.pmk, snonce, wpa.ptk);
            if (eapol_mic_ok(wpa.ptk, m2, len)) {
                wpa.pmk_set = true;
                g_strlcpy(wpa.pmk_for, ssid, sizeof(wpa.pmk_for));
                printf("esp32_wifi: the station proved the network's password\n");
                fflush(stdout);
                return true;
            }
        }
    }
    return false;
}

bool esp32_wpa_eapol(Esp32WifiState *s, const char *ssid, const uint8_t *e, size_t len)
{
    if (len < 4 || e[1] != EAPOL_KEY) {
        return false;
    }
    /* The frame is what its own length says; anything after is the MAC's. */
    len = MIN(len, 4 + (size_t)lduw_be_p(e + 2));
    if (len < EK_DATA) {
        return true;
    }
    uint16_t info = lduw_be_p(e + EK_INFO);
    if (wpa.state == WPA_SENT_1 && !(info & KI_SECURE)) {
        if (!find_pmk(ssid, e + EK_NONCE, e, len)) {
            printf("esp32_wifi: the station's password is not the network's - "
                   "it is refused, as a real access point refuses it\n");
            fflush(stdout);
            wpa.state = WPA_IDLE;
            return true;
        }
        /* Message 3: our RSN element and the group key, wrapped. */
        uint8_t plain[64] = { 0 }, wrapped[72], m3[EK_DATA + sizeof(wrapped)];
        size_t p = 0;
        memcpy(plain, rsn_ie, sizeof(rsn_ie));
        p = sizeof(rsn_ie);
        const uint8_t kde[] = { 0xdd, 22, 0x00, 0x0f, 0xac, 0x01, 0x01, 0x00 };
        memcpy(plain + p, kde, sizeof(kde));
        memcpy(plain + p + sizeof(kde), wpa.gtk, 16);
        p += sizeof(kde) + 16;
        plain[p] = 0xdd; /* padding to the wrap's eight bytes */
        p = (p + 8) & ~7u;
        aes_wrap(wpa.ptk + 16, plain, p / 8, wrapped);
        size_t mlen = build_key(m3, KI_VER_AES | KI_PAIRWISE | KI_INSTALL | KI_ACK | KI_MIC |
                                    KI_SECURE | KI_ENCRYPTED, wrapped, p + 8);
        eapol_mic(wpa.ptk, m3, mlen);
        wpa.state = WPA_SENT_3;
        send_eapol(s, m3, mlen);
        return true;
    }
    if (wpa.state == WPA_SENT_3 && (info & KI_SECURE) && eapol_mic_ok(wpa.ptk, e, len)) {
        wpa.state = WPA_OPEN;
        printf("esp32_wifi: the station joined the protected network\n");
        fflush(stdout);
    }
    return true;
}

void esp32_wpa_reset(void)
{
    wpa.state = WPA_IDLE;
    wpa.replay = 0;
}

void esp32_wpa_protect(struct mac80211_frame *frame)
{
    static uint64_t pn;
    if (!esp32_wpa_open()) {
        return;
    }
    size_t body = frame->frame_length - IEEE80211_HEADER_SIZE;
    uint8_t keyid = (frame->destination_address[0] & 1) ? 1 : 0;
    pn++;
    memmove(frame->data_and_fcs + 8, frame->data_and_fcs, body);
    uint8_t *h = frame->data_and_fcs;
    h[0] = pn;
    h[1] = pn >> 8;
    h[2] = 0;
    h[3] = 0x20 | (keyid << 6);
    for (int i = 0; i < 4; i++) {
        h[4 + i] = pn >> (16 + 8 * i);
    }
    memset(frame->data_and_fcs + 8 + body, 0, 8);
    frame->frame_length += 16;
    frame->frame_control.flags |= 0x40;
}
