/*
 * WPA2-Personal for the bench's access point. See esp32_wifi_wpa.c.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once

#include "hw/misc/esp32_wifi.h"
#include "esp32_wlan.h"

void esp32_wpa_set_psk(const char *psk);
char *esp32_wpa_get_psk(void);
void esp32_wpa_set_psk_file(const char *path);
char *esp32_wpa_get_psk_file(void);

/* Whether the access point is protected: told a passphrase or where to find
 * one. */
bool esp32_wpa_enabled(void);
/* Whether the station has finished the handshake. */
bool esp32_wpa_open(void);
/* Marks a beacon, probe response or association response as protected: the
 * privacy bit in its capabilities, at cap, and the RSN element after the rest. */
void esp32_wpa_add_rsn(struct mac80211_frame *frame, int cap);
/* Message 1, to a station that has just associated. */
void esp32_wpa_start(Esp32WifiState *s, const uint8_t ap[6], const uint8_t sta[6]);
/* An EAPOL frame from the station, from its version byte; true when it was
 * the handshake's, which never goes on to the network. */
bool esp32_wpa_eapol(Esp32WifiState *s, const char *ssid, const uint8_t *e, size_t len);
void esp32_wpa_reset(void);
/* A frame to the station as the MAC hands it over once it has decrypted
 * it: still marked protected, with its CCMP header and MIC in place. */
void esp32_wpa_protect(struct mac80211_frame *frame);
/* Sends an Ethernet frame to the associated station, as from the network. */
void Esp32_WLAN_to_station(Esp32WifiState *s, const uint8_t *buf, size_t size);
