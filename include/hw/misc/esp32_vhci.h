#pragma once

#include "hw/sysbus.h"
#include "qom/object.h"

#define TYPE_ESP32_VHCI "esp32-vhci"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32VhciState, ESP32_VHCI)

struct Esp32VhciState {
    SysBusDevice parent;
    MemoryRegion code, regs, rx;
    char *path, *hooks;
    int fd;
    uint32_t status, cb, tx_ptr, task_create, task_delay, task_started;
    uint32_t task_stack, task_prio, task_wait;
    uint32_t tx_power;
    uint32_t osi, sem, sem_create, sem_take;
    bool sent;
    uint8_t *rx_buf;
    uint32_t rx_len;
    uint8_t in[4096];
    uint32_t in_len;
};

/* xtensa_redirect, in target/xtensa/translate.c, sends every call that
 * reaches from to to instead, before anything at from runs. Set before the
 * guest starts; never removed. */
void xtensa_redirect(uint32_t from, uint32_t to);
