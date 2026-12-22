/*
 * ESP32 SoC and machine
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/boards.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "hw/i2c/esp32_i2c.h"
#include "hw/xtensa/xtensa_memory.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "hw/ssi/ssi.h"
#include "hw/misc/esp32_wifi.h"
#include "hw/misc/esp32_vhci.h"
#include "hw/misc/esp32_phya.h"
#include "hw/misc/esp32_fe.h"
#include "hw/misc/esp32_ana.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "hw/xtensa/esp32.h"
#include "hw/gpio/esp32_gpio.h"
#include "hw/misc/ssi_psram.h"
#include "hw/misc/esp32s3_saradc.h"
#include "hw/sd/dwc_sdmmc.h"
#include "core-esp32/core-isa.h"
#include "qemu/datadir.h"
#include "sysemu/sysemu.h"
#include "sysemu/reset.h"
#include "sysemu/cpus.h"
#include "sysemu/runstate.h"
#include "sysemu/blockdev.h"
#include "sysemu/block-backend.h"
#include "exec/exec-all.h"
#include "net/net.h"
#include "elf.h"

#define TYPE_ESP32_SOC "xtensa.esp32"
#define ESP32_SOC(obj) OBJECT_CHECK(Esp32SocState, (obj), TYPE_ESP32_SOC)

#define TYPE_ESP32_CPU XTENSA_CPU_TYPE_NAME("esp32")



enum {
    ESP32_MEMREGION_IROM,
    ESP32_MEMREGION_DROM,
    ESP32_MEMREGION_DRAM,
    ESP32_MEMREGION_IRAM,
    ESP32_MEMREGION_ICACHE0,
    ESP32_MEMREGION_ICACHE1,
    ESP32_MEMREGION_RTCSLOW,
    ESP32_MEMREGION_RTCFAST_D,
    ESP32_MEMREGION_RTCFAST_I,
    ESP32_MEMREGION_FRAMEBUF,
};

static const struct MemmapEntry {
    hwaddr base;
    hwaddr size;
} esp32_memmap[] = {
    [ESP32_MEMREGION_DROM] = { 0x3ff90000, 0x10000 },
    [ESP32_MEMREGION_IROM] = { 0x40000000, 0x70000 },
    [ESP32_MEMREGION_DRAM] = { 0x3ffae000, 0x52000 },
    [ESP32_MEMREGION_IRAM] = { 0x40080000, 0x40000 },
    [ESP32_MEMREGION_ICACHE0] = { 0x40070000, 0x8000 },
    [ESP32_MEMREGION_ICACHE1] = { 0x40078000, 0x8000 },
    [ESP32_MEMREGION_RTCSLOW] = { 0x50000000, 0x2000 },
    [ESP32_MEMREGION_RTCFAST_I] = { 0x400C0000, 0x2000 },
    [ESP32_MEMREGION_RTCFAST_D] = { 0x3ff80000, 0x2000 },
    /* Virtual Framebuffer, used for the graphical interface */
    [ESP32_MEMREGION_FRAMEBUF] = { 0x20000000, ESP_RGB_MAX_VRAM_SIZE }
};


#define ESP32_SOC_RESET_PROCPU    0x1
#define ESP32_SOC_RESET_APPCPU    0x2
#define ESP32_SOC_RESET_PERIPH    0x4
#define ESP32_SOC_RESET_DIG       (ESP32_SOC_RESET_PROCPU | ESP32_SOC_RESET_APPCPU | ESP32_SOC_RESET_PERIPH)
#define ESP32_SOC_RESET_RTC       0x8
#define ESP32_SOC_RESET_ALL       (ESP32_SOC_RESET_RTC | ESP32_SOC_RESET_DIG)




static void remove_cpu_watchpoints(XtensaCPU* xcs)
{
    for (int i = 0; i < MAX_NDBREAK; ++i) {
        if (xcs->env.cpu_watchpoint[i]) {
            cpu_watchpoint_remove_by_ref(CPU(xcs), xcs->env.cpu_watchpoint[i]);
            xcs->env.cpu_watchpoint[i] = NULL;
        }
    }
}

static void esp32_dig_reset(void *opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if (level) {
        esp32_dport_clear_ill_trap_state(&s->dport);
        s->requested_reset |= ESP32_SOC_RESET_DIG;
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static void esp32_cpu_reset(void* opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if (level) {
        s->requested_reset |= (n == 0) ? ESP32_SOC_RESET_PROCPU : ESP32_SOC_RESET_APPCPU;
        /* Use different cause for APP CPU so that its reset doesn't cause QEMU to exit,
         * when -no-reboot option is given.
         */
        ShutdownCause cause = (n == 0) ? SHUTDOWN_CAUSE_GUEST_RESET : SHUTDOWN_CAUSE_SUBSYSTEM_RESET;
        s->rtc_cntl.reset_cause[n] = ESP32_SW_CPU_RESET;
        qemu_system_reset_request(cause);
    }
}

static void esp32_timg_cpu_reset(void* opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if (level) {
        s->requested_reset |= (n == 0) ? ESP32_SOC_RESET_PROCPU : ESP32_SOC_RESET_APPCPU;
        /* Use different cause for APP CPU so that its reset doesn't cause QEMU to exit,
         * when -no-reboot option is given.
         */
        ShutdownCause cause = (n == 0) ? SHUTDOWN_CAUSE_GUEST_RESET : SHUTDOWN_CAUSE_SUBSYSTEM_RESET;
        s->rtc_cntl.reset_cause[n] = ESP32_TGWDT_CPU_RESET;
        qemu_system_reset_request(cause);
    }
}

static void esp32_timg_sys_reset(void* opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if (level) {
        esp32_dport_clear_ill_trap_state(&s->dport);
        s->requested_reset |= ESP32_SOC_RESET_DIG;
        for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
            s->rtc_cntl.reset_cause[i] = ESP32_TG0WDT_SYS_RESET + n;
        }
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

/*
 * CPENABLE has no documented reset value on this part. The architecture's is
 * zero, and firmware that runs on real boards uses the floating point unit
 * before it enables it: Zephyr's builds do, in their main thread. So a board
 * can ask for the unit on, as the S3 machine's can.
 */
static void esp32_reset_core(Esp32SocState *s, int core)
{
    xtensa_select_static_vectors(&s->cpu[core].env, s->rtc_cntl.stat_vector_sel[core]);
    remove_cpu_watchpoints(&s->cpu[core]);
    cpu_reset(CPU(&s->cpu[core]));
    if (s->cp_at_reset) {
        s->cpu[core].env.sregs[CPENABLE] = 0xff;
    }
}

static void esp32_soc_reset(DeviceState *dev)
{
    Esp32SocState *s = ESP32_SOC(dev);

    uint32_t strap_mode = s->gpio.strap_mode;

    bool flash_boot_mode = ((strap_mode & 0x10) || (strap_mode & 0x1f) == 0x0c);
    qemu_set_irq(qdev_get_gpio_in_named(DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_DL_MODE_GPIO, 0), !flash_boot_mode);

    if (s->requested_reset == 0) {
        s->requested_reset = ESP32_SOC_RESET_ALL;
    }
    if (s->requested_reset & ESP32_SOC_RESET_RTC) {
        device_cold_reset(DEVICE(&s->rtc_cntl));
    }
    if (s->requested_reset & ESP32_SOC_RESET_PERIPH) {
        device_cold_reset(DEVICE(&s->dport));
        device_cold_reset(DEVICE(&s->intmatrix));
        device_cold_reset(DEVICE(&s->aes));
        device_cold_reset(DEVICE(&s->rsa));
        device_cold_reset(DEVICE(&s->gpio));
        for (int i = 0; i < ESP32_UART_COUNT; ++i) {
            device_cold_reset(DEVICE(&s->uart[i]));
        }
        for (int i = 0; i < ESP32_FRC_COUNT; ++i) {
            device_cold_reset(DEVICE(&s->frc_timer[i]));
        }
        for (int i = 0; i < ESP32_TIMG_COUNT; ++i) {
            device_cold_reset(DEVICE(&s->timg[i]));
        }
        s->timg[0].flash_boot_mode = flash_boot_mode;
        for (int i = 0; i < ESP32_SPI_COUNT; ++i) {
            device_cold_reset(DEVICE(&s->spi[i]));
        }
        for (int i = 0; i < ESP32_I2C_COUNT; i++) {
            device_cold_reset(DEVICE(&s->i2c[i]));
        }
        device_cold_reset(DEVICE(&s->twai));
        device_cold_reset(DEVICE(&s->efuse));
        if (s->eth) {
            device_cold_reset(s->eth);
        }

        device_cold_reset(DEVICE(&s->rgb));
    }
    if (s->requested_reset & ESP32_SOC_RESET_PROCPU) {
        esp32_reset_core(s, 0);
    }
    if (s->requested_reset & ESP32_SOC_RESET_APPCPU) {
        esp32_reset_core(s, 1);
    }
    s->requested_reset = 0;
}

static void esp32_cpu_stall(void* opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);

    bool stall;
    if (n == 0) {
        stall = s->rtc_cntl.cpu_stall_state[0];
    } else {
        stall = s->rtc_cntl.cpu_stall_state[1] || s->dport.appcpu_stall_state || (!s->dport.appcpu_clkgate_state);
    }

    if (stall != s->cpu[n].env.runstall) {
        xtensa_runstall(&s->cpu[n].env, stall);
    }
}

static void esp32_clk_update(void* opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if (!level) {
        return;
    }

    /* APB clock */
    uint32_t apb_clk_freq, cpu_clk_freq;
    if (s->rtc_cntl.soc_clk == ESP32_SOC_CLK_PLL) {
        const uint32_t cpu_clk_mul[] = {1, 2, 3};
        apb_clk_freq = s->rtc_cntl.pll_apb_freq;
        cpu_clk_freq = cpu_clk_mul[s->dport.cpuperiod_sel] * apb_clk_freq;
    } else {
        apb_clk_freq = s->rtc_cntl.xtal_apb_freq;
        cpu_clk_freq = apb_clk_freq;
    }
    qdev_prop_set_int32(DEVICE(&s->frc_timer), "apb_freq", apb_clk_freq);
    qdev_prop_set_int32(DEVICE(&s->timg[0]), "apb_freq", apb_clk_freq);
    qdev_prop_set_int32(DEVICE(&s->timg[1]), "apb_freq", apb_clk_freq);
    /* And the UARTs, whose divider is against this clock: a rate computed
     * from the wrong one is wrong by the ratio between them, which on this
     * part is a factor of two. */
    for (int i = 0; i < ESP32_UART_COUNT; ++i) {
        qdev_prop_set_uint32(DEVICE(&s->uart[i]), "apb_freq", apb_clk_freq);
    }
    clock_update_hz(s->cpu[0].clock, cpu_clk_freq );
    clock_update_hz(s->cpu[1].clock, cpu_clk_freq );
}

static void esp32_soc_add_periph_device(MemoryRegion *dest, void* dev, hwaddr dport_base_addr)
{
    MemoryRegion *mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0);
    memory_region_add_subregion_overlap(dest, dport_base_addr, mr, 0);
    MemoryRegion *mr_apb = g_new(MemoryRegion, 1);
    char *name = g_strdup_printf("mr-apb-0x%08x", (uint32_t) dport_base_addr);
    memory_region_init_alias(mr_apb, OBJECT(dev), name, mr, 0, memory_region_size(mr));
    memory_region_add_subregion_overlap(dest, dport_base_addr - DR_REG_DPORT_APB_BASE + APB_REG_BASE, mr_apb, 0);
    g_free(name);
}

static void esp32_soc_add_unimp_device(MemoryRegion *dest, const char* name, hwaddr dport_base_addr, size_t size)
{
    create_unimplemented_device(name, dport_base_addr, size);
    char * name_apb = g_strdup_printf("%s-apb", name);
    create_unimplemented_device(name_apb, dport_base_addr - DR_REG_DPORT_APB_BASE + APB_REG_BASE, size);
    g_free(name_apb);
}

static void esp32_soc_realize(DeviceState *dev, Error **errp)
{
    Esp32SocState *s = ESP32_SOC(dev);
    MachineState *ms = MACHINE(qdev_get_machine());

    const struct MemmapEntry *memmap = esp32_memmap;
    MemoryRegion *sys_mem = get_system_memory();

    MemoryRegion *dram = g_new(MemoryRegion, 1);
    MemoryRegion *iram = g_new(MemoryRegion, 1);
    MemoryRegion *icache0 = g_new(MemoryRegion, 1);
    MemoryRegion *icache1 = g_new(MemoryRegion, 1);
    MemoryRegion *rtcslow = g_new(MemoryRegion, 1);
    MemoryRegion *rtcfast_i = g_new(MemoryRegion, 1);
    MemoryRegion *rtcfast_d = g_new(MemoryRegion, 1);

    for (int i = 0; i < ms->smp.cpus; ++i) {
        assert(i >= 0 && i <= 9);
        MemoryRegion *drom = g_new(MemoryRegion, 1);
        MemoryRegion *irom = g_new(MemoryRegion, 1);

        char name[18];
        snprintf(name, sizeof(name), "esp32.irom.cpu%d", i);
        memory_region_init_rom(irom, NULL, name,
                            memmap[ESP32_MEMREGION_IROM].size, &error_fatal);
        memory_region_add_subregion(&s->cpu_specific_mem[i], memmap[ESP32_MEMREGION_IROM].base, irom);


        snprintf(name, sizeof(name), "esp32.drom.cpu%d", i);
        memory_region_init_alias(drom, NULL, name, irom, 0x60000, memmap[ESP32_MEMREGION_DROM].size);
        memory_region_add_subregion(&s->cpu_specific_mem[i], memmap[ESP32_MEMREGION_DROM].base, drom);
    }

    memory_region_init_ram(dram, NULL, "esp32.dram",
                           memmap[ESP32_MEMREGION_DRAM].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_DRAM].base, dram);

    memory_region_init_ram(iram, NULL, "esp32.iram",
                           memmap[ESP32_MEMREGION_IRAM].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_IRAM].base, iram);

    memory_region_init_ram(icache0, NULL, "esp32.icache0",
                           memmap[ESP32_MEMREGION_ICACHE0].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_ICACHE0].base, icache0);

    memory_region_init_ram(icache1, NULL, "esp32.icache1",
                           memmap[ESP32_MEMREGION_ICACHE1].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_ICACHE1].base, icache1);

    memory_region_init_ram(rtcslow, NULL, "esp32.rtcslow",
                           memmap[ESP32_MEMREGION_RTCSLOW].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_RTCSLOW].base, rtcslow);

    /* RTC Fast memory is only accessible by the PRO CPU */

    memory_region_init_ram(rtcfast_i, NULL, "esp32.rtcfast_i",
                           memmap[ESP32_MEMREGION_RTCSLOW].size, &error_fatal);
    memory_region_add_subregion(&s->cpu_specific_mem[0], memmap[ESP32_MEMREGION_RTCFAST_I].base, rtcfast_i);

    memory_region_init_alias(rtcfast_d, NULL, "esp32.rtcfast_d", rtcfast_i, 0, memmap[ESP32_MEMREGION_RTCFAST_D].size);
    memory_region_add_subregion(&s->cpu_specific_mem[0], memmap[ESP32_MEMREGION_RTCFAST_D].base, rtcfast_d);

    for (int i = 0; i < ms->smp.cpus; ++i) {
        qdev_realize(DEVICE(&s->cpu[i]), NULL, &error_fatal);
    }

    qdev_realize(DEVICE(&s->dport), &s->periph_bus, &error_fatal);
    MemoryRegion* dport_mem = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->dport), 0);

    memory_region_add_subregion(sys_mem, DR_REG_DPORT_BASE, dport_mem);
    qdev_connect_gpio_out_named(DEVICE(&s->dport), ESP32_DPORT_APPCPU_RESET_GPIO, 0,
                                qdev_get_gpio_in_named(dev, ESP32_RTC_CPU_RESET_GPIO, 1));
    qdev_connect_gpio_out_named(DEVICE(&s->dport), ESP32_DPORT_APPCPU_STALL_GPIO, 0,
                                qdev_get_gpio_in_named(dev, ESP32_RTC_CPU_STALL_GPIO, 1));
    qdev_connect_gpio_out_named(DEVICE(&s->rtc_cntl), ESP32_DPORT_CLK_UPDATE_GPIO, 0,
                                qdev_get_gpio_in_named(dev, ESP32_RTC_CLK_UPDATE_GPIO, 0));

    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        char name[16];
        snprintf(name, sizeof(name), "cpu%d", i);
        object_property_set_link(OBJECT(&s->intmatrix), name, OBJECT(qemu_get_cpu(i)), &error_abort);
    }
    qdev_realize(DEVICE(&s->intmatrix), &s->periph_bus, &error_fatal);
    DeviceState* intmatrix_dev = DEVICE(&s->intmatrix);
    memory_region_add_subregion_overlap(dport_mem, ESP32_DPORT_PRO_INTMATRIX_BASE, sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->intmatrix), 0), -1);

    bool init_cache_err = false;
    if (s->dport.flash_blk) {
        for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
            Esp32CacheRegionState *drom0 = &s->dport.cache_state[i].drom0;
            memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], drom0->base, &drom0->illegal_access_trap_mem, -2);
            memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], drom0->base, &drom0->mem, -1);
            Esp32CacheRegionState *iram0 = &s->dport.cache_state[i].iram0;
            memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], iram0->base, &iram0->illegal_access_trap_mem, -2);
            memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], iram0->base, &iram0->mem, -1);
        }
        init_cache_err = true;
    }
    if (s->dport.has_psram) {
        for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
            Esp32CacheRegionState *dram1 = &s->dport.cache_state[i].dram1;
            memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], dram1->base, &dram1->illegal_access_trap_mem, -2);
            memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], dram1->base, &dram1->mem, -1);
        }
        init_cache_err = true;
    }
    if (init_cache_err) {
        qdev_connect_gpio_out_named(DEVICE(&s->dport), ESP32_DPORT_CACHE_ILL_IRQ_GPIO, 0,
                                    qdev_get_gpio_in(DEVICE(&s->intmatrix), ETS_CACHE_IA_INTR_SOURCE));
    }

    int n_crosscore_irqs = ESP32_DPORT_CROSSCORE_INT_COUNT;
    object_property_set_int(OBJECT(&s->crosscore_int), "n_irqs", n_crosscore_irqs, &error_abort);
    qdev_realize(DEVICE(&s->crosscore_int), &s->periph_bus, &error_fatal);
    memory_region_add_subregion_overlap(dport_mem, ESP32_DPORT_CROSSCORE_INT_BASE, &s->crosscore_int.iomem, -1);

    for (int index = 0; index < ESP32_DPORT_CROSSCORE_INT_COUNT; ++index) {
        qemu_irq target = qdev_get_gpio_in(DEVICE(&s->intmatrix), ETS_FROM_CPU_INTR0_SOURCE + index);
        assert(target);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->crosscore_int), index, target);
    }

    qdev_realize(DEVICE(&s->rsa), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->rsa, DR_REG_RSA_BASE);

    qdev_realize(DEVICE(&s->sha), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->sha, DR_REG_SHA_BASE);

    qdev_realize(DEVICE(&s->aes), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->aes, DR_REG_AES_BASE);

    qdev_realize(DEVICE(&s->ledc), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->ledc, DR_REG_LEDC_BASE);

    qdev_realize(DEVICE(&s->rtc_cntl), &s->rtc_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->rtc_cntl, DR_REG_RTCCNTL_BASE);

    qdev_connect_gpio_out_named(DEVICE(&s->rtc_cntl), ESP32_RTC_DIG_RESET_GPIO, 0,
                                qdev_get_gpio_in_named(dev, ESP32_RTC_DIG_RESET_GPIO, 0));
    qdev_connect_gpio_out_named(DEVICE(&s->rtc_cntl), ESP32_RTC_CLK_UPDATE_GPIO, 0,
                                qdev_get_gpio_in_named(dev, ESP32_RTC_CLK_UPDATE_GPIO, 0));
    for (int i = 0; i < ms->smp.cpus; ++i) {
        qdev_connect_gpio_out_named(DEVICE(&s->rtc_cntl), ESP32_RTC_CPU_RESET_GPIO, i,
                                    qdev_get_gpio_in_named(dev, ESP32_RTC_CPU_RESET_GPIO, i));
        qdev_connect_gpio_out_named(DEVICE(&s->rtc_cntl), ESP32_RTC_CPU_STALL_GPIO, i,
                                    qdev_get_gpio_in_named(dev, ESP32_RTC_CPU_STALL_GPIO, i));
    }

    qdev_realize(DEVICE(&s->gpio), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->gpio, DR_REG_GPIO_BASE);
    /* The GPIO controller's line into the interrupt matrix. Nothing needed it
     * while every pin in this machine was read as a level; a peripheral that
     * signals by raising a pin needs the edge to reach the CPU, and without
     * this the controller latches its status register and no handler ever
     * runs. */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->gpio), 0,
                       qdev_get_gpio_in(intmatrix_dev, ETS_GPIO_INTR_SOURCE));

    for (int i = 0; i < ESP32_UART_COUNT; ++i) {
        const hwaddr uart_base[] = {DR_REG_UART_BASE, DR_REG_UART1_BASE, DR_REG_UART2_BASE};
        qdev_realize(DEVICE(&s->uart[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device(sys_mem, &s->uart[i], uart_base[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->uart[i]), 0,
                           qdev_get_gpio_in(intmatrix_dev, ETS_UART0_INTR_SOURCE + i));
    }

    for (int i = 0; i < ESP32_FRC_COUNT; ++i) {
        qdev_realize(DEVICE(&s->frc_timer[i]), &s->periph_bus, &error_fatal);

        esp32_soc_add_periph_device(sys_mem, &s->frc_timer[i], DR_REG_FRC_TIMER_BASE + i * ESP32_FRC_TIMER_STRIDE);

        sysbus_connect_irq(SYS_BUS_DEVICE(&s->frc_timer[i]), 0,
                           qdev_get_gpio_in(intmatrix_dev, ETS_TIMER1_INTR_SOURCE + i));
    }

    for (int i = 0; i < ESP32_TIMG_COUNT; ++i) {
        s->timg[i].id = i;

        /* The timer-group watchdogs keep the emulator's time, not the guest's.
         *
         * A watchdog is a bet that a piece of work finishes inside a deadline,
         * and the deadline is calibrated to silicon. Emulated, the same work
         * takes far longer against a virtual clock that keeps running, so
         * operations that are comfortably quick on hardware - formatting a
         * filesystem across 1.4 MB of flash, much of early boot - overrun it.
         * The result was a board that never stayed up: eight boots and
         * fourteen watchdog resets in a two-minute run, the filesystem
         * reformatted each time, and the clock never initialised because no
         * boot after the first was a power-on.
         *
         * Espressif's own guidance for running IDF under QEMU is the same:
         * turn the watchdogs off. Set here rather than left to -global, which
         * cannot name a device the machine builds for itself.
         */
        s->timg[i].wdt_disable = true;

        const hwaddr timg_base[] = {DR_REG_TIMERGROUP0_BASE, DR_REG_TIMERGROUP1_BASE};
        qdev_realize(DEVICE(&s->timg[i]), &s->periph_bus, &error_fatal);

        esp32_soc_add_periph_device(sys_mem, &s->timg[i], timg_base[i]);

        int timg_level_int[] = { ETS_TG0_T0_LEVEL_INTR_SOURCE, ETS_TG1_T0_LEVEL_INTR_SOURCE };
        int timg_edge_int[] = { ETS_TG0_T0_EDGE_INTR_SOURCE, ETS_TG1_T0_EDGE_INTR_SOURCE };
        for (Esp32TimgInterruptType it = TIMG_T0_INT; it < TIMG_INT_MAX; ++it) {
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->timg[i]), it, qdev_get_gpio_in(intmatrix_dev, timg_level_int[i] + it));
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->timg[i]), TIMG_INT_MAX + it, qdev_get_gpio_in(intmatrix_dev, timg_edge_int[i] + it));
        }

        qdev_connect_gpio_out_named(DEVICE(&s->timg[i]), ESP32_TIMG_WDT_CPU_RESET_GPIO, 0,
                                    qdev_get_gpio_in_named(dev, ESP32_TIMG_WDT_CPU_RESET_GPIO, i));
        qdev_connect_gpio_out_named(DEVICE(&s->timg[i]), ESP32_TIMG_WDT_SYS_RESET_GPIO, 0,
                                    qdev_get_gpio_in_named(dev, ESP32_TIMG_WDT_SYS_RESET_GPIO, i));
    }
    s->timg[0].wdt_en_at_reset = true;

    for (int i = 0; i < ESP32_SPI_COUNT; ++i) {
        const hwaddr spi_base[] = {
            DR_REG_SPI0_BASE, DR_REG_SPI1_BASE, DR_REG_SPI2_BASE, DR_REG_SPI3_BASE
        };
        qdev_realize(DEVICE(&s->spi[i]), &s->periph_bus, &error_fatal);

        esp32_soc_add_periph_device(sys_mem, &s->spi[i], spi_base[i]);

        sysbus_connect_irq(SYS_BUS_DEVICE(&s->spi[i]), 0,
                           qdev_get_gpio_in(intmatrix_dev, ETS_SPI0_INTR_SOURCE + i));
    }

    for (int i = 0; i < ESP32_I2C_COUNT; i++) {
        const hwaddr i2c_base[] = {
            DR_REG_I2C_EXT_BASE, DR_REG_I2C1_EXT_BASE
        };
        qdev_realize(DEVICE(&s->i2c[i]), &s->periph_bus, &error_fatal);

        esp32_soc_add_periph_device(sys_mem, &s->i2c[i], i2c_base[i]);

        sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[i]), 0,
                           qdev_get_gpio_in(intmatrix_dev, ETS_I2C_EXT0_INTR_SOURCE + i));
    }

    /* TWAI model passes intmatrix IRQs to the SJA1000 controller model
     * in realize function. That means that irq linking MUST be
     * performed before realization of TWAI peripheral.
     */
    qdev_realize(DEVICE(&s->twai), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->twai, DR_REG_CAN_BASE); 
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->twai), 0,
                       qdev_get_gpio_in(intmatrix_dev, ETS_CAN_INTR_SOURCE));

    qdev_realize(DEVICE(&s->rng), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->rng, ESP32_RNG_BASE);

    qdev_realize(DEVICE(&s->efuse), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device(sys_mem, &s->efuse, DR_REG_EFUSE_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->efuse), 0,
                       qdev_get_gpio_in(intmatrix_dev, ETS_EFUSE_INTR_SOURCE));

    qdev_realize(DEVICE(&s->flash_enc), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device(sys_mem, &s->flash_enc, DR_REG_SPI_ENCRYPT_BASE);

    qdev_connect_gpio_out_named(DEVICE(&s->efuse), ESP32_EFUSE_UPDATE_GPIO, 0,
                                qdev_get_gpio_in_named(DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_EFUSE_UPDATE_GPIO, 0));
    qdev_connect_gpio_out_named(DEVICE(&s->dport), ESP32_DPORT_FLASH_ENC_EN_GPIO, 0,
                                qdev_get_gpio_in_named(DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_ENC_EN_GPIO, 0));
    qdev_connect_gpio_out_named(DEVICE(&s->dport), ESP32_DPORT_FLASH_DEC_EN_GPIO, 0,
                                qdev_get_gpio_in_named(DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_DEC_EN_GPIO, 0));

    qdev_realize(DEVICE(&s->sdmmc), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device(sys_mem, &s->sdmmc, DR_REG_SDMMC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdmmc), 0,
                       qdev_get_gpio_in(intmatrix_dev, ETS_SDIO_HOST_INTR_SOURCE));

    /* Provide internal RAM MemoryRegion to the RGB display */
    s->rgb.intram = dram;
    qdev_realize(DEVICE(&s->rgb), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device(sys_mem, &s->rgb, DR_REG_FRAMEBUF_BASE);
    memory_region_add_subregion_overlap(sys_mem, esp32_memmap[ESP32_MEMREGION_FRAMEBUF].base, &s->rgb.vram, 0);

    esp32_soc_add_unimp_device(sys_mem, "esp32.analog", DR_REG_ANA_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.rtcio", DR_REG_RTCIO_BASE, 0x400);
    /* The converter, rather than nothing.
     *
     * This block used to be answered with zeroes, which is not the same as
     * being absent: firmware that reads its battery starts a conversion and
     * waits for a done bit, and a done bit that never arrives is a board
     * stopped dead with nothing on the console to say why. The same fault was
     * measured on the S3 at twenty-eight million reads of one register, and
     * this part has it too - latent only because a repeater is asked for its
     * cell voltage rarely, and a companion is asked constantly.
     *
     * Same device as the S3's, told where this part keeps the two registers
     * that mean anything. The original ESP32 has no ready bit on its
     * temperature sensor, which is what the zero says. */
    {
        DeviceState *adc = qdev_new(TYPE_ESP32S3_SARADC);
        qdev_prop_set_uint32(adc, "meas-offset", 0x54);
        qdev_prop_set_uint32(adc, "meas2-offset", 0x94);
        qdev_prop_set_uint32(adc, "tsens-offset", 0x4C);
        qdev_prop_set_uint32(adc, "tsens-ready-bit", 0);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(adc), &error_fatal);
        memory_region_add_subregion_overlap(sys_mem, DR_REG_SENS_BASE,
            sysbus_mmio_get_region(SYS_BUS_DEVICE(adc), 0), 0);
    }
    esp32_soc_add_unimp_device(sys_mem, "esp32.iomux", DR_REG_IO_MUX_BASE, 0x2000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.hinf", DR_REG_HINF_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.slc", DR_REG_SLC_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.slchost", DR_REG_SLCHOST_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.apbctrl", DR_REG_APB_CTRL_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.i2s0", DR_REG_I2S_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.i2s1", DR_REG_I2S1_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.rmt", DR_REG_RMT_BASE, 0x1000);
    esp32_soc_add_unimp_device(sys_mem, "esp32.pcnt", DR_REG_PCNT_BASE, 0x1000);

    /* Emulation of a fake register used to mark that the chip is run via QEMU */
    MemoryRegion *apbctrl_mem = g_new(MemoryRegion, 1);
    memory_region_init_ram(apbctrl_mem, NULL, "esp32.apbctrl_date_reg", 8 /* bytes */, &error_fatal);

    /* This register is not used in the real hardware (hardwired to 0), but is still accesible, reading
     * it won't trigger an exception, so we can override it */
    const hwaddr apb_ctrl_emu_reg = DR_REG_APB_CTRL_BASE + 0x78;
    /* Store "QEMU" as a 32-bit value */
    const uint32_t apb_ctrl_emu_val = 0x51454d55;
    /* The memory region must be added before writing to the CPU memory */
    memory_region_add_subregion(sys_mem, apb_ctrl_emu_reg, apbctrl_mem);
    cpu_physical_memory_write(apb_ctrl_emu_reg, &apb_ctrl_emu_val, 4);

    /* Emulation of APB_CTRL_DATE_REG, needed for ECO3 revision detection.
     * This is a small hack to avoid creating a whole new device just to emulate one
     * register.
     */
    const hwaddr apb_ctrl_date_reg = DR_REG_APB_CTRL_BASE + 0x7c;
    uint32_t apb_ctrl_date_reg_val = 0x16042000 | 0x80000000;  /* MSB indicates ECO3 silicon revision */
    cpu_physical_memory_write(apb_ctrl_date_reg, &apb_ctrl_date_reg_val, 4);

    qemu_register_reset((QEMUResetHandler*) esp32_soc_reset, dev);
}

static void esp32_soc_init(Object *obj)
{
    Esp32SocState *s = ESP32_SOC(obj);
    MachineState *ms = MACHINE(qdev_get_machine());
    char name[16];

    MemoryRegion *system_memory = get_system_memory();

    qbus_init(&s->periph_bus, sizeof(s->periph_bus),
                        TYPE_SYSTEM_BUS, DEVICE(s), "esp32-periph-bus");
    qbus_init(&s->rtc_bus, sizeof(s->rtc_bus),
                        TYPE_SYSTEM_BUS, DEVICE(s), "esp32-rtc-bus");

    for (int i = 0; i < ms->smp.cpus; ++i) {
        snprintf(name, sizeof(name), "cpu%d", i);
        object_initialize_child(obj, name, &s->cpu[i], TYPE_ESP32_CPU);

        const uint32_t cpuid[ESP32_CPU_COUNT] = { 0xcdcd, 0xabab };
        s->cpu[i].env.sregs[PRID] = cpuid[i];

        snprintf(name, sizeof(name), "cpu%d-mem", i);
        memory_region_init(&s->cpu_specific_mem[i], NULL, name, UINT32_MAX);

        CPUState* cs = CPU(&s->cpu[i]);
        cs->num_ases = 1;
        cpu_address_space_init(cs, 0, "cpu-memory", &s->cpu_specific_mem[i]);

        MemoryRegion *cpu_view_sysmem = g_new(MemoryRegion, 1);
        snprintf(name, sizeof(name), "cpu%d-sysmem", i);
        memory_region_init_alias(cpu_view_sysmem, NULL, name, system_memory, 0, UINT32_MAX);
        memory_region_add_subregion_overlap(&s->cpu_specific_mem[i], 0, cpu_view_sysmem, 0);
        cs->memory = &s->cpu_specific_mem[i];
    }

    for (int i = 0; i < ESP32_UART_COUNT; ++i) {
        snprintf(name, sizeof(name), "uart%d", i);
        object_initialize_child(obj, name, &s->uart[i], TYPE_ESP32_UART);
    }

    object_property_add_alias(obj, "serial0", OBJECT(&s->uart[0]), "chardev");
    object_property_add_alias(obj, "serial1", OBJECT(&s->uart[1]), "chardev");
    object_property_add_alias(obj, "serial2", OBJECT(&s->uart[2]), "chardev");

    object_initialize_child(obj, "gpio", &s->gpio, TYPE_ESP32_GPIO);

    object_initialize_child(obj, "dport", &s->dport, TYPE_ESP32_DPORT);

    object_initialize_child(obj, "intmatrix", &s->intmatrix, TYPE_ESP32_INTMATRIX);

    object_initialize_child(obj, "crosscore_int", &s->crosscore_int, TYPE_ESP32_CROSSCORE_INT);

    object_initialize_child(obj, "rtc_cntl", &s->rtc_cntl, TYPE_ESP32_RTC_CNTL);

    for (int i = 0; i < ESP32_FRC_COUNT; ++i) {
        snprintf(name, sizeof(name), "frc%d", i);
        object_initialize_child(obj, name, &s->frc_timer[i], TYPE_ESP32_FRC_TIMER);
    }

    for (int i = 0; i < ESP32_TIMG_COUNT; ++i) {
        snprintf(name, sizeof(name), "timg%d", i);
        object_initialize_child(obj, name, &s->timg[i], TYPE_ESP32_TIMG);
    }

    for (int i = 0; i < ESP32_SPI_COUNT; ++i) {
        snprintf(name, sizeof(name), "spi%d", i);
        object_initialize_child(obj, name, &s->spi[i], TYPE_ESP32_SPI);
    }

    for (int i = 0; i < ESP32_I2C_COUNT; ++i) {
        snprintf(name, sizeof(name), "i2c%d", i);
        object_initialize_child(obj, name, &s->i2c[i], TYPE_ESP32_I2C);
    }

    object_initialize_child(obj, "twai", &s->twai, TYPE_ESP32_TWAI);

    object_initialize_child(obj, "rng", &s->rng, TYPE_ESP32_RNG);

    object_initialize_child(obj, "sha", &s->sha, TYPE_ESP32_SHA);

    object_initialize_child(obj, "aes", &s->aes, TYPE_ESP32_AES);

    object_initialize_child(obj, "ledc", &s->ledc, TYPE_ESP32_LEDC);

    object_initialize_child(obj, "rsa", &s->rsa, TYPE_ESP32_RSA);

    object_initialize_child(obj, "efuse", &s->efuse, TYPE_ESP32_EFUSE);

    object_initialize_child(obj, "flash_enc", &s->flash_enc, TYPE_ESP32_FLASH_ENCRYPTION);

    object_initialize_child(obj, "sdmmc", &s->sdmmc, TYPE_DWC_SDMMC);

    object_initialize_child(obj, "rgb", &s->rgb, TYPE_ESP_RGB);

    qdev_init_gpio_in_named(DEVICE(s), esp32_dig_reset, ESP32_RTC_DIG_RESET_GPIO, 1);
    qdev_init_gpio_in_named(DEVICE(s), esp32_cpu_reset, ESP32_RTC_CPU_RESET_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_in_named(DEVICE(s), esp32_cpu_stall, ESP32_RTC_CPU_STALL_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_in_named(DEVICE(s), esp32_clk_update, ESP32_RTC_CLK_UPDATE_GPIO, 1);
    qdev_init_gpio_in_named(DEVICE(s), esp32_timg_cpu_reset, ESP32_TIMG_WDT_CPU_RESET_GPIO, 2);
    qdev_init_gpio_in_named(DEVICE(s), esp32_timg_sys_reset, ESP32_TIMG_WDT_SYS_RESET_GPIO, 2);
}

static Property esp32_soc_properties[] = {
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_soc_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = esp32_soc_realize;
    device_class_set_props(dc, esp32_soc_properties);
}

static const TypeInfo esp32_soc_info = {
    .name = TYPE_ESP32_SOC,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(Esp32SocState),
    .instance_init = esp32_soc_init,
    .class_init = esp32_soc_class_init
};

static void esp32_soc_register_types(void)
{
    type_register_static(&esp32_soc_info);
}

type_init(esp32_soc_register_types)


static uint64_t translate_phys_addr(void *opaque, uint64_t addr)
{
    XtensaCPU *cpu = opaque;

    return cpu_get_phys_page_debug(CPU(cpu), addr);
}


struct Esp32MachineState {
    MachineState parent;

    /* The LoRa radio, when one was asked for: the socket of the model that
     * answers its SPI, and where on the bus it sits. */
    char *radio_bridge;
    uint32_t radio_spi;
    uint32_t radio_cs;
    uint32_t radio_nss;
    uint32_t radio_busy;
    uint32_t radio_dio1;
    uint32_t radio_fem;

    /* The board around the chip, on the S3 machine's terms and with its
     * option names: the display, where it is wired and the socket its
     * frames go to; the socket the buttons, keyboard and touch panel are
     * driven through and their pins and addresses; the card's select. */
    char *panel_path;
    uint32_t panel_i2c;
    uint32_t panel_addr;
    uint32_t panel_offset;
    uint32_t panel_cs;
    uint32_t panel_dc;
    uint32_t panel_w;
    uint32_t panel_h;
    char *input_path;
    char *input_pins;
    uint32_t kbd_addr;
    uint32_t touch_addr;
    uint32_t card_cs;
    /* The power-management chip's I2C address on the board's first bus, or
     * zero for none: 0x34 is the T-Beam's AXP192. */
    uint32_t pmu_addr;
    uint32_t pmu_chip;
    bool cp_at_reset;

    Esp32SocState esp32;
    DeviceState *flash_dev;
};
#define TYPE_ESP32_MACHINE MACHINE_TYPE_NAME("esp32")

OBJECT_DECLARE_SIMPLE_TYPE(Esp32MachineState, ESP32_MACHINE)


/* The LoRa radio, when the machine was given a model to talk to.
 *
 * MeshCore's radio_init() drives an SX1262 over SPI and RadioLib spins waiting
 * for it; with nothing there the ESP32 task watchdog resets the board, which is
 * where the emulated backend used to stop. The chip itself is modelled in
 * MeshBench, so this only has to put a peripheral on the right bus and chip
 * select and hand it the socket.
 *
 * Default index 3 is VSPI, which is Arduino's default SPI object on ESP32 and
 * therefore what std_init(NULL) selects. Boards that route the radio elsewhere
 * override it with -machine radio-spi=N.
 */
/* No GPIO here, rather than pin 0, which is a real pin on every one of these
 * boards and would silently wire the module to whatever drives it. */
#define ESP32_RADIO_PIN_NONE UINT32_MAX

/* The board around the chip: its display, buttons, keyboard, touch panel and
 * card slot, wired as the S3 machine wires them (see esp32s3.c, which says
 * why each is the way it is). The devices are the same ones. */
static void esp32_machine_init_board(Esp32SocState *ss, Esp32MachineState *m)
{
    DeviceState *gpio = DEVICE(&ss->gpio);
    unsigned n = m->panel_i2c < ESP32_I2C_COUNT ? m->panel_i2c : 0;
    I2CBus *i2c = I2C_BUS(qdev_get_child_bus(DEVICE(&ss->i2c[n]), "i2c"));
    unsigned spi = m->radio_spi < ESP32_SPI_COUNT ? m->radio_spi : 3;
    BusState *spi_bus = qdev_get_child_bus(DEVICE(&ss->spi[spi]), "spi");
    bool input = m->input_path && *m->input_path;

    if (m->card_cs != ESP32_RADIO_PIN_NONE) {
        DeviceState *slot = qdev_new("ssi-sd");
        qdev_prop_set_uint8(slot, "cs", m->radio_cs == 0 ? 2 : 3);
        qdev_realize_and_unref(slot, spi_bus, &error_fatal);
        qemu_irq cs = qdev_get_gpio_in_named(slot, SSI_GPIO_CS, 0);
        qdev_connect_gpio_out_named(gpio, ESP32_GPIO_OUT, m->card_cs, cs);
        qemu_set_irq(cs, 1);
        DriveInfo *card_dinfo = drive_get(IF_SD, 0, 0);
        if (card_dinfo) {
            DeviceState *card = qdev_new(TYPE_SD_CARD_SPI);
            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(card_dinfo), &error_fatal);
            qdev_realize_and_unref(card, qdev_get_child_bus(slot, "sd-bus"), &error_fatal);
        }
    }

    if (input && m->input_pins && *m->input_pins) {
        DeviceState *in = qdev_new("mb-input");
        qdev_prop_set_string(in, "path", m->input_path);
        qdev_prop_set_string(in, "pins", m->input_pins);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(in), &error_fatal);
        const char *p = m->input_pins;
        for (int i = 0; *p; i++) {
            char *end = NULL;
            long pin = strtol(p, &end, 10);
            if (end == p) {
                break;
            }
            qdev_connect_gpio_out_named(in, "mb-input", i,
                qdev_get_gpio_in_named(gpio, ESP32_GPIO_IN, (int)pin));
            p = (*end == ',') ? end + 1 : end;
        }
    }
    if (input && m->kbd_addr != 0) {
        DeviceState *kbd = qdev_new("tdeck-keyboard");
        qdev_prop_set_string(kbd, "path", m->input_path);
        qdev_prop_set_uint8(kbd, "address", (uint8_t)m->kbd_addr);
        qdev_realize_and_unref(kbd, BUS(i2c), &error_fatal);
    }
    if (input && m->touch_addr != 0) {
        DeviceState *tp = qdev_new("gt911-touch");
        qdev_prop_set_string(tp, "path", m->input_path);
        qdev_prop_set_uint8(tp, "address", (uint8_t)m->touch_addr);
        qdev_realize_and_unref(tp, BUS(i2c), &error_fatal);
    }

    if (m->pmu_addr != 0) {
        DeviceState *pmu = qdev_new(m->pmu_chip == 2101 ? "axp2101" : "axp192");
        qdev_prop_set_uint8(pmu, "address", (uint8_t)m->pmu_addr);
        qdev_realize_and_unref(pmu, BUS(i2c), &error_fatal);
    }

    if (!m->panel_path || !*m->panel_path) {
        return;
    }
    if (m->panel_cs != ESP32_RADIO_PIN_NONE) {
        DeviceState *tft = qdev_new("st7789-panel");
        qdev_prop_set_string(tft, "path", m->panel_path);
        qdev_prop_set_uint32(tft, "width", m->panel_w);
        qdev_prop_set_uint32(tft, "height", m->panel_h);
        qdev_prop_set_uint8(tft, "cs", m->radio_cs == 0 ? 1 : 0);
        qdev_realize_and_unref(tft, spi_bus, &error_fatal);
        qdev_connect_gpio_out_named(gpio, ESP32_GPIO_OUT, m->panel_cs,
                                    qdev_get_gpio_in_named(tft, "st7789-cs", 0));
        if (m->panel_dc != ESP32_RADIO_PIN_NONE) {
            qdev_connect_gpio_out_named(gpio, ESP32_GPIO_OUT, m->panel_dc,
                                        qdev_get_gpio_in_named(tft, "st7789-dc", 0));
        }
        return;
    }
    DeviceState *panel = qdev_new("ssd1306-panel");
    qdev_prop_set_string(panel, "path", m->panel_path);
    qdev_prop_set_uint32(panel, "column-offset", m->panel_offset);
    qdev_prop_set_uint8(panel, "address", (uint8_t)m->panel_addr);
    qdev_realize_and_unref(panel, BUS(i2c), &error_fatal);
}

static void esp32_machine_init_radio(Esp32SocState *ss, const char *bridge,
                                     unsigned spi_index, unsigned cs,
                                     unsigned nss_pin, unsigned busy_pin,
                                     unsigned dio1_pin, unsigned fem_pin)
{
    if (spi_index >= ESP32_SPI_COUNT) {
        error_report("radio-spi=%u out of range, ESP32 has %d SPI controllers",
                     spi_index, ESP32_SPI_COUNT);
        return;
    }

    DeviceState *spi_master = DEVICE(&ss->spi[spi_index]);
    BusState *spi_bus = qdev_get_child_bus(spi_master, "spi");
    DeviceState *radio = qdev_new("sx1262");

    qdev_prop_set_string(radio, "bridge", bridge);
    qdev_prop_set_uint8(radio, "cs", cs);
    /* The data RAM, so the device can report how much of it the firmware has
     * written. */
    qdev_prop_set_uint32(radio, "ram-base", esp32_memmap[ESP32_MEMREGION_DRAM].base);
    qdev_prop_set_uint32(radio, "ram-size", esp32_memmap[ESP32_MEMREGION_DRAM].size);
    /* UART0, so the engine can be told what rate the console has been set to.
     * See the same line in esp32s3.c: which port a board's Serial is on is the
     * firmware's choice, so the machine reports the UART and whoever knows the
     * board decides whether that is the console at all. */
    object_property_set_link(OBJECT(radio), "console-uart",
                             OBJECT(&ss->uart[0]), &error_abort);
    qdev_realize_and_unref(radio, spi_bus, &error_fatal);

    /* NSS and BUSY are ordinary GPIOs on these boards, not the SPI
     * controller's own chip select, so they are wired pin to pin.
     *
     * NSS is what gives the device its transaction boundaries: RadioLib holds
     * it low across a multi-byte command while the controller clocks the bytes
     * out one transfer at a time. Without it the device sees an unframed byte
     * stream and cannot answer a register read. */
    DeviceState *gpio = DEVICE(&ss->gpio);

    qdev_connect_gpio_out_named(gpio, ESP32_GPIO_OUT, nss_pin,
                                qdev_get_gpio_in_named(radio, "sx1262-nss", 0));
    qdev_connect_gpio_out_named(radio, "sx1262-busy", 0,
                                qdev_get_gpio_in_named(gpio, ESP32_GPIO_IN,
                                                       busy_pin));

    /* DIO1, the packet-received interrupt. MeshCore reads a packet only from
     * the ISR this line fires, so a board left without it receives correctly
     * and never collects anything. Left unwired when no pin is given, which
     * is what a board that genuinely has no such line should look like. */
    if (dio1_pin != ESP32_RADIO_PIN_NONE) {
        qdev_connect_gpio_out_named(radio, "sx1262-dio1", 0,
                                    qdev_get_gpio_in_named(gpio, ESP32_GPIO_IN,
                                                           dio1_pin));
    }

    /* The front-end module's transmit enable, on boards that have one. Left
     * unwired by default because most do not, and a board with no module must
     * not be modelled as one whose module is permanently off. */
    if (fem_pin != ESP32_RADIO_PIN_NONE) {
        qdev_connect_gpio_out_named(gpio, ESP32_GPIO_OUT, fem_pin,
                                    qdev_get_gpio_in_named(radio,
                                                           "sx1262-fem", 0));
    }
}

static void esp32_machine_init_spi_flash(Esp32SocState *ss, BlockBackend* blk)
{
    /* "main" flash chip is attached to SPI1, CS0 */
    DeviceState *spi_master = DEVICE(&ss->spi[1]);
    BusState* spi_bus = qdev_get_child_bus(spi_master, "spi");

    /* select the flash chip based on the image size */
    int64_t image_size = blk_getlength(blk);
    const char* flash_chip_model = NULL;
    switch (image_size) {
        case 2 * 1024 * 1024: flash_chip_model = "w25x16"; break;
        case 4 * 1024 * 1024: flash_chip_model = "gd25q32"; break;
        case 8 * 1024 * 1024: flash_chip_model = "gd25q64"; break;
        case 16 * 1024 * 1024: flash_chip_model = "is25lp128"; break;
        default: error_report("Error: only 2, 4, 8, 16 MB flash images are supported"); return;
    }

    DeviceState *flash_dev = qdev_new(flash_chip_model);
    qdev_prop_set_drive(flash_dev, "drive", blk);
    qdev_prop_set_uint8(flash_dev, "cs", 0);
    qdev_realize_and_unref(flash_dev, spi_bus, &error_fatal);
    qdev_connect_gpio_out_named(spi_master, SSI_GPIO_CS, 0,
                                qdev_get_gpio_in_named(flash_dev, SSI_GPIO_CS, 0));
}

static void esp32_machine_init_psram(Esp32SocState *ss, uint32_t size_mbytes)
{
    /* PSRAM attached to SPI1, CS1 */
    DeviceState *spi_master = DEVICE(&ss->spi[1]);
    BusState* spi_bus = qdev_get_child_bus(spi_master, "spi");
    DeviceState *psram = qdev_new(TYPE_SSI_PSRAM);
    qdev_prop_set_uint32(psram, "size_mbytes", size_mbytes);
    qdev_prop_set_uint8(psram, "cs", 1);
    qdev_realize_and_unref(psram, spi_bus, &error_fatal);
    qdev_connect_gpio_out_named(spi_master, SSI_GPIO_CS, 1,
                                qdev_get_gpio_in_named(psram, SSI_GPIO_CS, 0));
}

static void esp32_machine_init_i2c(Esp32SocState *s)
{
    /* It should be possible to create an I2C device from the command line,
     * however for this to work the I2C bus must be reachable from sysbus-default.
     * At the moment the peripherals are added to an unrelated bus, to avoid being
     * reset on CPU reset.
     * If we find a way to decouple peripheral reset from sysbus reset,
     * we can move them to the sysbus and thus enable creation of i2c devices.
     */
    DeviceState *i2c_master = DEVICE(&s->i2c[0]);
    I2CBus* i2c_bus = I2C_BUS(qdev_get_child_bus(i2c_master, "i2c"));
    I2CSlave* tmp105 = i2c_slave_create_simple(i2c_bus, "tmp105", 0x48);
    object_property_set_int(OBJECT(tmp105), "temperature", 25 * 1000, &error_fatal);
}

static uint64_t esp32_radio_quiet_read(void *opaque, hwaddr addr, unsigned size)
{
    return (uint32_t)(uintptr_t)opaque;
}

static void esp32_radio_quiet_write(void *opaque, hwaddr addr, uint64_t v, unsigned size)
{
}

static const MemoryRegionOps esp32_radio_quiet_ops = {
    .read = esp32_radio_quiet_read,
    .write = esp32_radio_quiet_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* One of the radio's blocks, at its data-bus address and at the alias on
 * the peripheral bus the driver reaches some of them through, above the
 * unimplemented-device placeholders already there. */
static void esp32_wifi_map(MemoryRegion *sys_mem, DeviceState *dev, hwaddr base)
{
    MemoryRegion *mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0);
    MemoryRegion *alias = g_new(MemoryRegion, 1);
    memory_region_add_subregion_overlap(sys_mem, base, mr, 1);
    memory_region_init_alias(alias, OBJECT(dev), "esp32.wifi-apb", mr, 0, memory_region_size(mr));
    memory_region_add_subregion_overlap(sys_mem, base - DR_REG_DPORT_APB_BASE + APB_REG_BASE, alias, 1);
}

/* Wi-Fi, when the command line asks for it with -nic ...,model=esp32_wifi:
 * the MAC, the PHY's status block, the front end and the analog block the
 * channel is tuned through, from lcgamboa's PICSimLab fork. The MAC and the
 * Ethernet controller share an interrupt source, so a board has one or the
 * other. */
static bool esp32_machine_init_wifi(Esp32SocState *ss)
{
    NICInfo *nd = qemu_find_nic_info(TYPE_ESP32_WIFI, false, NULL);
    if (!nd) {
        return false;
    }
    MemoryRegion *sys_mem = get_system_memory();
    DeviceState *wifi = qdev_new(TYPE_ESP32_WIFI);
    qdev_set_nic_properties(wifi, nd);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(wifi), &error_fatal);
    esp32_wifi_map(sys_mem, wifi, 0x3ff73000);
    sysbus_connect_irq(SYS_BUS_DEVICE(wifi), 0,
        qdev_get_gpio_in(DEVICE(&ss->intmatrix), ETS_WIFI_MAC_INTR_SOURCE));

    static const struct { const char *type; hwaddr base; } blocks[] = {
        { TYPE_ESP32_PHYA, 0x3ff74000 },
        { TYPE_ESP32_FE, 0x3ff46000 },
        { TYPE_ESP32_ANA, 0x3ff4E000 },
    };
    for (size_t i = 0; i < ARRAY_SIZE(blocks); i++) {
        DeviceState *dev = qdev_new(blocks[i].type);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        esp32_wifi_map(sys_mem, dev, blocks[i].base);
    }
    /* The rest of the radio, which the PHY blob only has to find answering.
     * What each reads is lcgamboa's: all ones where the blob waits for a bit
     * to set, zeros where it waits for one to clear. */
    static const struct { const char *name; hwaddr base; uint32_t value; } quiet[] = {
        { "esp32.fe2", 0x3ff45000, UINT32_MAX },
        { "esp32.phy", 0x3ff71000, UINT32_MAX },
        { "esp32.nrx", 0x3ff5C000, UINT32_MAX },
        { "esp32.bb", 0x3ff5D000, UINT32_MAX },
    };
    for (size_t i = 0; i < ARRAY_SIZE(quiet); i++) {
        MemoryRegion *mr = g_new(MemoryRegion, 1);
        memory_region_init_io(mr, NULL, &esp32_radio_quiet_ops,
                              (void *)(uintptr_t)quiet[i].value, quiet[i].name, 0x1000);
        memory_region_add_subregion_overlap(sys_mem, quiet[i].base, mr, 1);
        MemoryRegion *alias = g_new(MemoryRegion, 1);
        memory_region_init_alias(alias, NULL, quiet[i].name, mr, 0, 0x1000);
        memory_region_add_subregion_overlap(sys_mem,
            quiet[i].base - DR_REG_DPORT_APB_BASE + APB_REG_BASE, alias, 1);
    }
    /* And under everything, the rest of the peripheral window reading zero
     * rather than faulting: the PHY blob walks blocks of the radio nobody has
     * documented (the Bluetooth baseband's interframe spacing, for one, at
     * 0x3ff5103c) to set them for Wi-Fi, and an access that faults there is a
     * panic in the middle of starting Wi-Fi. Lowest priority, so every
     * modelled device and placeholder above it is untouched. */
    static const struct { const char *name; hwaddr base; } window[] = {
        { "esp32.radio-rest", 0x3ff40000 },
        { "esp32.radio-rest-apb", 0x60000000 },
    };
    for (size_t i = 0; i < ARRAY_SIZE(window); i++) {
        MemoryRegion *mr = g_new(MemoryRegion, 1);
        memory_region_init_io(mr, NULL, &esp32_radio_quiet_ops, (void *)(uintptr_t)0,
                              window[i].name, 0x40000);
        memory_region_add_subregion_overlap(sys_mem, window[i].base, mr, -2000);
    }
    return true;
}

static void esp32_machine_init_openeth(Esp32SocState *ss)
{
    if (esp32_machine_init_wifi(ss)) {
        return;
    }
    SysBusDevice *sbd;
    MemoryRegion* sys_mem = get_system_memory();
    hwaddr reg_base = DR_REG_EMAC_BASE;
    hwaddr desc_base = reg_base + 0x400;
    qemu_irq irq = qdev_get_gpio_in(DEVICE(&ss->intmatrix), ETS_ETH_MAC_INTR_SOURCE);

    DeviceState* open_eth_dev = qemu_create_nic_device("open_eth", true, NULL);
    if (!open_eth_dev) {
        return;
    }

    ss->eth = open_eth_dev;
    sbd = SYS_BUS_DEVICE(open_eth_dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_connect_irq(sbd, 0, irq);
    memory_region_add_subregion(sys_mem, reg_base, sysbus_mmio_get_region(sbd, 0));
    memory_region_add_subregion(sys_mem, desc_base, sysbus_mmio_get_region(sbd, 1));
}

static void esp32_machine_init_sd(Esp32SocState *ss)
{
    DriveInfo *dinfo = drive_get(IF_SD, 0, 0);
    if (dinfo) {
        DeviceState *card;

        card = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(dinfo),
                                &error_fatal);
        /* See the comment on not using sysbus-default in esp32_machine_init_i2c */
        DeviceState *sdmmc = DEVICE(&ss->sdmmc);
        SDBus* sd_bus = SD_BUS(qdev_get_child_bus(sdmmc, "sd-bus"));
        qdev_realize_and_unref(card, BUS(sd_bus), &error_fatal);
    }
}

static void esp32_machine_init(MachineState *machine)
{
    BlockBackend* blk = NULL;
    DriveInfo *dinfo = drive_get(IF_MTD, 0, 0);
    if (dinfo) {
        qemu_log("Adding SPI flash device\n");
        blk = blk_by_legacy_dinfo(dinfo);
    } else {
        qemu_log("Not initializing SPI Flash\n");
    }

    Esp32MachineState *ms = ESP32_MACHINE(machine);
    object_initialize_child(OBJECT(ms), "soc", &ms->esp32, TYPE_ESP32_SOC);
    Esp32SocState *ss = ESP32_SOC(&ms->esp32);

    if (blk) {
        ss->dport.flash_blk = blk;
    }
    qdev_prop_set_chr(DEVICE(ss), "serial0", serial_hd(0));
    qdev_prop_set_chr(DEVICE(ss), "serial1", serial_hd(1));
    qdev_prop_set_chr(DEVICE(ss), "serial2", serial_hd(2));
    if (machine->ram_size > 0) {
        qdev_prop_set_bit(DEVICE(&ss->dport), "has_psram", true);
    }

    qdev_realize(DEVICE(ss), NULL, &error_fatal);

    if (blk) {
        esp32_machine_init_spi_flash(ss, blk);
    }

    {
        Esp32MachineState *mach = ESP32_MACHINE(OBJECT(machine));
        /* Either general-purpose controller reaches the board's bus. Its pins
         * are one set of copper, and the GPIO matrix routes whichever
         * controller the firmware picked onto them: on one T-Beam, MeshCore
         * uses SPI2 and Zephyr SPI3. SPI0 and SPI1 are the flash's. */
        if (mach->radio_spi == 2) {
            ss->spi[3].spi = ss->spi[2].spi;
        } else if (mach->radio_spi == 3) {
            ss->spi[2].spi = ss->spi[3].spi;
        }
        if (mach->radio_bridge) {
            esp32_machine_init_radio(ss, mach->radio_bridge, mach->radio_spi,
                                     mach->radio_cs, mach->radio_nss,
                                     mach->radio_busy, mach->radio_dio1,
                                     mach->radio_fem);
        }
        esp32_machine_init_board(ss, mach);
    }

    if (machine->ram_size > 0) {
        esp32_machine_init_psram(ss, (uint32_t) (machine->ram_size / MiB));
    }

    esp32_machine_init_i2c(ss);

    esp32_machine_init_openeth(ss);

    esp32_machine_init_sd(ss);

    /* Need MMU initialized prior to ELF loading,
     * so that ELF gets loaded into virtual addresses
     */
    ss->cp_at_reset = ms->cp_at_reset;
    esp32_reset_core(ss, 0);

    const char *load_elf_filename = NULL;
    if (machine->firmware) {
        load_elf_filename = machine->firmware;
    }
    if (machine->kernel_filename) {
        qemu_log("Warning: both -bios and -kernel arguments specified. Only loading the the -kernel file.\n");
        load_elf_filename = machine->kernel_filename;
    }

    if (load_elf_filename) {
        uint64_t elf_entry;
        uint64_t elf_lowaddr;
        int size = load_elf(load_elf_filename, NULL,
                               translate_phys_addr, &ss->cpu[0],
                               &elf_entry, &elf_lowaddr,
                               NULL, NULL, 0, EM_XTENSA, 0, 0);
        if (size < 0) {
            error_report("Error: could not load ELF file '%s'", load_elf_filename);
            exit(1);
        }

        if (elf_entry != XCHAL_RESET_VECTOR_PADDR) {
            // Since ROM is empty when loading elf file AND
            // PC value is 0x40000400 after reset
            // need to jump to elf entry point to run a programm
            uint8_t p[4];
            memcpy(p, &elf_entry, 4);
            uint8_t boot[] = {
                0x06, 0x01, 0x00,       /* j    1 */
                0x00,                   /* .literal_position */
                p[0], p[1], p[2], p[3], /* .literal elf_entry */
                                        /* 1: */
                0x01, 0xff, 0xff,       /* l32r a0, elf_entry */
                0xa0, 0x00, 0x00,       /* jx   a0 */
            };
            // Write boot function to reset-vector address (0x40000400) of the CPU 0
            rom_add_blob_fixed_as("boot", boot, sizeof(boot), XCHAL_RESET_VECTOR_PADDR, CPU(&ss->cpu[0])->as);
            ss->cpu[0].env.pc = XCHAL_RESET_VECTOR_PADDR;
        }
    } else {
        char *rom_binary = qemu_find_file(QEMU_FILE_TYPE_BIOS, "esp32-v3-rom.bin");
        if (rom_binary == NULL) {
            error_report("Error: -bios argument not set, and ROM code binary not found (1)");
            exit(1);
        }

        int size = load_image_targphys_as(rom_binary, esp32_memmap[ESP32_MEMREGION_IROM].base, esp32_memmap[ESP32_MEMREGION_IROM].size, CPU(&ss->cpu[0])->as);
        if (size < 0) {
            error_report("Error: could not load ROM binary '%s'", rom_binary);
            exit(1);
        }
        g_free(rom_binary);

        rom_binary = qemu_find_file(QEMU_FILE_TYPE_BIOS, "esp32-v3-rom-app.bin");
        if (rom_binary == NULL) {
            error_report("Error: -bios argument not set, and ROM code binary not found (2)");
            exit(1);
        }

        size = load_image_targphys_as(rom_binary, esp32_memmap[ESP32_MEMREGION_IROM].base, esp32_memmap[ESP32_MEMREGION_IROM].size, CPU(&ss->cpu[1])->as);
        if (size < 0) {
            error_report("Error: could not load ROM binary '%s'", rom_binary);
            exit(1);
        }
        g_free(rom_binary);
    }
}

static ram_addr_t esp32_fixup_ram_size(ram_addr_t requested_size)
{
    ram_addr_t size;
    if (requested_size == 0) {
        size = 0;
    } else if (requested_size <= 2 * MiB) {
        size = 2 * MiB;
    } else if (requested_size <= 4 * MiB ) {
        size = 4 * MiB;
    } else {
        qemu_log("RAM size larger than 4 MB not supported\n");
        size = 4 * MiB;
    }
    return size;
}

/* Initialize machine type */
static void esp32_machine_class_init(ObjectClass *oc, void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    mc->desc = "Espressif ESP32 machine";
    /* The Bluetooth controller is played at HCI, by -device esp32-vhci. */
    machine_class_allow_dynamic_sysbus_dev(mc, TYPE_ESP32_VHCI);
    mc->init = esp32_machine_init;
    mc->max_cpus = 2;
    mc->default_cpus = 2;
    mc->default_ram_size = 0;
    mc->fixup_ram_size = esp32_fixup_ram_size;
}

static char *esp32_get_radio_bridge(Object *obj, Error **errp)
{
    return g_strdup(ESP32_MACHINE(obj)->radio_bridge);
}

static void esp32_set_radio_bridge(Object *obj, const char *value, Error **errp)
{
    Esp32MachineState *ms = ESP32_MACHINE(obj);
    g_free(ms->radio_bridge);
    ms->radio_bridge = g_strdup(value);
}

static char *esp32_get_panel_path(Object *obj, Error **errp)
{
    return g_strdup(ESP32_MACHINE(obj)->panel_path);
}

static void esp32_set_panel_path(Object *obj, const char *value, Error **errp)
{
    Esp32MachineState *ms = ESP32_MACHINE(obj);
    g_free(ms->panel_path);
    ms->panel_path = g_strdup(value);
}

static char *esp32_get_input_path(Object *obj, Error **errp)
{
    return g_strdup(ESP32_MACHINE(obj)->input_path);
}

static void esp32_set_input_path(Object *obj, const char *value, Error **errp)
{
    Esp32MachineState *ms = ESP32_MACHINE(obj);
    g_free(ms->input_path);
    ms->input_path = g_strdup(value);
}

static char *esp32_get_input_pins(Object *obj, Error **errp)
{
    return g_strdup(ESP32_MACHINE(obj)->input_pins);
}

static void esp32_set_input_pins(Object *obj, const char *value, Error **errp)
{
    Esp32MachineState *ms = ESP32_MACHINE(obj);
    g_free(ms->input_pins);
    ms->input_pins = g_strdup(value);
}

static bool esp32_get_cp_at_reset(Object *obj, Error **errp)
{
    return ESP32_MACHINE(obj)->cp_at_reset;
}

static void esp32_set_cp_at_reset(Object *obj, bool value, Error **errp)
{
    ESP32_MACHINE(obj)->cp_at_reset = value;
}

/* The board's options, named and described as the S3 machine's are. */
static void esp32_machine_board_props(Object *obj, Esp32MachineState *ms)
{
    static const struct {
        const char *name;
        size_t off;
        uint32_t init;
        const char *what;
    } u32[] = {
        { "panel-i2c", offsetof(Esp32MachineState, panel_i2c), 0,
          "which I2C controller the display is on (default 0)" },
        { "panel-addr", offsetof(Esp32MachineState, panel_addr), 0x3C,
          "the display's I2C address (default 0x3C)" },
        { "panel-offset", offsetof(Esp32MachineState, panel_offset), 0,
          "the first column the controller shows" },
        { "panel-cs", offsetof(Esp32MachineState, panel_cs), ESP32_RADIO_PIN_NONE,
          "GPIO selecting an SPI colour panel on the radio's bus (default none: I2C)" },
        { "panel-dc", offsetof(Esp32MachineState, panel_dc), ESP32_RADIO_PIN_NONE,
          "GPIO the SPI panel reads as data/command" },
        { "panel-w", offsetof(Esp32MachineState, panel_w), 0, "SPI panel width" },
        { "panel-h", offsetof(Esp32MachineState, panel_h), 0, "SPI panel height" },
        { "kbd-addr", offsetof(Esp32MachineState, kbd_addr), 0,
          "the keyboard's I2C address (default none)" },
        { "touch-addr", offsetof(Esp32MachineState, touch_addr), 0,
          "the touch panel's I2C address (default none)" },
        { "card-cs", offsetof(Esp32MachineState, card_cs), ESP32_RADIO_PIN_NONE,
          "GPIO selecting the card on the radio's SPI bus (default none)" },
        { "pmu-addr", offsetof(Esp32MachineState, pmu_addr), 0,
          "the power-management chip's I2C address (default none; 0x34 on a T-Beam)" },
        { "pmu-chip", offsetof(Esp32MachineState, pmu_chip), 192,
          "which one it is: 192 for an AXP192, 2101 for an AXP2101 (default 192)" },
    };
    for (size_t i = 0; i < ARRAY_SIZE(u32); i++) {
        uint32_t *v = (uint32_t *)((char *)ms + u32[i].off);
        *v = u32[i].init;
        object_property_add_uint32_ptr(obj, u32[i].name, v, OBJ_PROP_FLAG_READWRITE);
        object_property_set_description(obj, u32[i].name, u32[i].what);
    }
    object_property_add_str(obj, "panel-path", esp32_get_panel_path, esp32_set_panel_path);
    object_property_set_description(obj, "panel-path",
        "socket the display's frames are sent to (default none: no display)");
    object_property_add_str(obj, "input-path", esp32_get_input_path, esp32_set_input_path);
    object_property_set_description(obj, "input-path",
        "socket the buttons, keyboard and touch panel are driven through");
    object_property_add_str(obj, "input-pins", esp32_get_input_pins, esp32_set_input_pins);
    object_property_set_description(obj, "input-pins", "button pins");
    object_property_add_bool(obj, "cp-at-reset", esp32_get_cp_at_reset, esp32_set_cp_at_reset);
    object_property_set_description(obj, "cp-at-reset",
        "start the cores with their coprocessors on (default off)");
}

static void esp32_machine_instance_init(Object *obj)
{
    Esp32MachineState *ms = ESP32_MACHINE(obj);

    ms->radio_spi = 3;   /* VSPI, Arduino's default SPI on ESP32 */
    ms->radio_cs = 0;
    ms->radio_nss = 18;  /* Heltec V2 and friends; per board */
    ms->radio_busy = 35;
    /* No interrupt line unless the board says which pin. Wiring one that is
     * not there would raise an edge on a GPIO the firmware is using for
     * something else. */
    ms->radio_dio1 = ESP32_RADIO_PIN_NONE;
    ms->radio_fem = ESP32_RADIO_PIN_NONE;  /* most boards have no module */
    object_property_add_str(obj, "radio-bridge",
                            esp32_get_radio_bridge, esp32_set_radio_bridge);
    object_property_set_description(obj, "radio-bridge",
        "host:port of the RF engine this node's radio joins");
    object_property_add_uint32_ptr(obj, "radio-spi", &ms->radio_spi,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "radio-spi",
        "which SPI controller the radio is on (default 3, VSPI)");
    object_property_add_uint32_ptr(obj, "radio-cs", &ms->radio_cs,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "radio-cs",
        "chip select the radio answers on (default 0)");
    object_property_add_uint32_ptr(obj, "radio-nss", &ms->radio_nss,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "radio-nss",
        "GPIO the driver toggles as the radio's chip select (default 18)");
    object_property_add_uint32_ptr(obj, "radio-busy", &ms->radio_busy,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "radio-busy",
        "GPIO the radio drives as its BUSY line (default 35)");
    object_property_add_uint32_ptr(obj, "radio-dio1", &ms->radio_dio1,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "radio-dio1",
        "GPIO the radio drives as its DIO1 interrupt, which is the only way "
        "the firmware learns a packet arrived (default none)");
    object_property_add_uint32_ptr(obj, "radio-fem", &ms->radio_fem,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "radio-fem",
        "GPIO the firmware drives as the front-end module's transmit enable "
        "(default none; 13 is TXEN on a Generic E22)");
    esp32_machine_board_props(obj, ms);
}

static const TypeInfo esp32_info = {
    .name = TYPE_ESP32_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(Esp32MachineState),
    .instance_init = esp32_machine_instance_init,
    .class_init = esp32_machine_class_init,
};

static void esp32_machine_type_init(void)
{
    type_register_static(&esp32_info);
}

type_init(esp32_machine_type_init);
