/*
 * The ESP32 Bluetooth controller, as far as the host stack can see it: the calls
 * the host makes into Espressif's controller, answered here instead and
 * carried to the esp32-vhci device as HCI packets. QEMU sends the board's
 * calls to these entry points in place of the controller's own, which drive
 * radio hardware nothing models.
 *
 * Assembled once with Espressif's toolchain (mkstub.sh) into stub.h, so
 * building QEMU needs no Xtensa toolchain. Windowed ABI throughout: each
 * entry point is reached by the board's own call8, so it starts with entry.
 */
        .set    REG_STATUS, 0x00
        .set    REG_CB, 0x04
        .set    REG_TX_PTR, 0x08
        .set    REG_TX_LEN, 0x0c
        .set    REG_RX_LEN, 0x10
        .set    REG_RX_ACK, 0x14
        .set    REG_TASK_CREATE, 0x18
        .set    REG_TASK_DELAY, 0x1c
        .set    REG_RX_BUF, 0x20
        .set    REG_TASK_STARTED, 0x28
        .set    REG_TASK_STACK, 0x2c
        .set    REG_TASK_PRIO, 0x30
        .set    REG_TASK_WAIT, 0x34
        .set    REG_SENT, 0x38
        .set    REG_TX_POWER, 0x3c
        .set    REG_OSI, 0x40
        .set    REG_SEM, 0x44
        .set    REG_SEM_CREATE, 0x48
        .set    REG_SEM_TAKE, 0x4c

        .section .text
        .literal_position
        .literal .Lregs, 0x40F01000
        .literal .Lname, name

        .align  4
        .global vhci_controller_init
vhci_controller_init:                   /* esp_err_t (esp_bt_controller_config_t *) */
        entry   a1, 32
        l32r    a8, .Lregs
        l32i    a9, a8, REG_STATUS
        bnez    a9, 1f
        movi    a9, 1                   /* ESP_BT_CONTROLLER_STATUS_INITED */
        s32i    a9, a8, REG_STATUS
1:      movi    a2, 0
        retw

        .align  4
        .global vhci_controller_deinit
vhci_controller_deinit:
        entry   a1, 32
        l32r    a8, .Lregs
        movi    a9, 0
        s32i    a9, a8, REG_STATUS
        movi    a2, 0
        retw

        .align  4
        .global vhci_controller_get_status
vhci_controller_get_status:
        entry   a1, 32
        l32r    a8, .Lregs
        l32i    a2, a8, REG_STATUS
        retw

        .align  4
        .global vhci_controller_disable
vhci_controller_disable:
        entry   a1, 32
        l32r    a8, .Lregs
        movi    a9, 1
        s32i    a9, a8, REG_STATUS
        movi    a2, 0
        retw

        .align  4
        .global vhci_controller_enable  /* esp_err_t (esp_bt_mode_t) */
vhci_controller_enable:
        entry   a1, 48
        l32r    a8, .Lregs
        l32i    a9, a8, REG_STATUS
        movi    a10, 2                  /* ESP_BT_CONTROLLER_STATUS_ENABLED */
        beq     a9, a10, 2f
        s32i    a10, a8, REG_STATUS
        /* Its own task, as the real controller has, so packets reach the
         * host from a task and never from an interrupt. Created once. */
        l32i    a9, a8, REG_TASK_STARTED
        bnez    a9, 2f
        movi    a9, 1
        s32i    a9, a8, REG_TASK_STARTED
        l32i    a12, a8, REG_TASK_STACK
        l32i    a14, a8, REG_TASK_PRIO
        l32i    a8, a8, REG_TASK_CREATE
        movi    a9, 0x7fffffff          /* tskNO_AFFINITY, the seventh argument */
        s32i    a9, a1, 0
        movi    a10, vhci_pump
        l32r    a11, .Lname
        movi    a13, 0
        addi    a15, a1, 4              /* the new task's handle, which some ports write unasked */
        callx8  a8
2:      movi    a2, 0
        retw

        .align  4
        .global vhci_host_check_send_available
vhci_host_check_send_available:
        entry   a1, 32
        movi    a2, 1
        retw

        .align  4
        .global vhci_host_send_packet   /* void (uint8_t *data, uint16_t len) */
vhci_host_send_packet:
        entry   a1, 32
        l32r    a8, .Lregs
        s32i    a2, a8, REG_TX_PTR
        extui   a3, a3, 0, 16
        memw
        s32i    a3, a8, REG_TX_LEN
        memw
        retw

        .align  4
        .global vhci_host_register_callback
vhci_host_register_callback:            /* esp_err_t (const esp_vhci_host_callback_t *) */
        entry   a1, 32
        l32r    a8, .Lregs
        s32i    a2, a8, REG_CB
        movi    a2, 0
        retw

        /* The transmit power goes straight to the controller rather than over
         * HCI. There is no air to send into, so it is only remembered. */
        .align  4
        .global vhci_tx_power_set       /* esp_err_t (type, level) */
vhci_tx_power_set:
        entry   a1, 32
        l32r    a8, .Lregs
        s32i    a3, a8, REG_TX_POWER
        movi    a2, 0
        retw

        .align  4
        .global vhci_tx_power_get       /* esp_power_level_t (type) */
vhci_tx_power_get:
        entry   a1, 32
        l32r    a8, .Lregs
        l32i    a2, a8, REG_TX_POWER
        retw

        /* A framework that drives the controller's own calls, below ESP-IDF's
         * wrappers for them, gives it a table of operating system calls
         * first. The device reads the task and semaphore calls out of it. */
        .align  4
        .global vhci_osi_register       /* int (const osi_funcs_t *) */
vhci_osi_register:
        entry   a1, 32
        l32r    a8, .Lregs
        s32i    a2, a8, REG_OSI
        memw
        movi    a2, 0
        retw

        /* The controller's settings that mean nothing without its radio. */
        .align  4
        .global vhci_nothing            /* void (...) */
vhci_nothing:
        entry   a1, 32
        retw

        .align  4
        .global vhci_yes                /* bool (...) */
vhci_yes:
        entry   a1, 32
        movi    a2, 1
        retw

        /* That table has no sleep, so the task waits on a semaphore nobody
         * gives. */
        .align  4
        .global vhci_sem_delay          /* void (uint32_t ticks) */
vhci_sem_delay:
        entry   a1, 32
        l32r    a8, .Lregs
        l32i    a10, a8, REG_SEM
        bnez    a10, 7f
        l32i    a9, a8, REG_SEM_CREATE
        movi    a10, 1
        movi    a11, 0
        callx8  a9
        l32r    a8, .Lregs
        s32i    a10, a8, REG_SEM
7:      l32i    a9, a8, REG_SEM_TAKE
        mov     a11, a2
        callx8  a9
        retw

        .align  4
        .global vhci_pump
vhci_pump:                              /* the controller's task: deliver, then sleep */
        entry   a1, 32
3:      l32r    a8, .Lregs
        l32i    a11, a8, REG_SENT       /* a packet taken since last asked */
        beqz    a11, 6f
        l32i    a9, a8, REG_CB
        beqz    a9, 6f
        l32i    a9, a9, 0               /* notify_host_send_available() */
        beqz    a9, 6f
        callx8  a9
6:      l32r    a8, .Lregs
        l32i    a11, a8, REG_RX_LEN
        beqz    a11, 5f
        l32i    a9, a8, REG_CB
        beqz    a9, 4f
        l32i    a12, a9, 4              /* notify_host_recv(data, len) */
        beqz    a12, 4f
        l32i    a10, a8, REG_RX_BUF
        callx8  a12
4:      l32r    a8, .Lregs
        movi    a9, 1
        s32i    a9, a8, REG_RX_ACK
        memw
        j       3b
5:      l32i    a10, a8, REG_TASK_WAIT
        movi    a11, 0                  /* the high half, where a tick count is 64 bits */
        l32i    a8, a8, REG_TASK_DELAY
        callx8  a8
        j       3b

        .section .rodata
name:   .asciz  "btController"
