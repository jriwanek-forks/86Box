/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Intel EEPro/100 (i8255x) 10/100 Ethernet NIC emulation.
 *
 *          Based on the QEMU eepro100 implementation and the Intel
 *          8255x 10/100 Mbps Ethernet Controller Open Source Software
 *          Developer Manual.
 *
 * Authors: Stefan Weil (QEMU original),
 *          Cacodemon345 (86Box port),
 *
 *          Copyright 2006-2024 QEMU contributors.
 *          Copyright 2024 Cacodemon345.
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/timer.h>
#include <86box/pci.h>
#include <86box/random.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/dma.h>
#include <86box/device.h>
#include <86box/thread.h>
#include <86box/network.h>
#include <86box/nmc93cxx.h>
#include <86box/nvr.h>
#include "cpu.h"
#include <86box/plat_unused.h>
#include <86box/bswap.h>

/* Debug logging */
#ifdef ENABLE_EEPRO100_LOG
int eepro100_do_log = ENABLE_EEPRO100_LOG;

static void
eepro100_log(const char *fmt, ...)
{
    va_list ap;
    if (eepro100_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define eepro100_log(fmt, ...)
#endif

/* Sizes */
#define PCI_MEM_SIZE   4096     /* 4 KiB MMIO */
#define PCI_IO_SIZE    64       /* 64-byte I/O */
#define PCI_FLASH_SIZE 0x20000  /* 128 KiB Flash (stub) */
#define MAX_ETH_FRAME_SIZE 1514
#define EEPROM_SIZE    64

/* Ethernet constants */
#define ETH_ALEN       6

/* PCI Device IDs */
#define PCI_VENDOR_ID_INTEL       0x8086
#define PCI_DEVICE_ID_INTEL_82557 0x1229
#define PCI_DEVICE_ID_INTEL_82551IT 0x1209
#define PCI_DEVICE_ID_INTEL_82801 0x2449

/* BITS helper */
#define BITS(n, m) (((0xffffffffU << (31 - n)) >> (31 - n + m)) << m)
#define BIT_(n) (1U << (n))

/*
 * ========================================================================
 *  CU/RU command definitions
 * ========================================================================
 */
#define CU_NOP       0x0000
#define CU_START     0x0010
#define CU_RESUME    0x0020
#define CU_STATSADDR 0x0040
#define CU_SHOWSTATS 0x0050
#define CU_CMD_BASE  0x0060
#define CU_DUMPSTATS 0x0070
#define CU_SRESUME   0x00A0

#define RU_NOP       0x0000
#define RX_START     0x0001
#define RX_RESUME    0x0002
#define RU_ABORT     0x0004
#define RX_ADDR_LOAD 0x0006
#define RX_RESUMENR  0x0007
#define INT_MASK     0x0100
#define DRVR_INT     0x0200

/*
 * ========================================================================
 *  SCB register offsets
 * ========================================================================
 */
typedef enum {
    SCBStatus   = 0,
    SCBAck      = 1,
    SCBCmd      = 2,
    SCBIntmask  = 3,
    SCBPointer  = 4,
    SCBPort     = 8,
    SCBflash    = 12,
    SCBeeprom   = 14,
    SCBCtrlMDI  = 16,
    SCBEarlyRx  = 20,
    SCBFlow     = 24,
    SCBpmdr     = 27,
    SCBgctrl    = 28,
    SCBgstat    = 29,
} E100RegisterOffset;

/*
 * ========================================================================
 *  Command block types
 * ========================================================================
 */
enum commands {
    CmdNOp = 0,
    CmdIASetup = 1,
    CmdConfigure = 2,
    CmdMulticastList = 3,
    CmdTx = 4,
    CmdTDR = 5,
    CmdDump = 6,
    CmdDiagnose = 7,
    CmdSuspend = 0x4000,
    CmdIntr = 0x2000,
    CmdTxFlex = 0x0008,
};

/* Command block bit definitions */
#define COMMAND_EL  BIT_(15)
#define COMMAND_S   BIT_(14)
#define COMMAND_I   BIT_(13)
#define COMMAND_NC  BIT_(4)
#define COMMAND_SF  BIT_(3)
#define COMMAND_CMD BITS(2, 0)

/* Status bits */
#define STATUS_C    BIT_(15)
#define STATUS_OK   BIT_(13)

/*
 * ========================================================================
 *  CU/RU state
 * ========================================================================
 */
typedef enum {
    cu_idle = 0,
    cu_suspended = 1,
    cu_active = 2,
} cu_state_t;

typedef enum {
    ru_idle = 0,
    ru_suspended = 1,
    ru_no_resources = 2,
    ru_ready = 4
} ru_state_t;

/*
 * ========================================================================
 *  Statistics block
 * ========================================================================
 */
typedef struct {
    uint32_t tx_good_frames, tx_max_collisions, tx_late_collisions,
             tx_underruns, tx_lost_crs, tx_deferred, tx_single_collisions,
             tx_multiple_collisions, tx_total_collisions;
    uint32_t rx_good_frames, rx_crc_errors, rx_alignment_errors,
             rx_resource_errors, rx_overrun_errors, rx_cdt_errors,
             rx_short_frame_errors;
    uint32_t fc_xmt_pause, fc_rcv_pause, fc_rcv_unsupported;
    uint16_t xmt_tco_frames, rcv_tco_frames;
    uint32_t reserved[4];
} eepro100_stats_t;

/*
 * ========================================================================
 *  TX/RX descriptor structures
 * ========================================================================
 */
typedef struct {
    uint16_t status;
    uint16_t command;
    uint32_t link;
    uint32_t tbd_array_addr;
    uint16_t tcb_bytes;
    uint8_t  tx_threshold;
    uint8_t  tbd_count;
} eepro100_tx_t;

typedef struct {
    int16_t  status;
    uint16_t command;
    uint32_t link;
    uint32_t rx_buf_addr;
    uint16_t count;
    uint16_t size;
} eepro100_rx_t;

/* SCB acknowledge bits */
enum scb_stat_ack {
    stat_ack_not_ours  = 0x00,
    stat_ack_sw_gen    = 0x04,
    stat_ack_rnr       = 0x10,
    stat_ack_cu_idle   = 0x20,
    stat_ack_frame_rx  = 0x40,
    stat_ack_cu_cmd_done = 0x80,
    stat_ack_not_present = 0xFF,
};

/* EEPROM word offsets */
enum eeprom_offsets {
    EEPROM_CNFG_MDIX = 0x03,
    EEPROM_ID        = 0x05,
    EEPROM_PHY_ID    = 0x06,
};

/* EEPROM ID flags */
#define EEPROM_ID_VALID  BIT_(14)

/* Port commands */
#define PORT_SOFTWARE_RESET  0
#define PORT_SELFTEST        1
#define PORT_SELECTIVE_RESET 2
#define PORT_DUMP            3
#define PORT_SELECTION_MASK  3

/* EEPROM serial interface bits */
#define EEPROM_CS  0x02
#define EEPROM_SK  0x01
#define EEPROM_DI  0x04
#define EEPROM_DO  0x08

/*
 * ========================================================================
 *  Device variant info
 * ========================================================================
 */
typedef struct {
    const char *name;
    const char *internal_name;
    uint16_t    device_id;
    uint8_t     revision;
    uint32_t    device;
    uint8_t     stats_size;
    bool        has_extended_tcb_support;
    bool        power_management;
} EEPRO100DeviceInfo;

#define i82557B  0x82557b
#define i82557C  0x82557c
#define i82558B  0x82558b
#define i82559C  0x82559c
#define i82559ER 0x82559e
#define i82801   0x82801

static const EEPRO100DeviceInfo eepro100_variants[] = {
    {
        .name          = "Intel i82557B EEPro/100",
        .internal_name = "i82557b",
        .device_id     = PCI_DEVICE_ID_INTEL_82557,
        .revision      = 0x02,
        .device        = i82557B,
        .stats_size    = 64,
        .has_extended_tcb_support = false,
        .power_management = false,
    },
    {
        .name          = "Intel i82558B EEPro/100+",
        .internal_name = "i82558b",
        .device_id     = PCI_DEVICE_ID_INTEL_82557,
        .revision      = 0x05,
        .device        = i82558B,
        .stats_size    = 76,
        .has_extended_tcb_support = true,
        .power_management = true,
    },
    {
        .name          = "Intel i82559C EEPro/100+",
        .internal_name = "i82559c",
        .device_id     = PCI_DEVICE_ID_INTEL_82557,
        .revision      = 0x0C,
        .device        = i82559C,
        .stats_size    = 80,
        .has_extended_tcb_support = true,
        .power_management = true,
    },
    {
        .name          = "Intel i82559ER EEPro/100+",
        .internal_name = "i82559er",
        .device_id     = PCI_DEVICE_ID_INTEL_82551IT,
        .revision      = 0x09,
        .device        = i82559ER,
        .stats_size    = 80,
        .has_extended_tcb_support = true,
        .power_management = true,
    },
    {
        .name          = "Intel i82801 (ICH) Ethernet",
        .internal_name = "i82801",
        .device_id     = PCI_DEVICE_ID_INTEL_82801,
        .revision      = 0x03,
        .device        = i82801,
        .stats_size    = 80,
        .has_extended_tcb_support = true,
        .power_management = true,
    },
};

#define EEPRO100_NUM_VARIANTS (sizeof(eepro100_variants) / sizeof(eepro100_variants[0]))

/*
 * ========================================================================
 *  Default MDI (PHY) register values
 * ========================================================================
 */
static const uint16_t eepro100_mdi_default[32] = {
    0x3000, 0x780D, 0x02A8, 0x0154, 0x05E1, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0003, 0x0000, 0x0001, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
};

/* Readonly mask for MDI registers */
static const uint16_t eepro100_mdi_mask[32] = {
    0x0000, 0xFFFF, 0xFFFF, 0xFFFF, 0xC01F, 0xFFFF, 0xFFFF, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0FFF, 0x0000, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
};

/*
 * ========================================================================
 *  Device state
 * ========================================================================
 */
typedef struct EEPRO100State {
    /* PCI */
    uint8_t       pci_conf[256];
    uint8_t       pci_slot;
    int           irq_state;
    mem_mapping_t bar_mem;
    uint32_t      mem_base;
    uint16_t      io_base;

    /* Device variant */
    int           variant;
    int           inst;

    /* Multicast hash register */
    uint8_t       mult[8];

    /* Network */
    netcard_t    *nic;
    uint8_t       mac_addr[6];

    /* SCB stat/ack */
    uint8_t       scb_stat;
    uint8_t       int_stat;

    /* MDI/PHY registers */
    uint16_t      mdimem[32];

    /* EEPROM */
    nmc93cxx_eeprom_t *eeprom;

    /* Device config */
    uint32_t      device;

    /* CU state */
    uint32_t      cu_base;
    uint32_t      cu_offset;

    /* RU state */
    uint32_t      ru_base;
    uint32_t      ru_offset;

    /* Statistics dump address */
    uint32_t      statsaddr;

    /* Current command block */
    eepro100_tx_t tx;
    uint32_t      cb_address;

    /* Statistical counters */
    eepro100_stats_t statistics;

    /* CSR memory (byte-addressable) */
    uint8_t       mem[PCI_MEM_SIZE] __attribute__((aligned(8)));

    /* Configuration bytes */
    uint8_t       configuration[22];

    /* Per-variant settings */
    uint16_t      stats_size;
    bool          has_extended_tcb_support;
} EEPRO100State;

/*
 * ========================================================================
 *  Forward declarations
 * ========================================================================
 */
static int eepro100_do_receive(void *priv, uint8_t *buf, int size);

static const EEPRO100DeviceInfo *
eepro100_get_info(const EEPRO100State *s)
{
    return &eepro100_variants[s->variant];
}

/*
 * ========================================================================
 *  Helper: read/write CSR registers in LE
 * ========================================================================
 */
static inline uint16_t
e100_read_reg2(EEPRO100State *s, int addr)
{
    return (uint16_t)(s->mem[addr] | (s->mem[addr + 1] << 8));
}

static inline uint32_t
e100_read_reg4(EEPRO100State *s, int addr)
{
    return (uint32_t)s->mem[addr] |
           ((uint32_t)s->mem[addr + 1] << 8) |
           ((uint32_t)s->mem[addr + 2] << 16) |
           ((uint32_t)s->mem[addr + 3] << 24);
}

static inline void
e100_write_reg2(EEPRO100State *s, int addr, uint16_t val)
{
    s->mem[addr]     = (uint8_t)(val);
    s->mem[addr + 1] = (uint8_t)(val >> 8);
}

static inline void
e100_write_reg4(EEPRO100State *s, int addr, uint32_t val)
{
    s->mem[addr]     = (uint8_t)(val);
    s->mem[addr + 1] = (uint8_t)(val >> 8);
    s->mem[addr + 2] = (uint8_t)(val >> 16);
    s->mem[addr + 3] = (uint8_t)(val >> 24);
}

/*
 * ========================================================================
 *  CU/RU state management
 * ========================================================================
 */
static inline cu_state_t
get_cu_state(EEPRO100State *s)
{
    return (cu_state_t)((s->mem[SCBStatus] & BITS(7, 6)) >> 6);
}

static inline void
set_cu_state(EEPRO100State *s, cu_state_t state)
{
    s->mem[SCBStatus] = (s->mem[SCBStatus] & ~BITS(7, 6)) | (state << 6);
}

static inline ru_state_t
get_ru_state(EEPRO100State *s)
{
    return (ru_state_t)((s->mem[SCBStatus] & BITS(5, 2)) >> 2);
}

static inline void
set_ru_state(EEPRO100State *s, ru_state_t state)
{
    s->mem[SCBStatus] = (s->mem[SCBStatus] & ~BITS(5, 2)) | (state << 2);
}

/*
 * ========================================================================
 *  Interrupt handling
 * ========================================================================
 */
static void
eepro100_disable_interrupt(EEPRO100State *s)
{
    if (s->int_stat) {
        pci_clear_irq(s->pci_slot, PCI_INTA, &s->irq_state);
        s->int_stat = 0;
    }
}

static void
eepro100_enable_interrupt(EEPRO100State *s)
{
    if (!s->int_stat) {
        pci_set_irq(s->pci_slot, PCI_INTA, &s->irq_state);
        s->int_stat = 1;
    }
}

static void
eepro100_acknowledge(EEPRO100State *s)
{
    s->scb_stat &= ~s->mem[SCBAck];
    s->mem[SCBAck] = s->scb_stat;
    if (s->scb_stat == 0)
        eepro100_disable_interrupt(s);
}

static void
eepro100_interrupt(EEPRO100State *s, uint8_t status)
{
    uint8_t mask = ~s->mem[SCBIntmask];
    s->mem[SCBAck] |= status;
    status = s->scb_stat = s->mem[SCBAck];
    status &= (mask | 0x0F);
    if (status && (mask & 0x01)) {
        eepro100_enable_interrupt(s);
    } else if (s->int_stat) {
        eepro100_disable_interrupt(s);
    }
}

static void eepro100_cx_interrupt(EEPRO100State *s) { eepro100_interrupt(s, 0x80); }
static void eepro100_cna_interrupt(EEPRO100State *s) { eepro100_interrupt(s, 0x20); }
static void eepro100_fr_interrupt(EEPRO100State *s) { eepro100_interrupt(s, 0x40); }
static void eepro100_rnr_interrupt(EEPRO100State *s) { eepro100_interrupt(s, 0x10); }
static void eepro100_mdi_interrupt(EEPRO100State *s) { eepro100_interrupt(s, 0x08); }
static void eepro100_swi_interrupt(EEPRO100State *s) { eepro100_interrupt(s, 0x04); }

/*
 * ========================================================================
 *  Statistics dump
 * ========================================================================
 */
static void
eepro100_dump_statistics(EEPRO100State *s)
{
    if (!s->statsaddr)
        return;

    dma_bm_write(s->statsaddr, (uint8_t *) &s->statistics, s->stats_size, 4);

    /* Write specific values in LE */
    uint32_t val;

    val = htole32(s->statistics.tx_good_frames);
    dma_bm_write(s->statsaddr + 0, (uint8_t *) &val, 4, 4);

    val = htole32(s->statistics.rx_good_frames);
    dma_bm_write(s->statsaddr + 36, (uint8_t *) &val, 4, 4);

    val = htole32(s->statistics.rx_resource_errors);
    dma_bm_write(s->statsaddr + 48, (uint8_t *) &val, 4, 4);

    val = htole32(s->statistics.rx_short_frame_errors);
    dma_bm_write(s->statsaddr + 60, (uint8_t *) &val, 4, 4);
}

/*
 * ========================================================================
 *  TX path
 * ========================================================================
 */
static void
eepro100_read_cb(EEPRO100State *s)
{
    dma_bm_read(s->cb_address, (uint8_t *) &s->tx, sizeof(s->tx), 1);
    s->tx.status      = le16toh(s->tx.status);
    s->tx.command      = le16toh(s->tx.command);
    s->tx.link         = le32toh(s->tx.link);
    s->tx.tbd_array_addr = le32toh(s->tx.tbd_array_addr);
    s->tx.tcb_bytes    = le16toh(s->tx.tcb_bytes);
}

static void
eepro100_tx_command(EEPRO100State *s)
{
    uint32_t tbd_array = s->tx.tbd_array_addr;
    uint16_t tcb_bytes = s->tx.tcb_bytes & 0x3FFF;
    uint8_t  buf[2600];
    uint16_t size = 0;
    uint32_t tbd_address = s->cb_address + 0x10;

    if (tcb_bytes > 2600)
        tcb_bytes = 2600;

    /* Simplified mode: data follows the TCB directly */
    while (size < tcb_bytes) {
        dma_bm_read(tbd_address, &buf[size], tcb_bytes - size, 1);
        size += (tcb_bytes - size);
    }

    if (tbd_array == 0xFFFFFFFF) {
        /* Simplified mode: already handled above */
    } else {
        /* Flexible mode: walk the TBD array */
        uint8_t tbd_count = 0;
        uint32_t tx_buf_addr;
        uint16_t tx_buf_size;
        uint16_t tx_buf_el;

        if (s->has_extended_tcb_support && !(s->configuration[6] & BIT_(4))) {
            /* Extended Flexible TCB: first 2 TBDs inline */
            for (; tbd_count < 2; tbd_count++) {
                dma_bm_read(tbd_address, (uint8_t *) &tx_buf_addr, 4, 4);
                dma_bm_read(tbd_address + 4, (uint8_t *) &tx_buf_size, 2, 2);
                dma_bm_read(tbd_address + 6, (uint8_t *) &tx_buf_el, 2, 2);
                tx_buf_addr = le32toh(tx_buf_addr);
                tx_buf_size = le16toh(tx_buf_size);
                tx_buf_el   = le16toh(tx_buf_el);
                tbd_address += 8;
                if (tx_buf_size > sizeof(buf) - size)
                    tx_buf_size = (uint16_t)(sizeof(buf) - size);
                dma_bm_read(tx_buf_addr, &buf[size], tx_buf_size, 1);
                size += tx_buf_size;
                if (tx_buf_el & 1)
                    break;
            }
        }

        tbd_address = tbd_array;
        for (; tbd_count < s->tx.tbd_count; tbd_count++) {
            dma_bm_read(tbd_address, (uint8_t *) &tx_buf_addr, 4, 4);
            dma_bm_read(tbd_address + 4, (uint8_t *) &tx_buf_size, 2, 2);
            dma_bm_read(tbd_address + 6, (uint8_t *) &tx_buf_el, 2, 2);
            tx_buf_addr = le32toh(tx_buf_addr);
            tx_buf_size = le16toh(tx_buf_size);
            tx_buf_el   = le16toh(tx_buf_el);
            tbd_address += 8;
            if (tx_buf_size > sizeof(buf) - size)
                tx_buf_size = (uint16_t)(sizeof(buf) - size);
            dma_bm_read(tx_buf_addr, &buf[size], tx_buf_size, 1);
            size += tx_buf_size;
            if (tx_buf_el & 1)
                break;
        }
    }

    network_tx(s->nic, buf, size);
    s->statistics.tx_good_frames++;
}

/*
 * ========================================================================
 *  Multicast setup
 * ========================================================================
 */
static uint32_t
eepro100_crc32_le(const uint8_t *p, int len)
{
    uint32_t crc = 0xFFFFFFFF;
    for (int i = 0; i < len; i++) {
        uint8_t b = p[i];
        for (int j = 0; j < 8; j++) {
            int carry = (crc & 1) ^ (b & 1);
            crc >>= 1;
            b >>= 1;
            if (carry)
                crc ^= 0xEDB88320;
        }
    }
    return crc;
}

static void
eepro100_set_multicast_list(EEPRO100State *s)
{
    uint16_t multicast_count = s->tx.tbd_array_addr & BITS(13, 0);
    memset(s->mult, 0, sizeof(s->mult));
    for (uint16_t i = 0; i < multicast_count; i += 6) {
        uint8_t mcast_addr[6];
        dma_bm_read(s->cb_address + 10 + i, mcast_addr, 6, 1);
        unsigned mcast_idx = (eepro100_crc32_le(mcast_addr, ETH_ALEN) & BITS(7, 2)) >> 2;
        if (mcast_idx < 64)
            s->mult[mcast_idx >> 3] |= (1 << (mcast_idx & 7));
    }
}

/*
 * ========================================================================
 *  CU command processing
 * ========================================================================
 */
static void
eepro100_action_command(EEPRO100State *s)
{
    unsigned max_loop_count = 16;

    for (;;) {
        bool bit_el, bit_s, bit_i;
        uint16_t ok_status = STATUS_OK;

        s->cb_address = s->cu_base + s->cu_offset;
        eepro100_read_cb(s);
        bit_el = (s->tx.command & COMMAND_EL) != 0;
        bit_s  = (s->tx.command & COMMAND_S) != 0;
        bit_i  = (s->tx.command & COMMAND_I) != 0;

        if (max_loop_count-- == 0)
            break;

        s->cu_offset = s->tx.link;

        switch (s->tx.command & COMMAND_CMD) {
            case CmdNOp:
                break;

            case CmdIASetup:
                dma_bm_read(s->cb_address + 8, s->mac_addr, 6, 1);
                break;

            case CmdConfigure:
                dma_bm_read(s->cb_address + 8, s->configuration, sizeof(s->configuration), 1);
                if (s->configuration[20] & BIT_(6)) {
                    eepro100_log("EEPRO100: Multiple IA bit set\n");
                }
                break;

            case CmdMulticastList:
                eepro100_set_multicast_list(s);
                break;

            case CmdTx:
                if (s->tx.command & COMMAND_NC) {
                    ok_status = 0;
                    break;
                }
                eepro100_tx_command(s);
                break;

            case CmdTDR:
                /* Microcode load - ignored */
                break;

            case CmdDiagnose:
                s->tx.status = 0;
                break;

            default:
                ok_status = 0;
                break;
        }

        /* Write back status */
        uint16_t wb_status = htole16(s->tx.status | ok_status | STATUS_C);
        dma_bm_write(s->cb_address, (uint8_t *) &wb_status, 2, 2);

        if (bit_i)
            eepro100_cx_interrupt(s);

        if (bit_el) {
            set_cu_state(s, cu_idle);
            eepro100_cna_interrupt(s);
            break;
        } else if (bit_s) {
            set_cu_state(s, cu_suspended);
            eepro100_cna_interrupt(s);
            break;
        }
    }
}

static void
eepro100_cu_command(EEPRO100State *s, uint8_t val)
{
    switch (val) {
        case CU_NOP:
            break;

        case CU_START:
            set_cu_state(s, cu_active);
            s->cu_offset = e100_read_reg4(s, SCBPointer);
            eepro100_action_command(s);
            break;

        case CU_RESUME:
            if (get_cu_state(s) == cu_suspended) {
                set_cu_state(s, cu_active);
                eepro100_action_command(s);
            }
            break;

        case CU_STATSADDR:
            s->statsaddr = e100_read_reg4(s, SCBPointer);
            s->statsaddr &= ~3u;
            break;

        case CU_SHOWSTATS: {
            eepro100_dump_statistics(s);
            uint32_t marker = htole32(0xA005);
            dma_bm_write(s->statsaddr + s->stats_size, (uint8_t *) &marker, 4, 4);
            break;
        }

        case CU_CMD_BASE:
            s->cu_base = e100_read_reg4(s, SCBPointer);
            break;

        case CU_DUMPSTATS: {
            eepro100_dump_statistics(s);
            uint32_t marker = htole32(0xA007);
            dma_bm_write(s->statsaddr + s->stats_size, (uint8_t *) &marker, 4, 4);
            memset(&s->statistics, 0, sizeof(s->statistics));
            break;
        }

        case CU_SRESUME:
            /* Not implemented */
            break;

        default:
            break;
    }
}

/*
 * ========================================================================
 *  RU command processing
 * ========================================================================
 */
static void
eepro100_ru_command(EEPRO100State *s, uint8_t val)
{
    switch (val) {
        case RU_NOP:
            break;

        case RX_START:
            set_ru_state(s, ru_ready);
            s->ru_offset = e100_read_reg4(s, SCBPointer);
            break;

        case RX_RESUME:
            if (get_ru_state(s) == ru_suspended)
                set_ru_state(s, ru_ready);
            break;

        case RU_ABORT:
            if (get_ru_state(s) == ru_ready)
                eepro100_rnr_interrupt(s);
            set_ru_state(s, ru_idle);
            break;

        case RX_ADDR_LOAD:
            s->ru_base = e100_read_reg4(s, SCBPointer);
            break;

        default:
            break;
    }
}

static void
eepro100_write_command(EEPRO100State *s, uint8_t val)
{
    eepro100_ru_command(s, val & 0x0F);
    eepro100_cu_command(s, val & 0xF0);
    s->mem[SCBCmd] = 0;
}

/*
 * ========================================================================
 *  EEPROM serial interface
 * ========================================================================
 */
static uint16_t
eepro100_read_eeprom(EEPRO100State *s)
{
    uint16_t val = e100_read_reg2(s, SCBeeprom);
    if (nmc93cxx_eeprom_read(s->eeprom))
        val |= EEPROM_DO;
    else
        val &= ~EEPROM_DO;
    return val;
}

static void
eepro100_write_eeprom(EEPRO100State *s, uint8_t val)
{
    nmc93cxx_eeprom_write(s->eeprom,
                          !!(val & EEPROM_CS),
                          !!(val & EEPROM_SK),
                          !!(val & EEPROM_DI));
}

/*
 * ========================================================================
 *  MDI / PHY
 * ========================================================================
 */
static uint32_t
eepro100_read_mdi(EEPRO100State *s)
{
    uint32_t val = e100_read_reg4(s, SCBCtrlMDI);
    val |= BIT_(28); /* MDI ready */
    return val;
}

static void
eepro100_write_mdi(EEPRO100State *s)
{
    uint32_t val     = e100_read_reg4(s, SCBCtrlMDI);
    uint8_t  raiseint = (val & BIT_(29)) >> 29;
    uint8_t  opcode  = (val & BITS(27, 26)) >> 26;
    uint8_t  phy     = (val & BITS(25, 21)) >> 21;
    uint8_t  reg     = (val & BITS(20, 16)) >> 16;
    uint16_t data    = (val & BITS(15, 0));

    if (phy != 1) {
        data = 0;
    } else if (opcode != 1 && opcode != 2) {
        data = 0;
    } else if (reg > 6) {
        data = 0;
    } else {
        if (opcode == 1) {
            /* MDI write */
            switch (reg) {
                case 0: /* Control */
                    if (data & 0x8000) {
                        s->mdimem[0] = eepro100_mdi_default[0];
                        s->mdimem[1] = eepro100_mdi_default[1];
                        data = s->mdimem[reg];
                    } else {
                        data &= ~0x0200; /* Clear restart autoneg */
                    }
                    break;
                case 1: /* Status - readonly */
                    break;
                case 2: case 3: /* PHY ID - readonly */
                    break;
                default:
                    break;
            }
            s->mdimem[reg] = (s->mdimem[reg] & eepro100_mdi_mask[reg]) |
                             (data & ~eepro100_mdi_mask[reg]);
        } else {
            /* MDI read */
            switch (reg) {
                case 0: /* Control */
                    if (data & 0x8000) {
                        s->mdimem[0] = eepro100_mdi_default[0];
                        s->mdimem[1] = eepro100_mdi_default[1];
                    }
                    break;
                case 1: /* Status - set AN complete */
                    s->mdimem[reg] |= 0x0020;
                    break;
                case 5: /* ANLPAR */
                    s->mdimem[reg] = 0x41FE;
                    break;
                case 6: /* ANER */
                    s->mdimem[reg] = 0x0001;
                    break;
                default:
                    break;
            }
            data = s->mdimem[reg];
        }

        s->mem[SCBAck] |= 0x08;
        val |= BIT_(28);
        if (raiseint)
            eepro100_mdi_interrupt(s);
    }

    val = (val & 0xFFFF0000) | data;
    e100_write_reg4(s, SCBCtrlMDI, val);
}

/*
 * ========================================================================
 *  Port commands
 * ========================================================================
 */
static void eepro100_selective_reset(EEPRO100State *s);
static void eepro100_reset(void *priv);

static void
eepro100_write_port(EEPRO100State *s)
{
    uint32_t val = e100_read_reg4(s, SCBPort);
    uint32_t address = val & ~PORT_SELECTION_MASK;
    uint8_t  selection = val & PORT_SELECTION_MASK;

    switch (selection) {
        case PORT_SOFTWARE_RESET:
            eepro100_reset(s);
            break;

        case PORT_SELFTEST: {
            uint32_t data[2];
            dma_bm_read(address, (uint8_t *) data, sizeof(data), 4);
            data[0] = htole32(0xFFFFFFFF); /* signature */
            data[1] = htole32(0x00000000); /* result: passed */
            dma_bm_write(address, (uint8_t *) data, sizeof(data), 4);
            break;
        }

        case PORT_SELECTIVE_RESET:
            eepro100_selective_reset(s);
            break;

        default:
            break;
    }
}

/*
 * ========================================================================
 *  RX path
 * ========================================================================
 */
static int
eepro100_do_receive(void *priv, uint8_t *buf, int size_)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    size_t   size = (size_t) size_;
    uint16_t rfd_status = 0xA000;
    uint8_t  min_buf[60];
    static const uint8_t bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    /* Pad to minimum size */
    if (size < sizeof(min_buf)) {
        memcpy(min_buf, buf, size);
        memset(&min_buf[size], 0, sizeof(min_buf) - size);
        buf = min_buf;
        size = sizeof(min_buf);
    }

    /* Check CSMA disabled */
    if (s->configuration[8] & 0x80)
        return -1;

    /* Check max size */
    if (size > MAX_ETH_FRAME_SIZE + 4 && !(s->configuration[18] & BIT_(3)))
        return -1;

    /* Receive filtering */
    if (memcmp(buf, s->mac_addr, 6) == 0) {
        /* Unicast match */
    } else if (memcmp(buf, bcast, 6) == 0) {
        rfd_status |= 0x0002;
    } else if (buf[0] & 0x01) {
        /* Multicast */
        if (s->configuration[21] & BIT_(3)) {
            /* Multicast all */
        } else {
            unsigned mcast_idx = (eepro100_crc32_le(buf, ETH_ALEN) & BITS(7, 2)) >> 2;
            if (mcast_idx < 64 && (s->mult[mcast_idx >> 3] & (1 << (mcast_idx & 7)))) {
                /* Allowed by hash */
            } else if (s->configuration[15] & BIT_(0)) {
                rfd_status |= 0x0004; /* Promiscuous */
            } else {
                return -1;
            }
        }
        rfd_status |= 0x0002;
    } else if (s->configuration[15] & BIT_(0)) {
        rfd_status |= 0x0004; /* Promiscuous */
    } else if (s->configuration[20] & BIT_(6)) {
        /* Multiple IA: hash check */
        unsigned mcast_idx = eepro100_crc32_le(buf, ETH_ALEN) >> 26;
        if (mcast_idx < 64 && (s->mult[mcast_idx >> 3] & (1 << (mcast_idx & 7)))) {
            /* Accepted */
        } else {
            return -1;
        }
    } else {
        return (int) size;
    }

    if (get_ru_state(s) != ru_ready) {
        eepro100_rnr_interrupt(s);
        s->statistics.rx_resource_errors++;
        return -1;
    }

    eepro100_rx_t rx;
    dma_bm_read(s->ru_base + s->ru_offset, (uint8_t *) &rx, sizeof(rx), 1);
    uint16_t rfd_command = le16toh(rx.command);
    uint16_t rfd_size    = le16toh(rx.size);

    if (size > rfd_size)
        size = rfd_size;

    if (size < 64)
        rfd_status |= 0x0080;

    /* Write status */
    uint16_t ws;
    ws = htole16(rfd_status);
    dma_bm_write(s->ru_base + s->ru_offset + offsetof(eepro100_rx_t, status),
                 (uint8_t *) &ws, 2, 2);

    /* Write count */
    ws = htole16((uint16_t) size);
    dma_bm_write(s->ru_base + s->ru_offset + offsetof(eepro100_rx_t, count),
                 (uint8_t *) &ws, 2, 2);

    /* Write frame data after RFD header */
    dma_bm_write(s->ru_base + s->ru_offset + sizeof(eepro100_rx_t),
                 buf, (uint32_t) size, 1);

    s->statistics.rx_good_frames++;
    eepro100_fr_interrupt(s);

    s->ru_offset = le32toh(rx.link);

    if (rfd_command & COMMAND_EL) {
        set_ru_state(s, ru_no_resources);
        eepro100_rnr_interrupt(s);
    }
    if (rfd_command & COMMAND_S) {
        set_ru_state(s, ru_suspended);
    }

    return (int) size;
}

/*
 * ========================================================================
 *  SCB register read / write
 * ========================================================================
 */
static uint8_t
eepro100_scb_readb(EEPRO100State *s, uint32_t addr)
{
    uint8_t val = 0;
    if (addr < sizeof(s->mem))
        val = s->mem[addr];

    switch (addr) {
        case SCBStatus:
        case SCBAck:
        case SCBCmd:
        case SCBIntmask:
        case SCBPort + 3:
            break;
        case SCBeeprom:
            val = (uint8_t) eepro100_read_eeprom(s);
            break;
        case SCBCtrlMDI: case SCBCtrlMDI + 1:
        case SCBCtrlMDI + 2: case SCBCtrlMDI + 3:
            val = (uint8_t)(eepro100_read_mdi(s) >> (8 * (addr & 3)));
            break;
        case SCBpmdr:
            val = 0;
            break;
        case SCBgstat:
            val = 0x07; /* 100 Mbps full duplex, valid link */
            break;
        default:
            break;
    }
    return val;
}

static uint16_t
eepro100_scb_readw(EEPRO100State *s, uint32_t addr)
{
    uint16_t val = 0;
    if (addr <= sizeof(s->mem) - 2)
        val = e100_read_reg2(s, addr);

    switch (addr) {
        case SCBStatus:
        case SCBCmd:
            break;
        case SCBeeprom:
            val = eepro100_read_eeprom(s);
            break;
        case SCBCtrlMDI: case SCBCtrlMDI + 2:
            val = (uint16_t)(eepro100_read_mdi(s) >> (8 * (addr & 3)));
            break;
        default:
            break;
    }
    return val;
}

static uint32_t
eepro100_scb_readl(EEPRO100State *s, uint32_t addr)
{
    uint32_t val = 0;
    if (addr <= sizeof(s->mem) - 4)
        val = e100_read_reg4(s, addr);

    switch (addr) {
        case SCBStatus:
        case SCBPointer:
            break;
        case SCBPort:
            val = 0;
            break;
        case SCBflash:
            val = eepro100_read_eeprom(s);
            break;
        case SCBCtrlMDI:
            val = eepro100_read_mdi(s);
            break;
        default:
            break;
    }
    return val;
}

static void
eepro100_scb_writeb(EEPRO100State *s, uint32_t addr, uint8_t val)
{
    if (addr > SCBStatus && addr < sizeof(s->mem))
        s->mem[addr] = val;

    switch (addr) {
        case SCBStatus:
            break;
        case SCBAck:
            eepro100_acknowledge(s);
            break;
        case SCBCmd:
            eepro100_write_command(s, val);
            break;
        case SCBIntmask:
            if (val & BIT_(1))
                eepro100_swi_interrupt(s);
            eepro100_interrupt(s, 0);
            break;
        case SCBPort: case SCBPort + 1: case SCBPort + 2:
            break;
        case SCBPort + 3:
            eepro100_write_port(s);
            break;
        case SCBFlow: case SCBFlow + 1: case SCBFlow + 2:
        case SCBpmdr:
            break;
        case SCBeeprom:
            eepro100_write_eeprom(s, val);
            break;
        case SCBCtrlMDI: case SCBCtrlMDI + 1: case SCBCtrlMDI + 2:
            break;
        case SCBCtrlMDI + 3:
            eepro100_write_mdi(s);
            break;
        default:
            break;
    }
}

static void
eepro100_scb_writew(EEPRO100State *s, uint32_t addr, uint16_t val)
{
    if (addr > SCBStatus && addr <= sizeof(s->mem) - 2)
        e100_write_reg2(s, addr, val);

    switch (addr) {
        case SCBStatus:
            s->mem[SCBAck] = (uint8_t)(val >> 8);
            eepro100_acknowledge(s);
            break;
        case SCBCmd:
            eepro100_write_command(s, (uint8_t) val);
            eepro100_scb_writeb(s, SCBIntmask, (uint8_t)(val >> 8));
            break;
        case SCBPointer: case SCBPointer + 2:
            break;
        case SCBPort:
            break;
        case SCBPort + 2:
            eepro100_write_port(s);
            break;
        case SCBeeprom:
            eepro100_write_eeprom(s, (uint8_t) val);
            break;
        case SCBCtrlMDI:
            break;
        case SCBCtrlMDI + 2:
            eepro100_write_mdi(s);
            break;
        default:
            break;
    }
}

static void
eepro100_scb_writel(EEPRO100State *s, uint32_t addr, uint32_t val)
{
    if (addr < sizeof(s->mem) - 3)
        e100_write_reg4(s, addr, val);

    switch (addr) {
        case SCBPointer:
            break;
        case SCBPort:
            eepro100_write_port(s);
            break;
        case SCBflash:
            eepro100_write_eeprom(s, (uint8_t)(val >> 16));
            break;
        case SCBCtrlMDI:
            eepro100_write_mdi(s);
            break;
        default:
            break;
    }
}

/*
 * ========================================================================
 *  MMIO callbacks (mem_mapping_t)
 * ========================================================================
 */
static uint8_t
eepro100_mmio_readb(uint32_t addr, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    return eepro100_scb_readb(s, addr - s->mem_base);
}

static uint16_t
eepro100_mmio_readw(uint32_t addr, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    return eepro100_scb_readw(s, addr - s->mem_base);
}

static uint32_t
eepro100_mmio_readl(uint32_t addr, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    return eepro100_scb_readl(s, addr - s->mem_base);
}

static void
eepro100_mmio_writeb(uint32_t addr, uint8_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    eepro100_scb_writeb(s, addr - s->mem_base, val);
}

static void
eepro100_mmio_writew(uint32_t addr, uint16_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    eepro100_scb_writew(s, addr - s->mem_base, val);
}

static void
eepro100_mmio_writel(uint32_t addr, uint32_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    eepro100_scb_writel(s, addr - s->mem_base, val);
}

/*
 * ========================================================================
 *  I/O port callbacks
 * ========================================================================
 */
static uint8_t
eepro100_io_readb(uint16_t port, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    return eepro100_scb_readb(s, port - s->io_base);
}

static uint16_t
eepro100_io_readw(uint16_t port, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    return eepro100_scb_readw(s, port - s->io_base);
}

static uint32_t
eepro100_io_readl(uint16_t port, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    return eepro100_scb_readl(s, port - s->io_base);
}

static void
eepro100_io_writeb(uint16_t port, uint8_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    eepro100_scb_writeb(s, port - s->io_base, val);
}

static void
eepro100_io_writew(uint16_t port, uint16_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    eepro100_scb_writew(s, port - s->io_base, val);
}

static void
eepro100_io_writel(uint16_t port, uint32_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    eepro100_scb_writel(s, port - s->io_base, val);
}

/*
 * ========================================================================
 *  PCI config space
 * ========================================================================
 */
static uint8_t
eepro100_pci_read(UNUSED(int func), int addr, UNUSED(int len), void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    const EEPRO100DeviceInfo *info = eepro100_get_info(s);

    switch (addr) {
        case 0x00: return PCI_VENDOR_ID_INTEL & 0xFF;
        case 0x01: return (PCI_VENDOR_ID_INTEL >> 8) & 0xFF;
        case 0x02: return info->device_id & 0xFF;
        case 0x03: return (info->device_id >> 8) & 0xFF;
        case 0x06: return 0x80;  /* Status: fast back-to-back, medium devsel */
        case 0x07: return 0x02;
        case 0x08: return info->revision;
        case 0x09: return 0x00;
        case 0x0A: return 0x00;  /* Ethernet */
        case 0x0B: return 0x02;  /* Network */
        case 0x0D: return s->pci_conf[0x0D];
        case 0x10: return 0x00;  /* BAR0: Memory, prefetchable */
        case 0x14: return 0x01;  /* BAR1: I/O */
        case 0x18: return 0x00;  /* BAR2: Memory (flash) */
        case 0x2C: return PCI_VENDOR_ID_INTEL & 0xFF;
        case 0x2D: return (PCI_VENDOR_ID_INTEL >> 8) & 0xFF;
        case 0x2E: return info->device_id & 0xFF;
        case 0x2F: return (info->device_id >> 8) & 0xFF;
        case 0x3D: return PCI_INTA;
        case 0x3E: return 0x08;  /* MIN_GNT */
        case 0x3F: return 0x18;  /* MAX_LAT */
        default:
            return s->pci_conf[addr & 0xFF];
    }
}

static void
eepro100_pci_write(UNUSED(int func), int addr, UNUSED(int len), uint8_t val, void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;

    switch (addr) {
        case 0x04: /* Command */
            io_removehandler(s->io_base, PCI_IO_SIZE,
                             eepro100_io_readb, eepro100_io_readw, eepro100_io_readl,
                             eepro100_io_writeb, eepro100_io_writew, eepro100_io_writel, priv);
            mem_mapping_disable(&s->bar_mem);

            s->pci_conf[0x04] = val;

            if (val & PCI_COMMAND_IO)
                io_sethandler(s->io_base, PCI_IO_SIZE,
                              eepro100_io_readb, eepro100_io_readw, eepro100_io_readl,
                              eepro100_io_writeb, eepro100_io_writew, eepro100_io_writel, priv);
            if ((val & PCI_COMMAND_MEM) && s->mem_base)
                mem_mapping_enable(&s->bar_mem);
            break;

        case 0x05:
            s->pci_conf[0x05] = val & 0x01;
            break;

        case 0x0C:
            s->pci_conf[0x0C] = val;
            break;

        case 0x0D:
            s->pci_conf[0x0D] = val;
            break;

        /* BAR0 (MMIO - 4 KiB) */
        case 0x10: case 0x11: case 0x12: case 0x13:
            s->pci_conf[addr] = val;
            s->mem_base = (s->pci_conf[0x10] & 0xF0) |
                          ((uint32_t) s->pci_conf[0x11] << 8) |
                          ((uint32_t) s->pci_conf[0x12] << 16) |
                          ((uint32_t) s->pci_conf[0x13] << 24);
            s->mem_base &= 0xFFFFF000;  /* 4 KiB aligned */
            if ((s->pci_conf[0x04] & PCI_COMMAND_MEM) && s->mem_base)
                mem_mapping_set_addr(&s->bar_mem, s->mem_base, PCI_MEM_SIZE);
            break;

        /* BAR1 (I/O - 64 bytes) */
        case 0x14: case 0x15:
            io_removehandler(s->io_base, PCI_IO_SIZE,
                             eepro100_io_readb, eepro100_io_readw, eepro100_io_readl,
                             eepro100_io_writeb, eepro100_io_writew, eepro100_io_writel, priv);
            s->pci_conf[addr] = val;
            s->io_base = (s->pci_conf[0x14] & 0xC0) |
                         ((uint16_t) s->pci_conf[0x15] << 8);
            if (s->pci_conf[0x04] & PCI_COMMAND_IO)
                io_sethandler(s->io_base, PCI_IO_SIZE,
                              eepro100_io_readb, eepro100_io_readw, eepro100_io_readl,
                              eepro100_io_writeb, eepro100_io_writew, eepro100_io_writel, priv);
            break;

        case 0x3C:
            s->pci_conf[0x3C] = val;
            break;

        default:
            break;
    }
}

/*
 * ========================================================================
 *  Reset
 * ========================================================================
 */
static void
eepro100_selective_reset(EEPRO100State *s)
{
    memset(s->mem, 0, sizeof(s->mem));
    e100_write_reg4(s, SCBCtrlMDI, BIT_(21));
    memcpy(s->mdimem, eepro100_mdi_default, sizeof(s->mdimem));
}

static void
eepro100_reset(void *priv)
{
    EEPRO100State *s = (EEPRO100State *) priv;
    memset(s->mult, 0, sizeof(s->mult));
    memset(&s->statistics, 0, sizeof(s->statistics));
    memset(s->configuration, 0, sizeof(s->configuration));
    s->configuration[6] |= BIT_(4); /* Standard TxCB */
    s->configuration[6] |= BIT_(5); /* Standard statistical counters */

    /* Compute effective stats_size */
    const EEPRO100DeviceInfo *info = eepro100_get_info(s);
    s->stats_size = info->stats_size;
    if (s->stats_size == 80) {
        if (s->configuration[6] & BIT_(5))
            s->stats_size = 64;
    } else {
        if (s->configuration[6] & BIT_(5))
            s->stats_size = 64;
    }

    s->cu_base = 0;
    s->cu_offset = 0;
    s->ru_base = 0;
    s->ru_offset = 0;
    s->statsaddr = 0;

    eepro100_selective_reset(s);
}

/*
 * ========================================================================
 *  Device init / close
 * ========================================================================
 */
static void *
eepro100_init(const device_t *info)
{
    EEPRO100State *s = calloc(1, sizeof(EEPRO100State));
    nmc93cxx_eeprom_params_t params;
    char filename[1024] = { 0 };
    uint32_t mac;

    s->variant = info->local;
    s->inst = device_get_instance();

    const EEPRO100DeviceInfo *dev_info = eepro100_get_info(s);
    s->device = dev_info->device;
    s->has_extended_tcb_support = dev_info->has_extended_tcb_support;
    s->stats_size = dev_info->stats_size;

    /* Memory-mapped I/O BAR */
    mem_mapping_add(&s->bar_mem, 0, 0,
                    eepro100_mmio_readb, eepro100_mmio_readw, eepro100_mmio_readl,
                    eepro100_mmio_writeb, eepro100_mmio_writew, eepro100_mmio_writel,
                    NULL, MEM_MAPPING_EXTERNAL, s);

    /* PCI card */
    pci_add_card(PCI_ADD_NORMAL, eepro100_pci_read, eepro100_pci_write, s, &s->pci_slot);

    s->pci_conf[0x0D] = 0x20; /* Latency timer */

    /* MAC address - Intel OUI 00:AA:00 (common for EEPro/100) */
    uint8_t mac_bytes[6];
    mac_bytes[0] = 0x00;
    mac_bytes[1] = 0xAA;
    mac_bytes[2] = 0x00;

    mac = device_get_config_mac("mac", -1);
    if (mac & 0xFF000000) {
        mac_bytes[3] = random_generate();
        mac_bytes[4] = random_generate();
        mac_bytes[5] = random_generate();
        mac = ((int) mac_bytes[3] << 16) | ((int) mac_bytes[4] << 8) | (int) mac_bytes[5];
        device_set_config_mac("mac", mac);
    } else {
        mac_bytes[3] = (mac >> 16) & 0xFF;
        mac_bytes[4] = (mac >> 8) & 0xFF;
        mac_bytes[5] = mac & 0xFF;
    }
    memcpy(s->mac_addr, mac_bytes, 6);

    /* EEPROM setup (93C46 - 64 word) */
    uint16_t eeprom_default[EEPROM_SIZE];
    memset(eeprom_default, 0, sizeof(eeprom_default));
    /* MAC address in words 0-2 */
    memcpy(eeprom_default, mac_bytes, 6);
    eeprom_default[EEPROM_ID] = EEPROM_ID_VALID;
    eeprom_default[EEPROM_PHY_ID] = 1;

    /* Checksum */
    uint32_t csum = 0;
    for (int i = 0; i < EEPROM_SIZE - 1; i++)
        csum += eeprom_default[i];
    eeprom_default[EEPROM_SIZE - 1] = (uint16_t)(0xBABA - csum);

    params.type            = NMC_93C46_x16_64;
    params.default_content = eeprom_default;
    params.filename        = filename;
    snprintf(filename, sizeof(filename), "nmc93cxx_eeprom_%s_%d.nvr",
             info->internal_name, s->inst);
    s->eeprom = device_add_inst_params(&nmc93cxx_device, s->inst, &params);

    /* Network attach */
    s->nic = network_attach(s, s->mac_addr, eepro100_do_receive, NULL);

    /* Reset device state */
    eepro100_reset(s);

    return s;
}

static void
eepro100_close(void *priv)
{
    free(priv);
}

/*
 * ========================================================================
 *  Device config and registration
 * ========================================================================
 */
// clang-format off
static const device_config_t eepro100_config[] = {
    {
        .name           = "mac",
        .description    = "MAC Address",
        .type           = CONFIG_MAC,
        .default_string = NULL,
        .default_int    = -1,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};
// clang-format on

const device_t intel_eepro100_i82557b_device = {
    .name          = "Intel i82557B EEPro/100",
    .internal_name = "i82557b",
    .flags         = DEVICE_PCI,
    .local         = 0,
    .init          = eepro100_init,
    .close         = eepro100_close,
    .reset         = eepro100_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = eepro100_config
};

const device_t intel_eepro100_i82558b_device = {
    .name          = "Intel i82558B EEPro/100+",
    .internal_name = "i82558b",
    .flags         = DEVICE_PCI,
    .local         = 1,
    .init          = eepro100_init,
    .close         = eepro100_close,
    .reset         = eepro100_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = eepro100_config
};

const device_t intel_eepro100_i82559c_device = {
    .name          = "Intel i82559C EEPro/100+",
    .internal_name = "i82559c",
    .flags         = DEVICE_PCI,
    .local         = 2,
    .init          = eepro100_init,
    .close         = eepro100_close,
    .reset         = eepro100_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = eepro100_config
};

const device_t intel_eepro100_i82559er_device = {
    .name          = "Intel i82559ER EEPro/100+",
    .internal_name = "i82559er",
    .flags         = DEVICE_PCI,
    .local         = 3,
    .init          = eepro100_init,
    .close         = eepro100_close,
    .reset         = eepro100_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = eepro100_config
};

const device_t intel_eepro100_i82801_device = {
    .name          = "Intel i82801 (ICH) Ethernet",
    .internal_name = "i82801",
    .flags         = DEVICE_PCI,
    .local         = 4,
    .init          = eepro100_init,
    .close         = eepro100_close,
    .reset         = eepro100_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = eepro100_config
};
