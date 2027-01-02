/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM SDLC emulation.
 *
 * Authors: Jasmine Iwanek, <jasmine@iwanek.co.uk>
 *
 *          Copyright 2022-2026 Jasmine Iwanek.
 */
#ifdef ENABLE_SDLC_LOG
#include <stdarg.h>
#endif

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <86box/86box.h>
#include "cpu.h"
#include <86box/device.h>
#include <86box/timer.h>
#include <86box/io.h>
#include <86box/log.h>
#include <86box/pic.h>
#include <86box/pit.h>
#include <86box/ppi.h>
#include <86box/sdlc.h>
#include <86box/plat_unused.h>

#define SDLC_IO_BASE     0x0380
#define SDLC_IO_ALT_BASE 0x03a0
#define SDLC_IO_LEN      0x000d
#define SDLC_CHIP_INST   32

typedef struct sdlc_s {
    i8255_t *ppi;
    pit_t   *pit;
    uint8_t sdlc_cmd_status;
    uint8_t sdlc_param_result;
    uint8_t sdlc_tx_int_status;
    uint8_t sdlc_rx_int_status;
    uint8_t sdlc_data;
    uint8_t port_a_external;
    uint8_t port_c_external;
    uint8_t port_b_output;
    uint8_t port_c_output;
    uint8_t irq3;
    uint8_t irq4;
    uint16_t base_address;
    void   *log;
} sdlc_t;

#ifdef ENABLE_SDLC_LOG
int sdlc_do_log = ENABLE_SDLC_LOG;

static void
sdlc_log(void *priv, const char *fmt, ...)
{
    va_list ap;

    if (sdlc_do_log) {
        va_start(ap, fmt);
        log_out(priv, fmt, ap);
        va_end(ap);
    }
}
#else
#define sdlc_log(priv, fmt, ...)
#endif

static void sdlc_update_irq(sdlc_t *sdlc);

static uint8_t
sdlc_port_a_in(void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;
    return sdlc->port_a_external;
}

static uint8_t
sdlc_port_c_in(void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;
    return sdlc->port_c_external;
}

static void
sdlc_port_b_out(uint8_t val, void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;

    sdlc->port_b_output = val;
    pit_ctr_set_gate(sdlc->pit, 1, !!(val & 0x20));
    pit_ctr_set_gate(sdlc->pit, 2, !!(val & 0x40));
    if (!(val & 0x80))
        sdlc->irq4 = 0;
    if (val & 0x10) {
        sdlc->sdlc_cmd_status = sdlc->sdlc_param_result = 0;
        sdlc->sdlc_tx_int_status = sdlc->sdlc_rx_int_status = 0;
        sdlc->sdlc_data = 0;
        sdlc->irq3 = 0;
    }
    sdlc_update_irq(sdlc);
}

static void
sdlc_port_c_out(uint8_t val, void *priv)
{
    ((sdlc_t *) priv)->port_c_output = val;
}

static void
sdlc_update_irq(sdlc_t *sdlc)
{
    if (sdlc->irq3)
        picint(1 << 3);
    else
        picintc(1 << 3);

    if (sdlc->irq4)
        picint(1 << 4);
    else
        picintc(1 << 4);
}

static void
sdlc_pit_out(int new_out, UNUSED(int old_out), void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;

    /* PIT counter 1/2 outputs are visible on PPI A7/A6 and drive IRQ4. */
    if (new_out && (sdlc->port_b_output & 0x80))
        sdlc->irq4 = 1;
    else if (sdlc->pit->counters[1].out == 0 && sdlc->pit->counters[2].out == 0)
        sdlc->irq4 = 0;
    sdlc->port_a_external = (sdlc->port_a_external & 0x3f) |
                            (sdlc->pit->counters[1].out ? 0x80 : 0) |
                            (sdlc->pit->counters[2].out ? 0x40 : 0);
    sdlc_update_irq(sdlc);
}

void
sdlc_write(uint16_t addr, uint8_t val, void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;
    uint8_t offset = (uint8_t) (addr - sdlc->base_address);

    if (offset < 4) {
        sdlc_log(sdlc->log, "[%04X:%08X] SDLC PPI [W] %04X = %02X\n",
                 CS, cpu_state.pc, addr, val);
        i8255_write(sdlc->ppi, offset, val);
        return;
    }
    if (offset < 8) {
        sdlc_log(sdlc->log, "[%04X:%08X] SDLC PIT [W] %04X = %02X\n",
                 CS, cpu_state.pc, addr, val);
        pit_classic_intf.write(offset - 4, val, sdlc->pit);
        return;
    }

    switch (offset) {
        case 8:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 command %02X\n", CS, cpu_state.pc, val);
            sdlc->sdlc_cmd_status = 0x01; /* command accepted */
            sdlc->sdlc_tx_int_status |= 0x80;
            sdlc->irq3 = 1;
            break;
        case 9:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 parameter %02X\n", CS, cpu_state.pc, val);
            sdlc->sdlc_param_result = val;
            break;
        case 10:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 TX acknowledge %02X\n", CS, cpu_state.pc, val);
            sdlc->sdlc_tx_int_status = val;
            sdlc->irq3 = 0;
            break;
        case 11:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 RX acknowledge %02X\n", CS, cpu_state.pc, val);
            sdlc->sdlc_rx_int_status = val;
            sdlc->irq3 = 0;
            break;
        case 12:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 data write %02X\n", CS, cpu_state.pc, val);
            sdlc->sdlc_data = val;
            sdlc->sdlc_rx_int_status |= 0x01;
            sdlc->irq3 = 1;
            break;
        default: break;
    }
    sdlc_update_irq(sdlc);
}

uint8_t
sdlc_read(uint16_t addr, void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;
    uint8_t offset = (uint8_t) (addr - sdlc->base_address);

    if (offset < 4)
    {
        uint8_t val = i8255_read(sdlc->ppi, offset);
        sdlc_log(sdlc->log, "[%04X:%08X] SDLC PPI [R] %04X = %02X\n",
                 CS, cpu_state.pc, addr, val);
        return val;
    }
    if (offset < 8)
    {
        uint8_t val = pit_classic_intf.read(offset - 4, sdlc->pit);
        sdlc_log(sdlc->log, "[%04X:%08X] SDLC PIT [R] %04X = %02X\n",
                 CS, cpu_state.pc, addr, val);
        return val;
    }

    switch (offset) {
        case 8:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 status read %02X\n", CS, cpu_state.pc, sdlc->sdlc_cmd_status);
            return sdlc->sdlc_cmd_status;
        case 9:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 result read %02X\n", CS, cpu_state.pc, sdlc->sdlc_param_result);
            return sdlc->sdlc_param_result;
        case 10:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 TX status read %02X\n", CS, cpu_state.pc, sdlc->sdlc_tx_int_status);
            return sdlc->sdlc_tx_int_status;
        case 11:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 RX status read %02X\n", CS, cpu_state.pc, sdlc->sdlc_rx_int_status);
            return sdlc->sdlc_rx_int_status;
        case 12:
            sdlc_log(sdlc->log, "[%04X:%08X] SDLC 8273 data read %02X\n", CS, cpu_state.pc, sdlc->sdlc_data);
            return sdlc->sdlc_data;
        default:
            return 0xff;
    }
}

static void
sdlc_reset(void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;

    sdlc->sdlc_cmd_status = sdlc->sdlc_param_result = 0;
    sdlc->sdlc_tx_int_status = sdlc->sdlc_rx_int_status = sdlc->sdlc_data = 0;
    sdlc->irq3 = sdlc->irq4 = 0;
    sdlc->port_a_external = sdlc->port_c_external = 0;
    i8255_reset(sdlc->ppi);
    pit_device_reset(sdlc->pit);
    sdlc_update_irq(sdlc);
}

static void
sdlc_close(void *priv)
{
    sdlc_t *sdlc = (sdlc_t *) priv;

    log_close(sdlc->log);
    io_removehandler(sdlc->base_address, SDLC_IO_LEN, sdlc_read, NULL, NULL,
                     sdlc_write, NULL, NULL, sdlc);
    free(sdlc);
}

static void *
sdlc_init(const device_t *info)
{
    sdlc_t *sdlc = (sdlc_t *) calloc(1, sizeof(sdlc_t));
    if (sdlc == NULL)
        return NULL;
    sdlc->base_address = (info->local & 0x01) ? SDLC_IO_ALT_BASE : SDLC_IO_BASE;
    sdlc->log = log_open("IBM SDLC");
    sdlc->ppi = (i8255_t *) device_add_inst(&i8255_device, SDLC_CHIP_INST);
    sdlc->pit = (pit_t *) device_add_inst(&i8253_ext_io_device, SDLC_CHIP_INST);
    if (sdlc->ppi == NULL || sdlc->pit == NULL) {
        log_close(sdlc->log);
        free(sdlc);
        return NULL;
    }
    i8255_set_priv(sdlc->ppi, sdlc);
    i8255_set_in(sdlc->ppi, I8255_PORT_A, sdlc_port_a_in);
    i8255_set_in(sdlc->ppi, I8255_PORT_C, sdlc_port_c_in);
    i8255_set_out(sdlc->ppi, I8255_PORT_B, sdlc_port_b_out);
    i8255_set_out(sdlc->ppi, I8255_PORT_C, sdlc_port_c_out);
    pit_ctr_set_out_func(sdlc->pit, 1, sdlc_pit_out);
    pit_ctr_set_out_func(sdlc->pit, 2, sdlc_pit_out);
    io_sethandler(sdlc->base_address, SDLC_IO_LEN, sdlc_read, NULL, NULL,
                  sdlc_write, NULL, NULL, sdlc);
    sdlc_reset(sdlc);
    return sdlc;
}

const device_t ibm_sdlc_device = {
    .name          = "IBM SDLC Adapter",
    .internal_name = "ibmsdlc",
    .flags         = DEVICE_ISA,
    .local         = 0,
    .init          = sdlc_init,
    .close         = sdlc_close,
    .reset         = sdlc_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

const device_t ibm_sdlc_alt_device = {
    .name          = "IBM SDLC Adapter (Alternate Address)",
    .internal_name = "ibmsdlc_alt",
    .flags         = DEVICE_ISA,
    .local         = 1,
    .init          = sdlc_init,
    .close         = sdlc_close,
    .reset         = sdlc_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
