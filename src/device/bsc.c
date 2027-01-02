/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM BSC emulation.
 *
 * Authors: Jasmine Iwanek, <jasmine@iwanek.co.uk>
 *
 *          Copyright 2022-2026 Jasmine Iwanek.
 */
#ifdef ENABLE_BSC_LOG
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
#include <86box/serial.h>
#include <86box/bsc.h>
#include <86box/plat_unused.h>

#define BSC_CHIP_INST_BASE 16

bsc_port_t bsc_ports[BSC_MAX];

static uint8_t next_bsc_inst;

typedef struct bsc_card_s {
    bsc_t   *compat;
    i8255_t *ppi;
    pit_t   *pit;
    void    *usart;
    void    *log;
    serial_device_t wrap_device;
    uint8_t  wrap_plug;
    uint8_t  port_a_external;
    uint8_t  port_c_external;
    uint8_t  irq4;
} bsc_card_t;

#ifdef ENABLE_BSC_LOG
int bsc_do_log = ENABLE_BSC_LOG;

static void
bsc_log(void *priv, const char *fmt, ...)
{
    va_list ap;

    if (bsc_do_log) {
        va_start(ap, fmt);
        log_out(priv, fmt, ap);
        va_end(ap);
    }
}
#else
#define bsc_log(priv, fmt, ...)
#endif

static uint8_t
bsc_port_a_in(void *priv)
{
    return ((bsc_card_t *) priv)->port_a_external;
}

static uint8_t
bsc_port_c_in(void *priv)
{
    return ((bsc_card_t *) priv)->port_c_external;
}

/* The IBM communications wrap plug connects TXD to RXD, RTS to CTS/DCD,
   DTR to DSR/RI and TEST to TEST INDICATE.  The 8251 already provides the
   correctly timed byte boundary at this seam, so receive the completed byte
   through the USART rather than inventing a second serial clock. */
static void
bsc_wrap_write(UNUSED(struct serial_s *serial), void *priv, uint8_t val)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    bsc_log(dev->log, "[%04X:%08X] [WRAP] TXD -> RXD %02X\n", CS, cpu_state.pc, val);
    i8251_receive(dev->usart, val, 0, 0);
}

static void
bsc_wrap_control(void *priv, uint32_t flags)
{
    bsc_card_t *dev = (bsc_card_t *) priv;
    int rts = !!(flags & CHAR_COM_RTS);
    int dtr = !!(flags & CHAR_COM_DTR);

    /* RS-232 inputs are active low at the PPI.  The wrap plug returns RTS on
       CTS and DCD, and DTR on DSR and RI. */
    if (rts)
        dev->port_a_external &= (uint8_t) ~(0x50);
    else
        dev->port_a_external |= 0x50;

    if (dtr)
        dev->port_a_external &= (uint8_t) ~(0xa0);
    else
        dev->port_a_external |= 0xa0;

    i8251_set_cts(dev->usart, rts);
    i8251_set_dsr(dev->usart, dtr);
}

static void
bsc_port_b_out(uint8_t val, void *priv)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    dev->compat->mctrl = val;
    pit_ctr_set_gate(dev->pit, 1, !!(val & 0x02));
    pit_ctr_set_gate(dev->pit, 2, !!(val & 0x04));

    if (dev->wrap_plug) {
        if (val & 0x20)
            dev->port_c_external |= 0x02;
        else
            dev->port_c_external &= (uint8_t) ~0x02;
    }
}

static void
bsc_rxrdy_changed(void *priv, int level)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    if (level)
        dev->port_a_external |= 0x08;
    else
        dev->port_a_external &= (uint8_t) ~0x08;
}

static void
bsc_txrdy_changed(void *priv, int level)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    if (level)
        dev->port_a_external |= 0x04;
    else
        dev->port_a_external &= (uint8_t) ~0x04;
}

static void
bsc_pit_out(int new_out, UNUSED(int old_out), void *priv)
{
    pit_t *pit = (pit_t *) priv;
    bsc_card_t *dev = (bsc_card_t *) pit->dev_priv;

    dev->port_a_external = (dev->port_a_external & 0xfc) |
                            (pit->counters[1].out ? 0x01 : 0) |
                            (pit->counters[2].out ? 0x02 : 0);
    if (new_out && (dev->compat->mctrl & 0x01)) {
        dev->irq4 = 1;
        picint(1 << dev->compat->irq);
    }
}

void
bsc_transmit_period(UNUSED(bsc_t *dev))
{
    //
}

static void
bsc_update_speed(bsc_card_t *dev)
{
    i8251_set_clock(dev->usart, dev->compat->clock_src);
}

void
bsc_write(uint16_t addr, uint8_t val, void *priv)
{
    bsc_card_t *dev = (bsc_card_t *) priv;
    bsc_t *bsc = dev->compat;
    uint8_t offset = (uint8_t) (addr - bsc->base_address);

    bsc_log(dev->log, "[%04X:%08X] [W] %04X = %02X\n", CS, cpu_state.pc, addr, val);

    if (offset < 4) {
        i8255_write(dev->ppi, offset, val);
        if (offset == 1) {
            if (val & 0x10)
                i8251_reset_chip(dev->usart);
            if (!(val & 0x01)) {
                dev->irq4 = 0;
                picintc(1 << bsc->irq);
            }
        }
    } else if (offset < 8) {
        pit_classic_intf.write(offset - 4, val, dev->pit);
    } else if (offset < 10) {
        i8251_write_ctl(dev->usart, offset - 8, val);
    }
}

uint8_t
bsc_read(uint16_t addr, void *priv)
{
    bsc_card_t *dev = (bsc_card_t *) priv;
    uint8_t offset = (uint8_t) (addr - dev->compat->base_address);
    uint8_t val;

    if (offset < 4)
        val = i8255_read(dev->ppi, offset);
    else if (offset < 8)
        val = pit_classic_intf.read(offset - 4, dev->pit);
    else if (offset < 10)
        val = i8251_read_ctl(dev->usart, offset - 8);
    else
        val = 0xff;

    bsc_log(dev->log, "[%04X:%08X] [R] %04X = %02X\n", CS, cpu_state.pc, addr, val);
    return val;
}

static void
bsc_speed_changed(void *priv)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    bsc_update_speed(dev);
}

static void
bsc_close(void *priv)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    if (dev == NULL)
        return;
    io_removehandler(dev->compat->base_address, 10, bsc_read, NULL, NULL, bsc_write, NULL, NULL, dev);
    i8251_destroy(dev->usart);
    log_close(dev->log);
    free(dev->compat);
    if (next_bsc_inst)
        next_bsc_inst--;
    free(dev);
}

static void
bsc_reset(void *priv)
{
    bsc_card_t *dev = (bsc_card_t *) priv;

    dev->port_a_external = 0xd4;
    dev->port_c_external = 0x0e;
    dev->irq4 = 0;
    i8255_reset(dev->ppi);
    pit_device_reset(dev->pit);
    i8251_reset_chip(dev->usart);
    picintc(1 << dev->compat->irq);
}

void
bsc_setup(bsc_t *dev, uint16_t addr, uint8_t irq)
{
    if (dev != NULL) {
        dev->base_address = addr;
        dev->irq = irq;
    }
}

static void *
bsc_init(const device_t *info)
{
    bsc_card_t *dev = (bsc_card_t *) calloc(1, sizeof(bsc_card_t));
    uint8_t inst = next_bsc_inst++;
    uint8_t alternate = !!(info->local & 0x02);
    uint16_t base = alternate ? BSC2_ADDR : BSC1_ADDR;

    if (dev == NULL)
        return NULL;
    dev->compat = (bsc_t *) calloc(1, sizeof(bsc_t));
    if (dev->compat == NULL) {
        free(dev);
        return NULL;
    }
    dev->compat->inst = inst;
    dev->compat->irq = alternate ? BSC2_IRQ : BSC1_IRQ;
    dev->compat->base_address = base;
    dev->compat->clock_src = 1843200.0;
    dev->wrap_plug = !!(info->local & 0x01);
    dev->log = log_open("IBM BSC");
    dev->ppi = (i8255_t *) device_add_inst(&i8255_device, BSC_CHIP_INST_BASE + inst);
    dev->pit = (pit_t *) device_add_inst(&i8253_ext_io_device, BSC_CHIP_INST_BASE + inst);
    dev->usart = i8251_create();
    if (dev->ppi == NULL || dev->pit == NULL || dev->usart == NULL) {
        log_close(dev->log);
        free(dev->compat);
        free(dev);
        return NULL;
    }
    dev->pit->dev_priv = dev;
    i8255_set_priv(dev->ppi, dev);
    i8255_set_in(dev->ppi, I8255_PORT_A, bsc_port_a_in);
    i8255_set_in(dev->ppi, I8255_PORT_C, bsc_port_c_in);
    i8255_set_out(dev->ppi, I8255_PORT_B, bsc_port_b_out);
    i8251_set_status_callbacks(dev->usart, dev, bsc_rxrdy_changed, bsc_txrdy_changed, NULL);
    i8251_set_irq(dev->usart, 1 << 3);
    bsc_update_speed(dev);
    if (dev->wrap_plug) {
        dev->wrap_device.dev_write = bsc_wrap_write;
        dev->wrap_device.control_callback = bsc_wrap_control;
        dev->wrap_device.priv = dev;
        serial_endpoint_attach_device(i8251_endpoint(dev->usart), &dev->wrap_device);
    }
    pit_ctr_set_out_func(dev->pit, 1, bsc_pit_out);
    pit_ctr_set_out_func(dev->pit, 2, bsc_pit_out);
    io_sethandler(base, 10, bsc_read, NULL, NULL, bsc_write, NULL, NULL, dev);
    i8255_reset(dev->ppi);
    bsc_log(dev->log, "Adding BSC port %u at %04X%s\n", inst, base,
            dev->wrap_plug ? " with wrap plug" : "");
    return dev;
}

const device_t ibm_bsc_device = {
    .name          = "IBM Binary Synchronous Communications Adapter",
    .internal_name = "ibmbsc",
    .flags         = DEVICE_ISA,
    .local         = 0,
    .init          = bsc_init,
    .close         = bsc_close,
    .reset         = bsc_reset,
    .available     = NULL,
    .speed_changed = bsc_speed_changed,
    .force_redraw  = NULL,
    .config        = NULL
};

const device_t ibm_bsc_wrap_device = {
    .name = "IBM Binary Synchronous Communications Adapter with Wrap Plug",
    .internal_name = "ibmbsc_wrap",
    .flags         = DEVICE_ISA,
    .local         = 1,
    .init          = bsc_init,
    .close         = bsc_close,
    .reset         = bsc_reset,
    .available     = NULL,
    .speed_changed = bsc_speed_changed,
    .force_redraw  = NULL,
    .config        = NULL
};

const device_t ibm_bsc_alt_device = {
    .name          = "IBM Binary Synchronous Communications Adapter (Alternate Address)",
    .internal_name = "ibmbsc_alt",
    .flags         = DEVICE_ISA,
    .local         = 2,
    .init          = bsc_init,
    .close         = bsc_close,
    .reset         = bsc_reset,
    .available     = NULL,
    .speed_changed = bsc_speed_changed,
    .force_redraw  = NULL,
    .config        = NULL
};

const device_t ibm_bsc_alt_wrap_device = {
    .name          = "IBM Binary Synchronous Communications Adapter with Wrap Plug (Alternate Address)",
    .internal_name = "ibmbsc_alt_wrap",
    .flags         = DEVICE_ISA,
    .local         = 3,
    .init          = bsc_init,
    .close         = bsc_close,
    .reset         = bsc_reset,
    .available     = NULL,
    .speed_changed = bsc_speed_changed,
    .force_redraw  = NULL,
    .config        = NULL
};
