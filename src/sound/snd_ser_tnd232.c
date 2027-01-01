/*
 * TND232 serial (RS232) sound device for 86Box
 *
 * Receives bytes from an emulated serial port and forwards them
 * to an SN76489/Tandy PSG instance. Modeled after snd_tndlpt.c and
 * the serial attach patterns used in mouse_serial.c.
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#define HAVE_STDARG_H

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/sound.h>
#include <86box/snd_sn76489.h>
#include <86box/timer.h>
#include <86box/serial.h>
#include <86box/plat_unused.h>

#ifdef ENABLE_TND232_LOG
uint8_t tnd232_do_log = ENABLE_TND232_LOG;

static void
tnd232_log(const char *fmt, ...)
{
    va_list ap;

    if (tnd232_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define tnd232_log(fmt, ...)
#endif

typedef struct tnd232_t {
    serial_t *serial;
    sn76489_t *sn76489;
    const char *name;
} tnd232_t;

static void
tnd232_dev_write(serial_t *serial, void *priv, uint8_t data)
{
    tnd232_t *dev = (tnd232_t *) priv;

    tnd232_log("tnd232ser_dev_write: byte=%02x\n", data);

    /* Forward each received byte to the PSG emulation. */
    sn76489_write(0, data, dev->sn76489);
}

static void
tnd232ser_close(void *priv)
{
    tnd232_t *dev = (tnd232_t *) priv;

    tnd232_log("tnd232_close\n");

    free(dev->sn76489);
    free(dev);
}

static void *
tnd232_init(const device_t *info)
{
    tnd232_t *dev = calloc(1, sizeof(tnd232_t));

    dev->name = info->name;

    /* Attach to selected serial port. Use config "port" like other serial devices. */
    int port = device_get_config_int("port");
    dev->serial = serial_attach_ex(port, NULL, tnd232_dev_write, NULL, NULL, dev);

    tnd232_log("tnd232ser_init: port=COM%d\n", port + 1);

    dev->sn76489 = calloc(1, sizeof(sn76489_t));
    /* Initialize a standard Tandy PSG (SN76489) */
    sn76489_init(dev->sn76489, 0, 0, SN76496, 3579545);

    return dev;
}

static const device_config_t tnd232_config[] = {
    {
        .name           = "port",
        .description    = "Serial Port",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "COM1", .value = 0 },
            { .description = "COM2", .value = 1 },
            { .description = "COM3", .value = 2 },
            { .description = "COM4", .value = 3 },
            { 0 }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

const device_t ser_tnd232_device = {
    .name          = "TND232 (Serial RS232)",
    .internal_name = "ser_tnd232",
    .flags         = DEVICE_COM,
    .local         = 0,
    .init          = tnd232_init,
    .close         = tnd232ser_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = tnd232_config
};
