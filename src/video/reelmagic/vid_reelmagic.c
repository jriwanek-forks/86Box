/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          ReelMagic (Sigma Designs REALmagic) ISA MPEG-1 decoder card
 *          emulation — MPEG player and video mixer.
 *
 *          Ported from DOSBox Staging which uses the PL_MPEG single-header
 *          MPEG-1 decoder library.  The 86Box port replaces DOSBox-specific
 *          APIs (RENDER_, MIXER, VGA hooks) with 86Box equivalents
 *          (svga_t overlay, sound_add_handler / givealbuffer, io_*).
 *
 * Authors: Jon Dennis (original DOSBox Staging implementation)
 *          The DOSBox Staging Team
 *
 *          Original Copyright 2022-2026 Jon Dennis.
 *          Original Copyright 2022-2026 The DOSBox Staging Team.
 *          86Box port     2026.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include <86box/86box.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/timer.h>
#include <86box/device.h>
#include <86box/video.h>
#include <86box/sound.h>
#include <86box/vid_reelmagic.h>

/* ---------- PL_MPEG integration ----------------------------------------- */
#define PL_MPEG_IMPLEMENTATION
#include "mpeg_decoder.h"

/* ---------- Forward declarations ---------------------------------------- */
static void *reelmagic_init(const device_t *info);
static void  reelmagic_close(void *priv);
static void  reelmagic_speed_changed(void *priv);

/* ---------- Constants --------------------------------------------------- */
#define RM_BASE_PORT        0x9800
#define RM_IRQ              11
#define RM_DRIVER_VER_MAJOR 2
#define RM_DRIVER_VER_MINOR 21

#define COMMON_MAGIC_KEY    0x40044041u
#define THEHORDE_MAGIC_KEY  0xC39D7088u

#define RM_MAX_WIDTH        640
#define RM_MAX_HEIGHT       480

#define RM_AUDIO_BUFLEN     2048   /* per-channel sample buffer */

/* ---------- Player ------------------------------------------------------ */
typedef struct rm_player_t {
    reelmagic_player_config_t config;
    reelmagic_player_attrs_t  attrs;

    plm_t          *plm;
    plm_frame_t    *next_frame;
    float           framerate;
    uint8_t         magical_rsize_override;

    int     playing;
    int     stop_on_complete;
    int     loop;
    float   vga_fps;
    float   vga_frames_per_mpeg_frame;
    float   wait_vga_frames;
    int     draw_next_frame;

    /* decoded RGB picture buffer */
    uint8_t picture[RM_MAX_WIDTH * RM_MAX_HEIGHT * 3];
    uint32_t picture_w, picture_h;

    /* audio FIFO from MPEG layer-II decoder */
    plm_samples_t *mp2_buf;
    int  mp2_pos;
    int  audio_rate;
    int  audio_active;
} rm_player_t;

/* ---------- Device state ------------------------------------------------ */
typedef struct rm_t {
    /* I/O ports */
    uint16_t base;
    uint8_t  irq;

    /* Players (handle 0 unused, 1..REELMAGIC_MAX_PLAYERS) */
    rm_player_t *players[REELMAGIC_MAX_PLAYERS + 1];
    int          active_player_idx;   /* index into players[], -1 = none */

    /* Global default config for new players */
    reelmagic_player_config_t default_config;

    /* Video mixer palette (VGA palette shadow) */
    struct {
        uint8_t r, g, b;
    } palette[256];

    /* Mixed picture (32-bit BGRX) used by overlay_draw */
    uint32_t mixed_line[2048];

    /* Audio output */
    int32_t audio_buf[RM_AUDIO_BUFLEN * 2];  /* stereo interleaved */
    int     audio_pos;

    /* Timer for driving audio at ~48kHz */
    pc_timer_t audio_timer;
    uint64_t   audio_period;
} rm_t;

static rm_t *rm_state = NULL;

int reelmagic_video_mixer_enabled = 0;

/* ======================================================================== */
/*  PALETTE                                                                 */
/* ======================================================================== */

void
reelmagic_set_palette(uint8_t entry, uint8_t r, uint8_t g, uint8_t b)
{
    if (!rm_state)
        return;
    rm_state->palette[entry].r = r;
    rm_state->palette[entry].g = g;
    rm_state->palette[entry].b = b;
}

/* ======================================================================== */
/*  PLAYER — MPEG decoding                                                  */
/* ======================================================================== */

static void
player_advance_frame(rm_player_t *p)
{
    p->next_frame = plm_decode_video(p->plm);
    if (!p->next_frame) {
        if (p->loop) {
            p->next_frame = plm_decode_video(p->plm);
        }
        if (!p->next_frame)
            p->playing = 0;
    }
}

static void
player_collect_stats(rm_player_t *p)
{
    p->attrs.picture_width  = (uint16_t)plm_get_width(p->plm);
    p->attrs.picture_height = (uint16_t)plm_get_height(p->plm);
    p->framerate            = (float)plm_get_framerate(p->plm);
    if (p->framerate < 1.0f)
        p->framerate = 30.0f;
}

/* Create a player from a memory buffer containing an MPEG-1 file. */
static rm_player_t *
player_create(const uint8_t *data, uint32_t size, const reelmagic_player_config_t *cfg)
{
    rm_player_t *p;

    p = (rm_player_t *)calloc(1, sizeof(rm_player_t));
    if (!p)
        return NULL;

    p->config = *cfg;
    p->plm    = plm_create_with_memory((uint8_t *)data, size, FALSE);
    if (!p->plm) {
        free(p);
        return NULL;
    }

    plm_set_loop(p->plm, FALSE);

    player_collect_stats(p);
    player_advance_frame(p);

    if (!p->next_frame || p->attrs.picture_width == 0 || p->attrs.picture_height == 0) {
        plm_destroy(p->plm);
        free(p);
        return NULL;
    }

    /* Audio setup */
    if (plm_get_audio_enabled(p->plm) && plm_get_num_audio_streams(p->plm) > 0) {
        p->audio_rate   = plm_get_samplerate(p->plm);
        p->audio_active = 1;
        plm_set_audio_enabled(p->plm, TRUE);
    }

    p->picture_w = p->attrs.picture_width;
    p->picture_h = p->attrs.picture_height;
    p->config.magic_decode_key = cfg->magic_decode_key;

    pclog("ReelMagic: Created player %ux%u @ %.2ffps\n",
          p->picture_w, p->picture_h, (double)p->framerate);

    return p;
}

static void
player_destroy(rm_player_t *p)
{
    if (!p)
        return;
    if (p->plm)
        plm_destroy(p->plm);
    free(p);
}

static void
player_play(rm_player_t *p, int loop, int stop_on_complete)
{
    if (!p || !p->plm || p->playing)
        return;
    p->playing          = 1;
    p->loop             = loop;
    p->stop_on_complete = stop_on_complete;
    plm_set_loop(p->plm, loop ? TRUE : FALSE);
    p->vga_fps = 0.0f; /* force timing reset */
}

static void
player_pause(rm_player_t *p)
{
    if (p)
        p->playing = 0;
}

static void
player_stop(rm_player_t *p)
{
    if (!p)
        return;
    p->playing = 0;
}

/*
 * Called once per VGA vertical refresh to advance the MPEG player.
 * Outputs decoded RGB pixels into p->picture[].
 */
static void
player_on_vblank(rm_player_t *p, float fps)
{
    if (!p || !p->plm)
        return;

    if (fps != p->vga_fps) {
        p->vga_fps                    = fps;
        p->vga_frames_per_mpeg_frame  = fps / p->framerate;
        p->wait_vga_frames            = p->vga_frames_per_mpeg_frame;
        p->draw_next_frame            = 1;
    }

    if (p->draw_next_frame) {
        if (p->next_frame) {
            plm_frame_to_rgb(p->next_frame, p->picture,
                             (int)(p->picture_w * 3));
        }
        p->draw_next_frame = 0;
    }

    if (!p->playing) {
        return;
    }

    for (p->wait_vga_frames -= 1.0f;
         p->wait_vga_frames < 0.0f;
         p->wait_vga_frames += p->vga_frames_per_mpeg_frame) {
        player_advance_frame(p);
        p->draw_next_frame = 1;
    }
}

/* ======================================================================== */
/*  AUDIO — PCM output from MPEG Layer-II decoder                           */
/* ======================================================================== */

static void
rm_audio_get_buffer(int32_t *buffer, int len, void *priv)
{
    rm_t        *rm = (rm_t *)priv;
    rm_player_t *p;
    int          i;

    if (rm->active_player_idx < 0)
        return;

    p = rm->players[rm->active_player_idx];
    if (!p || !p->playing || !p->audio_active || !p->plm)
        return;

    for (i = 0; i < len; i++) {
        plm_samples_t *samples;
        float          left, right;

        /* Get next audio sample pair from MPEG decoder */
        if (!p->mp2_buf || p->mp2_pos >= PLM_AUDIO_SAMPLES_PER_FRAME) {
            samples = plm_decode_audio(p->plm);
            if (!samples)
                break;
            p->mp2_buf = samples;
            p->mp2_pos = 0;
        }

        left  = p->mp2_buf->interleaved[p->mp2_pos * 2 + 0];
        right = p->mp2_buf->interleaved[p->mp2_pos * 2 + 1];
        p->mp2_pos++;

        /* Convert float [-1,+1] to int32_t and mix additively */
        buffer[i * 2 + 0] += (int32_t)(left  * 32767.0f);
        buffer[i * 2 + 1] += (int32_t)(right * 32767.0f);
    }
}

/* ======================================================================== */
/*  VIDEO MIXER — overlays MPEG picture on the VGA framebuffer              */
/* ======================================================================== */

/*
 * Called from the VGA polling path (svga_t.overlay_draw) for each scanline.
 * Composites the MPEG video over/under the VGA output using the configured
 * alpha-key colour.
 */
void
reelmagic_overlay_draw(void *svga_ptr, int displine)
{
    rm_t            *rm;
    rm_player_t     *p;
    uint32_t        *dst;
    const uint8_t   *src;
    int              vga_w, mpeg_x, mpeg_y, x;
    int              scale_x, scale_y;
    uint32_t         alpha_r, alpha_g, alpha_b;

    rm = rm_state;
    if (!rm || rm->active_player_idx < 0)
        return;

    p = rm->players[rm->active_player_idx];
    if (!p || !p->config.video_output_visible || p->picture_w == 0)
        return;

    /* Get the destination bitmap line */
    dst   = buffer32->line[displine];
    vga_w = buffer32->w;

    /* Alpha key colour from palette */
    alpha_r = rm->palette[p->config.vga_alpha_index].r;
    alpha_g = rm->palette[p->config.vga_alpha_index].g;
    alpha_b = rm->palette[p->config.vga_alpha_index].b;

    /* Calculate MPEG source Y coordinate relative to display position */
    mpeg_y = displine - p->config.display_pos_y;

    /* Scale factor: if display_size is set, scale the MPEG picture */
    scale_x = p->config.display_size_w ? p->config.display_size_w : p->picture_w;
    scale_y = p->config.display_size_h ? p->config.display_size_h : p->picture_h;

    if (mpeg_y < 0 || mpeg_y >= scale_y)
        return;

    /* Map mpeg_y back to source coordinates */
    int src_y = (int)((uint32_t)mpeg_y * p->picture_h / (uint32_t)scale_y);
    if (src_y >= (int)p->picture_h)
        return;

    src = p->picture + src_y * p->picture_w * 3;

    for (x = 0; x < scale_x && (x + p->config.display_pos_x) < vga_w; x++) {
        int px = p->config.display_pos_x + x;
        int src_x = (int)((uint32_t)x * p->picture_w / (uint32_t)scale_x);

        if (px < 0)
            continue;

        if (p->config.under_vga) {
            /* MPEG is behind VGA — only draw where VGA pixel matches alpha key */
            uint32_t vga_pixel = dst[px];
            uint8_t vr = (vga_pixel >> 16) & 0xFF;
            uint8_t vg = (vga_pixel >> 8) & 0xFF;
            uint8_t vb = vga_pixel & 0xFF;

            if (vr == alpha_r && vg == alpha_g && vb == alpha_b) {
                const uint8_t *sp = src + src_x * 3;
                dst[px] = makecol32(sp[0], sp[1], sp[2]);
            }
        } else {
            /* MPEG is over VGA — always draw MPEG pixels (non-transparent) */
            const uint8_t *sp = src + src_x * 3;
            uint8_t mr = sp[0], mg = sp[1], mb = sp[2];
            if (mr || mg || mb)
                dst[px] = makecol32(mr, mg, mb);
        }
    }
}

/* ======================================================================== */
/*  I/O PORT handlers                                                       */
/* ======================================================================== */

static uint8_t
rm_io_read(uint16_t port, void *priv)
{
    rm_t *rm = (rm_t *)priv;
    (void)rm;

    switch (port - rm->base) {
        case 0x00:
            /* Status register — report as ready */
            return 0x00;
        case 0x02:
            return RM_DRIVER_VER_MAJOR;
        case 0x03:
            return RM_DRIVER_VER_MINOR;
        default:
            return 0xFF;
    }
}

static void
rm_io_write(uint16_t port, uint8_t val, void *priv)
{
    rm_t *rm = (rm_t *)priv;
    (void)rm;
    (void)val;

    switch (port - rm->base) {
        case 0x00:
            /* Command register — placeholder */
            break;
        default:
            break;
    }
}

/* ======================================================================== */
/*  DEVICE LIFECYCLE                                                        */
/* ======================================================================== */

static const device_config_t reelmagic_config[] = {
    {
        .name          = "base",
        .description   = "Address",
        .type          = CONFIG_HEX16,
        .default_string = "",
        .default_int   = 0x9800,
        .file_filter   = "",
        .spinner       = { 0 },
        .selection     = {
            { .description = "0x9800", .value = 0x9800 },
            { .description = "0x0260", .value = 0x0260 },
            { .description = ""                        }
        }
    },
    {
        .name          = "irq",
        .description   = "IRQ",
        .type          = CONFIG_SELECTION,
        .default_string = "",
        .default_int   = 11,
        .file_filter   = "",
        .spinner       = { 0 },
        .selection     = {
            { .description = "IRQ 9",  .value = 9  },
            { .description = "IRQ 10", .value = 10 },
            { .description = "IRQ 11", .value = 11 },
            { .description = ""                     }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

static void *
reelmagic_init(const device_t *info)
{
    rm_t *rm;

    rm = (rm_t *)calloc(1, sizeof(rm_t));
    if (!rm)
        return NULL;

    rm->base = device_get_config_hex16("base");
    rm->irq  = device_get_config_int("irq");

    /* Default player configuration */
    rm->default_config.video_output_visible = 1;
    rm->default_config.under_vga            = 0;
    rm->default_config.vga_alpha_index      = 0;
    rm->default_config.magic_decode_key     = COMMON_MAGIC_KEY;
    rm->default_config.display_pos_x        = 0;
    rm->default_config.display_pos_y        = 0;
    rm->default_config.display_size_w       = 0;
    rm->default_config.display_size_h       = 0;

    rm->active_player_idx = -1;

    /* Register I/O ports */
    io_sethandler(rm->base, 4, rm_io_read, NULL, NULL,
                  rm_io_write, NULL, NULL, rm);

    /* Register audio handler so MPEG audio mixes into the main sound output */
    sound_add_handler(rm_audio_get_buffer, rm);

    rm_state = rm;
    reelmagic_video_mixer_enabled = 1;

    pclog("ReelMagic: Initialized at port 0x%04X, IRQ %d\n", rm->base, rm->irq);

    return rm;
}

static void
reelmagic_close(void *priv)
{
    rm_t *rm = (rm_t *)priv;
    int   i;

    if (!rm)
        return;

    /* Destroy all players */
    for (i = 1; i <= REELMAGIC_MAX_PLAYERS; i++) {
        if (rm->players[i]) {
            player_destroy(rm->players[i]);
            rm->players[i] = NULL;
        }
    }

    io_removehandler(rm->base, 4, rm_io_read, NULL, NULL,
                     rm_io_write, NULL, NULL, rm);

    reelmagic_video_mixer_enabled = 0;
    rm_state = NULL;

    free(rm);
}

static void
reelmagic_speed_changed(void *priv)
{
    (void) priv;
}

const device_t reelmagic_device = {
    .name          = "ReelMagic (Sigma Designs REALmagic) MPEG Decoder",
    .internal_name = "reelmagic",
    .flags         = DEVICE_ISA16,
    .local         = 0,
    .init          = reelmagic_init,
    .close         = reelmagic_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = reelmagic_speed_changed,
    .force_redraw  = NULL,
    .config        = reelmagic_config
};
