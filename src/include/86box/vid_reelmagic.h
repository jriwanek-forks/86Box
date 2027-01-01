/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Definitions for the ReelMagic (Sigma Designs REALmagic)
 *          ISA MPEG-1 decoder card emulation.
 *
 *          Ported from DOSBox Staging.
 *
 * Authors: Jon Dennis (original DOSBox Staging implementation)
 *          The DOSBox Staging Team
 *
 *          Original Copyright 2022-2026 Jon Dennis.
 *          Original Copyright 2022-2026 The DOSBox Staging Team.
 */
#ifndef EMU_VID_REELMAGIC_H
#define EMU_VID_REELMAGIC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Configuration for an MPEG player instance */
typedef struct reelmagic_player_config_t {
    int      video_output_visible;
    int      under_vga;
    uint8_t  vga_alpha_index;
    uint32_t magic_decode_key;
    uint16_t display_pos_x;
    uint16_t display_pos_y;
    uint16_t display_size_w;
    uint16_t display_size_h;
} reelmagic_player_config_t;

/* Attributes of a loaded MPEG asset */
typedef struct reelmagic_player_attrs_t {
    uint16_t picture_width;
    uint16_t picture_height;
    uint8_t  handle_base;
    uint8_t  handle_demux;
    uint8_t  handle_video;
    uint8_t  handle_audio;
} reelmagic_player_attrs_t;

/*
 * The MPEG player handle type.  Handle 0 is invalid; 1+ are valid.
 */
typedef uint8_t reelmagic_handle_t;
#define REELMAGIC_INVALID_HANDLE 0
#define REELMAGIC_MAX_PLAYERS    16

/*
 * Video mixer state - the mixer composites MPEG video over/under the
 * primary VGA output.
 */
extern int reelmagic_video_mixer_enabled;

/* Called by the VGA palette write path to keep the MPEG overlay in sync. */
extern void reelmagic_set_palette(uint8_t entry, uint8_t r, uint8_t g, uint8_t b);

/*
 * Called during VGA vblank to composite the MPEG picture with the VGA
 * framebuffer.  If MPEG overlay is active, this writes the mixed output
 * into the target bitmap.
 */
extern void reelmagic_overlay_draw(void *svga, int displine);

#ifdef EMU_DEVICE_H
extern const device_t reelmagic_device;
#endif

#ifdef __cplusplus
}
#endif

#endif /* EMU_VID_REELMAGIC_H */
