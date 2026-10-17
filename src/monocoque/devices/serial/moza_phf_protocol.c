/*
 * MOZA PHF (Pedal Haptic Feedback) protocol implementation
 *
 * Protocol derived from giantorth/AZOM (GPL-3.0), commit 3557c0c (2026-10-15).
 * See moza_phf_protocol.h for full attribution.
 */

#include "moza_phf_protocol.h"

/* Clamp helpers */
static uint16_t clamp_u16(uint32_t val, uint16_t min, uint16_t max)
{
    if (val < min) return min;
    if (val > max) return max;
    return (uint16_t)val;
}

static uint16_t clamp_freq(uint16_t hz)
{
    return clamp_u16(hz, MOZA_PHF_FREQ_MIN, MOZA_PHF_FREQ_MAX);
}

/* Validate pedal (1-3) and slot (0-8) */
static int valid_pedal_slot(uint8_t pedal, uint8_t slot)
{
    return (pedal >= 1 && pedal <= 3 && slot <= 8);
}

uint8_t moza_phf_checksum(const uint8_t *logical, size_t len)
{
    if (logical == NULL || len == 0)
        return 0;

    uint32_t sum = MOZA_PHF_MAGIC;

    for (size_t i = 0; i < len; i++)
    {
        sum += logical[i];
        /* Add an extra 0x7E for each 0x7E found at index >= 2 */
        if (i >= 2 && logical[i] == MOZA_PHF_FRAME_START)
        {
            sum += MOZA_PHF_FRAME_START;
        }
    }

    return (uint8_t)(sum & 0xFF);
}

/*
 * Apply 0x7E escaping (StuffFrame): every 0x7E at index >= 2 is doubled.
 * Bytes 0-1 (start and length) are never escaped.
 */
static size_t stuff_frame(const uint8_t *logical, size_t logical_len,
                          uint8_t *wire, size_t wire_cap)
{
    size_t wi = 0;

    for (size_t i = 0; i < logical_len; i++)
    {
        if (wi >= wire_cap) return 0;
        wire[wi++] = logical[i];

        /* Escape 0x7E at index >= 2 by doubling it */
        if (i >= 2 && logical[i] == MOZA_PHF_FRAME_START)
        {
            if (wi >= wire_cap) return 0;
            wire[wi++] = MOZA_PHF_FRAME_START;
        }
    }

    return wi;
}

/*
 * Build a logical frame (before escaping).
 * Frame format:
 *   7E 0B 4D 12 01 SC PD SL EN DH DL FH FL SH SL CK
 *   0  1  2  3  4  5  6  7  8  9  10 11 12 13 14 15
 */
static size_t build_logical_frame(uint8_t subcmd, uint8_t pedal, uint8_t slot,
                                  uint8_t enable, uint16_t dur_ms,
                                  uint16_t freq, uint16_t strength,
                                  uint8_t *out)
{
    out[0]  = MOZA_PHF_FRAME_START;
    out[1]  = MOZA_PHF_PAYLOAD_LEN;
    out[2]  = MOZA_PHF_GROUP;
    out[3]  = MOZA_PHF_DEVICE;
    out[4]  = MOZA_PHF_VIBRATION_CMD;
    out[5]  = subcmd;
    out[6]  = pedal;
    out[7]  = slot;
    out[8]  = enable;
    out[9]  = (uint8_t)(dur_ms >> 8);    /* DH - duration high */
    out[10] = (uint8_t)(dur_ms & 0xFF);  /* DL - duration low */
    out[11] = (uint8_t)(freq >> 8);      /* FH - frequency high */
    out[12] = (uint8_t)(freq & 0xFF);    /* FL - frequency low */
    out[13] = (uint8_t)(strength >> 8);  /* SH - strength high */
    out[14] = (uint8_t)(strength & 0xFF);/* SL - strength low */
    out[15] = moza_phf_checksum(out, 15);

    return 16;
}

size_t moza_phf_build_set(uint8_t pedal, uint8_t slot,
                          uint32_t dur_ms, uint16_t freq_hz, uint16_t strength,
                          uint8_t *out, size_t outcap)
{
    if (out == NULL || outcap < MOZA_PHF_MAX_FRAME_SIZE)
        return 0;
    if (!valid_pedal_slot(pedal, slot))
        return 0;

    uint8_t logical[16];

    /* Clamp inputs for enabled frames - dur_ms is uint32_t to allow proper clamping */
    uint16_t clamped_dur = clamp_u16(dur_ms, MOZA_PHF_DUR_MIN, MOZA_PHF_DUR_MAX);
    /* Slot 8's position is 0-100; the 10 Hz floor would flatten the bottom
     * tenth of the travel onto 10. */
    uint16_t clamped_freq = (slot == MOZA_PHF_SLOT_TEXTURE)
                          ? clamp_u16(freq_hz, MOZA_PHF_POS_MIN, MOZA_PHF_POS_MAX)
                          : clamp_freq(freq_hz);
    /* Strength is already 0-65535, no clamping needed but cap at max */
    if (strength > MOZA_PHF_STRENGTH_MAX)
        strength = MOZA_PHF_STRENGTH_MAX;

    build_logical_frame(MOZA_PHF_SUBCMD_SET, pedal, slot,
                        1, /* enable */
                        clamped_dur, clamped_freq, strength,
                        logical);

    return stuff_frame(logical, 16, out, outcap);
}

size_t moza_phf_build_stop(uint8_t pedal, uint8_t slot,
                           uint8_t *out, size_t outcap)
{
    if (out == NULL || outcap < MOZA_PHF_MAX_FRAME_SIZE)
        return 0;
    if (!valid_pedal_slot(pedal, slot))
        return 0;

    uint8_t logical[16];

    /* Stop frames: enable=0, all values=0 (no clamping for disabled frames) */
    build_logical_frame(MOZA_PHF_SUBCMD_SET, pedal, slot,
                        0, /* enable */
                        0, 0, 0,
                        logical);

    return stuff_frame(logical, 16, out, outcap);
}

size_t moza_phf_build_query(uint8_t pedal, uint8_t slot,
                            uint8_t *out, size_t outcap)
{
    if (out == NULL || outcap < MOZA_PHF_MAX_FRAME_SIZE)
        return 0;
    if (!valid_pedal_slot(pedal, slot))
        return 0;

    uint8_t logical[16];

    /* Query frames: sub-command 0x02, zero-padded payload */
    build_logical_frame(MOZA_PHF_SUBCMD_QUERY, pedal, slot,
                        0, /* enable field (zero for query) */
                        0, 0, 0,
                        logical);

    return stuff_frame(logical, 16, out, outcap);
}

uint16_t moza_phf_freq_hz(double hz)
{
    if (hz < MOZA_PHF_FREQ_MIN) return MOZA_PHF_FREQ_MIN;
    if (hz > MOZA_PHF_FREQ_MAX) return MOZA_PHF_FREQ_MAX;
    return (uint16_t)(hz + 0.5);  /* round instead of truncate */
}

uint16_t moza_phf_position(double level01)
{
    if (level01 <= 0.0) return MOZA_PHF_POS_MIN;
    if (level01 >= 1.0) return MOZA_PHF_POS_MAX;

    return (uint16_t)(level01 * (double)MOZA_PHF_POS_MAX + 0.5);
}

uint16_t moza_phf_strength(double level01)
{
    if (level01 <= 0.0) return 0;
    if (level01 >= 1.0) return MOZA_PHF_STRENGTH_MAX;

    double val = level01 * (double)MOZA_PHF_STRENGTH_MAX;
    return (uint16_t)(val + 0.5);  /* round instead of truncate */
}
