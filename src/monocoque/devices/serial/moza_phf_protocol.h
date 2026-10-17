/*
 * MOZA PHF (Pedal Haptic Feedback) protocol implementation
 *
 * Protocol derived from giantorth/AZOM (GPL-3.0), commit 3557c0c (2026-10-15).
 * AZOM is a SimHub plugin that drives MOZA devices including the PHF.
 *
 * Sources within AZOM:
 *   - Protocol/MozaPedalHapticsProtocol.cs
 *   - Protocol/MozaProtocol.cs (checksum, StuffFrame)
 *   - docs/protocol/devices/pedal-haptics.md
 *   - tools/pedal-haptics-frame-check
 *
 * The PHF control box is AZOM's "S12 pedal vibration" module.
 * Direct USB connection: VID 0x346E, PID 0x002F, CDC-ACM serial, 115200 8N1.
 */

#ifndef MOZA_PHF_PROTOCOL_H
#define MOZA_PHF_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

/* Frame constants */
#define MOZA_PHF_FRAME_START      0x7E
#define MOZA_PHF_PAYLOAD_LEN      0x0B  /* logical length, before escaping */
#define MOZA_PHF_GROUP            0x4D
#define MOZA_PHF_DEVICE           0x12
#define MOZA_PHF_VIBRATION_CMD    0x01
#define MOZA_PHF_SUBCMD_SET       0x01
#define MOZA_PHF_SUBCMD_QUERY     0x02
#define MOZA_PHF_MAGIC            0x0D  /* checksum seed */

/* USB identifiers */
#define MOZA_PHF_USB_VID          0x346E
#define MOZA_PHF_USB_PID          0x002F
#define MOZA_PHF_BAUD             115200

/* Pedal identifiers (reverse of silkscreen order: CLUTCH/BRAKE/THROTTLE) */
#define MOZA_PHF_PEDAL_THROTTLE   1
#define MOZA_PHF_PEDAL_BRAKE      2
#define MOZA_PHF_PEDAL_CLUTCH     3

/* Effect slots */
#define MOZA_PHF_SLOT_TC          0  /* Traction control */
#define MOZA_PHF_SLOT_ABS         1  /* ABS */
#define MOZA_PHF_SLOT_LOCKUP      2  /* Lockup */
#define MOZA_PHF_SLOT_THRESHOLD   3  /* Brake threshold */
#define MOZA_PHF_SLOT_ENGINE      4  /* Engine (auto-expires ~1s) */
#define MOZA_PHF_SLOT_CLUTCH      5  /* Clutch bite */
#define MOZA_PHF_SLOT_GEAR        6  /* Gear shift */
#define MOZA_PHF_SLOT_SLIP        7  /* Wheel slip */
#define MOZA_PHF_SLOT_TEXTURE     8  /* Road texture (position stream) */

/* Value ranges */
#define MOZA_PHF_FREQ_MIN         10
#define MOZA_PHF_FREQ_MAX         100
/* Slot 8 reuses the frequency field as a 0-100 position, not a Hz value. */
#define MOZA_PHF_POS_MIN          0
#define MOZA_PHF_POS_MAX          100
#define MOZA_PHF_DUR_MIN          1
#define MOZA_PHF_DUR_MAX          60000
#define MOZA_PHF_STRENGTH_MAX     65535

/* Maximum wire frame size: 16 logical + up to 8 escaped 0x7E bytes */
#define MOZA_PHF_MAX_FRAME_SIZE   24

/**
 * Calculate the checksum for a MOZA PHF frame.
 *
 * The checksum is computed over the logical (unescaped) frame bytes,
 * starting from byte 0 (the 0x7E start marker) through the last payload byte
 * (excluding the checksum slot itself).
 *
 * Algorithm: start with 0x0D, add each byte, then add an extra 0x7E for each
 * 0x7E found at index >= 2. Result is masked to 8 bits.
 *
 * @param logical  Pointer to the logical frame bytes
 * @param len      Number of bytes (excluding the checksum byte itself)
 * @return         The computed checksum byte
 */
uint8_t moza_phf_checksum(const uint8_t *logical, size_t len);

/**
 * Build a SET frame to enable/update a vibration effect.
 *
 * Inputs are clamped to valid ranges:
 *   - dur_ms: 1-60000 (accepts uint32_t to allow proper clamping)
 *   - freq_hz: 10-100 (or 0-100 for slot 8 position)
 *   - strength: 0-65535
 *
 * @param pedal     Pedal number (1=throttle, 2=brake, 3=clutch)
 * @param slot      Effect slot (0-8)
 * @param dur_ms    Duration in milliseconds (clamped to 1-60000)
 * @param freq_hz   Frequency in Hz, clamped to 10-100. For slot 8
 *                  (MOZA_PHF_SLOT_TEXTURE) this field is a suspension
 *                  position instead and is clamped to 0-100.
 * @param strength  Strength 0-65535 (0x3333 = 20%)
 * @param out       Output buffer for wire bytes (must be >= MOZA_PHF_MAX_FRAME_SIZE)
 * @param outcap    Capacity of output buffer
 * @return          Number of bytes written, or 0 on error
 */
size_t moza_phf_build_set(uint8_t pedal, uint8_t slot,
                          uint32_t dur_ms, uint16_t freq_hz, uint16_t strength,
                          uint8_t *out, size_t outcap);

/**
 * Build a STOP frame to disable an effect slot.
 *
 * Stop frames have enable=0 and all values set to 0.
 *
 * @param pedal     Pedal number (1=throttle, 2=brake, 3=clutch)
 * @param slot      Effect slot (0-8)
 * @param out       Output buffer for wire bytes
 * @param outcap    Capacity of output buffer
 * @return          Number of bytes written, or 0 on error
 */
size_t moza_phf_build_stop(uint8_t pedal, uint8_t slot,
                           uint8_t *out, size_t outcap);

/**
 * Build a QUERY frame to read the state of an effect slot.
 *
 * Query frames use sub-command 0x02 with a zero-padded payload.
 *
 * @param pedal     Pedal number (1=throttle, 2=brake, 3=clutch)
 * @param slot      Effect slot (0-8)
 * @param out       Output buffer for wire bytes
 * @param outcap    Capacity of output buffer
 * @return          Number of bytes written, or 0 on error
 */
size_t moza_phf_build_query(uint8_t pedal, uint8_t slot,
                            uint8_t *out, size_t outcap);

/**
 * Convert a frequency value in Hz to the protocol's u16 representation.
 * Clamps to 10-100 Hz range.
 *
 * @param hz  Frequency in Hz
 * @return    Clamped u16 value for the protocol
 */
uint16_t moza_phf_freq_hz(double hz);

/**
 * Convert a 0.0-1.0 strength level to the protocol's u16 representation.
 * Clamps to 0-65535 range.
 *
 * @param level01  Strength level (0.0 = off, 1.0 = full)
 * @return         u16 value for the protocol (0-65535)
 */
uint16_t moza_phf_strength(double level01);

/**
 * Encode a normalised level as a slot 8 suspension position.
 *
 * @param level01   Normalised level; values outside 0.0-1.0 are clamped
 * @return          Position 0-100
 */
uint16_t moza_phf_position(double level01);

#endif /* MOZA_PHF_PROTOCOL_H */
