/*
 * Unit tests for MOZA PHF protocol implementation.
 *
 * Tests verify against reference vectors from AZOM (giantorth/AZOM, GPL-3.0,
 * commit 3557c0c). These are from AZOM's tools/pedal-haptics-frame-check which
 * has 32/32 tests passing.
 *
 * The test vectors come from a written spec, not a USB capture.
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "../src/monocoque/devices/serial/moza_phf_protocol.h"

static int tests_run = 0;
static int tests_passed = 0;

static void print_hex(const char *label, const uint8_t *data, size_t len)
{
    printf("  %s: ", label);
    for (size_t i = 0; i < len; i++)
        printf("%02x ", data[i]);
    printf("\n");
}

static int check_frame(const char *name,
                       const uint8_t *expected, size_t expected_len,
                       const uint8_t *actual, size_t actual_len)
{
    tests_run++;

    if (actual_len != expected_len)
    {
        printf("FAIL: %s - length mismatch (expected %zu, got %zu)\n",
               name, expected_len, actual_len);
        print_hex("expected", expected, expected_len);
        print_hex("actual  ", actual, actual_len);
        return 0;
    }

    if (memcmp(expected, actual, expected_len) != 0)
    {
        printf("FAIL: %s - content mismatch\n", name);
        print_hex("expected", expected, expected_len);
        print_hex("actual  ", actual, actual_len);
        return 0;
    }

    printf("PASS: %s\n", name);
    tests_passed++;
    return 1;
}

static int check_value(const char *name, uint16_t expected, uint16_t actual)
{
    tests_run++;

    if (expected != actual)
    {
        printf("FAIL: %s - expected 0x%04x (%u), got 0x%04x (%u)\n",
               name, expected, expected, actual, actual);
        return 0;
    }

    printf("PASS: %s\n", name);
    tests_passed++;
    return 1;
}

/*
 * AZOM reference vectors (logical bytes, from direct-USB spec):
 *
 * ABS  brake 500ms 50Hz str 0x8000   7e 0b 4d 12 01 01 02 01 01 01 f4 00 32 80 00 a2
 * ABS  brake stop                    7e 0b 4d 12 01 01 02 01 00 00 00 00 00 00 00 fa
 * TC   brake stop                    7e 0b 4d 12 01 01 02 00 00 00 00 00 00 00 00 f9
 * TC   brake 500ms 50Hz 20%          7e 0b 4d 12 01 01 02 00 01 01 f4 00 32 33 33 87
 * Eng  brake 1000ms 60Hz 20%         7e 0b 4d 12 01 01 02 04 01 03 e8 00 3c 33 33 8b
 * Query brake slot 0                 7e 0b 4d 12 01 02 02 00 00 00 00 00 00 00 00 fa
 *
 * Note: These vectors have no 0x7E in payload, so wire bytes = logical bytes.
 */

static void test_abs_brake_500ms_50hz_str8000(void)
{
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x01,
        0x01, 0x01, 0xf4, 0x00, 0x32, 0x80, 0x00, 0xa2
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_set(
        MOZA_PHF_PEDAL_BRAKE,   /* pedal 2 */
        MOZA_PHF_SLOT_ABS,      /* slot 1 */
        500,                    /* 500ms */
        50,                     /* 50Hz */
        0x8000,                 /* strength */
        out, sizeof(out)
    );

    check_frame("ABS brake 500ms 50Hz str 0x8000", expected, sizeof(expected), out, len);
}

static void test_abs_brake_stop(void)
{
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfa
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_stop(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_ABS,
        out, sizeof(out)
    );

    check_frame("ABS brake stop", expected, sizeof(expected), out, len);
}

static void test_tc_brake_stop(void)
{
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf9
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_stop(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_TC,
        out, sizeof(out)
    );

    check_frame("TC brake stop", expected, sizeof(expected), out, len);
}

static void test_tc_brake_500ms_50hz_20pct(void)
{
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x00,
        0x01, 0x01, 0xf4, 0x00, 0x32, 0x33, 0x33, 0x87
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    /* 20% = 0x3333 */
    size_t len = moza_phf_build_set(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_TC,
        500,
        50,
        0x3333,
        out, sizeof(out)
    );

    check_frame("TC brake 500ms 50Hz 20%", expected, sizeof(expected), out, len);
}

static void test_engine_brake_1000ms_60hz_20pct(void)
{
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x04,
        0x01, 0x03, 0xe8, 0x00, 0x3c, 0x33, 0x33, 0x8b
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_set(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_ENGINE,
        1000,
        60,
        0x3333,
        out, sizeof(out)
    );

    check_frame("Engine brake 1000ms 60Hz 20%", expected, sizeof(expected), out, len);
}

static void test_query_brake_slot0(void)
{
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x02, 0x02, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfa
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_query(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_TC,
        out, sizeof(out)
    );

    check_frame("Query brake slot 0", expected, sizeof(expected), out, len);
}

/*
 * Escaping test vectors (from AZOM, cross-checked against frame builder):
 *
 * Slip throttle 100ms 40Hz str 0x7E00 (0x7E in payload)
 *   logical: 7e 0b 4d 12 01 01 01 07 01 00 64 00 28 7e 00 88
 *   wire:    7e 0b 4d 12 01 01 01 07 01 00 64 00 28 7e 7e 00 88
 *
 * ABS brake 100ms 83Hz str 0x6666 (checksum == 0x7E)
 *   logical: 7e 0b 4d 12 01 01 02 01 01 00 64 00 53 66 66 7e
 *   wire:    7e 0b 4d 12 01 01 02 01 01 00 64 00 53 66 66 7e 7e
 */

static void test_escape_payload_7e(void)
{
    /* Slip throttle 100ms 40Hz str 0x7E00 */
    const uint8_t expected_wire[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x01, 0x07,
        0x01, 0x00, 0x64, 0x00, 0x28, 0x7e, 0x7e, 0x00, 0x88
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_set(
        MOZA_PHF_PEDAL_THROTTLE,  /* pedal 1 */
        MOZA_PHF_SLOT_SLIP,       /* slot 7 */
        100,                      /* 100ms */
        40,                       /* 40Hz */
        0x7E00,                   /* strength with 0x7E high byte */
        out, sizeof(out)
    );

    check_frame("Escape: payload 0x7E (slip throttle)", expected_wire, sizeof(expected_wire), out, len);
}

static void test_escape_checksum_7e(void)
{
    /* ABS brake 100ms 83Hz str 0x6666 - checksum happens to be 0x7E */
    const uint8_t expected_wire[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x01,
        0x01, 0x00, 0x64, 0x00, 0x53, 0x66, 0x66, 0x7e, 0x7e
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_set(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_ABS,
        100,
        83,
        0x6666,
        out, sizeof(out)
    );

    check_frame("Escape: checksum 0x7E (ABS brake)", expected_wire, sizeof(expected_wire), out, len);
}

/* Verify the query reply checksum (we don't build replies, but can verify checksum) */
static void test_query_reply_checksum(void)
{
    /* Query reply (disabled, cleared): 7e 0b cd 21 01 02 02 00 00 00 00 00 00 00 00 89 */
    const uint8_t reply[] = {
        0x7e, 0x0b, 0xcd, 0x21, 0x01, 0x02, 0x02, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };

    uint8_t expected_checksum = 0x89;
    uint8_t actual_checksum = moza_phf_checksum(reply, sizeof(reply));

    check_value("Query reply checksum", expected_checksum, actual_checksum);
}

/* Clamping tests */
static void test_clamp_freq_low(void)
{
    /* 5 Hz should clamp to 10 Hz */
    uint16_t result = moza_phf_freq_hz(5.0);
    check_value("Clamp freq 5 -> 10", MOZA_PHF_FREQ_MIN, result);
}

static void test_clamp_freq_high(void)
{
    /* 250 Hz should clamp to 100 Hz */
    uint16_t result = moza_phf_freq_hz(250.0);
    check_value("Clamp freq 250 -> 100", MOZA_PHF_FREQ_MAX, result);
}

static void test_clamp_strength_high(void)
{
    /* 1.2 should clamp to 65535 */
    uint16_t result = moza_phf_strength(1.2);
    check_value("Clamp strength 1.2 -> 65535", MOZA_PHF_STRENGTH_MAX, result);
}

static void test_clamp_duration_high(void)
{
    /* 90000ms should clamp to 60000ms */
    const uint8_t expected[] = {
        0x7e, 0x0b, 0x4d, 0x12, 0x01, 0x01, 0x02, 0x00,
        0x01, 0xea, 0x60,  /* 60000 = 0xEA60 */
        0x00, 0x32,        /* 50Hz */
        0x33, 0x33,        /* 20% */
        0x00               /* checksum will be calculated */
    };
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    size_t len = moza_phf_build_set(
        MOZA_PHF_PEDAL_BRAKE,
        MOZA_PHF_SLOT_TC,
        90000,  /* should clamp to 60000 */
        50,
        0x3333,
        out, sizeof(out)
    );

    tests_run++;
    /* Just verify the duration bytes are 0xEA 0x60 (60000) */
    if (len >= 11 && out[9] == 0xea && out[10] == 0x60)
    {
        printf("PASS: Clamp duration 90000 -> 60000\n");
        tests_passed++;
    }
    else
    {
        printf("FAIL: Clamp duration 90000 -> 60000 - expected dur bytes EA 60, got %02x %02x\n",
               len >= 10 ? out[9] : 0, len >= 11 ? out[10] : 0);
    }
}

static void test_strength_conversion(void)
{
    /* 20% = 0.2 * 65535 = 13107 = 0x3333 (with rounding) */
    uint16_t result = moza_phf_strength(0.2);
    check_value("Strength 0.2 -> 0x3333", 0x3333, result);
}

/* Edge case tests for defensive programming */
static void test_invalid_pedal(void)
{
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    /* Pedal 0 is invalid (must be 1-3) */
    size_t len = moza_phf_build_set(0, MOZA_PHF_SLOT_ABS, 100, 50, 0x8000,
                                     out, sizeof(out));
    tests_run++;
    if (len == 0) {
        printf("PASS: Invalid pedal 0 returns 0\n");
        tests_passed++;
    } else {
        printf("FAIL: Invalid pedal 0 should return 0, got %zu\n", len);
    }

    /* Pedal 4 is invalid */
    len = moza_phf_build_set(4, MOZA_PHF_SLOT_ABS, 100, 50, 0x8000,
                             out, sizeof(out));
    tests_run++;
    if (len == 0) {
        printf("PASS: Invalid pedal 4 returns 0\n");
        tests_passed++;
    } else {
        printf("FAIL: Invalid pedal 4 should return 0, got %zu\n", len);
    }
}

static void test_invalid_slot(void)
{
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    /* Slot 9 is invalid (must be 0-8) */
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, 9, 100, 50, 0x8000,
                                     out, sizeof(out));
    tests_run++;
    if (len == 0) {
        printf("PASS: Invalid slot 9 returns 0\n");
        tests_passed++;
    } else {
        printf("FAIL: Invalid slot 9 should return 0, got %zu\n", len);
    }
}

static void test_null_buffer(void)
{
    /* NULL buffer should return 0 */
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_ABS,
                                     100, 50, 0x8000, NULL, 24);
    tests_run++;
    if (len == 0) {
        printf("PASS: NULL buffer returns 0\n");
        tests_passed++;
    } else {
        printf("FAIL: NULL buffer should return 0, got %zu\n", len);
    }
}

static void test_buffer_too_small(void)
{
    uint8_t out[8];  /* Too small */

    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_ABS,
                                     100, 50, 0x8000, out, sizeof(out));
    tests_run++;
    if (len == 0) {
        printf("PASS: Buffer too small returns 0\n");
        tests_passed++;
    } else {
        printf("FAIL: Buffer too small should return 0, got %zu\n", len);
    }
}

static void test_duration_clamp_low(void)
{
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];

    /* Duration 0 should clamp to 1 */
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_TC,
                                     0, 50, 0x3333, out, sizeof(out));
    tests_run++;
    /* Check duration bytes are 0x00 0x01 (1ms) */
    if (len >= 11 && out[9] == 0x00 && out[10] == 0x01) {
        printf("PASS: Duration 0 clamped to 1\n");
        tests_passed++;
    } else {
        printf("FAIL: Duration 0 should clamp to 1, got %02x %02x\n",
               len >= 10 ? out[9] : 0, len >= 11 ? out[10] : 0);
    }
}

static void test_negative_strength(void)
{
    uint16_t result = moza_phf_strength(-0.5);
    check_value("Negative strength -0.5 -> 0", 0, result);
}

static void test_checksum_null(void)
{
    uint8_t result = moza_phf_checksum(NULL, 10);
    tests_run++;
    if (result == 0) {
        printf("PASS: Checksum NULL returns 0\n");
        tests_passed++;
    } else {
        printf("FAIL: Checksum NULL should return 0, got %u\n", result);
    }
}

/* Slot 8's frequency field is a 0-100 position, so the 10-100 Hz clamp that
 * applies to every other slot must not apply here. */

static void test_texture_position_below_freq_floor(void)
{
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_TEXTURE,
                                    100, 3 /* position 3, below the 10Hz floor */,
                                    0x3333, out, sizeof(out));
    tests_run++;
    /* position lands in the frequency field: bytes 11 (high) and 12 (low) */
    if (len >= 13 && out[11] == 0x00 && out[12] == 0x03)
    {
        printf("PASS: Slot 8 position 3 is not clamped to 10\n");
        tests_passed++;
    }
    else
    {
        printf("FAIL: Slot 8 position 3 - expected freq field 00 03, got %02x %02x\n",
               len >= 12 ? out[11] : 0, len >= 13 ? out[12] : 0);
    }
}

static void test_texture_position_zero_preserved(void)
{
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_TEXTURE,
                                    100, 0, 0x3333, out, sizeof(out));
    tests_run++;
    if (len >= 13 && out[11] == 0x00 && out[12] == 0x00)
    {
        printf("PASS: Slot 8 position 0 stays 0\n");
        tests_passed++;
    }
    else
    {
        printf("FAIL: Slot 8 position 0 - expected freq field 00 00, got %02x %02x\n",
               len >= 12 ? out[11] : 0, len >= 13 ? out[12] : 0);
    }
}

static void test_texture_position_clamped_high(void)
{
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_TEXTURE,
                                    100, 250, 0x3333, out, sizeof(out));
    tests_run++;
    if (len >= 13 && out[11] == 0x00 && out[12] == 0x64)  /* 100 */
    {
        printf("PASS: Slot 8 position 250 clamps to 100\n");
        tests_passed++;
    }
    else
    {
        printf("FAIL: Slot 8 position 250 - expected freq field 00 64, got %02x %02x\n",
               len >= 12 ? out[11] : 0, len >= 13 ? out[12] : 0);
    }
}

static void test_other_slots_still_clamp_freq(void)
{
    /* Regression guard: the slot 8 carve-out must not leak into other slots. */
    uint8_t out[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_set(MOZA_PHF_PEDAL_BRAKE, MOZA_PHF_SLOT_ABS,
                                    100, 3, 0x3333, out, sizeof(out));
    tests_run++;
    if (len >= 13 && out[11] == 0x00 && out[12] == 0x0a)  /* clamped up to 10 */
    {
        printf("PASS: Slot 1 freq 3 still clamps to 10\n");
        tests_passed++;
    }
    else
    {
        printf("FAIL: Slot 1 freq 3 - expected freq field 00 0a, got %02x %02x\n",
               len >= 12 ? out[11] : 0, len >= 13 ? out[12] : 0);
    }
}

static void test_position_encoder(void)
{
    struct { double in; uint16_t want; const char* label; } cases[] = {
        { -0.5, 0,   "position -0.5 -> 0" },
        {  0.0, 0,   "position 0.0 -> 0" },
        {  0.5, 50,  "position 0.5 -> 50" },
        {  1.0, 100, "position 1.0 -> 100" },
        {  1.7, 100, "position 1.7 -> 100" },
    };
    for (size_t i = 0; i < sizeof(cases)/sizeof(cases[0]); i++)
    {
        check_value(cases[i].label, cases[i].want, moza_phf_position(cases[i].in));
    }
}

int main(void)
{
    printf("=== MOZA PHF Protocol Tests ===\n\n");

    /* AZOM reference vectors */
    printf("-- AZOM Reference Vectors --\n");
    test_abs_brake_500ms_50hz_str8000();
    test_abs_brake_stop();
    test_tc_brake_stop();
    test_tc_brake_500ms_50hz_20pct();
    test_engine_brake_1000ms_60hz_20pct();
    test_query_brake_slot0();

    /* Escaping tests */
    printf("\n-- Escaping Tests --\n");
    test_escape_payload_7e();
    test_escape_checksum_7e();

    /* Checksum verification */
    printf("\n-- Checksum Verification --\n");
    test_query_reply_checksum();

    /* Clamping tests */
    printf("\n-- Clamping Tests --\n");
    test_clamp_freq_low();
    test_clamp_freq_high();
    test_clamp_strength_high();
    test_clamp_duration_high();

    /* Slot 8 road-texture position semantics */
    printf("\n-- Slot 8 Road Texture --\n");
    test_texture_position_below_freq_floor();
    test_texture_position_zero_preserved();
    test_texture_position_clamped_high();
    test_other_slots_still_clamp_freq();
    test_position_encoder();

    /* Conversion tests */
    printf("\n-- Conversion Tests --\n");
    test_strength_conversion();

    /* Edge case / defensive programming tests */
    printf("\n-- Edge Case Tests --\n");
    test_invalid_pedal();
    test_invalid_slot();
    test_null_buffer();
    test_buffer_too_small();
    test_duration_clamp_low();
    test_negative_strength();
    test_checksum_null();

    printf("\n=== Results: %d/%d tests passed ===\n", tests_passed, tests_run);

    return (tests_passed == tests_run) ? 0 : 1;
}
