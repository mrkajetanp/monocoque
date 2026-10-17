/*
 * MOZA PHF (Pedal Haptic Feedback) device driver
 *
 * Sends haptic effects to the MOZA PHF control box over serial (CDC-ACM).
 * One device entry corresponds to one effect on one pedal.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "moza_phf.h"
#include "moza_phf_protocol.h"
#include "../serialadapter.h"
#include "../hapticeffect.h"
#include "../../slog/slog.h"

#define MOZA_PHF_TIMEOUT       1000

/* Frames must outlast several ticks, since monocoque_serial_write() drops
 * refreshes when the shared port is busy. Derived from fps, not fixed: at
 * fps=10 a 100ms duration would leave no margin at all. */
#define MOZA_PHF_DURATION_MIN_MS   100
#define MOZA_PHF_DURATION_TICKS    4
#define MOZA_PHF_DEFAULT_FPS       60

/* Default frequencies per effect type (Hz) */
#define DEFAULT_FREQ_ABS       50
#define DEFAULT_FREQ_TYRELOCK  50
#define DEFAULT_FREQ_TYRESLIP  40
#define DEFAULT_FREQ_GEAR      60
#define DEFAULT_FREQ_ENGINE    20
#define DEFAULT_FREQ_ENGINE_MAX 80

/* Suspension velocity (m/s) that maps to position 100. A guess, not a
 * measurement -- needs tuning on hardware. Scaled by ampfactor. */
#define TEXTURE_FULL_SCALE_MPS  0.5

/* Map effect type to default slot */
static uint8_t effect_to_slot(VibrationEffectType effect)
{
    switch (effect)
    {
        case EFFECT_ABSBRAKES: return MOZA_PHF_SLOT_ABS;
        case EFFECT_TYRELOCK:  return MOZA_PHF_SLOT_LOCKUP;
        case EFFECT_TYRESLIP:  return MOZA_PHF_SLOT_SLIP;
        case EFFECT_ENGINERPM: return MOZA_PHF_SLOT_ENGINE;
        case EFFECT_GEARSHIFT: return MOZA_PHF_SLOT_GEAR;
        case EFFECT_SUSPENSION: return MOZA_PHF_SLOT_TEXTURE;
        default:               return MOZA_PHF_SLOT_TC;
    }
}

/*
 * Set up default frequency and modulation based on effect type.
 * Note: May modify he->modulationType for Engine effects.
 */
static void setup_defaults(SerialDevice *sd, HapticEffect *he)
{
    uint16_t base = (uint16_t)he->basefrequency;
    uint16_t max = (uint16_t)he->frequencyMax;

    if (base == 0)
    {
        switch (he->effecttype)
        {
            case EFFECT_ABSBRAKES: base = DEFAULT_FREQ_ABS; break;
            case EFFECT_TYRELOCK:  base = DEFAULT_FREQ_TYRELOCK; break;
            case EFFECT_TYRESLIP:  base = DEFAULT_FREQ_TYRESLIP; break;
            case EFFECT_GEARSHIFT: base = DEFAULT_FREQ_GEAR; break;
            case EFFECT_ENGINERPM:
                base = DEFAULT_FREQ_ENGINE;
                if (max == 0) max = DEFAULT_FREQ_ENGINE_MAX;
                /* Engine defaults to frequency modulation */
                if (he->modulationType == EFFECT_MODULATION_NONE)
                    he->modulationType = EFFECT_MODULATION_FREQUENCY;
                break;
            case EFFECT_SUSPENSION:
                /* No frequency to modulate on slot 8, so refuse it loudly
                 * rather than doing nothing. */
                if (he->modulationType == EFFECT_MODULATION_FREQUENCY)
                {
                    slogw("MOZA PHF: modulation \"frequency\" is meaningless for "
                          "Suspension (slot 8 streams a position, not a frequency); "
                          "falling back to none. Use \"amplify\" to scale strength "
                          "with surface roughness.");
                    he->modulationType = EFFECT_MODULATION_NONE;
                }
                break;
            default: base = 50; break;
        }
    }

    sd->u.phf.base_freq = base;
    sd->u.phf.max_freq = (max > base) ? max : base;
}

static double suspension_velocity(SimData *simdata, int tyre)
{
    double sum = 0.0;
    int n = 0;

    if (tyre == FRONTLEFT  || tyre == FRONTS || tyre == ALLFOUR) { sum += simdata->suspvelocity[0]; n++; }
    if (tyre == FRONTRIGHT || tyre == FRONTS || tyre == ALLFOUR) { sum += simdata->suspvelocity[1]; n++; }
    if (tyre == REARLEFT   || tyre == REARS  || tyre == ALLFOUR) { sum += simdata->suspvelocity[2]; n++; }
    if (tyre == REARRIGHT  || tyre == REARS  || tyre == ALLFOUR) { sum += simdata->suspvelocity[3]; n++; }

    if (n == 0)
        return 0.0;

    return sum / (double)n;
}

/* 0.0-1.0 road roughness; 0 below `threshold` so a flat road stays quiet. */
static double texture_level(SerialDevice *sd, HapticEffect *he, SimData *simdata)
{
    double vel = suspension_velocity(simdata, he->tyre);

    if (vel <= he->threshold)
        return 0.0;

    double scale = TEXTURE_FULL_SCALE_MPS;
    if (sd->ampfactor > 0.0)
        scale /= sd->ampfactor;

    double x = (vel - he->threshold) / scale;
    if (x > 1.0) x = 1.0;
    if (x < 0.0) x = 0.0;

    return x;
}

/* Not compute_output(): that would re-apply ampfactor, which texture_level()
 * has already folded into its scale. */
static uint16_t texture_strength(HapticEffect *he, double x)
{
    double pct = (double)he->baseamplitude / 100.0;

    if (he->modulationType == EFFECT_MODULATION_AMPLIFY)
    {
        pct = ((double)he->baseamplitude +
               ((double)he->amplitudeMax - (double)he->baseamplitude) * x) / 100.0;
    }

    return moza_phf_strength(pct);
}

/* Compute frequency and strength from play value and modulation settings */
static void compute_output(SerialDevice *sd, HapticEffect *he, double play,
                           uint16_t *out_freq, uint16_t *out_strength)
{
    double x = play * sd->ampfactor;
    if (x > 1.0) x = 1.0;
    if (x < 0.0) x = 0.0;

    uint16_t freq = sd->u.phf.base_freq;
    double strength_pct = (double)he->baseamplitude / 100.0;

    switch (he->modulationType)
    {
        case EFFECT_MODULATION_FREQUENCY:
            /* Cast to int32_t to avoid underflow if max_freq < base_freq */
            freq = (uint16_t)(sd->u.phf.base_freq +
                   (int32_t)(sd->u.phf.max_freq - sd->u.phf.base_freq) * x);
            break;

        case EFFECT_MODULATION_AMPLIFY:
            strength_pct = ((double)he->baseamplitude +
                           ((double)he->amplitudeMax - (double)he->baseamplitude) * x) / 100.0;
            break;

        case EFFECT_MODULATION_NONE:
        default:
            break;
    }

    *out_freq = moza_phf_freq_hz((double)freq);
    *out_strength = moza_phf_strength(strength_pct);
}

int moza_phf_init(SerialDevice *serialdevice, const char *portdev)
{
    slogi("Initializing MOZA PHF device on port %s", portdev);

    int id = monocoque_serial_open(serialdevice, portdev);
    if (id < 0)
    {
        sloge("MOZA PHF: Failed to open port %s", portdev);
        return id;
    }
    serialdevice->id = id;

    /* Drain any stale input data */
    monocoque_serial_drain(id);

    /* Send initial stop frame to ensure known state */
    uint8_t frame[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_stop(serialdevice->u.phf.pedal,
                                      serialdevice->u.phf.slot,
                                      frame, sizeof(frame));
    if (len > 0)
    {
        monocoque_serial_write_block(serialdevice->id, frame, len, MOZA_PHF_TIMEOUT);
    }

    slogi("MOZA PHF: Initialized pedal=%d slot=%d",
          serialdevice->u.phf.pedal, serialdevice->u.phf.slot);

    return 0;
}

int moza_phf_update(SimDevice *this, SimData *simdata)
{
    SerialDevice *sd = (SerialDevice *)this->derived;
    HapticEffect *he = &this->hapticeffect;

    /* Drain any pending input to prevent buffer buildup */
    monocoque_serial_drain(sd->id);

    uint8_t frame[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = 0;
    int active = 0;

    uint16_t freq = sd->u.phf.base_freq;
    uint16_t strength = 0;

    switch (he->effecttype)
    {
        case EFFECT_ABSBRAKES:
        case EFFECT_TYRELOCK:
        case EFFECT_TYRESLIP:
        {
            double play = slipeffect(simdata, he);
            if (play > 0)
            {
                compute_output(sd, he, play, &freq, &strength);
                active = 1;
            }
            break;
        }

        case EFFECT_ENGINERPM:
        {
            if (simdata->rpms > 0 && simdata->maxrpm > 0)
            {
                double x = (double)simdata->rpms / (double)simdata->maxrpm;
                compute_output(sd, he, x, &freq, &strength);
                active = 1;
            }
            break;
        }

        case EFFECT_GEARSHIFT:
        {
            /* Send one frame on gear change, then let duration expire */
            if (simdata->gear != sd->u.phf.last_gear && simdata->gear > 1)
            {
                /* Guard against negative duration wrapping to huge uint32_t */
                uint32_t dur_ms;
                if (he->duration <= 0)
                    dur_ms = 125;  /* default 125ms */
                else
                    dur_ms = (uint32_t)(he->duration * 1000);

                strength = moza_phf_strength((double)he->baseamplitude / 100.0);

                len = moza_phf_build_set(sd->u.phf.pedal, sd->u.phf.slot,
                                         dur_ms, freq, strength,
                                         frame, sizeof(frame));
                if (len > 0)
                {
                    monocoque_serial_write(sd->id, frame, len, MOZA_PHF_TIMEOUT);
                    slogt("MOZA PHF: Gear shift pedal=%d slot=%d dur=%u freq=%u str=%u",
                          sd->u.phf.pedal, sd->u.phf.slot, dur_ms, freq, strength);
                }
            }
            sd->u.phf.last_gear = simdata->gear;
            /* Gear effect is fire-and-forget, no continuous streaming */
            return 0;
        }

        case EFFECT_SUSPENSION:
        {
            /* Slot 8's frequency field is a 0-100 position, and the box
             * needs it to keep changing to produce anything. */
            double x = texture_level(sd, he, simdata);
            if (x > 0.0)
            {
                strength = texture_strength(he, x);
                freq = moza_phf_position(x);
                active = 1;
            }
            break;
        }

        default:
            return 0;
    }

    /* Continuous streaming effects */
    if (active)
    {
        len = moza_phf_build_set(sd->u.phf.pedal, sd->u.phf.slot,
                                 sd->u.phf.duration_ms, freq, strength,
                                 frame, sizeof(frame));
        if (len > 0)
        {
            monocoque_serial_write(sd->id, frame, len, MOZA_PHF_TIMEOUT);
            if (he->effecttype == EFFECT_SUSPENSION)
            {
                /* suspvel is the number to tune TEXTURE_FULL_SCALE_MPS against. */
                slogt("MOZA PHF: Active pedal=%d slot=%d pos=%u str=%u suspvel=%.4f m/s",
                      sd->u.phf.pedal, sd->u.phf.slot, freq, strength,
                      suspension_velocity(simdata, he->tyre));
            }
            else
            {
                slogt("MOZA PHF: Active pedal=%d slot=%d freq=%u str=%u",
                      sd->u.phf.pedal, sd->u.phf.slot, freq, strength);
            }
        }
        sd->u.phf.was_active = 1;
    }
    else if (sd->u.phf.was_active)
    {
        /* Transition to inactive: send stop */
        len = moza_phf_build_stop(sd->u.phf.pedal, sd->u.phf.slot,
                                  frame, sizeof(frame));
        if (len > 0)
        {
            monocoque_serial_write_block(sd->id, frame, len, MOZA_PHF_TIMEOUT);
            slogt("MOZA PHF: Stop pedal=%d slot=%d", sd->u.phf.pedal, sd->u.phf.slot);
        }
        sd->u.phf.was_active = 0;
    }

    return 0;
}

int moza_phf_free(SimDevice *this)
{
    SerialDevice *sd = (SerialDevice *)this->derived;

    /* Send blocking stop frame */
    uint8_t frame[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_stop(sd->u.phf.pedal, sd->u.phf.slot,
                                      frame, sizeof(frame));
    if (len > 0)
    {
        monocoque_serial_write_block(sd->id, frame, len, MOZA_PHF_TIMEOUT);
        slogi("MOZA PHF: Sent stop on free pedal=%d slot=%d",
              sd->u.phf.pedal, sd->u.phf.slot);
    }

    monocoque_serial_free(sd);
    free(sd);

    return 0;
}

/* Called during device setup to initialize PHF-specific fields */
void moza_phf_setup(SerialDevice *sd, DeviceSettings *ds, HapticEffect *he)
{
    sd->u.phf.pedal = ds->serialdevsettings.pedal;
    sd->u.phf.was_active = 0;
    sd->u.phf.last_gear = 0;

    /* Use configured slot or default based on effect type */
    if (ds->serialdevsettings.slot >= 0 && ds->serialdevsettings.slot <= 8)
    {
        sd->u.phf.slot = (uint8_t)ds->serialdevsettings.slot;
    }
    else
    {
        sd->u.phf.slot = effect_to_slot(he->effecttype);
    }

    setup_defaults(sd, he);

    /* Derive the per-frame duration from this device's tick rate. */
    uint32_t fps = (ds->fps > 0) ? ds->fps : MOZA_PHF_DEFAULT_FPS;
    uint32_t tick_ms = 1000u / fps;
    uint32_t dur = tick_ms * MOZA_PHF_DURATION_TICKS;
    if (dur < MOZA_PHF_DURATION_MIN_MS)
        dur = MOZA_PHF_DURATION_MIN_MS;
    if (dur > MOZA_PHF_DUR_MAX)
        dur = MOZA_PHF_DUR_MAX;
    sd->u.phf.duration_ms = (uint16_t)dur;

    slogt("MOZA PHF setup: pedal=%d slot=%d base_freq=%d max_freq=%d effect=%d "
          "fps=%u tick=%ums duration=%ums",
          sd->u.phf.pedal, sd->u.phf.slot, sd->u.phf.base_freq,
          sd->u.phf.max_freq, he->effecttype, fps, tick_ms,
          sd->u.phf.duration_ms);
}
