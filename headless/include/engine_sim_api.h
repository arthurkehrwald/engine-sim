/*
 * Headless C API for the engine-sim audio simulation.
 *
 * Designed to be loaded from other languages (e.g. Python via ctypes). No UI,
 * no graphics, no audio device: the caller pulls 16-bit mono PCM samples
 * with es_read_audio() and sends them to whatever audio output it likes.
 *
 * Typical use:
 *     es_config cfg; es_default_config(&cfg);
 *     cfg.simulation_frequency = 12000;          // optional cost tuning
 *     es_handle *h = es_create("/path/to/main.mr", "/path/to/engine-sim/es", &cfg);
 *     es_set_ignition(h, 1);
 *     es_start(h);                               // background simulation thread
 *     ... es_set_throttle(h, x); es_read_audio(h, buf, n); ...
 *     es_destroy(h);
 */

#ifndef ENGINE_SIM_API_H
#define ENGINE_SIM_API_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct es_handle es_handle;

typedef struct es_config {
    /* Physics steps per simulated second. 0 = value from the engine script.
     * This is the dominant cost of the physics thread (cost is linear). */
    int simulation_frequency;

    /* Used when simulation_frequency is 0: multiplies the engine script's own
     * frequency (e.g. 0.8 = 20% cheaper physics). 0 = 1.0. */
    double simulation_frequency_scale;

    /* Gas-dynamics sub-steps per physics step. 0 = default (8).
     * Second biggest physics cost; lower values are cheaper but less stable. */
    int fluid_simulation_steps;

    /* Max length of the exhaust impulse response (convolution reverb) in
     * samples @ 44.1 kHz. 0 = default (10000). This is the dominant cost of
     * the audio thread: cost = taps * 44100 * exhaust_count multiply-adds/s. */
    int max_impulse_samples;

    /* Target amount of simulated-but-not-yet-synthesized audio (seconds).
     * 0 = default (0.1). Lower = snappier pedal response, but more prone to
     * dropouts if the CPU can't keep up. */
    double target_latency;

    /* Rate (Hz) at which the background thread runs simulation batches.
     * 0 = default (240). */
    double frame_rate;

    /* Smoothing time constants (seconds) applied to throttle and clutch
     * inputs to avoid clicks from abrupt changes. Negative = default. */
    double throttle_smoothing;
    double clutch_smoothing;

    /* Deceleration (m/s^2) at full brake (es_set_brake(h, 1)).
     * 0 = default (9.81, i.e. 1 g). */
    double max_brake_deceleration;
} es_config;

typedef struct es_stats {
    double rpm;
    double vehicle_speed;           /* m/s */
    double throttle;                /* smoothed value actually applied */
    double brake;                   /* 0..1 as applied */
    int    gear;                    /* -1 = neutral */
    int    simulation_frequency;
    double physics_us_per_step;     /* average CPU time per physics step */
    double physics_load;            /* physics thread busy fraction (0..1+) */
    double synth_latency;           /* seconds of input waiting for the synth */
    long long underrun_samples;     /* samples es_read_audio couldn't supply */
    long long samples_read;
} es_stats;

void es_default_config(es_config *cfg);

/* Compile an engine script (.mr) and build the simulation.
 * es_dir: path to the repo's "es" directory (script standard library), or
 *         NULL to rely on the working directory.
 * cfg:    may be NULL for defaults.
 * Returns NULL on failure; see es_last_error(). */
es_handle *es_create(const char *script_path, const char *es_dir, const es_config *cfg);
void es_destroy(es_handle *h);
const char *es_last_error(void);

/* Background simulation thread (recommended). */
int  es_start(es_handle *h);
void es_stop(es_handle *h);

/* Manual stepping alternative to es_start(): one simulation batch for `dt`
 * seconds of wall-clock time. Like the background thread, the number of
 * physics steps is adjusted by up to +-10% to keep the synthesizer at its
 * target latency, so the simulated time is NOT exactly `dt`, and the
 * simulation stops advancing when nobody reads audio. Do not mix with
 * es_start(). */
void es_update(es_handle *h, double dt);

/* Offline stepping: simulate exactly `seconds` of simulated time (rounded to
 * whole physics steps), as fast as the CPU allows, independent of audio
 * consumption. Synthesized audio produced meanwhile is discarded, so the
 * synthesizer's buffers can't overflow. For tests and tuning; do not mix with
 * es_start(). */
void es_simulate(es_handle *h, double seconds);

/* Pull up to `samples` mono int16 samples @ 44100 Hz. The buffer is always
 * fully written (zero-padded); returns the number of real samples. */
int es_read_audio(es_handle *h, int16_t *buffer, int samples);

/* Number of synthesized samples ready to be read without padding. */
int es_audio_available(es_handle *h);

/* Controls (thread-safe, take effect on the next simulation batch). */
void es_set_throttle(es_handle *h, double value);      /* 0..1 */
void es_set_clutch(es_handle *h, double pressure);     /* 0 = disengaged .. 1 = engaged */
void es_set_brake(es_handle *h, double value);         /* 0..1, see max_brake_deceleration */
void es_set_starter(es_handle *h, int enabled);
void es_set_ignition(es_handle *h, int enabled);
void es_set_gear(es_handle *h, int gear);              /* -1 = neutral, 0 = first .. */
void es_set_dyno(es_handle *h, int enabled, double rpm); /* hold engine at rpm */
void es_set_volume(es_handle *h, double volume);       /* synthesizer volume */

int    es_get_gear_count(es_handle *h);
double es_get_redline_rpm(es_handle *h);
int    es_get_cylinder_count(es_handle *h);
int    es_get_exhaust_count(es_handle *h);
const char *es_get_engine_name(es_handle *h);
void   es_get_stats(es_handle *h, es_stats *out);

#ifdef __cplusplus
}
#endif

#endif /* ENGINE_SIM_API_H */
