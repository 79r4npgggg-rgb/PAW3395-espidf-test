/*
 * Host test of main/yaw_estimator.c (no ESP-IDF needed).
 *
 *   gcc -std=c11 -O2 -Wall -Wextra -I main test/host/test_yaw_estimator.c main/yaw_estimator.c -lm
 *   ./a.out
 *
 * The simulated car reads the PAW3395 every 10 ms and, right after it, the
 * BMI270 frames sampled up to 0.5 ms later (as the phase 6 sampler does).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "yaw_estimator.h"

static int s_failures;
static int s_checks;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        ++s_checks;                                                   \
        if (!(cond)) {                                                \
            ++s_failures;                                             \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);               \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
        }                                                             \
    } while (0)

/* Deterministic noise, roughly Gaussian (sum of uniforms), unit variance. */
static unsigned long s_rng = 12345;
static double noise(void)
{
    double sum = 0.0;
    for (int i = 0; i < 12; ++i) {
        s_rng = s_rng * 1103515245UL + 12345UL;
        sum += (double)((s_rng >> 8) & 0xFFFF) / 65536.0;
    }
    return sum - 6.0;
}

typedef struct {
    double rate_z_dps;   /* true vehicle yaw rate */
    float acc[3];        /* true specific force in g */
    int16_t paw_dx;
    int16_t paw_dy;
    uint8_t squal;
    bool paw_valid;
} motion_t;

typedef struct {
    yaw_estimator_t est;
    double tick_us;          /* PAW3395 clock */
    double next_frame_us;    /* BMI270 sample times */
    double frame_period_us;
    double bias[3];          /* true gyro bias */
    double noise_dps;
    int drop_frames;         /* frames to lose, starting with the next one */
    uint16_t pending_lost;
    yaw_output_t out;
    uint16_t flags_seen;
    uint32_t ticks;
    int max_frames_per_tick;
    int empty_ticks;
    double max_step_error;   /* largest |output step - true step| during a run */
} sim_t;

static const yaw_config_t k_config = {
    .still_gyro_dps = 2.0f,
    .still_acc_g = 0.05f,
    .still_paw_counts = 1,
    .still_min_squal = 20,
    .still_hold_us = 500000,
    .still_correction = true,
    .bias_tau_s = 2.0f,
    .tilt_tau_s = 1.0f,
    .tilt_acc_gate_g = 0.1f,
    .imu_period_us = 10000,
};

static void sim_init(sim_t *sim, const yaw_config_t *config, double frame_period_us)
{
    memset(sim, 0, sizeof(*sim));
    yaw_estimator_init(&sim->est, config);
    sim->tick_us = 5000000.0;
    sim->next_frame_us = sim->tick_us - 6300.0;
    sim->frame_period_us = frame_period_us;
    sim->bias[0] = 0.5;
    sim->bias[1] = -0.3;
    sim->bias[2] = 0.8;
    sim->noise_dps = 0.05;
}

static const motion_t k_still = {.acc = {0.0f, 0.0f, -1.0f}, .squal = 60, .paw_valid = true};

static motion_t moving(double rate_z_dps)
{
    motion_t m = k_still;
    m.rate_z_dps = rate_z_dps;
    m.paw_dx = 40;
    m.acc[1] = (float)(rate_z_dps * 0.002); /* a little lateral acceleration */
    return m;
}

static void sim_run(sim_t *sim, double seconds, const motion_t *m)
{
    const int ticks = (int)lround(seconds * 100.0);
    sim->max_step_error = 0.0;
    for (int k = 0; k < ticks; ++k) {
        const double previous_output = sim->out.yaw_deg;
        sim->tick_us += 10000.0;
        int frames = 0;
        while (sim->next_frame_us <= sim->tick_us + 500.0) {
            const double t = sim->next_frame_us;
            sim->next_frame_us += sim->frame_period_us;
            if (sim->drop_frames > 0) {
                --sim->drop_frames;
                ++sim->pending_lost;
                continue;
            }
            yaw_imu_sample_t s = {
                .timestamp_us = (uint32_t)llround(t),
                .lost_before = sim->pending_lost,
            };
            sim->pending_lost = 0;
            for (int i = 0; i < 3; ++i) {
                s.acc_g[i] = m->acc[i] + (float)(0.002 * noise());
                s.gyr_dps[i] = (float)(sim->bias[i] + sim->noise_dps * noise());
            }
            s.gyr_dps[2] += (float)m->rate_z_dps;
            yaw_estimator_add_imu(&sim->est, &s);
            ++frames;
        }
        if (frames > sim->max_frames_per_tick) sim->max_frames_per_tick = frames;
        if (frames == 0) ++sim->empty_ticks;
        const yaw_paw_sample_t paw = {
            .timestamp_us = (uint32_t)llround(sim->tick_us),
            .delta_x = m->paw_dx,
            .delta_y = m->paw_dy,
            .squal = m->squal,
            .valid = m->paw_valid,
        };
        yaw_estimator_end_tick(&sim->est, &paw, &sim->out);
        sim->flags_seen |= sim->out.flags;
        ++sim->ticks;
        /* The first tick of a run may still carry the previous motion. */
        if (k > 1) {
            const double step_error = fabs((sim->out.yaw_deg - previous_output) - m->rate_z_dps * 0.01);
            if (step_error > sim->max_step_error) sim->max_step_error = step_error;
        }
    }
}

/* Rolling with the yaw rate changing linearly (a car does not stop turning instantly). */
static void sim_ramp(sim_t *sim, double seconds, double from_dps, double to_dps)
{
    const int ticks = (int)lround(seconds * 100.0);
    for (int k = 0; k < ticks; ++k) {
        const motion_t m = moving(from_dps + (to_dps - from_dps) * (double)(k + 1) / (double)ticks);
        sim_run(sim, 0.01, &m);
    }
}

static void test_wrap(void)
{
    CHECK(yaw_wrap_deg(190.0) == -170.0, "190 -> %f", yaw_wrap_deg(190.0));
    CHECK(yaw_wrap_deg(-190.0) == 170.0, "-190 -> %f", yaw_wrap_deg(-190.0));
    CHECK(yaw_wrap_deg(180.0) == 180.0, "180 -> %f", yaw_wrap_deg(180.0));
    CHECK(yaw_wrap_deg(-180.0) == 180.0, "-180 -> %f", yaw_wrap_deg(-180.0));
    CHECK(yaw_wrap_deg(540.0) == 180.0, "540 -> %f", yaw_wrap_deg(540.0));
    CHECK(fabs(yaw_wrap_deg(450.0) - 90.0) < 1e-9, "450 -> %f", yaw_wrap_deg(450.0));
}

/* Start-up calibration, right and left turns, stops, an IMU gap and a straight run. */
static void test_drive(void)
{
    sim_t sim;
    sim_init(&sim, &k_config, 10000.0);

    sim_run(&sim, 0.01, &k_still);
    CHECK(sim.out.flags & YAW_FLAG_RESET, "start-up counts as a reset");
    sim_run(&sim, 0.3, &k_still);
    CHECK(!(sim.out.flags & YAW_FLAG_RESET), "reset flag only on the first record");
    CHECK(sim.out.flags & YAW_FLAG_UNCALIBRATED, "uncalibrated before the first stop completes");
    CHECK(sim.out.flags & YAW_FLAG_STILL, "still conditions met at rest");
    CHECK(!(sim.out.flags & YAW_FLAG_STATIONARY), "not yet confirmed after 0.3 s");

    sim_run(&sim, 0.7, &k_still);
    CHECK(sim.out.flags & YAW_FLAG_STATIONARY, "stationary after 1 s at rest");
    CHECK(!(sim.out.flags & YAW_FLAG_UNCALIBRATED), "calibrated after the first stop");
    CHECK(fabs(sim.out.bias_dps[2] - 0.8) < 0.03, "bias z %.4f, expected 0.8", sim.out.bias_dps[2]);
    CHECK(fabs(sim.out.bias_dps[0] - 0.5) < 0.03, "bias x %.4f, expected 0.5", sim.out.bias_dps[0]);
    CHECK(fabs(sim.out.yaw_deg) < 0.01, "yaw held at 0 during the start-up stop: %.4f", sim.out.yaw_deg);

    const motion_t right = moving(90.0);
    sim_run(&sim, 1.0, &right);
    CHECK(fabs(sim.out.yaw_deg - 90.0) < 1.0, "right turn 90 deg/s x 1 s: yaw %.3f", sim.out.yaw_deg);
    CHECK(!(sim.out.flags & YAW_FLAG_STATIONARY), "not stationary while turning");
    CHECK(sim.out.yaw_rate_dps > 89.0f && sim.out.yaw_rate_dps < 91.0f, "rate %.2f", sim.out.yaw_rate_dps);
    CHECK(sim.max_step_error < 0.2, "smooth output while turning: max step error %.3f", sim.max_step_error);

    sim_ramp(&sim, 0.5, 90.0, 0.0); /* +22.5 deg while straightening */
    CHECK(fabs(sim.out.yaw_deg - 112.5) < 1.5, "after straightening: yaw %.3f, expected 112.5", sim.out.yaw_deg);
    const double at_stop = sim.out.yaw_deg;
    sim_run(&sim, 3.0, &k_still);
    CHECK(sim.out.flags & YAW_FLAG_STATIONARY, "stationary at the stop");
    CHECK(fabs(sim.out.yaw_deg - at_stop) < 0.05, "yaw held during a 3 s stop: %.4f -> %.4f", at_stop,
          sim.out.yaw_deg);

    const motion_t left = moving(-45.0);
    sim_run(&sim, 2.0, &left);
    CHECK(fabs(sim.out.yaw_deg - (at_stop - 90.0)) < 1.5, "left turn -90 deg: yaw %.3f, expected %.3f",
          sim.out.yaw_deg, at_stop - 90.0);

    /* 3 frames lost during a 30 deg/s turn: 4 intervals x 10 ms x 30 deg/s = 1.2 deg not integrated. */
    const motion_t gentle = moving(30.0);
    sim_run(&sim, 0.5, &gentle);
    const double before_gap = sim.out.yaw_deg;
    sim.flags_seen = 0;
    sim.drop_frames = 3;
    sim_run(&sim, 1.0, &gentle);
    CHECK(sim.flags_seen & YAW_FLAG_IMU_GAP, "gap flagged");
    CHECK(sim.out.gaps == 1, "one gap counted: %u", sim.out.gaps);
    const double gained = sim.out.yaw_deg - before_gap;
    CHECK(fabs(gained - (30.0 - 1.2)) < 0.3, "1 s turn across a gap: +%.3f deg, expected about 28.8", gained);

    /* Long straight drive: yaw stays put with the calibrated bias. */
    const motion_t straight = moving(0.0);
    sim_run(&sim, 0.1, &straight);
    const double before_straight = sim.out.yaw_deg;
    sim.flags_seen = 0;
    sim_run(&sim, 10.0, &straight);
    CHECK(fabs(sim.out.yaw_deg - before_straight) < 0.2, "10 s straight: drift %.4f deg",
          sim.out.yaw_deg - before_straight);
    CHECK(!(sim.flags_seen & (YAW_FLAG_IMU_STALE | YAW_FLAG_IMU_GAP)), "no stale IMU, no gap");
}

/* The bias drifts; a later stop moves the estimate by T / (T + tau). */
static void test_bias_update(bool still_correction)
{
    yaw_config_t config = k_config;
    config.still_correction = still_correction;
    sim_t sim;
    sim_init(&sim, &config, 10000.0);
    sim.noise_dps = 0.0;
    sim_run(&sim, 1.0, &k_still);
    CHECK(fabs(sim.out.bias_dps[2] - 0.8) < 1e-4, "initial bias %.5f", sim.out.bias_dps[2]);

    const motion_t straight = moving(0.0);
    sim_run(&sim, 2.0, &straight);
    sim.bias[2] = 1.4; /* temperature drift */
    const double before = sim.out.yaw_deg;
    sim_run(&sim, 2.0, &straight);
    CHECK(fabs(sim.out.bias_dps[2] - 0.8) < 1e-4, "bias unchanged while driving: %.5f", sim.out.bias_dps[2]);
    CHECK(fabs((sim.out.yaw_deg - before) - 1.2) < 0.05, "uncorrected 0.6 deg/s for 2 s: %.3f",
          sim.out.yaw_deg - before);

    sim_run(&sim, 3.0, &k_still);
    if (still_correction) {
        /* A 3 s window with tau 2 s: weight 0.6, so 0.8 + 0.6 x 0.6 = 1.16. */
        CHECK(sim.out.bias_dps[2] > 1.12f && sim.out.bias_dps[2] < 1.2f, "bias after a 3 s stop: %.4f",
              sim.out.bias_dps[2]);
        CHECK(sim.out.flags & YAW_FLAG_STATIONARY, "stationary");
    } else {
        CHECK(fabs(sim.out.bias_dps[2] - 0.8) < 1e-4, "correction off: bias kept at %.5f", sim.out.bias_dps[2]);
        CHECK(!(sim.out.flags & YAW_FLAG_STATIONARY), "correction off: later stops not used");
        CHECK(sim.out.flags & YAW_FLAG_STILL, "still conditions still reported");
    }
}

static void test_not_stationary(void)
{
    sim_t sim;
    sim_init(&sim, &k_config, 10000.0);
    sim_run(&sim, 1.0, &k_still);

    /* Rolling slowly straight ahead: the gyro is quiet but the PAW3395 moves. */
    motion_t slow = k_still;
    slow.paw_dx = 3;
    sim.flags_seen = 0;
    sim_run(&sim, 2.0, &slow);
    CHECK(!(sim.flags_seen & (YAW_FLAG_STATIONARY | YAW_FLAG_STILL)), "slow rolling is not a stop");

    /* PAW3395 lifted off the surface: SQUAL low, Delta 0. */
    motion_t lifted = k_still;
    lifted.squal = 5;
    sim.flags_seen = 0;
    sim_run(&sim, 2.0, &lifted);
    CHECK(!(sim.flags_seen & YAW_FLAG_STILL), "low SQUAL is not a stop");
    CHECK(sim.out.flags & YAW_FLAG_PAW_INVALID, "low SQUAL flagged");

    /* Acceleration with the PAW3395 at rest (e.g. the car pushed sideways). */
    motion_t pushed = k_still;
    pushed.acc[1] = 0.35f;
    sim.flags_seen = 0;
    sim_run(&sim, 2.0, &pushed);
    CHECK(!(sim.flags_seen & YAW_FLAG_STILL), "acceleration is not a stop");

    /* |a| changes by only 6 % at 0.35 g lateral, but by 12 % at 0.5 g: outside the 0.1 g gate. */
    pushed.acc[1] = 0.5f;
    sim.flags_seen = 0;
    sim_run(&sim, 0.5, &pushed);
    CHECK(sim.flags_seen & YAW_FLAG_TILT_GYRO_ONLY, "0.5 g lateral: tilt from the gyro only");
}

static void test_reset(void)
{
    sim_t sim;
    sim_init(&sim, &k_config, 10000.0);
    sim_run(&sim, 1.0, &k_still);
    const motion_t right = moving(90.0);
    sim_run(&sim, 1.0, &right);
    yaw_estimator_reset(&sim.est);
    sim_run(&sim, 0.01, &right);
    CHECK(sim.out.flags & YAW_FLAG_RESET, "reset flagged");
    CHECK(fabs(sim.out.yaw_deg) < 1e-9, "yaw exactly 0 at the PAW3395 time of the reset: %.6f", sim.out.yaw_deg);
    sim_run(&sim, 0.01, &right);
    CHECK(fabs(sim.out.yaw_deg - 0.9) < 0.1, "turning on from 0: %.3f", sim.out.yaw_deg);
    CHECK(fabs(sim.out.bias_dps[2] - 0.8) < 0.03, "bias kept: %.4f", sim.out.bias_dps[2]);

    /* A reset inside a stop must not be undone when the stop is confirmed. */
    sim_run(&sim, 0.2, &k_still);
    yaw_estimator_reset(&sim.est);
    sim_run(&sim, 1.0, &k_still);
    CHECK(sim.out.flags & YAW_FLAG_STATIONARY, "stationary");
    CHECK(fabs(sim.out.yaw_deg) < 0.01, "yaw stays 0 after a reset during a stop: %.4f", sim.out.yaw_deg);

    /* Beyond a full turn the unwrapped yaw keeps counting. */
    sim_run(&sim, 5.0, &right);
    CHECK(fabs(sim.out.yaw_deg - 450.0) < 2.0, "450 deg turn: %.3f", sim.out.yaw_deg);
    CHECK(fabs(yaw_wrap_deg(sim.out.yaw_deg) - 90.0) < 2.0, "wrapped %.3f", yaw_wrap_deg(sim.out.yaw_deg));
}

/* BMI270 clock 0.3 % slow or fast: some ticks read 0 or 2 frames. */
static void test_clock_drift(double frame_period_us)
{
    sim_t sim;
    sim_init(&sim, &k_config, frame_period_us);
    sim_run(&sim, 1.0, &k_still);
    const motion_t right = moving(90.0);
    sim_run(&sim, 4.0, &right);
    CHECK(fabs(sim.out.yaw_deg - 360.0) < 1.5, "period %.0f us: 360 deg turn gives %.3f", frame_period_us,
          sim.out.yaw_deg);
    CHECK(sim.max_step_error < 0.2, "period %.0f us: smooth output, max step error %.3f", frame_period_us,
          sim.max_step_error);
    CHECK(sim.max_frames_per_tick == 2 || sim.empty_ticks > 0, "period %.0f us: drift exercised",
          frame_period_us);
    sim_ramp(&sim, 0.5, 90.0, 0.0);
    const double at_stop = sim.out.yaw_deg;
    sim_run(&sim, 2.0, &k_still);
    CHECK(sim.out.flags & YAW_FLAG_STATIONARY, "period %.0f us: stationary", frame_period_us);
    CHECK(fabs(sim.out.yaw_deg - at_stop) < 0.05, "period %.0f us: yaw held (%.4f -> %.4f)", frame_period_us,
          at_stop, sim.out.yaw_deg);
}

/* Edges of a stop: what is held back and what is kept. */
static void test_stop_edges(void)
{
    /* An abrupt stop: confirming the stop must not take back the rotation before it. */
    sim_t sim;
    sim_init(&sim, &k_config, 10000.0);
    sim.noise_dps = 0.0;
    sim_run(&sim, 1.0, &k_still);
    const motion_t right = moving(90.0);
    sim_run(&sim, 1.0, &right);
    const double at_stop = sim.out.yaw_deg;
    sim_run(&sim, 2.0, &k_still);
    CHECK(sim.out.flags & YAW_FLAG_STATIONARY, "stationary after an abrupt stop");
    CHECK(fabs(sim.out.yaw_deg - at_stop) < 0.2, "abrupt stop: yaw %.4f -> %.4f", at_stop, sim.out.yaw_deg);

    /* Driving off straight with a slow rotation below the gyro threshold: only the PAW3395
     * sees the motion in the first tick, whose rotation must still count.  100 frames at
     * 1.9 deg/s after one at rest (trapezoid) plus 6.3 ms carried to the PAW3395 time. */
    const double before = sim.out.yaw_deg;
    const motion_t creep = moving(1.9);
    sim_run(&sim, 1.0, &creep);
    const double expected = 0.5 * 1.9 * 0.01 + 99 * 1.9 * 0.01 + 1.9 * 0.0063;
    CHECK(fabs((sim.out.yaw_deg - before) - expected) < 0.004, "slow start: +%.4f deg, expected %.4f",
          sim.out.yaw_deg - before, expected);

    /* A stop longer than the 71.6 min wrap of the 32-bit time stamps keeps learning the bias. */
    sim.bias[2] = 1.4;
    sim_run(&sim, 72.0 * 60.0, &k_still);
    const double weight = 4320.0 / (4320.0 + 2.0);
    const double expected_bias = 0.8 + weight * 0.6;
    CHECK(fabs(sim.out.bias_dps[2] - expected_bias) < 0.01, "72 min stop: bias %.4f, expected %.4f",
          sim.out.bias_dps[2], expected_bias);
}

static void test_tilt(void)
{
    sim_t sim;
    sim_init(&sim, &k_config, 10000.0);
    motion_t nose_up = k_still;
    const double pitch = 10.0 / 57.29577951308232;
    nose_up.acc[0] = (float)sin(pitch);
    nose_up.acc[2] = (float)-cos(pitch);
    sim_run(&sim, 3.0, &nose_up);
    CHECK(fabs(sim.out.pitch_deg - 10.0) < 0.5, "pitch %.3f, expected 10 (nose up)", sim.out.pitch_deg);
    CHECK(fabs(sim.out.roll_deg) < 0.5, "roll %.3f, expected 0", sim.out.roll_deg);

    motion_t right_down = k_still;
    const double roll = 5.0 / 57.29577951308232;
    right_down.acc[1] = (float)-sin(roll);
    right_down.acc[2] = (float)-cos(roll);
    sim_run(&sim, 5.0, &right_down);
    CHECK(fabs(sim.out.roll_deg - 5.0) < 0.5, "roll %.3f, expected 5 (right side down)", sim.out.roll_deg);
    CHECK(fabs(sim.out.pitch_deg) < 0.5, "pitch %.3f, expected 0", sim.out.pitch_deg);
}

static void test_no_imu(void)
{
    yaw_estimator_t est;
    yaw_estimator_init(&est, &k_config);
    yaw_output_t out;
    const yaw_paw_sample_t paw = {.timestamp_us = 1000, .squal = 60, .valid = true};
    yaw_estimator_end_tick(&est, &paw, &out);
    CHECK(out.flags & YAW_FLAG_NO_IMU, "no IMU flagged");
    CHECK(!(out.flags & YAW_FLAG_STILL), "no IMU: never still");
    CHECK(out.yaw_deg == 0.0, "no IMU: yaw 0");
}

int main(void)
{
    test_wrap();
    test_drive();
    test_bias_update(true);
    test_bias_update(false);
    test_not_stationary();
    test_reset();
    test_clock_drift(10030.0);
    test_clock_drift(9970.0);
    test_stop_edges();
    test_tilt();
    test_no_imu();
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return s_failures == 0 ? 0 : 1;
}
