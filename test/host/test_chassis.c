/*
 * Host test of main/rpm_meter.c and main/ride_filter.c (no ESP-IDF needed).
 *
 *   gcc -std=c11 -O2 -Wall -Wextra -I main test/host/test_chassis.c main/rpm_meter.c main/ride_filter.c -lm
 *   ./a.out
 *
 * The rpm meter is fed the pulse times of a simulated gear, one update per
 * 10 ms tick, as the sampling task does; the ride filter gets distances.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ride_filter.h"
#include "rpm_meter.h"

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

#define TICK_US 10000
#define EDGE_BUFFER 16

/* A gear simulation: pulse times on a schedule, handed out per tick like spur_speed.c does. */
typedef struct {
    rpm_meter_t meter;
    int64_t pulses[4096];
    size_t pulse_count;
    size_t next_pulse;
    int64_t now_us;
    rpm_meter_output_t out;
} gear_t;

static void gear_init(gear_t *g, uint32_t pulses_per_rev, uint32_t timeout_us)
{
    memset(g, 0, sizeof(*g));
    const rpm_meter_config_t config = {.pulses_per_rev = pulses_per_rev, .timeout_us = timeout_us};
    rpm_meter_init(&g->meter, &config);
}

static void gear_pulse(gear_t *g, int64_t t_us)
{
    g->pulses[g->pulse_count++] = t_us;
}

/* Pulses every interval_us from first_us (inclusive) to before end_us. */
static void gear_steady(gear_t *g, int64_t first_us, int64_t end_us, double interval_us)
{
    for (double t = (double)first_us; t < (double)end_us; t += interval_us) {
        gear_pulse(g, (int64_t)llround(t));
    }
}

/* One tick: the pulses up to now go to the meter (newest EDGE_BUFFER kept, like the ESP32 ring). */
static void gear_tick(gear_t *g)
{
    g->now_us += TICK_US;
    size_t first = g->next_pulse;
    while (g->next_pulse < g->pulse_count && g->pulses[g->next_pulse] <= g->now_us) {
        ++g->next_pulse;
    }
    const uint32_t count = (uint32_t)(g->next_pulse - first);
    const size_t stored = count < EDGE_BUFFER ? count : EDGE_BUFFER;
    rpm_meter_update(&g->meter, &g->pulses[g->next_pulse - stored], stored, count, g->now_us, &g->out);
}

static void gear_run_until(gear_t *g, int64_t t_us)
{
    while (g->now_us + TICK_US <= t_us) {
        gear_tick(g);
    }
}

static int near(double a, double b, double relative)
{
    return fabs(a - b) <= relative * fabs(b) + 1e-6;
}

static void test_rpm_steady(void)
{
    gear_t g;
    /* 6000 rpm, one magnet: a pulse every 10 ms, off the tick grid. */
    gear_init(&g, 1, 1000000);
    gear_steady(&g, 3000, 2000000, 10000.0);
    gear_run_until(&g, 1000000);
    CHECK(near(g.out.rpm, 6000.0, 1e-4), "6000 rpm: got %.3f", (double)g.out.rpm);
    CHECK(!g.out.stopped, "6000 rpm: not stopped");

    /* 25000 rpm with 2 magnets: 833 pulses/s, several per tick, averaged over the tick. */
    gear_init(&g, 2, 1000000);
    gear_steady(&g, 1234, 1000000, 60.0e6 / (25000.0 * 2.0));
    gear_run_until(&g, 500000);
    CHECK(near(g.out.rpm, 25000.0, 1e-3), "25000 rpm, 2 magnets: got %.3f", (double)g.out.rpm);
    CHECK(g.out.measured && g.out.pulses >= 8, "several pulses per tick: %u", (unsigned)g.out.pulses);

    /* 120000 rpm with 1 magnet: 20 pulses per tick, more than the edge buffer keeps. */
    gear_init(&g, 1, 1000000);
    gear_steady(&g, 777, 600000, 500.0);
    gear_run_until(&g, 300000);
    CHECK(g.out.pulses > EDGE_BUFFER, "overflow tick: %u pulses", (unsigned)g.out.pulses);
    CHECK(near(g.out.rpm, 120000.0, 1e-3), "120000 rpm across an overflowing buffer: got %.3f", (double)g.out.rpm);

    /* A stop, then a tick that overflows: the stopped time must not enter the average. */
    gear_init(&g, 4, 1000000);
    gear_steady(&g, 2000, 102000, 5000.0); /* 3000 rpm with 4 magnets, last pulse at 97000 */
    gear_run_until(&g, 100000);
    gear_run_until(&g, 2100000);
    CHECK(g.out.stopped, "stopped before the burst");
    gear_steady(&g, 2101000, 2109999, 450.0); /* 20 pulses inside one tick */
    gear_run_until(&g, 2110000);
    CHECK(g.out.pulses == 20, "burst of 20 pulses: %u", (unsigned)g.out.pulses);
    CHECK(near(g.out.rpm, 60.0e6 / (450.0 * 4.0), 1e-3), "after a stop, overflow uses fresh intervals: got %.3f",
          (double)g.out.rpm);
}

static void test_rpm_start_stop(void)
{
    gear_t g;
    gear_init(&g, 1, 1000000);
    gear_run_until(&g, 100000);
    CHECK(g.out.stopped && g.out.rpm == 0.0f, "no pulse yet: stopped");

    /* First pulse after standstill: no interval yet. */
    gear_pulse(&g, 105000);
    gear_tick(&g);
    CHECK(g.out.pulses == 1 && g.out.rpm == 0.0f && !g.out.stopped && !g.out.measured,
          "first pulse: rpm 0, not stopped (rpm %.1f)", (double)g.out.rpm);
    /* Second pulse 50 ms later: 1200 rpm. */
    gear_pulse(&g, 155000);
    gear_run_until(&g, 160000);
    CHECK(near(g.out.rpm, 1200.0, 1e-6) && g.out.measured, "second pulse: 1200 rpm, got %.3f", (double)g.out.rpm);

    /* Steady 600 rpm (100 ms), then the pulses stop: the reading falls with the time since the last pulse. */
    gear_steady(&g, 255000, 1055001, 100000.0); /* last pulse at 1055000 */
    gear_run_until(&g, 1060000);
    CHECK(near(g.out.rpm, 600.0, 1e-6), "600 rpm: got %.3f", (double)g.out.rpm);
    gear_run_until(&g, 1160000); /* 105 ms after the last pulse: bound 571 rpm */
    CHECK(near(g.out.rpm, 60.0e6 / 105000.0, 1e-6), "decay after 105 ms: got %.3f", (double)g.out.rpm);
    gear_run_until(&g, 1450000); /* 395 ms: about 152 rpm */
    CHECK(near(g.out.rpm, 60.0e6 / 395000.0, 1e-6) && !g.out.stopped, "decay after 395 ms: got %.3f",
          (double)g.out.rpm);
    gear_run_until(&g, 2060000); /* > 1 s timeout */
    CHECK(g.out.stopped && g.out.rpm == 0.0f, "timeout: stopped, rpm %.3f", (double)g.out.rpm);

    /* The next pulse comes 3 s after the last one: that interval is from standstill and not used. */
    gear_pulse(&g, 4055000);
    gear_run_until(&g, 4060000);
    CHECK(g.out.rpm == 0.0f && g.out.pulses == 1 && !g.out.stopped, "restart: interval from standstill ignored");
    gear_pulse(&g, 4155000);
    gear_run_until(&g, 4160000);
    CHECK(near(g.out.rpm, 600.0, 1e-6), "restart then 600 rpm: got %.3f", (double)g.out.rpm);

    /* A tick that holds a pulse after standstill and a short interval: only the short one counts. */
    gear_init(&g, 1, 1000000);
    gear_pulse(&g, 1000);
    gear_run_until(&g, 10000);
    gear_pulse(&g, 3001000);
    gear_pulse(&g, 3005000); /* both in the tick that ends at 3010000 */
    gear_run_until(&g, 3010000);
    CHECK(g.out.pulses == 2, "both pulses in one tick: %u", (unsigned)g.out.pulses);
    CHECK(near(g.out.rpm, 15000.0, 1e-6), "standstill interval excluded inside a tick: got %.3f", (double)g.out.rpm);
}

static void test_rpm_settings(void)
{
    gear_t g;
    gear_init(&g, 0, 1000000); /* 0 magnets is taken as 1 */
    CHECK(g.meter.config.pulses_per_rev == 1, "0 pulses per revolution -> 1");
    gear_steady(&g, 0, 500000, 20000.0);
    gear_run_until(&g, 200000);
    CHECK(near(g.out.rpm, 3000.0, 1e-6), "1 magnet: 3000 rpm, got %.3f", (double)g.out.rpm);
    rpm_meter_set_pulses_per_rev(&g.meter, 2);
    gear_run_until(&g, 400000);
    CHECK(near(g.out.rpm, 1500.0, 1e-6), "2 magnets: same pulses are 1500 rpm, got %.3f", (double)g.out.rpm);
    rpm_meter_set_pulses_per_rev(&g.meter, 0);
    CHECK(g.meter.config.pulses_per_rev == 2, "setting 0 is ignored");
}

static void test_ride_filter(void)
{
    ride_filter_t f;
    float mean = 0.0f;
    ride_filter_init(&f, 1, 200000);
    CHECK(!ride_filter_mean(&f, &mean), "empty filter has no mean");
    ride_filter_add(&f, 40, 0);
    ride_filter_add(&f, 43, 10000);
    CHECK(ride_filter_mean(&f, &mean) && mean == 43.0f, "window 1 = newest: %.2f", (double)mean);

    ride_filter_init(&f, 4, 200000);
    const uint16_t values[] = {10, 20, 30, 40, 50, 60};
    for (unsigned i = 0; i < 6; ++i) {
        ride_filter_add(&f, values[i], i * 10000U);
    }
    CHECK(ride_filter_mean(&f, &mean) && mean == 45.0f, "window 4 over 6 values = 45: %.2f", (double)mean);
    ride_filter_add(&f, 70, 60000);
    CHECK(ride_filter_mean(&f, &mean) && mean == 55.0f, "window slides: %.2f", (double)mean);

    /* A dropout longer than the gap restarts the average. */
    ride_filter_add(&f, 100, 60000 + 200001);
    CHECK(ride_filter_mean(&f, &mean) && mean == 100.0f && f.count == 1, "gap restarts: %.2f", (double)mean);
    /* Exactly the gap keeps it. */
    ride_filter_add(&f, 50, 260001 + 200000);
    CHECK(ride_filter_mean(&f, &mean) && mean == 75.0f, "gap boundary kept: %.2f", (double)mean);

    /* Wrapping 32-bit time is not a gap. */
    ride_filter_init(&f, 2, 200000);
    ride_filter_add(&f, 10, 0xFFFFFF00U);
    ride_filter_add(&f, 30, 0x00000100U);
    CHECK(ride_filter_mean(&f, &mean) && mean == 20.0f, "32-bit wrap: %.2f", (double)mean);

    ride_filter_set_window(&f, 3);
    CHECK(f.window == 3 && !ride_filter_mean(&f, &mean), "new window restarts");
    ride_filter_set_window(&f, 0);
    CHECK(f.window == 1, "window 0 -> 1");
    ride_filter_set_window(&f, 1000);
    CHECK(f.window == RIDE_FILTER_MAX_WINDOW && f.max_gap_us == 200000, "window clamped, gap kept");

    /* Full window of maximum distances: exact. */
    for (unsigned i = 0; i < RIDE_FILTER_MAX_WINDOW + 5; ++i) {
        ride_filter_add(&f, 65535, i);
    }
    CHECK(ride_filter_mean(&f, &mean) && mean == 65535.0f, "64 x 65535 exact: %.2f", (double)mean);
}

int main(void)
{
    test_rpm_steady();
    test_rpm_start_stop();
    test_rpm_settings();
    test_ride_filter();
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return s_failures == 0 ? 0 : 1;
}
