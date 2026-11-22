/*
 * Host test of main/trajectory.c (no ESP-IDF needed).
 *
 *   gcc -std=c11 -O2 -Wall -Wextra -I main test/host/test_trajectory.c main/trajectory.c -lm
 *   ./a.out
 *
 * The car moves with a given body-centre velocity and yaw rate.  The motion the
 * PAW3395 sees (surface motion at its mounting point, vehicle frame) is integrated
 * in 1 ms steps, quantised to counts every 10 ms read, and fed to the trajectory
 * together with the exact yaw.  The computed centre is compared with the truth.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "trajectory.h"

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

#define PI 3.14159265358979323846
#define COUNTS_PER_M 20000.0f /* 20 counts per mm */

typedef struct {
    traj_state_t traj;
    double psi_rad;          /* true yaw */
    double center_x;         /* true body centre, road frame [mm] */
    double center_y;
    double carry[2];         /* sub-count remainder of the PAW3395 */
    traj_output_t out;
    int skipped;
} sim_t;

static traj_config_t default_config(void)
{
    return (traj_config_t){
        .counts_per_m = COUNTS_PER_M,
        .paw_axis = {0, 1},
        .paw_sign = {1, 1},
        .mount_x_mm = -180.0f,
        .mount_y_mm = 0.0f,
        .offset_correction = true,
    };
}

static void sim_init(sim_t *sim, const traj_config_t *config)
{
    memset(sim, 0, sizeof(*sim));
    traj_init(&sim->traj, config);
}

/* v_fwd/v_right: body-centre velocity in the vehicle frame [mm/s]; omega: yaw rate [deg/s]. */
static void sim_run(sim_t *sim, double seconds, double v_fwd, double v_right, double omega_dps, bool paw_valid,
                    bool yaw_valid)
{
    const traj_config_t *c = &sim->traj.config;
    const double omega = omega_dps * PI / 180.0;
    const double rx = c->mount_x_mm;
    const double ry = c->mount_y_mm;
    const int ticks = (int)lround(seconds * 100.0);
    for (int k = 0; k < ticks; ++k) {
        double body[2] = {0.0, 0.0};
        for (int sub = 0; sub < 10; ++sub) {
            const double dt = 0.001;
            const double psi_mid = sim->psi_rad + 0.5 * omega * dt;
            sim->center_x += (cos(psi_mid) * v_fwd - sin(psi_mid) * v_right) * dt;
            sim->center_y += (sin(psi_mid) * v_fwd + cos(psi_mid) * v_right) * dt;
            /* Sensor point velocity in the vehicle frame: v + omega x r (Z down). */
            body[0] += (v_fwd - omega * ry) * dt;
            body[1] += (v_right + omega * rx) * dt;
            sim->psi_rad += omega * dt;
        }
        int16_t counts[2];
        for (int i = 0; i < 2; ++i) {
            const double exact = body[i] * (double)COUNTS_PER_M / 1000.0 + sim->carry[i];
            counts[i] = (int16_t)lround(exact);
            sim->carry[i] = exact - counts[i];
        }
        if (!paw_valid) {
            counts[0] = counts[1] = 0; /* a failed read returns no motion */
            sim->carry[0] = sim->carry[1] = 0.0;
        }
        traj_update(&sim->traj, counts[0], counts[1], paw_valid, sim->psi_rad * 180.0 / PI, yaw_valid, &sim->out);
        if (sim->out.skipped) ++sim->skipped;
    }
}

static double center_error(const sim_t *sim)
{
    return hypot(sim->out.center_x_mm - sim->center_x, sim->out.center_y_mm - sim->center_y);
}

static void test_parse(void)
{
    uint8_t axis = 9;
    int8_t sign = 0;
    CHECK(traj_parse_axis("+X", &axis, &sign) && axis == 0 && sign == 1, "+X");
    CHECK(traj_parse_axis(" -y ", &axis, &sign) && axis == 1 && sign == -1, "-y");
    CHECK(traj_parse_axis("Y", &axis, &sign) && axis == 1 && sign == 1, "Y");
    CHECK(!traj_parse_axis("Z", &axis, &sign), "Z rejected");
    CHECK(!traj_parse_axis("+XY", &axis, &sign), "XY rejected");
}

static void test_straight(void)
{
    const traj_config_t config = default_config();
    sim_t sim;
    sim_init(&sim, &config);
    sim_run(&sim, 0.01, 0.0, 0.0, 0.0, true, true);
    CHECK(fabs(sim.out.sensor_x_mm + 180.0) < 1e-9 && fabs(sim.out.sensor_y_mm) < 1e-9,
          "sensor starts at its mounting offset: (%.3f, %.3f)", sim.out.sensor_x_mm, sim.out.sensor_y_mm);
    CHECK(fabs(sim.out.center_x_mm) < 1e-9 && fabs(sim.out.center_y_mm) < 1e-9, "centre starts at the origin");

    sim_run(&sim, 2.0, 500.0, 0.0, 0.0, true, true); /* 1 m forward */
    CHECK(fabs(sim.out.center_x_mm - 1000.0) < 0.1 && fabs(sim.out.center_y_mm) < 0.1,
          "1 m forward: centre (%.3f, %.3f)", sim.out.center_x_mm, sim.out.center_y_mm);
    CHECK(fabs(sim.out.sensor_x_mm - 820.0) < 0.1, "sensor 180 mm behind: %.3f", sim.out.sensor_x_mm);
    CHECK(fabs(sim.out.distance_mm - 1000.0) < 0.1, "distance %.3f", sim.out.distance_mm);
    CHECK(fabs(sim.out.world_dx_mm - 5.0f) < 0.06f, "per-read displacement %.3f mm", sim.out.world_dx_mm);

    sim_run(&sim, 1.0, -500.0, 0.0, 0.0, true, true); /* back 0.5 m */
    CHECK(fabs(sim.out.center_x_mm - 500.0) < 0.1, "reverse: centre x %.3f", sim.out.center_x_mm);
    CHECK(fabs(sim.out.distance_mm - 1500.0) < 0.1, "distance counts both ways: %.3f", sim.out.distance_mm);
}

/* Pivot on the spot: the sensor swings on a 180 mm circle, the centre stays put. */
static void test_pivot(void)
{
    const traj_config_t config = default_config();
    sim_t sim;
    sim_init(&sim, &config);
    sim_run(&sim, 1.0, 0.0, 0.0, 90.0, true, true); /* 90 deg right */
    CHECK(center_error(&sim) < 0.5, "pivot 90: centre (%.3f, %.3f)", sim.out.center_x_mm, sim.out.center_y_mm);
    /* Turned right by 90 deg, the rear-mounted sensor is now on the left: road (0, -180). */
    CHECK(fabs(sim.out.sensor_x_mm) < 0.5 && fabs(sim.out.sensor_y_mm + 180.0) < 0.5,
          "pivot 90: sensor (%.3f, %.3f), expected (0, -180)", sim.out.sensor_x_mm, sim.out.sensor_y_mm);

    /* Then 0.5 m forward: the car now points along road +Y (right). */
    sim_run(&sim, 1.0, 500.0, 0.0, 0.0, true, true);
    CHECK(fabs(sim.out.center_x_mm) < 1.0 && fabs(sim.out.center_y_mm - 500.0) < 1.0,
          "forward after a right turn goes to road +Y: centre (%.3f, %.3f)", sim.out.center_x_mm,
          sim.out.center_y_mm);

    sim_init(&sim, &config);
    sim_run(&sim, 4.0, 0.0, 0.0, -90.0, true, true); /* full turn left */
    CHECK(center_error(&sim) < 1.0, "pivot 360 left: centre (%.3f, %.3f)", sim.out.center_x_mm,
          sim.out.center_y_mm);
    CHECK(fabs(sim.out.sensor_x_mm + 180.0) < 1.0 && fabs(sim.out.sensor_y_mm) < 1.0,
          "pivot 360: sensor back at (%.3f, %.3f)", sim.out.sensor_x_mm, sim.out.sensor_y_mm);
    CHECK(fabs(sim.out.distance_mm - 2.0 * PI * 180.0) < 2.0, "sensor path %.2f, expected %.2f",
          sim.out.distance_mm, 2.0 * PI * 180.0);

    /* Without the offset correction the "centre" is the sensor itself. */
    traj_config_t no_offset = config;
    no_offset.offset_correction = false;
    sim_init(&sim, &no_offset);
    sim_run(&sim, 1.0, 0.0, 0.0, 90.0, true, true);
    CHECK(sim.out.center_x_mm == sim.out.sensor_x_mm && sim.out.center_y_mm == sim.out.sensor_y_mm,
          "correction off: centre = sensor");
    CHECK(fabs(sim.out.sensor_x_mm - 180.0) < 0.5 && fabs(sim.out.sensor_y_mm + 180.0) < 0.5,
          "correction off: sensor path starts at the origin (%.3f, %.3f)", sim.out.sensor_x_mm,
          sim.out.sensor_y_mm);
}

/* Drive a full circle of radius 1 m (right turn) and a slalom: the centre returns. */
static void test_circle_and_slalom(void)
{
    const traj_config_t config = default_config();
    sim_t sim;
    sim_init(&sim, &config);
    const double v = 500.0;
    const double omega = v / 1000.0 * 180.0 / PI; /* R = 1 m */
    const double period = 360.0 / omega;
    sim_run(&sim, period / 2.0, v, 0.0, omega, true, true);
    CHECK(fabs(sim.out.center_x_mm) < 5.0 && fabs(sim.out.center_y_mm - 2000.0) < 5.0,
          "half circle right: centre (%.2f, %.2f), expected (0, 2000)", sim.out.center_x_mm, sim.out.center_y_mm);
    sim_run(&sim, period / 2.0, v, 0.0, omega, true, true);
    CHECK(center_error(&sim) < 2.0 && hypot(sim.out.center_x_mm, sim.out.center_y_mm) < 10.0,
          "full circle: centre (%.2f, %.2f), truth (%.2f, %.2f)", sim.out.center_x_mm, sim.out.center_y_mm,
          sim.center_x, sim.center_y);

    sim_init(&sim, &config);
    for (int i = 0; i < 4; ++i) {
        sim_run(&sim, 1.0, 800.0, 0.0, 60.0, true, true);
        sim_run(&sim, 1.0, 800.0, 0.0, -60.0, true, true);
    }
    CHECK(center_error(&sim) < 3.0, "slalom 6.4 m: centre (%.2f, %.2f), truth (%.2f, %.2f)", sim.out.center_x_mm,
          sim.out.center_y_mm, sim.center_x, sim.center_y);
    /* Lateral slip (a sideways velocity) is measured by the PAW3395 and must appear too. */
    sim_init(&sim, &config);
    sim_run(&sim, 2.0, 600.0, 100.0, 30.0, true, true);
    CHECK(center_error(&sim) < 1.0, "turn with slip: centre (%.2f, %.2f), truth (%.2f, %.2f)", sim.out.center_x_mm,
          sim.out.center_y_mm, sim.center_x, sim.center_y);
}

static void test_missing_data(void)
{
    const traj_config_t config = default_config();
    sim_t sim;
    sim_init(&sim, &config);
    sim_run(&sim, 1.0, 500.0, 0.0, 0.0, true, true);
    const double x = sim.out.center_x_mm;
    sim_run(&sim, 0.2, 500.0, 0.0, 0.0, true, false); /* yaw unavailable */
    CHECK(sim.skipped == 20, "skipped reads without yaw: %d", sim.skipped);
    CHECK(fabs(sim.out.center_x_mm - x) < 1e-9, "no motion added without yaw");
    sim_run(&sim, 0.1, 500.0, 0.0, 0.0, false, true); /* PAW3395 read errors */
    CHECK(sim.skipped == 30 && fabs(sim.out.center_x_mm - x) < 1e-9, "read errors skipped");
    sim_run(&sim, 1.0, 500.0, 0.0, 0.0, true, true);
    CHECK(fabs(sim.out.center_x_mm - (x + 500.0)) < 0.2, "continues after the outage: %.3f", sim.out.center_x_mm);

    /* Standing still with no yaw is not a skip. */
    sim.skipped = 0;
    sim_run(&sim, 0.5, 0.0, 0.0, 0.0, true, false);
    CHECK(sim.skipped == 0, "no motion, no skip: %d", sim.skipped);
}

static void test_axes_scale_reset(void)
{
    /* PAW3395 mounted rotated: its -Y points forward and its +X points right. */
    traj_config_t config = default_config();
    config.paw_axis[0] = 1;
    config.paw_sign[0] = -1;
    config.paw_axis[1] = 0;
    config.paw_sign[1] = 1;
    traj_state_t traj;
    traj_init(&traj, &config);
    traj_output_t out;
    traj_update(&traj, 0, -200, true, 0.0, true, &out); /* 10 mm forward */
    CHECK(fabs(out.center_x_mm - 10.0) < 1e-6 && fabs(out.center_y_mm) < 1e-6, "-Y forward: (%.3f, %.3f)",
          out.center_x_mm, out.center_y_mm);
    traj_update(&traj, 100, 0, true, 0.0, true, &out); /* 5 mm right */
    CHECK(fabs(out.center_y_mm - 5.0) < 1e-6, "+X right: y %.3f", out.center_y_mm);

    traj_set_counts_per_m(&traj, 10000.0f); /* 10 counts per mm from now on */
    traj_update(&traj, 0, -100, true, 0.0, true, &out);
    CHECK(fabs(out.center_x_mm - 20.0) < 1e-6, "new scale: x %.3f", out.center_x_mm);

    traj_reset(&traj);
    traj_update(&traj, 0, 0, true, 0.0, true, &out);
    CHECK(out.center_x_mm == 0.0 && out.center_y_mm == 0.0 && out.distance_mm == 0.0, "reset to the origin");
    CHECK(fabs(out.sensor_x_mm + 180.0) < 1e-9, "reset: sensor back at its offset");
}

int main(void)
{
    test_parse();
    test_straight();
    test_pivot();
    test_circle_and_slalom();
    test_missing_data();
    test_axes_scale_reset();
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return s_failures == 0 ? 0 : 1;
}
