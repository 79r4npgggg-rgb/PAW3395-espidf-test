#!/usr/bin/env python3
"""Mock PAW3395 Wi-Fi monitor for testing the web app without hardware.

Serves main/web/* and implements the same HTTP + WebSocket protocol as the
phase 5 firmware (v1) or, with --imu, the phase 6 firmware (v3: BMI270 frames
and yaw records with trajectory, ride height and spur gear speed).  See
main/motion_protocol.h.  Python standard library only.

    python tools/mock_device.py --port 8080
    python tools/mock_device.py --port 8080 --imu
    -> open http://127.0.0.1:8080/ in Chrome

Fault injection for testing the browser side:
    --drop-every N        do not send every N-th packet (samples are lost)
    --disconnect-every S  close the WebSocket every S seconds (tests resume)
    --stall-at S          stop sending for --stall-seconds once, S seconds after connect
    --imu-lose-every N    with --imu, lose 3 BMI270 frames inside the "sensor" every N frames
    --no-tof / --no-hall  with --imu, report the VL53L4CD / the hall input as absent

The simulated car alternates 3 s of driving (with left/right turns) and 3 s
standing still, so the yaw calibration and stop detection can be seen.
"""

import argparse
import asyncio
import base64
import collections
import gzip
import hashlib
import json
import math
import os
import random
import struct
import time

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "main", "web")
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
PROTOCOL_VERSION = 1
PROTOCOL_VERSION_IMU = 3
HEADER = struct.Struct("<2sBBBBHII")
HEADER_IMU = struct.Struct("<2sBBBBBBIIBBH")
SAMPLE = struct.Struct("<IIhhBBBB")
IMU_FRAME = struct.Struct("<IIII3h3hBBH")
NAV_RECORD = struct.Struct("<IIIfffffHHB3x7fHBBHHfIff")
MAX_SAMPLES = 64
MAX_IMU_FRAMES = 64
MAX_NAV_RECORDS = 64
IMU_FLAG_GAP_BEFORE = 0x02
IMU_FLAG_SYNTHETIC = 0x04
IMU_ACC_LSB_PER_G = 4096.0      # +-8 g
IMU_GYR_LSB_PER_DPS = 16.4      # +-2000 deg/s
IMU_SENSORTIME_PER_FRAME = 256  # 100 Hz = 256 x 39.0625 us
# main/yaw_estimator.h
YAW_FLAG_UNCALIBRATED = 0x0001
YAW_FLAG_STATIONARY = 0x0002
YAW_FLAG_STILL = 0x0004
YAW_FLAG_IMU_GAP = 0x0008
YAW_FLAG_IMU_STALE = 0x0010
YAW_FLAG_NO_IMU = 0x0020
YAW_FLAG_RESET = 0x0040
YAW_FLAG_TILT_GYRO_ONLY = 0x0100
YAW_FLAG_PAW_INVALID = 0x0200
NAV_FLAG_TRAJ_SKIPPED = 0x0400
# main/ride_height.h RIDE_FLAG_*, main/spur_speed.h SPUR_FLAG_*
AUX_TOF_NEW = 0x01
AUX_TOF_VALID = 0x02
AUX_TOF_ABSENT = 0x08
AUX_HALL_PULSE = 0x10
AUX_HALL_STOPPED = 0x20
AUX_HALL_ABSENT = 0x40
NAV_CONFIG = {"still_gyro_dps": 2.0, "still_acc_g": 0.05, "still_paw_counts": 1, "still_min_squal": 20,
              "still_hold_ms": 500, "still_correction": True, "bias_tau_ms": 2000, "tilt_tau_ms": 1000,
              "tilt_gate_g": 0.1, "paw_axes": ["+X", "+Y"], "mount_x_mm": -180.0, "mount_y_mm": 0.0,
              "offset_correction": True, "default_counts_per_m": 20000.0}
CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
}


class MockYaw:
    """Python rendition of main/yaw_estimator.c (same rules; roll/pitch without gyro coupling)."""

    def __init__(self, period_us=10000):
        c = NAV_CONFIG
        self.period_us = period_us
        self.still_gyro = c["still_gyro_dps"]
        self.still_acc = c["still_acc_g"]
        self.still_paw = c["still_paw_counts"]
        self.min_squal = c["still_min_squal"]
        self.hold_us = c["still_hold_ms"] * 1000
        self.tau = c["bias_tau_ms"] / 1000.0
        self.yaw = 0.0
        self.tick_start_yaw = 0.0
        self.bias = [0.0, 0.0, 0.0]
        self.calibrated = False
        self.have_frame = False
        self.last_us = 0
        self.last_gyr = [0.0, 0.0, 0.0]
        self.last_still = False
        self.roll = None
        self.pitch = 0.0
        self.gaps = 0
        self.reset_flag = True
        self.reset_pending = False
        self.reset_count = 0
        self.have_paw = False
        self.last_paw_us = 0
        self.candidate = False
        self.stationary = False
        self.imu_seq = 0
        self.new_tick()

    def new_tick(self):
        self.tick_frames = 0
        self.tick_still = True
        self.tick_gap = False
        self.tick_tilt_gyro_only = False
        self.tick_sum = [0.0, 0.0, 0.0]
        self.tick_held = 0.0
        self.tick_anchor = self.yaw

    def reset(self):
        # As yaw_estimator_reset(): applied in the next end_tick(), 0 at that PAW3395 time.
        self.reset_pending = True

    def add(self, ts, acc, gyr, lost, imu_seq):
        rate = [gyr[i] - self.bias[i] for i in range(3)]
        acc_norm = math.sqrt(sum(a * a for a in acc))
        still = abs(acc_norm - 1.0) < self.still_acc and math.sqrt(sum(r * r for r in rate)) < self.still_gyro
        dt = 0.0
        if self.have_frame:
            if lost:
                self.gaps = min(self.gaps + 1, 0xFFFF)
                self.tick_gap = True
                self.tick_still = False
                self.candidate = False
                self.stationary = False
            else:
                d = (ts - self.last_us) & 0xFFFFFFFF
                dt = (d if self.period_us // 2 <= d <= self.period_us * 3 // 2 else self.period_us) * 1e-6
        if self.stationary and not still:
            self.stationary = False
            self.candidate = False
            self.yaw += self.tick_held
            self.tick_held = 0.0
        if dt > 0:
            increment = 0.5 * ((self.last_gyr[2] - self.bias[2]) + rate[2]) * dt
            if self.stationary:
                self.tick_held += increment
            else:
                self.yaw += increment
        if self.tick_frames == 0:
            self.tick_anchor = self.yaw
        roll_acc = math.degrees(math.atan2(-acc[1], -acc[2]))
        pitch_acc = math.degrees(math.atan2(acc[0], math.hypot(acc[1], acc[2])))
        usable = abs(acc_norm - 1.0) < NAV_CONFIG["tilt_gate_g"]
        if not usable:
            self.tick_tilt_gyro_only = True
        if self.roll is None:
            self.roll, self.pitch = roll_acc, pitch_acc
        elif dt > 0:
            self.roll += rate[0] * dt
            self.pitch += rate[1] * dt
            if usable:
                alpha = dt / (NAV_CONFIG["tilt_tau_ms"] / 1000.0 + dt)
                self.roll += alpha * (roll_acc - self.roll)
                self.pitch += alpha * (pitch_acc - self.pitch)
        self.tick_frames += 1
        self.tick_still = self.tick_still and still
        for i in range(3):
            self.tick_sum[i] += gyr[i]
        self.last_gyr = list(gyr)
        self.last_still = still
        self.last_us = ts
        self.have_frame = True
        self.imu_seq = imu_seq

    def end_tick(self, seq, ts, dx, dy, squal):
        since = ((ts - self.last_us + 0x80000000) & 0xFFFFFFFF) - 0x80000000
        fresh = self.have_frame and abs(since) <= 3 * self.period_us
        paw_ok = squal >= self.min_squal
        paw_still = paw_ok and abs(dx) <= self.still_paw and abs(dy) <= self.still_paw
        imu_still = fresh and (self.tick_still if self.tick_frames else self.last_still)
        still = paw_still and imu_still and not self.tick_gap
        if not still:
            self.yaw += self.tick_held
        self.tick_held = 0.0
        if not still:
            self.candidate = False
            self.stationary = False
        else:
            if not self.candidate:
                self.candidate = True
                self.cand_first = not self.calibrated
                self.cand_us = 0
                self.cand_yaw = self.tick_anchor if self.tick_frames else self.tick_start_yaw
                self.cand_sum = [0.0, 0.0, 0.0]
                self.cand_n = 0
                self.cand_ref = list(self.bias)
            self.cand_us += ((ts - self.last_paw_us) & 0xFFFFFFFF) if self.have_paw else self.period_us
            self.cand_n += self.tick_frames
            for i in range(3):
                self.cand_sum[i] += self.tick_sum[i]
            duration = self.cand_us
            if not self.stationary and duration >= self.hold_us and self.cand_n > 0:
                self.stationary = True
                self.yaw = self.cand_yaw
            if self.stationary:
                d = duration * 1e-6
                w = 1.0 if self.cand_first or self.tau <= 0 else d / (d + self.tau)
                self.bias = [self.cand_ref[i] + w * (self.cand_sum[i] / self.cand_n - self.cand_ref[i])
                             for i in range(3)]
                self.calibrated = True
        rate = self.last_gyr[2] - self.bias[2] if self.have_frame else 0.0
        carry = rate * since * 1e-6 if fresh and not self.stationary else 0.0
        if self.reset_pending:
            self.reset_pending = False
            self.yaw = -carry
            self.cand_yaw = self.yaw
            self.gaps = 0
            self.reset_flag = True
            self.reset_count = (self.reset_count + 1) & 0xFF
        yaw = self.yaw + carry
        flags = 0
        if not self.calibrated: flags |= YAW_FLAG_UNCALIBRATED
        if self.stationary: flags |= YAW_FLAG_STATIONARY
        if still: flags |= YAW_FLAG_STILL
        if self.tick_gap: flags |= YAW_FLAG_IMU_GAP
        if not self.have_frame: flags |= YAW_FLAG_NO_IMU
        elif not fresh: flags |= YAW_FLAG_IMU_STALE
        if self.reset_flag: flags |= YAW_FLAG_RESET
        if self.tick_tilt_gyro_only: flags |= YAW_FLAG_TILT_GYRO_ONLY
        if not paw_ok: flags |= YAW_FLAG_PAW_INVALID
        record = (seq & 0xFFFFFFFF, ts & 0xFFFFFFFF, self.imu_seq & 0xFFFFFFFF, yaw, rate, self.roll or 0.0,
                  self.pitch, self.bias[2], flags, self.gaps, self.reset_count)
        self.reset_flag = False
        self.new_tick()
        self.tick_start_yaw = self.yaw
        self.last_paw_us = ts
        self.have_paw = True
        return record


class MockTraj:
    """Python rendition of main/trajectory.c (PAW3395 axes +X +Y)."""

    def __init__(self):
        self.counts_per_m = NAV_CONFIG["default_counts_per_m"]
        self.scale_saved = False
        self.mount = (NAV_CONFIG["mount_x_mm"], NAV_CONFIG["mount_y_mm"])
        self.skipped_total = 0
        self.reset()

    def reset(self):
        self.sx, self.sy = self.mount
        self.dist = 0.0
        self.last_yaw = None

    def update(self, dx, dy, yaw_deg, yaw_valid):
        psi = math.radians(yaw_deg)
        wdx = wdy = 0.0
        skipped = False
        if yaw_valid:
            k = 1000.0 / self.counts_per_m
            bx, by = dx * k, dy * k
            heading = 0.5 * ((self.last_yaw if self.last_yaw is not None else psi) + psi)
            wdx = math.cos(heading) * bx - math.sin(heading) * by
            wdy = math.sin(heading) * bx + math.cos(heading) * by
            self.sx += wdx
            self.sy += wdy
            self.dist += math.hypot(bx, by)
            self.last_yaw = psi
        else:
            skipped = dx != 0 or dy != 0
            self.last_yaw = None
        mx, my = self.mount
        cx = self.sx - (math.cos(psi) * mx - math.sin(psi) * my)
        cy = self.sy - (math.sin(psi) * mx + math.cos(psi) * my)
        if skipped:
            self.skipped_total += 1
        return (wdx, wdy, self.sx, self.sy, cx, cy, self.dist), skipped


class MockRide:
    """Python rendition of main/ride_height.c with a simulated VL53L4CD (100 Hz, its clock 0.4 % slow)."""

    def __init__(self, present, budget_ms=10, ppm=-4000):
        self.present = present
        self.budget_ms = budget_ms
        self.period_us = budget_ms * 1000 * (1 - ppm * 1e-6)
        self.max_gap_us = max(200_000, budget_ms * 1000 * 20)
        self.default_window = 5
        self.avg_window = self.default_window
        self.offset_mm = 0.0
        self.offset_saved = False
        self.values = collections.deque(maxlen=self.avg_window)
        self.last_valid_us = None
        self.next_us = None
        self.last = None  # (distance, status, signal kcps, sigma 1/4 mm)
        self.measurements = 0
        self.invalid = 0
        self.times = collections.deque()

    def set_window(self, window):
        self.avg_window = window
        self.values = collections.deque(maxlen=window)

    def poll(self, now_us):
        """Returns (distance, status, flags, signal, sigma, height) of this tick."""
        if not self.present:
            return 0, 255, AUX_TOF_ABSENT, 0, 0, math.nan
        flags = 0
        if self.next_us is None:
            self.next_us = now_us
        ready = None
        while self.next_us <= now_us:  # an unread measurement is replaced by the next one
            ready = self.next_us
            self.next_us += self.period_us
        if ready is not None:
            flags |= AUX_TOF_NEW
            t = ready / 1e6
            moving = 1.0 if math.sin(2 * math.pi * t / 6.0) > 0 else 0.0
            distance = 40.0 + 3.0 * math.sin(2 * math.pi * 0.5 * t) + 1.5 * moving + random.gauss(0, 0.7)
            status = 2 if t % 4.0 < 0.05 else 0  # a short dropout every 4 s
            self.last = (int(round(distance)), status, 4000 + random.randint(-200, 200), 6)
            self.measurements += 1
            self.times.append(now_us)
            while len(self.times) > 2 and self.times[-1] - self.times[0] > 1_000_000:
                self.times.popleft()
            if status == 0:
                if self.last_valid_us is not None and now_us - self.last_valid_us > self.max_gap_us:
                    self.values.clear()
                self.values.append(self.last[0])
                self.last_valid_us = now_us
            else:
                self.invalid += 1
        if self.last and self.last[1] == 0:
            flags |= AUX_TOF_VALID
        recent = self.last_valid_us is not None and now_us - self.last_valid_us <= self.max_gap_us
        height = sum(self.values) / len(self.values) + self.offset_mm if recent and self.values else math.nan
        d, s, sig, sigma = self.last if self.last else (0, 255, 0, 0)
        return d, s, flags, sig, sigma, height


class MockSpur:
    """Python rendition of main/spur_speed.c + rpm_meter.c with one magnet on a simulated spur gear."""

    def __init__(self, present, timeout_ms=1000):
        self.present = present
        self.ppr = 1               # setting used for the rpm
        self.ratio = 1.0
        self.settings_saved = False
        self.timeout_us = timeout_ms * 1000
        self.phase = 0.0
        self.last_t = None
        self.pulses = 0
        self.have_edge = False
        self.last_edge = 0.0
        self.rpm = 0.0

    def update(self, now_us, true_rpm):
        """Returns (pulses, spur rpm, motor rpm, flags) of this tick."""
        if not self.present:
            return 0, 0.0, 0.0, AUX_HALL_ABSENT
        edges = []
        if self.last_t is not None:
            span = now_us - self.last_t
            step = true_rpm / 60.0 * span / 1e6  # one physical magnet
            nxt = self.phase + step
            e = math.floor(self.phase) + 1.0
            while step > 0 and e <= nxt:
                edges.append(self.last_t + (e - self.phase) / step * span)
                e += 1.0
            self.phase = nxt - math.floor(nxt)
        self.last_t = now_us
        stopped = False
        if edges:
            total, n = 0.0, 0
            prev = self.last_edge if self.have_edge else None
            for e in edges:
                if prev is not None and 0 < e - prev <= self.timeout_us:
                    total += e - prev
                    n += 1
                prev = e
            self.have_edge = True
            self.last_edge = edges[-1]
            self.rpm = 60e6 * n / (total * self.ppr) if n else 0.0
        elif not self.have_edge or now_us - self.last_edge > self.timeout_us:
            self.rpm = 0.0
            stopped = True
        elif self.rpm > 0 and now_us > self.last_edge:
            self.rpm = min(self.rpm, 60e6 / ((now_us - self.last_edge) * self.ppr))
        self.pulses += len(edges)
        flags = (AUX_HALL_PULSE if edges else 0) | (AUX_HALL_STOPPED if stopped else 0)
        return self.pulses, self.rpm, self.rpm * self.ratio, flags


class Sampler:
    """Generates samples on a fixed schedule into a ring buffer, like motion_logger.

    With an IMU, each 10 ms tick also stores the BMI270 frames sampled since the
    previous tick (like imu_logger_poll from the tick hook).  The simulated BMI270
    clock runs imu_ppm faster than the ESP32 clock, so some ticks read 0 or 2 frames.
    """

    def __init__(self, period_ms, ring_samples, imu=None):
        self.period_us = period_ms * 1000
        self.ring_samples = ring_samples
        self.ring = [None] * ring_samples
        self.next_seq = 0
        self.t0 = time.monotonic()
        self.boot_us = random.randint(5_000_000, 20_000_000)
        self.window = collections.deque()
        self.imu = imu
        if imu:
            self.imu_ring_samples = imu.imu_ring_samples
            self.imu_ring = [None] * self.imu_ring_samples
            self.imu_next_seq = 0
            self.imu_period_us = 10_000 / (1 + imu.imu_ppm * 1e-6)
            self.imu_phase_us = random.uniform(0, self.imu_period_us)
            self.imu_sensortime0 = random.randint(0, 1 << 23)
            self.imu_n = 0               # next BMI270 sample index (including lost ones)
            self.imu_pending_lost = 0
            self.imu_sensor_lost = 0
            self.imu_window = collections.deque()
            self.imu_max_per_poll = 0
            # One yaw record per PAW3395 sample (same sequence), as nav_logger.
            self.nav = MockYaw()
            self.traj = MockTraj()
            self.nav_ring_samples = imu.nav_ring_samples
            self.nav_ring = [None] * self.nav_ring_samples
            self.nav_next_seq = 0
            self.nav_filled = 0
            self.nav_still_periods = 0
            self.nav_gap_ticks = 0
            self.nav_resets = 0
            self.nav_last_still_us = None
            self.nav_reset_requested = False
            self.ride = MockRide(present=not imu.no_tof)
            self.spur = MockSpur(present=not imu.no_hall)

    def now_us(self):
        return self.boot_us + int((time.monotonic() - self.t0) * 1e6)

    def imu_frame_time(self, n):
        return self.boot_us + self.imu_phase_us + n * self.imu_period_us

    def imu_poll(self, seq, store=True):
        """Collect the frames sampled up to this tick's FIFO read (0.5 ms after the tick)."""
        read_us = self.boot_us + seq * self.period_us + 500
        count = 0
        lose_every = self.imu.imu_lose_every
        while self.imu_frame_time(self.imu_n) <= read_us:
            n = self.imu_n
            self.imu_n += 1
            if not store:
                self.imu_next_seq += 1
                continue
            if lose_every and n % lose_every >= lose_every - 3:
                self.imu_pending_lost += 1
                self.imu_sensor_lost += 1
                continue
            ts = int(round(self.imu_frame_time(n)))
            acc, gyr = imu_motion(ts / 1e6)
            lost = self.imu_pending_lost
            self.imu_pending_lost = 0
            flags = IMU_FLAG_SYNTHETIC | (IMU_FLAG_GAP_BEFORE if lost else 0)
            sensortime = (self.imu_sensortime0 + n * IMU_SENSORTIME_PER_FRAME) & 0xFFFFFFFF
            frame = (self.imu_next_seq & 0xFFFFFFFF, ts & 0xFFFFFFFF, seq & 0xFFFFFFFF, sensortime,
                     *acc, *gyr, flags, 0, min(lost, 0xFFFF))
            self.imu_ring[self.imu_next_seq % self.imu_ring_samples] = frame
            # Vehicle frame for the yaw estimate (default mounting +X -Y -Z).
            body_acc = (acc[0] / IMU_ACC_LSB_PER_G, -acc[1] / IMU_ACC_LSB_PER_G, -acc[2] / IMU_ACC_LSB_PER_G)
            body_gyr = (gyr[0] / IMU_GYR_LSB_PER_DPS, -gyr[1] / IMU_GYR_LSB_PER_DPS, -gyr[2] / IMU_GYR_LSB_PER_DPS)
            self.nav.add(ts & 0xFFFFFFFF, body_acc, body_gyr, lost, self.imu_next_seq)
            self.imu_next_seq += 1
            self.imu_window.append(ts)
            count += 1
        if store:
            self.imu_max_per_poll = max(self.imu_max_per_poll, count)
            while len(self.imu_window) > 2 and self.imu_window[-1] - self.imu_window[0] > 1_000_000:
                self.imu_window.popleft()

    def produce_until_now(self):
        due = int((time.monotonic() - self.t0) * 1e6) // self.period_us
        if due - self.next_seq >= self.ring_samples:
            # Samples older than the ring would be overwritten anyway; only their sequence numbers advance.
            self.next_seq = due - self.ring_samples + 1
            if self.imu:
                self.imu_poll(self.next_seq - 1, store=False)
                self.nav_next_seq = self.next_seq
                self.nav_filled = 0
        while self.next_seq <= due:
            seq = self.next_seq
            ts = self.boot_us + seq * self.period_us + random.randint(0, 40)
            t = ts / 1e6
            # Car-like pattern: 3 s driving (forward speed oscillates, lateral slip in turns), 3 s standing.
            moving = math.sin(2 * math.pi * t / 6.0) > 0
            noise = 2.0 if moving else 0.3
            dx = int(round(150 * max(0.0, math.sin(2 * math.pi * t / 6.0)) + random.gauss(0, noise)))
            dy = int(round(30 * math.sin(2 * math.pi * t / 2.0) * (dx > 20) + random.gauss(0, noise / 2)))
            squal = max(0, min(255, int(round(105 + 15 * math.sin(2 * math.pi * t / 9.0) + random.gauss(0, 2)))))
            motion = 0x80 if (dx or dy) else 0x00
            self.ring[seq % self.ring_samples] = (seq, ts & 0xFFFFFFFF, dx, dy, squal, motion, 0x02)
            self.window.append(ts)
            self.next_seq += 1
            if self.imu:
                self.imu_poll(seq)
                if self.nav_reset_requested:
                    # Same order as nav_logger: after the IMU frames, before the PAW3395 motion.
                    self.nav_reset_requested = False
                    self.nav.reset()
                    self.traj.reset()
                    self.nav_resets += 1
                    tdx = tdy = 0
                else:
                    tdx, tdy = dx, dy
                record = self.nav.end_tick(seq, ts & 0xFFFFFFFF, dx, dy, squal)
                yaw_valid = not (record[8] & (YAW_FLAG_NO_IMU | YAW_FLAG_IMU_STALE))
                traj, skipped = self.traj.update(tdx, tdy, record[3], yaw_valid)
                if skipped:
                    record = record[:8] + (record[8] | NAV_FLAG_TRAJ_SKIPPED,) + record[9:]
                ride = self.ride.poll(ts)
                spur_rpm = 600.0 * max(0.0, math.sin(2 * math.pi * t / 6.0))
                spur = self.spur.update(ts, spur_rpm)
                aux = (ride[0], ride[1], ride[2] | spur[3], ride[3], ride[4], ride[5], spur[0] & 0xFFFFFFFF,
                       spur[1], spur[2])
                record = record + traj + aux
                if record[8] & YAW_FLAG_STATIONARY:
                    if self.nav_last_still_us is None or ts - self.nav_last_still_us > 2 * self.period_us:
                        self.nav_still_periods += 1
                    self.nav_last_still_us = ts
                if record[8] & YAW_FLAG_IMU_GAP:
                    self.nav_gap_ticks += 1
                self.nav_ring[seq % self.nav_ring_samples] = record
                self.nav_next_seq = seq + 1
                self.nav_filled = min(self.nav_filled + 1, self.nav_ring_samples)
        while len(self.window) > 2 and self.window[-1] - self.window[0] > 1_000_000:
            self.window.popleft()

    def read(self, cursor, max_samples):
        """Return (samples, new_cursor, lost) with the same clamping as motion_logger_read()."""
        return ring_read(self.ring, self.ring_samples, self.next_seq, cursor, max_samples)

    def imu_read(self, cursor, max_frames):
        return ring_read(self.imu_ring, self.imu_ring_samples, self.imu_next_seq, cursor, max_frames)

    def nav_read(self, cursor, max_records):
        return ring_read(self.nav_ring, self.nav_ring_samples, self.nav_next_seq, cursor, max_records,
                         self.nav_filled)


def ring_read(ring, size, next_seq, cursor, max_count, filled=None):
    retained = min(next_seq if filled is None else filled, size)
    oldest = next_seq - retained
    lost = 0
    if cursor > next_seq:
        cursor = next_seq
    elif cursor < oldest:
        lost = oldest - cursor
        cursor = oldest
    count = min(next_seq - cursor, max_count)
    return [ring[(cursor + i) % size] for i in range(count)], cursor + count, lost


def imu_motion(t):
    """Synthetic BMI270 raw LSB (sensor frame) for a car-like motion matching the PAW3395 pattern.

    Vehicle frame (SAE): X forward, Y right, Z down; at rest accel Z = -1 g.  The default
    mounting (body axes +X -Y -Z) means sensor X = body X, sensor Y = -body Y, sensor Z = -body Z.
    """
    moving = 1.0 if math.sin(2 * math.pi * t / 6.0) > 0 else 0.0
    body_acc = (0.25 * math.cos(2 * math.pi * t / 6.0) * moving + random.gauss(0, 0.01),
                0.3 * math.sin(2 * math.pi * t / 2.0) * moving + random.gauss(0, 0.01),
                -1.0 + random.gauss(0, 0.01))
    body_gyr = (random.gauss(0, 0.3), random.gauss(0, 0.3),
                40.0 * math.sin(2 * math.pi * t / 2.0) * moving + 0.5 + random.gauss(0, 0.3))
    clamp = lambda v: max(-32768, min(32767, int(round(v))))
    acc = (clamp(body_acc[0] * IMU_ACC_LSB_PER_G), clamp(-body_acc[1] * IMU_ACC_LSB_PER_G),
           clamp(-body_acc[2] * IMU_ACC_LSB_PER_G))
    gyr = (clamp(body_gyr[0] * IMU_GYR_LSB_PER_DPS), clamp(-body_gyr[1] * IMU_GYR_LSB_PER_DPS),
           clamp(-body_gyr[2] * IMU_GYR_LSB_PER_DPS))
    return acc, gyr


def encode_packet(packet_seq, period_us, samples):
    out = bytearray(HEADER.pack(b"PW", PROTOCOL_VERSION, HEADER.size, SAMPLE.size, len(samples), 0,
                                packet_seq & 0xFFFFFFFF, period_us))
    for s in samples:
        out += SAMPLE.pack(*s, 0)
    return bytes(out)


def encode_imu_packet(packet_seq, period_us, samples, frames, records):
    out = bytearray(HEADER_IMU.pack(b"PW", PROTOCOL_VERSION_IMU, HEADER_IMU.size, SAMPLE.size, len(samples),
                                    IMU_FRAME.size, len(frames), packet_seq & 0xFFFFFFFF, period_us,
                                    NAV_RECORD.size, len(records), 0))
    for s in samples:
        out += SAMPLE.pack(*s, 0)
    for f in frames:
        out += IMU_FRAME.pack(*f)
    for r in records:
        out += NAV_RECORD.pack(*r)
    return bytes(out)


def ws_frame(opcode, payload):
    header = bytearray([0x80 | opcode])
    n = len(payload)
    if n < 126:
        header.append(n)
    elif n < 65536:
        header += bytes([126]) + struct.pack(">H", n)
    else:
        header += bytes([127]) + struct.pack(">Q", n)
    return bytes(header) + payload


async def read_ws_frame(reader):
    b0, b1 = await reader.readexactly(2)
    opcode = b0 & 0x0F
    n = b1 & 0x7F
    if n == 126:
        n = struct.unpack(">H", await reader.readexactly(2))[0]
    elif n == 127:
        n = struct.unpack(">Q", await reader.readexactly(8))[0]
    mask = await reader.readexactly(4) if b1 & 0x80 else b"\0\0\0\0"
    data = bytearray(await reader.readexactly(n))
    for i in range(n):
        data[i] ^= mask[i % 4]
    return opcode, bytes(data)


class MockDevice:
    def __init__(self, args):
        self.args = args
        self.sampler = Sampler(args.period_ms, args.ring_samples, args if args.imu else None)
        self.boot_id = "%08x" % random.getrandbits(32)
        self.active_writer = None
        self.protocol = PROTOCOL_VERSION_IMU if args.imu else PROTOCOL_VERSION
        self.firmware = "mock-imu-device" if args.imu else "mock-device"

    async def handle(self, reader, writer):
        try:
            request = await reader.readuntil(b"\r\n\r\n")
        except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, ConnectionError):
            writer.close()
            return
        lines = request.decode("latin-1").split("\r\n")
        method, path, _ = lines[0].split(" ", 2)
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        path = path.split("?", 1)[0]
        if path == "/ws" and headers.get("upgrade", "").lower() == "websocket":
            await self.websocket(reader, writer, headers)
            return
        await self.http(writer, method, path)

    async def http(self, writer, method, path):
        if path == "/":
            path = "/index.html"
        status, ctype, body = "404 Not Found", "text/plain", b"not found"
        encoding = ""
        if path == "/api/info":
            info = {"firmware": self.firmware, "protocol": self.protocol, "boot_id": self.boot_id,
                    "uptime_ms": self.sampler.now_us() // 1000, "ssid": "PAW3395-MONITOR",
                    "ip": "127.0.0.1", "stations": 1, "rssi_dbm": -42,
                    "period_us": self.sampler.period_us, "synthetic": True}
            status, ctype, body = "200 OK", "application/json", json.dumps(info).encode()
        elif path == "/favicon.ico":
            status, ctype, body = "204 No Content", "text/plain", b""
        else:
            name = os.path.basename(path)
            file = os.path.join(WEB_DIR, name)
            ext = os.path.splitext(name)[1]
            if ext in CONTENT_TYPES and os.path.isfile(file):
                with open(file, "rb") as f:
                    body = f.read()
                status, ctype = "200 OK", CONTENT_TYPES[ext]
                if self.args.gzip:
                    # Same delivery as the firmware (main/CMakeLists.txt, tools/gzip_asset.py).
                    body = gzip.compress(body, compresslevel=9, mtime=0)
                    encoding = "Content-Encoding: gzip\r\n"
        writer.write(("HTTP/1.1 %s\r\nContent-Type: %s\r\n%sContent-Length: %d\r\nCache-Control: no-store\r\n"
                      "Connection: close\r\n\r\n" % (status, ctype, encoding, len(body))).encode() + body)
        await writer.drain()
        writer.close()

    async def websocket(self, reader, writer, headers):
        accept = base64.b64encode(hashlib.sha1((headers["sec-websocket-key"] + WS_GUID).encode()).digest())
        writer.write(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                     b"Sec-WebSocket-Accept: " + accept + b"\r\n\r\n")
        await writer.drain()
        if self.active_writer is not None:
            self.active_writer.close()
        self.active_writer = writer
        print("WebSocket client connected")

        state = {"cursor": None, "imu_cursor": None, "nav_cursor": None}
        s = self.sampler

        async def receive():
            while True:
                opcode, data = await read_ws_frame(reader)
                if opcode == 0x8:
                    return
                if opcode == 0x9:
                    writer.write(ws_frame(0xA, data))
                elif opcode == 0x1:
                    message = json.loads(data.decode())
                    if message.get("cmd") == "reset_nav" and s.imu:
                        s.nav_reset_requested = True
                        print("yaw/trajectory reset requested")
                    elif message.get("cmd") == "set_scale" and s.imu:
                        value = float(message.get("counts_per_m", 0))
                        if 100 <= value <= 1e7:
                            s.traj.counts_per_m = value
                            s.traj.scale_saved = True
                            print("scale set to", value, "counts/m")
                        else:
                            print("rejected scale", value)
                    elif message.get("cmd") == "set_ride" and s.imu:
                        offset = message.get("offset_mm")
                        window = message.get("avg")
                        if ((offset is None and window is None) or
                                (offset is not None and not -1000 <= float(offset) <= 1000) or
                                (window is not None and not (isinstance(window, int) and 1 <= window <= 64))):
                            print("rejected ride height settings", message)
                        else:
                            if offset is not None:
                                s.ride.offset_mm = float(offset)
                                s.ride.offset_saved = True
                            if window is not None:
                                s.ride.set_window(window)
                            print("ride height: offset", s.ride.offset_mm, "mm, average of", s.ride.avg_window)
                    elif message.get("cmd") == "set_gear" and s.imu:
                        ppr = message.get("ppr")
                        ratio = message.get("ratio")
                        if ((ppr is None and ratio is None) or
                                (ppr is not None and not (isinstance(ppr, int) and 1 <= ppr <= 64)) or
                                (ratio is not None and not 0.1 <= float(ratio) <= 100)):
                            print("rejected gear settings", message)
                        else:
                            if ppr is not None:
                                s.spur.ppr = ppr
                            if ratio is not None:
                                s.spur.ratio = float(ratio)
                            s.spur.settings_saved = True
                            print("gear: %d pulse(s)/rev, ratio %.4f" % (s.spur.ppr, s.spur.ratio))
                    elif message.get("cmd") == "stream":
                        s.produce_until_now()
                        state["cursor"] = message.get("from", s.next_seq)
                        if s.imu:
                            resume = "from" in message
                            state["imu_cursor"] = (message["imu_from"] if resume and "imu_from" in message
                                                   else s.imu_next_seq)
                            state["nav_cursor"] = (message.get("nav_from", message["from"]) if resume
                                                   else s.nav_next_seq)
                        print("stream requested from", state["cursor"], "imu from", state["imu_cursor"],
                              "nav from", state["nav_cursor"])

        receiver = asyncio.ensure_future(receive())
        s.produce_until_now()
        hello = {"type": "hello", "protocol": self.protocol, "firmware": self.firmware, "boot_id": self.boot_id,
                 "period_us": s.period_us, "packet_samples": self.args.packet_samples,
                 "ring_samples": s.ring_samples, "synthetic": True, "next_seq": s.next_seq,
                 "ssid": "PAW3395-MONITOR"}
        if s.imu:
            hello["imu"] = {"present": True, "synthetic": True, "chip_id": 0x24, "address": 0x68, "odr_hz": 100,
                            "acc_range_g": 8, "gyr_range_dps": 2000, "acc_lsb_per_g": IMU_ACC_LSB_PER_G,
                            "gyr_lsb_per_dps": IMU_GYR_LSB_PER_DPS, "body_axes": ["+X", "-Y", "-Z"],
                            "right_handed": True, "ring_samples": s.imu_ring_samples, "next_seq": s.imu_next_seq}
            hello["nav"] = dict(NAV_CONFIG, record_size=NAV_RECORD.size, ring_samples=s.nav_ring_samples,
                                next_seq=s.nav_next_seq, counts_per_m=round(s.traj.counts_per_m, 2),
                                scale_saved=s.traj.scale_saved)
            r = s.ride
            hello["tof"] = {"enabled": True, "present": r.present, "synthetic": True, "address": 0x29,
                            "model_id": 0xEBAA if r.present else 0, "timing_budget_ms": r.budget_ms,
                            "avg_window": r.avg_window, "offset_mm": round(r.offset_mm, 2),
                            "offset_saved": r.offset_saved, "default_avg_window": r.default_window,
                            "default_offset_mm": 0.0}
            g = s.spur
            hello["hall"] = {"enabled": True, "present": g.present, "synthetic": True, "gpio": 4,
                             "pulses_per_rev": g.ppr, "gear_ratio": round(g.ratio, 4),
                             "settings_saved": g.settings_saved, "default_pulses_per_rev": 1,
                             "default_gear_ratio": 1.0, "timeout_ms": g.timeout_us // 1000, "min_interval_us": 100}
        writer.write(ws_frame(0x1, json.dumps(hello).encode()))
        packet_seq = 0
        packets = 0
        ring_lost = 0
        imu_ring_lost = 0
        nav_ring_lost = 0
        connected_at = time.monotonic()
        next_status = time.monotonic()
        stalled = False
        try:
            while not receiver.done() and self.active_writer is writer:
                await asyncio.sleep(s.period_us * self.args.packet_samples / 1e6)
                s.produce_until_now()
                elapsed = time.monotonic() - connected_at
                if self.args.disconnect_every and elapsed > self.args.disconnect_every:
                    print("injected disconnect")
                    break
                if self.args.stall_at and not stalled and elapsed > self.args.stall_at:
                    stalled = True
                    print("injected stall")
                    await asyncio.sleep(self.args.stall_seconds)
                    s.produce_until_now()
                if state["cursor"] is not None:
                    while True:
                        samples, state["cursor"], lost = s.read(state["cursor"], MAX_SAMPLES)
                        ring_lost += lost
                        frames = []
                        records = []
                        if s.imu:
                            frames, state["imu_cursor"], lost = s.imu_read(state["imu_cursor"], MAX_IMU_FRAMES)
                            imu_ring_lost += lost
                            records, state["nav_cursor"], lost = s.nav_read(state["nav_cursor"], MAX_NAV_RECORDS)
                            nav_ring_lost += lost
                        if not samples and not frames and not records:
                            break
                        skip = self.args.drop_every and (packet_seq + 1) % self.args.drop_every == 0
                        if not skip:
                            packet = (encode_imu_packet(packet_seq, s.period_us, samples, frames, records) if s.imu
                                      else encode_packet(packet_seq, s.period_us, samples))
                            writer.write(ws_frame(0x2, packet))
                            packets += 1
                        packet_seq += 1
                        if (len(samples) < MAX_SAMPLES and len(frames) < MAX_IMU_FRAMES and
                                len(records) < MAX_NAV_RECORDS):
                            break
                if time.monotonic() >= next_status:
                    next_status = time.monotonic() + 1.0
                    w = list(s.window)
                    periods = [b - a for a, b in zip(w, w[1:])] or [0]
                    status = {"type": "status", "boot_id": self.boot_id, "uptime_ms": s.now_us() // 1000,
                              "next_seq": s.next_seq, "window_samples": max(0, len(w) - 1),
                              "window_us": (w[-1] - w[0]) if len(w) > 1 else 0,
                              "motion_samples": max(0, len(w) - 1), "min_period_us": min(periods),
                              "max_period_us": max(periods), "max_read_us": 210, "late_reads": 0,
                              "read_errors": 0,
                              "backlog": 0 if state["cursor"] is None else s.next_seq - state["cursor"],
                              "ring_lost": ring_lost, "packets": packets, "send_failures": 0,
                              "stations": 1, "rssi_dbm": -42, "free_heap": 180000, "min_free_heap": 170000}
                    if s.imu:
                        iw = list(s.imu_window)
                        status.update({
                            "imu_present": True, "imu_next_seq": s.imu_next_seq,
                            "imu_window_frames": max(0, len(iw) - 1),
                            "imu_window_us": (iw[-1] - iw[0]) if len(iw) > 1 else 0,
                            "imu_window_polls": max(0, len(w) - 1), "imu_max_per_poll": s.imu_max_per_poll,
                            "imu_max_read_us": 460, "imu_read_errors": 0, "imu_lost": s.imu_sensor_lost,
                            "imu_estimated": 0, "imu_resyncs": 0, "imu_partial": 0, "imu_parse_errors": 0,
                            "imu_saturated": 0,
                            "imu_tick_ns": 39062.5 / (1 + self.args.imu_ppm * 1e-6),
                            "imu_backlog": 0 if state["imu_cursor"] is None else s.imu_next_seq - state["imu_cursor"],
                            "imu_ring_lost": imu_ring_lost})
                        s.imu_max_per_poll = 0
                        n = s.nav
                        status.update({
                            "nav_next_seq": s.nav_next_seq, "nav_calibrated": n.calibrated,
                            "nav_stationary": n.stationary, "nav_bias_dps": [round(b, 4) for b in n.bias],
                            "nav_still_periods": s.nav_still_periods,
                            "nav_last_still_ms": (-1 if s.nav_last_still_us is None
                                                  else (s.now_us() - s.nav_last_still_us) // 1000),
                            "nav_gap_ticks": s.nav_gap_ticks, "nav_resets": s.nav_resets,
                            "nav_backlog": 0 if state["nav_cursor"] is None else s.nav_next_seq - state["nav_cursor"],
                            "nav_ring_lost": nav_ring_lost,
                            "nav_counts_per_m": round(s.traj.counts_per_m, 2),
                            "nav_scale_saved": s.traj.scale_saved, "nav_traj_skipped": s.traj.skipped_total})
                        r, g = s.ride, s.spur
                        rt = list(r.times)
                        latest = s.nav_ring[(s.nav_next_seq - 1) % s.nav_ring_samples] if s.nav_next_seq else None
                        height = latest[-4] if latest else math.nan
                        status.update({
                            "tof_measurements": r.measurements, "tof_invalid": r.invalid, "tof_read_errors": 0,
                            "tof_window_measurements": max(0, len(rt) - 1),
                            "tof_window_us": (rt[-1] - rt[0]) if len(rt) > 1 else 0, "tof_max_read_us": 520,
                            "tof_height_mm": None if math.isnan(height) else round(height, 2),
                            "tof_avg_window": r.avg_window, "tof_offset_mm": round(r.offset_mm, 2),
                            "tof_offset_saved": r.offset_saved, "hall_pulses": g.pulses, "hall_glitches": 0,
                            "hall_overflows": 0, "hall_spur_rpm": round(g.rpm, 1), "hall_pulses_per_rev": g.ppr,
                            "hall_gear_ratio": round(g.ratio, 4), "hall_settings_saved": g.settings_saved})
                    writer.write(ws_frame(0x1, json.dumps(status).encode()))
                await writer.drain()
        except (ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            receiver.cancel()
            writer.close()
            if self.active_writer is writer:
                self.active_writer = None
            print("WebSocket client closed")


async def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--period-ms", type=int, default=10)
    parser.add_argument("--packet-samples", type=int, default=5)
    parser.add_argument("--ring-samples", type=int, default=2048)
    parser.add_argument("--drop-every", type=int, default=0)
    parser.add_argument("--disconnect-every", type=float, default=0)
    parser.add_argument("--stall-at", type=float, default=0)
    parser.add_argument("--stall-seconds", type=float, default=5)
    parser.add_argument("--imu", action="store_true",
                        help="emulate phase 6 (protocol v3: BMI270 frames and yaw records)")
    parser.add_argument("--imu-ring-samples", type=int, default=2048)
    parser.add_argument("--nav-ring-samples", type=int, default=1024)
    parser.add_argument("--imu-ppm", type=float, default=3000,
                        help="BMI270 clock error vs ESP32 (makes some ticks read 0 or 2 frames)")
    parser.add_argument("--imu-lose-every", type=int, default=0)
    parser.add_argument("--no-tof", action="store_true", help="with --imu, report the VL53L4CD as absent")
    parser.add_argument("--no-hall", action="store_true", help="with --imu, report the hall input as absent")
    parser.add_argument("--gzip", action="store_true",
                        help="send the page gzip-compressed (Content-Encoding: gzip), as the firmware does")
    args = parser.parse_args()
    device = MockDevice(args)
    server = await asyncio.start_server(device.handle, args.host, args.port)
    print("mock device on http://%s:%d/  (boot_id=%s)" % (args.host, args.port, device.boot_id))
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
