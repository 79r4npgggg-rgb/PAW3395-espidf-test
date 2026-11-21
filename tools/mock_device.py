#!/usr/bin/env python3
"""Mock PAW3395 Wi-Fi monitor for testing the web app without hardware.

Serves main/web/* and implements the same HTTP + WebSocket protocol as the
phase 5 firmware (v1) or, with --imu, the phase 6 firmware (v2, BMI270 frames).
See main/motion_protocol.h.  Python standard library only.

    python tools/mock_device.py --port 8080
    python tools/mock_device.py --port 8080 --imu
    -> open http://127.0.0.1:8080/ in Chrome

Fault injection for testing the browser side:
    --drop-every N        do not send every N-th packet (samples are lost)
    --disconnect-every S  close the WebSocket every S seconds (tests resume)
    --stall-at S          stop sending for --stall-seconds once, S seconds after connect
    --imu-lose-every N    with --imu, lose 3 BMI270 frames inside the "sensor" every N frames
"""

import argparse
import asyncio
import base64
import collections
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
PROTOCOL_VERSION_IMU = 2
HEADER = struct.Struct("<2sBBBBHII")
HEADER_IMU = struct.Struct("<2sBBBBBBII")
SAMPLE = struct.Struct("<IIhhBBBB")
IMU_FRAME = struct.Struct("<IIII3h3hBBH")
MAX_SAMPLES = 64
MAX_IMU_FRAMES = 64
IMU_FLAG_GAP_BEFORE = 0x02
IMU_FLAG_SYNTHETIC = 0x04
IMU_ACC_LSB_PER_G = 4096.0      # +-8 g
IMU_GYR_LSB_PER_DPS = 16.4      # +-2000 deg/s
IMU_SENSORTIME_PER_FRAME = 256  # 100 Hz = 256 x 39.0625 us
CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
}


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
        while self.next_seq <= due:
            seq = self.next_seq
            ts = self.boot_us + seq * self.period_us + random.randint(0, 40)
            t = ts / 1e6
            # Car-like pattern: forward speed oscillates, lateral slips during turns.
            dx = int(round(150 * max(0.0, math.sin(2 * math.pi * t / 6.0)) + random.gauss(0, 2)))
            dy = int(round(30 * math.sin(2 * math.pi * t / 2.0) * (dx > 20) + random.gauss(0, 1)))
            squal = max(0, min(255, int(round(105 + 15 * math.sin(2 * math.pi * t / 9.0) + random.gauss(0, 2)))))
            motion = 0x80 if (dx or dy) else 0x00
            self.ring[seq % self.ring_samples] = (seq, ts & 0xFFFFFFFF, dx, dy, squal, motion, 0x02)
            self.window.append(ts)
            self.next_seq += 1
            if self.imu:
                self.imu_poll(seq)
        while len(self.window) > 2 and self.window[-1] - self.window[0] > 1_000_000:
            self.window.popleft()

    def read(self, cursor, max_samples):
        """Return (samples, new_cursor, lost) with the same clamping as motion_logger_read()."""
        return ring_read(self.ring, self.ring_samples, self.next_seq, cursor, max_samples)

    def imu_read(self, cursor, max_frames):
        return ring_read(self.imu_ring, self.imu_ring_samples, self.imu_next_seq, cursor, max_frames)


def ring_read(ring, size, next_seq, cursor, max_count):
    retained = min(next_seq, size)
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


def encode_imu_packet(packet_seq, period_us, samples, frames):
    out = bytearray(HEADER_IMU.pack(b"PW", PROTOCOL_VERSION_IMU, HEADER_IMU.size, SAMPLE.size, len(samples),
                                    IMU_FRAME.size, len(frames), packet_seq & 0xFFFFFFFF, period_us))
    for s in samples:
        out += SAMPLE.pack(*s, 0)
    for f in frames:
        out += IMU_FRAME.pack(*f)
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
        writer.write(("HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %d\r\nCache-Control: no-store\r\n"
                      "Connection: close\r\n\r\n" % (status, ctype, len(body))).encode() + body)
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

        state = {"cursor": None, "imu_cursor": None}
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
                    if message.get("cmd") == "stream":
                        s.produce_until_now()
                        state["cursor"] = message.get("from", s.next_seq)
                        if s.imu:
                            state["imu_cursor"] = (message["imu_from"] if "from" in message and "imu_from" in message
                                                   else s.imu_next_seq)
                        print("stream requested from", state["cursor"], "imu from", state["imu_cursor"])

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
        writer.write(ws_frame(0x1, json.dumps(hello).encode()))
        packet_seq = 0
        packets = 0
        ring_lost = 0
        imu_ring_lost = 0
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
                        if s.imu:
                            frames, state["imu_cursor"], lost = s.imu_read(state["imu_cursor"], MAX_IMU_FRAMES)
                            imu_ring_lost += lost
                        if not samples and not frames:
                            break
                        skip = self.args.drop_every and (packet_seq + 1) % self.args.drop_every == 0
                        if not skip:
                            packet = (encode_imu_packet(packet_seq, s.period_us, samples, frames) if s.imu
                                      else encode_packet(packet_seq, s.period_us, samples))
                            writer.write(ws_frame(0x2, packet))
                            packets += 1
                        packet_seq += 1
                        if len(samples) < MAX_SAMPLES and len(frames) < MAX_IMU_FRAMES:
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
    parser.add_argument("--imu", action="store_true", help="emulate phase 6 (protocol v2 with BMI270 frames)")
    parser.add_argument("--imu-ring-samples", type=int, default=2048)
    parser.add_argument("--imu-ppm", type=float, default=3000,
                        help="BMI270 clock error vs ESP32 (makes some ticks read 0 or 2 frames)")
    parser.add_argument("--imu-lose-every", type=int, default=0)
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
