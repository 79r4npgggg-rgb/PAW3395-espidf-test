# PAW3395 test firmware for XIAO ESP32-S3

This is an ESP-IDF v6.0.2 test project for the wired XIAO ESP32-S3 and PAW3395 module.

| PAW3395 signal | XIAO ESP32-S3 pin |
| --- | --- |
| SCLK | GPIO7 / D8 |
| MOSI | GPIO9 / D10 |
| MISO | GPIO8 / D9 |
| NCS | GPIO1 / D0 |
| NRESET | GPIO2 / D1 |
| VDD, VDDIO | 3V3 on this regulator-equipped module |
| GND | GND |
| MOTION | not connected |

The bare PAW3395 IC requires VDD of 1.8-2.1 V, but this board's stated 1.8-6 V VDD input is possible only because it includes its own 2.0 V regulator. Keep VDDIO at 3.3 V or below.

## 1. Build and flash the safe SPI probe

The default configuration reads only the fixed identity registers. It does not write any sensor registers.

```sh
cd /Users/m-swm/Documents/Codex/2026-10-17/referenced-chatgpt-conversation-this-is-an/paw3395-espidf-test
. /Users/m-swm/.espressif/v6.0.2/esp-idf/export.sh
idf.py set-target esp32s3
idf.py build flash monitor
```

Expected result:

```text
Product_ID=0x51 (expected 0x51), Inv_Product_ID=0xAE (expected 0xAE)
SPI probe passed.
```

If either value differs, stop there. Check NCS, MISO, MOSI, SCLK, common ground, and that the board's 3.3 V feeds the module input - do not proceed to phase 2.

## 2. Run the verified initialization and plot movement

After the identity check passes, run:

```sh
idf.py menuconfig
```

Select `PAW3395 test firmware` -> `Test phase` -> `2 - Full datasheet initialization and numeric plot output`, then save, exit, and run:

```sh
idf.py build flash monitor
```

The initial log confirms startup. Every following row has precisely three numeric fields:

```text
SQUAL,Delta_X,Delta_Y
42,0,0
57,-18,6
```

The firmware sends only numeric CSV after the startup log, so it can be used directly by a serial plotter at 115200 baud. SQUAL is the first channel; X and Y are signed 16-bit counts.

## 3. Inspect the 36 x 36 RAW image in a browser

This mode turns the XIAO into a local Wi-Fi access point and shows one still RAW frame each time `Capture` is pressed. Keep the sensor and its target surface completely still during capture.

1. Run `idf.py menuconfig`.
2. Select `PAW3395 test firmware` -> `Test phase` -> `3 - RAW image web viewer (Wi-Fi access point)`.
3. Optionally change the Wi-Fi password in the same menu. The default is `paw3395raw`.
4. Build and flash. Do not run the serial plotter at the same time.
5. Join Wi-Fi network `PAW3395-RAW` from a phone or computer, then open [http://192.168.4.1/](http://192.168.4.1/).

The browser page scales the 36 x 36, 7-bit PAW3395 frame without smoothing. Use `Capture` only when the sensor is still. Bright, structured texture indicates that the lens, illumination, and sensor are seeing the surface; a mostly black or uniform image is a useful indication that focus, alignment, or illumination needs attention.

## 4. Log motion to microSD and monitor it over BLE

This is a separate **Phase 4**. It runs the ordinary PAW3395 motion-read path
from Phase 2, then records every sample to a FAT-formatted microSD card and
sends the same current sample over BLE. It does not enable the Wi-Fi RAW
viewer, so Phase 3 stays independent.

In idf.py menuconfig, select:

~~~text
PAW3395 test firmware
  -> Test phase
  -> 4 - Motion logger (microSD CSV + BLE notifications)
~~~

The default sample interval is 20 ms. The same menu has settings for the SD
flush interval, SD mount retry interval, CS pin, and advertised BLE name.

### microSD wiring

The card and PAW3395 deliberately share one SPI bus. Each device has a unique
chip-select line, so the ESP-IDF SPI driver selects only one device for each
transaction.

| microSD SPI signal | XIAO ESP32-S3 | Shared with / reason |
| --- | --- | --- |
| SCK / CLK | GPIO7 / D8 | Shared PAW3395 SCLK |
| MOSI / DI | GPIO9 / D10 | Shared PAW3395 MOSI |
| MISO / DO | GPIO8 / D9 | Shared PAW3395 MISO |
| CS | **GPIO3 / D2** | Dedicated to microSD; PAW3395 keeps GPIO1 / D0 for NCS |
| VCC | 3V3 | Use a 3.3 V-logic microSD breakout |
| GND | GND | Must be common with XIAO and PAW3395 |

GPIO3 is the default and has been checked against the existing PAW3395 pins
(GPIO1, 2, 7, 8, and 9). The firmware rejects a configured SD CS that conflicts
with any of those pins. Do not use a 5 V SPI output level on any XIAO pin.
The SD adapter's MISO output must release the bus when its CS is high; use a
proper SPI microSD adapter with the normal pull-ups. This is especially
important because PAW3395 and the card share MISO.

The card is mounted at /sdcard without formatting. Use a FAT32-formatted
card. The logger appends to /sdcard/paw3395.csv, writing the header only if
the file is empty:

~~~csv
elapsed_ms,elapsed_us,delta_x,delta_y,squal,motion
60342,60342017,-18,6,57,128
~~~

Both time columns are monotonic time since the firmware boot, not wall-clock
UTC: elapsed_us is the precise timestamp and elapsed_ms is convenient for
plotting. The board has no RTC or time source in this mode, so do not interpret
them as calendar time. Rows are buffered and flushed once per second by
default. If the card is absent at boot, fails to mount, or is removed, motion
sampling and BLE continue; the firmware logs the failure on UART and retries
the mount every five seconds. A clean card removal is still preferred to avoid
losing the last buffered second of rows.

### BLE GATT contract and nRF Connect

The device advertises as PAW3395-Logger by default. Its custom 128-bit primary
service contains the original combined packet plus individual values. Each
characteristic is independently readable and subscribable for notifications:

| Item | UUID | Properties |
| --- | --- | --- |
| Motion logger service | 8f3c0001-8c18-4f6f-a69c-0c3a1df3e001 | Primary service |
| Current motion (existing) | 8f3c0002-8c18-4f6f-a69c-0c3a1df3e001 | Read, Notify; 10-byte packet |
| Delta X | 8f3c0003-8c18-4f6f-a69c-0c3a1df3e001 | Read, Notify; int16_le (2 bytes) |
| Delta Y | 8f3c0004-8c18-4f6f-a69c-0c3a1df3e001 | Read, Notify; int16_le (2 bytes) |
| SQUAL | 8f3c0005-8c18-4f6f-a69c-0c3a1df3e001 | Read, Notify; uint8 (1 byte) |

The existing Current motion characteristic is unchanged: every read and
notification is a fixed 10-byte, little-endian packet. It fits within the
default BLE notification payload, so monitoring does not depend on an MTU
change.

| Byte offset | Type | Meaning |
| --- | --- | --- |
| 0–3 | uint32_le | elapsed_ms since this boot |
| 4–5 | int16_le | delta_x |
| 6–7 | int16_le | delta_y |
| 8 | uint8 | squal |
| 9 | uint8 | PAW3395 Motion register, bit 7 indicates motion |

To monitor on iPhone with **nRF Connect**:

1. Flash Phase 4 and open the Scanner tab. Find PAW3395-Logger and tap
   **Connect**.
2. After service discovery, open
   8f3c0001-8c18-4f6f-a69c-0c3a1df3e001.
3. On 8f3c0002-8c18-4f6f-a69c-0c3a1df3e001, tap the notification bell
   (**Notify**). nRF Connect writes the CCCD; the UART log confirms
   "motion notifications enabled".
4. Notifications now arrive at the configured sample interval. Leave the
   display in hex and decode the fields as little-endian using the table
   above; a read returns the latest packet as a quick connection check.
5. To graph values independently, enable **Notify** on any combination of the
   Delta X, Delta Y, and SQUAL characteristics. Delta X and Delta Y are signed
   16-bit little-endian values; SQUAL is an unsigned 8-bit value. Enabling or
   disabling one characteristic does not affect the others or the existing
   10-byte Current motion notification.

All four notifications are produced from the same PAW3395 sample. They are
sent as separate BLE notifications, so their receive timestamps at the central
can differ slightly.

BLE is intentionally optional from the logger's point of view: a disconnect
only stops radio notifications. PAW3395 sampling and SD CSV recording continue
unchanged while there is no central connection.

## 5. Wireless real-time monitor (Wi-Fi + Chrome)

Phase 5 streams **every** PAW3395 sample at 100 Hz to Google Chrome on a
Windows PC over the XIAO's own Wi-Fi access point. Nothing has to be installed
on the PC: the page (HTML/CSS/JS, no external libraries or CDN) is embedded in
the firmware, gzip-compressed to save flash (the browser unpacks it). Phases
1-4 are unchanged; microSD and BLE are not started in
Phase 5 so that they cannot disturb the sampling period.

### Build and use

1. `idf.py menuconfig` -> `PAW3395 test firmware` -> `Test phase` ->
   `5 - Wireless real-time monitor (Wi-Fi SoftAP + WebSocket)`.
   Settings are in the `Wireless monitor (phases 5 and 6)` submenu (table below).
2. `idf.py build flash monitor`. The UART log ends with
   `Join Wi-Fi 'PAW3395-MONITOR' and open http://192.168.4.1/`.
3. Connect the PC to Wi-Fi `PAW3395-MONITOR` (default password
   `paw3395monitor`; change it in menuconfig) and open
   [http://192.168.4.1/](http://192.168.4.1/) in Chrome.
4. **CONNECT** -> **START** -> drive the car -> **STOP** -> **CSV EXPORT**.

Keep the monitor tab in the foreground while recording. Chrome throttles
timers in background tabs, which delays automatic reconnects.

| menuconfig option | Default | Meaning |
| --- | --- | --- |
| Wi-Fi access point SSID | `PAW3395-MONITOR` | 1-32 characters |
| Wi-Fi access point password (WPA2) | `paw3395monitor` | 8-63 characters |
| Wi-Fi channel | 1 | 1-13 |
| Access point IPv4 address | `192.168.4.1` | /24 subnet; DHCP server for the PC |
| Maximum Wi-Fi stations | 2 | Designed for one PC |
| PAW3395 read period (ms) | 10 | 10 ms = 100 Hz; needs `CONFIG_FREERTOS_HZ=1000` |
| Samples per WebSocket packet | 5 | 5 x 10 ms = one packet every 50 ms |
| Sample history kept on the ESP32 | 2048 | Rounded up to a power of two; 16 bytes each (20.48 s at defaults) |
| Send generated test data | off | Link/UI test without moving the sensor; page shows `TEST DATA` |

### What the X and Y values are

The firmware calls the existing `paw3395_read_motion()` unchanged. Delta_X and
Delta_Y are signed 16-bit counts: the motion the PAW3395 accumulated since the
**previous read** (0 when Motion bit 7 is clear). They are the same values as
BLE 0003/0004. BLE 0006/0007 ("graph") carry `delta + 32768` as uint16 only so
that graphing apps show negative values; Phase 5 sends the signed value itself,
so no 32768 offset exists or is subtracted anywhere.

A Delta is therefore displacement per read period, proportional to speed only
while the period is constant. The page and the CSV keep the raw counts; the
trajectory is the running sum of the Deltas (sensor frame, no yaw correction).
Converting counts to a physical value (CPI, lens magnification, mounting
direction and sign) is left to the slope/intercept settings described below.

### How 100 Hz is kept

| Task | Core / priority | Work |
| --- | --- | --- |
| `paw_sampler` (motion_logger.c) | core 1 / 20 | `xTaskDelayUntil` every 10 ms -> `paw3395_read_motion()` -> write to ring buffer. No logging, Wi-Fi or allocation. |
| `paw_ws_sender` (motion_webserver.c) | any / 5 | every 50 ms: read new samples from the ring, encode, send over WebSocket; 1 s status JSON |
| HTTP server, lwIP, Wi-Fi | ESP-IDF defaults (Wi-Fi on core 0) | page delivery, `/ws`, TCP |

- Each sample carries a sequence number (+1 per scheduled read since boot) and
  the `esp_timer` microsecond timestamp taken just before the SPI read.
- If Wi-Fi stalls, the sender catches up with larger packets (up to 64
  samples each) instead of dropping samples. After a reconnect the browser
  asks to resume from the next sequence it needs, so a gap shorter than the
  ring history loses nothing. Anything older is counted as lost, never
  silently skipped.
- If a read starts after its scheduled tick, the schedule restarts (no burst
  of catch-up reads), the sample is flagged `late`, and `late_reads` increments.
  The resulting gap shows up in the measured rate rather than being hidden.
- The 100 Hz SPI read rate is not the PAW3395's internal frame rate. The page
  shows the share of reads with Motion bit 7 set as a hint of whether each read
  carried new motion; it is not a claim that 100 new sensor frames per second
  were captured.

### Monitoring page

- **Dashboard**: ESP32 reachability, WebSocket state, sensor state, `TEST DATA`
  and `REC` markers; acquisition rate (sequence numbers / ESP32 time), received
  rate, received/lost samples and packets, latest SQUAL/X/Y, RSSI seen by the
  ESP32, and recording time/size/lost count.
- **Charts**: X (0006), Y (0007) and SQUAL (0005) versus ESP32 time with a zero
  line, a 1/5/10/30 s window and a raw/physical switch. Charts redraw at about
  30 fps independently of data reception; gaps from lost samples are not bridged.
- **XY trajectory**: running sum of Deltas (raw) or time integral of the scaled
  value (physical), with origin, hold, zoom, auto-fit and reset. Screen up is
  +X (front/back), right is +Y (left/right); axis directions and signs are
  assumptions until checked on the car.
- **Statistics** since START or RESET: max/min/mean/standard deviation of X, Y,
  SQUAL, the magnitude sqrt(X^2 + Y^2), sample count, measured rate and lost
  samples.
- **ESP32 diagnostics** (1 s): period min/max, longest SPI read, Motion bit 7
  share, late reads, read errors, backlog, ring overwrite losses, packets,
  send failures and free heap.

| Button | Action |
| --- | --- |
| CONNECT / DISCONNECT | Open the WebSocket (reconnects automatically) / close it and stop reconnecting |
| START | Start a new recording; also resets statistics and trajectory |
| STOP | Stop recording |
| RESET | Clear charts, trajectory, statistics and loss counters; recorded data is kept |
| CSV EXPORT | Download the stopped recording |

### Physical-value conversion (PC side only)

`X physical = X raw x X slope + X intercept` and likewise for Y, each axis with
its own slope and intercept, plus a unit (m/s, mm/s, cm/s, ...). Changes apply
immediately to the physical charts, statistics and trajectory. The settings are
stored in the browser's `localStorage`, so they survive a reload and do not
depend on which ESP32 is connected. The ESP32 never sees them; raw values are
not modified.

### CSV

The file name contains the start time, sample count and acquisition rate, e.g.
`paw3395_20261116_093404_N2488_100.00Hz.csv`. Lines starting with `#` hold
metadata: export/start/stop times (PC clock), stop reason, firmware, protocol
version, ESP32 boot id, nominal period, samples, first/last sequence, lost
samples/packets, duration, acquisition and received rates, slopes, intercepts,
unit, and one `# gap,<first missing sequence>,<count>` line per gap.

| Column | Meaning |
| --- | --- |
| sequence | sample sequence number since ESP32 boot |
| timestamp_us | ESP32 `esp_timer` microseconds since boot (monotonic, unwrapped) |
| elapsed_ms | time since the first recorded sample |
| squal | SQUAL |
| x_raw, y_raw | Delta_X, Delta_Y int16 counts |
| x_processed, y_processed | raw x slope + intercept, in the configured unit |
| packet_sequence | WebSocket packet sequence number (restarts at 0 per connection) |
| motion | PAW3395 Motion register |
| flags | bit 0 SPI read error, bit 1 synthetic test data, bit 2 late read |

Recording keeps about 23 bytes per sample in the browser and stops
automatically at 2,000,000 samples (about 5.5 h at 100 Hz). Recording also
stops when the ESP32 reboots (new boot id) or on DISCONNECT. The page warns
before a reload or a new START would discard an unexported recording.

### WebSocket protocol v1 (`ws://<ip>/ws`)

After the handshake the ESP32 sends a JSON `hello` (protocol, boot id, period,
samples per packet, ring size, synthetic flag). The browser answers
`{"cmd":"stream"}` for live data or `{"cmd":"stream","from":<sequence>}` to
resume. Status JSON follows once per second. Samples arrive as binary
messages, all fields little-endian (see `main/motion_protocol.h`):

| Offset | Type | Header field (16 bytes) |
| --- | --- | --- |
| 0 | char[2] | magic `PW` |
| 2 | uint8 | protocol version (1) |
| 3 | uint8 | header size (16) |
| 4 | uint8 | sample size (16) |
| 5 | uint8 | sample count (1-64) |
| 6 | uint16 | reserved |
| 8 | uint32 | packet sequence (0 at each connection) |
| 12 | uint32 | nominal sample period in us |

| Offset | Type | Sample field (16 bytes each) |
| --- | --- | --- |
| 0 | uint32 | sample sequence |
| 4 | uint32 | timestamp in us (low 32 bits; the browser unwraps it) |
| 8 | int16 | Delta_X |
| 10 | int16 | Delta_Y |
| 12 | uint8 | SQUAL |
| 13 | uint8 | Motion register |
| 14 | uint8 | flags |
| 15 | uint8 | reserved |

Only one browser streams at a time; a new connection replaces the old one.

### Testing the page without hardware

`tools/mock_device.py` (Python 3 standard library only) serves `main/web` and
emulates the same HTTP/WebSocket protocol with generated data:

~~~sh
python tools/mock_device.py --port 8080
# open http://127.0.0.1:8080/ in Chrome
~~~

`--drop-every N` omits every N-th packet, `--disconnect-every S` closes the
connection every S seconds, and `--stall-at S --stall-seconds T` pauses
sending once per connection, so loss detection, resume and CSV gap reporting
can be checked.

### Checks on the real car

| Item | Pass criterion |
| --- | --- |
| Wi-Fi | Windows connects to `PAW3395-MONITOR` and stays connected |
| Web page | `http://192.168.4.1/` opens in Chrome |
| WebSocket | Stays connected; reconnects and resumes after Wi-Fi interruptions |
| Sensor reads | Acquisition rate about 100 Hz, period about 10 ms, read errors 0 |
| Display | X/Y/SQUAL update in real time |
| CSV | Every received sample is saved; gaps are listed |
| Loss detection | Lost samples are counted from sequence numbers |
| Endurance | 10 minutes or longer recording |
| Existing function | Phases 1-4 still build and behave as before |

Suggested runs: stationary, slow straight, forward/reverse, slalom, full
acceleration, hard stop and lateral slip. The CSV `x_raw`/`y_raw` columns are
the same values as BLE 0003/0004 (0006/0007 minus 32768), so earlier BLE
Insight CSV files can be compared directly.

## 6. IMU monitor: PAW3395 + BMI270 (Wi-Fi + Chrome)

Phase 6 is Phase 5 plus a Bosch BMI270 6-axis IMU (SparkFun Micro 6DoF IMU
Breakout, SEN-22398) on I2C. The PAW3395 path is unchanged: same 10 ms sampler,
same sample format, same page. Every BMI270 sample is streamed and recorded
next to it on the same ESP32 clock. The ESP32 also computes the relative yaw
angle (see [Yaw angle](#yaw-angle)) and turns the PAW3395 motion into a
road-frame trajectory of the PAW3395 and of the body centre (see
[Road-frame trajectory](#road-frame-trajectory)). Two optional chassis sensors
are read in the same 10 ms tick: a VL53L4CD time-of-flight sensor for the ride
height (see [Ride height](#ride-height-vl53l4cd)) and a DRV5033 hall switch on
the spur gear for the spur and motor speed (see
[Spur gear and motor speed](#spur-gear-and-motor-speed-drv5033)). Phases 1-5
are unchanged, and Phase 6 starts no microSD or BLE.

### Wiring

The IMU plugs into the Qwiic/STEMMA QT connector of the Adafruit Terminal
Block BFF with a Qwiic cable. The VL53L4CD board is daisy-chained to the IMU
board on the same I2C bus with a second Qwiic/STEMMA QT cable.

| BMI270 board / VL53L4CD board | BFF / XIAO ESP32-S3 |
| --- | --- |
| SDA | D4 = GPIO5 |
| SCL | D5 = GPIO6 |
| 3V3 | 3V3 |
| GND | GND |
| BMI270 INT, VL53L4CD GPIO1 / XSHUT | not connected (both are polled; XSHUT is pulled up on the board) |

| DRV5033 hall switch | XIAO ESP32-S3 |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| OUT | D3 = GPIO4, with a 10 kOhm pull-up to 3V3 (open-drain output, low while a magnet is near) |

The BFF has no I2C pull-ups. The SparkFun board's pull-up jumper must stay
closed, which is the default. The ESP32 internal pull-ups are also enabled.
The BMI270 address is 0x68 by default, or 0x69 when the ADR jumper is changed;
the VL53L4CD is at 0x29, so they do not collide. These pins do not overlap the
PAW3395 SPI pins, and the firmware refuses to start the I2C bus or the hall
input if they are configured to overlap. D6/D7 (GPIO43/44) are the serial
console and must stay free. The internal pull-up on GPIO4 is enabled too, but
at about 45 kOhm it is weak for a long cable.

### Build and use

1. `idf.py menuconfig` -> `PAW3395 test firmware` -> `Test phase` ->
   `6 - IMU monitor (PAW3395 + BMI270, Wi-Fi SoftAP + WebSocket)`.
   The Wi-Fi settings are shared with Phase 5. The IMU settings are in
   `BMI270 IMU (phase 6)`, and the chassis sensors in
   `Ride height: VL53L4CD (phase 6)` and
   `Spur gear speed: DRV5033 hall switch (phase 6)`.
2. `idf.py build flash monitor`. While the IMU runs, the UART log shows three
   lines per second:
   `imu: 100.0 Hz | acc[g] X=+0.002 Y=-0.004 Z=-1.001 | gyro[dps] X=+0.06 Y=-0.12 Z=+0.18 | max 2 frames/tick, read max 640 us | errors 0, lost 0, saturated 0`
   `nav: yaw   +0.00 deg (total +0.0) rate   +0.01 dps | roll  +0.3 pitch  -0.2 | bias z +0.180 dps, stationary, correcting | stops 1, gap ticks 0, resets 0`
   `nav: trajectory: centre X +0.0 Y +0.0 mm | PAW3395 X -180.0 Y +0.0 mm | distance 0.000 m | 62992.0 counts/m (menuconfig default, not calibrated) | skipped reads 0`
   With the chassis sensors there are two more lines:
   `ride: ride height 25.3 mm (distance 39 mm, status 0, offset -13.5 mm, average of 5) | 100.0 Hz, max read 520 us | invalid 0, read errors 0`
   `spur: spur 563 rpm, motor 1802 rpm (ratio 3.200, 1 pulse(s)/rev) | pulses 496, ignored 0, overflows 0`
   Start-up also logs `free internal RAM after start-up: ... bytes`.
3. Open the page the same way as in Phase 5. The IMU, yaw, trajectory, ride
   height and rpm charts, metrics and diagnostics appear automatically.
4. Keep the car still for about one second after power-on so that the gyro
   offset is measured (`UNCALIBRATED` in the log and `ヨー: 未校正` on the
   page until then).
5. Calibrate the PAW3395 distance once (see
   [Road-frame trajectory](#road-frame-trajectory)); it is saved on the ESP32.

If the BMI270 does not answer, the log says so, the page shows `IMU: 未検出`,
and the PAW3395 monitor keeps running. The IMU is not essential.

| menuconfig option | Default | Meaning |
| --- | --- | --- |
| I2C SDA / SCL GPIO | 5 / 6 | BFF STEMMA QT port (D4/D5) |
| BMI270 I2C address | 0x68 | 0x69 with the ADR jumper changed |
| I2C clock (Hz) | 400000 | Fast mode |
| Output data rate | 100 Hz | 100 or 200 Hz; accelerometer and gyroscope both |
| Accelerometer range | +/-8 g | 4096 LSB/g |
| Gyroscope range | +/-2000 deg/s | 16.4 LSB/(deg/s) |
| BMI270 axis pointing forward / right / down | `+X` / `-Y` / `-Z` | Mounting: which signed BMI270 axis is vehicle X, Y, Z |
| IMU frames kept on the ESP32 | 2048 | Resume history (20 s at 100 Hz) |

The synthetic test-data option in the wireless menu also replaces the BMI270
with generated frames: +1 g on the sensor Z axis, flagged as synthetic.

### Axes and units

The vehicle frame is SAE: **X forward, Y right, Z down**. A positive rotation
follows the right-hand rule about each axis, so a positive yaw (gyro Z) is a
clockwise turn seen from above, which is a right turn. At rest the
accelerometer reads **Z = -1 g**: it measures the reaction to gravity, which
points up.

Raw BMI270 values are kept in the sensor frame. Only the display, the
`accel_*_g`/`gyro_*_dps` CSV columns and the firmware log convert them, as
`vehicle axis = sign x BMI270 axis` using the three menuconfig strings. The
defaults (`+X -Y -Z`) assume the board lies flat, component side up, with the
BMI270's +X axis pointing forward. The mapping must be right-handed. A mirrored
setting is accepted but reported as a warning on the page.

Confirm the mapping on the car before relying on signs:

| Action | Expected (vehicle frame) |
| --- | --- |
| Car level and still | accel Z about -1 g, X and Y about 0 |
| Nose down (front lower) | accel X becomes negative (toward -1 g at 90 deg) |
| Right side down | accel Y becomes negative |
| Turn right on the spot (clockwise from above) | gyro Z positive |
| Roll right side down | gyro X positive |
| Pitch nose up | gyro Y positive |

If an axis is wrong, change the three strings rather than the code.

### Timing and synchronization

- The BMI270 FIFO (header mode, accelerometer + gyroscope + sensortime) is read
  by the PAW3395 sampler right after each 10 ms PAW3395 read, on the same task.
  The VL53L4CD on the same I2C bus is read by the same task right after it, so
  no extra task or locking is involved. One FIFO read takes about 0.5 ms at
  400 kHz and is limited to 16 frames per tick; the VL53L4CD adds about 0.1 ms
  per tick, or about 0.6 ms in a tick with a new measurement.
- Each IMU frame gets a timestamp on the PAW3395 clock (`esp_timer` us). The
  timestamp comes from the BMI270 sensortime counter, 39.0625 us per LSB, mapped
  to ESP32 time with a slowly adapting offset and rate. The I2C read time
  therefore does not appear as jitter. Frames without a usable sensortime are
  flagged as estimated.
- Each IMU frame also records the PAW3395 sequence of the tick that read it.
  Because the two clocks differ slightly, a tick normally carries one frame and
  occasionally 0 or 2.
- IMU frame sequence numbers are contiguous on the ESP32. Samples lost inside
  the IMU path (FIFO overflow, I2C errors) are reported as `lost_before` on the
  next frame. Transport losses show up as sequence gaps, the same as for
  PAW3395 samples. Both kinds are counted separately on the page and in the CSV.

### Yaw angle

The ESP32 computes the yaw in the same 10 ms task, right after the PAW3395 read
and the BMI270 FIFO read (`main/yaw_estimator.c`, `main/nav_logger.c`). It
keeps one yaw record per PAW3395 sample, with the same sequence number, so
Wi-Fi losses never corrupt the yaw: a lost record is missing on the page and in
the CSV, but the next one is right again. The raw PAW3395 samples and IMU
frames are sent unchanged next to it.

- **Definition.** `yaw = integral of (gyro Z - bias Z) dt`, using the vehicle-Z
  rate and the trapezoid rule between consecutive BMI270 samples. It is 0 at
  power-on and after each reset, positive for a clockwise (right) turn seen from
  above, and unwrapped: two full right turns give +720 deg. The page and the CSV
  also give it wrapped to (-180, 180]. It is relative, because the BMI270 has no
  magnetometer. Each record holds the yaw at its PAW3395 sample time; the yaw of
  the newest IMU frame is carried forward at the current rate, by up to 30 ms.
- **No tilt compensation.** The yaw uses the gyro Z rate directly. Roll and
  pitch from the accelerometer are disturbed by cornering and braking, and
  feeding them into the yaw would make it worse on a flat floor.
- **Stationary detection.** The car counts as stationary when, for 500 ms
  without interruption, all of the following hold:
  - The PAW3395 read succeeds with SQUAL >= 20 and |Delta_X|, |Delta_Y| <= 1
    count. A lifted sensor (low SQUAL) does not count.
  - Every IMU frame has | |a| - 1 g | < 0.05 g and a bias-corrected angular
    rate below 2 deg/s.
  - No IMU sample is lost.
- **Drift correction.** While stationary, the yaw is held, and the rotation
  integrated during the 500 ms detection window is taken back, because it was
  only gyro offset. The gyro bias (X, Y, Z) is measured as the mean rate over the
  stop. The first stop after power-on sets it directly. Later stops move it by
  `T / (T + 2 s)` towards the new mean, where T is the length of the stop, so a
  short or mistaken stop cannot ruin it. Driving straight with moving PAW3395
  counts never updates the bias.
- **Missing IMU data.** When BMI270 samples are lost (FIFO overflow, I2C error),
  the missing interval is not integrated, the record is flagged, and a counter
  increments. If only the time base jumped and no sample was lost, the interval
  is integrated over one nominal sample period.
- **Reset.** START and the `YAW・XY 0` button send `{"cmd":"reset_nav"}`. At
  its next tick the ESP32 sets the yaw to 0 and the trajectory to its origin;
  it keeps the bias. `reset_count` in each record increments, and the first
  record after the reset is flagged.
- **Roll / pitch** are for reference only. They come from a complementary
  filter with tau = 1 s; the accelerometer is used only while
  | |a| - 1 g | < 0.1 g. Roll is positive with the right side down, pitch with
  the nose up. Sustained cornering below about 0.45 g still tilts them, because
  the magnitude of the acceleration hardly changes.

| menuconfig option (`Yaw estimation (phase 6)`) | Default | Meaning |
| --- | --- | --- |
| Stationary: angular rate below (milli-deg/s) | 2000 | Raise if the yaw never gets calibrated |
| Stationary: \| \|acceleration\| - 1 g \| below (milli-g) | 50 | |
| Stationary: PAW3395 \|Delta\| at most (counts per read) | 1 | |
| Stationary: PAW3395 SQUAL at least | 20 | |
| Stationary: all conditions held for (ms) | 500 | |
| Correct the gyro drift at every stop | yes | No = only the first stop after power-on |
| Bias update time constant for later stops (ms) | 2000 | 0 = replace with the latest stop's mean |
| Roll/pitch complementary filter time constant (ms) | 1000 | |
| Roll/pitch: use the accelerometer only if \| \|a\| - 1 g \| below (milli-g) | 100 | |
| Yaw/trajectory records kept on the ESP32 | 1024 | 92 bytes each (with ride height and rpm); about 10 s of resume history. Made smaller automatically (logged) if less than 100 KB of internal RAM would be left |

Checks on the car:

| Test | Expected |
| --- | --- |
| Power on, car still for 1 s | `ヨー: 未校正` changes to `停止中（ゼロ点補正）`; bias Z a fraction of 1 deg/s |
| Car still for 10 minutes | yaw stays within a few tenths of a degree |
| Turn 90 deg right on the spot (by hand, against a square), stop | yaw about +90 |
| Turn 360 deg left, stop | yaw changes by about -360 |
| Drive a closed loop back to the start heading | yaw returns to a multiple of 360 deg |
| Drive straight for 10 s | yaw stays within about 1 deg |
| YAW・XY 0 / START | yaw jumps to 0 |

A 90 deg turn that reads 88 or 92 deg points to a gyro scale error, not to a
bias error. Keep such runs as CSV files for the analysis.

### Road-frame trajectory

The ESP32 turns each PAW3395 read into road coordinates in the same 10 ms tick,
right after the yaw (`main/trajectory.c`), and stores the result in the same
record as the yaw.

- **Frames.** The vehicle frame is X forward and Y right. The road frame is the
  vehicle frame at the last reset: X is the heading then and Y its right. The
  origin is the body centre at the last reset. All lengths are in mm.
- **Per read.**
  - The vehicle-frame displacement of the PAW3395 point is
    `d = sign x Delta[axis] x 1000 / counts_per_m`. The axis and sign of each
    vehicle direction come from menuconfig.
  - It is rotated into the road frame with the mean yaw over the read interval
    (the Delta covers the time since the previous read):
    `[dX dY] = [cos psi  -sin psi; sin psi  cos psi] [dx dy]`. A positive yaw
    (a right turn) turns forward motion toward road +Y.
  - The PAW3395 position is the running sum, and `distance` is the PAW3395
    path length.
- **Body centre.** `centre = PAW3395 position - R(psi) r`, where `r` is the
  PAW3395 position relative to the body centre in the vehicle frame: default
  180 mm behind it, so `r = (-180, 0)`. The centre therefore starts at (0, 0)
  and the PAW3395 at (-180, 0). When the car pivots on the spot, the PAW3395
  swings on a circle and the centre stays put. With the correction switched off
  both paths are the PAW3395 path, starting at the origin.
- **Missing data.** When the PAW3395 read failed or no current yaw exists (no
  IMU, or no IMU frame for 30 ms), the read is not added; the record is
  flagged (`nav_flags` bit 10) and counted. Low SQUAL is flagged (bit 9) but
  the motion is still added. Without an IMU the road trajectory stays at the
  origin; use the sensor-frame view instead. Wi-Fi losses do not affect it: a
  missing record only leaves a gap in the display and the CSV.
- **Scale calibration.** The counts per metre depend on the PAW3395 resolution,
  the lens and the height above the surface. The menuconfig value (62992 =
  1600 counts per inch) is only a placeholder, and the page marks it
  `未校正`. To calibrate:
  1. Place the car against a ruler and press `測定開始` in the
     `距離校正（ESP32 に保存）` panel.
  2. Push the car straight forward a known distance, e.g. 1000 mm, and stop.
  3. Enter the distance and press `計算して保存`. The page divides the summed
     PAW3395 counts by the distance and sends
     `{"cmd":"set_scale","counts_per_m":...}`.
  4. The ESP32 saves it in NVS. It is used from the next read and after every
     reboot, until a new value is saved. A known value can also be typed in
     directly.
  Saving writes flash, which can delay one PAW3395 read (flagged `late`).
- **Reset.** The same as the yaw: START, `YAW・XY 0`, or `軌跡リセット` in the
  road view.

| menuconfig option (`Trajectory (phase 6)`) | Default | Meaning |
| --- | --- | --- |
| PAW3395 axis pointing forward (vehicle +X) | `+X` | PAW3395 count axis and sign that grows when the car moves forward |
| PAW3395 axis pointing right (vehicle +Y) | `+Y` | ... that grows when the car moves to its right; a mirrored pair is allowed |
| PAW3395 counts per metre | 62992 | Used until a calibration is saved from the page |
| PAW3395 position forward of the body centre (mm) | -180 | Negative = behind |
| PAW3395 position right of the body centre (mm) | 0 | Negative = left |
| Correct the trajectory to the body centre | yes | No = centre path = PAW3395 path |

Checks on the car, after the yaw checks above:

| Test | Expected |
| --- | --- |
| Push straight forward 1 m (after calibration) | centre X about +1000 mm, Y about 0; PAW3395 X about +820 |
| Push sideways to the right | road Y increases. If X or Y has the wrong sign, fix the two axis strings |
| Pivot 90 deg right on the spot | centre stays near (0, 0); PAW3395 moves to about (0, -180) |
| Pivot 90 deg right, then push forward 0.5 m | centre about (0, +500) |
| Drive a closed loop back to the start | centre returns near the origin; the error grows with the distance |
| Square or circle course | shape and size match the floor marks |

### Ride height (VL53L4CD)

A VL53L4CD time-of-flight sensor looking down at the road measures the ride
height (`main/vl53l4cd.c`, `main/ride_height.c`). It is meant for correcting
the PAW3395 speed for the sensor height later; that correction is not
implemented yet. The firmware measures, shows and records it.

- **Measurement.** The sensor ranges continuously, one measurement per timing
  budget (default 10 ms = 100 Hz). The sampler checks it once per 10 ms tick
  and reads a finished measurement. Each measurement is reported in exactly one
  record, flagged `tof_new`. The two clocks drift, so now and then a tick has
  no new measurement, and the next one gets the newer of two (one is skipped).
  With a longer budget (for example 20 ms = 50 Hz) none is skipped, and the noise
  per measurement is lower.
- **Ride height** = moving average of the newest N valid measurements + offset.
  Only range status 0 counts as valid. Measurements with another status are
  recorded raw but left out of the average. N is 5 by default; 1 means no
  averaging. If no valid measurement came for 200 ms (or 20 timing budgets),
  the ride height is empty (NaN) and the average starts again.
- **Zero adjustment.** In the `車高・回転数の設定（ESP32 に保存）` panel:
  1. Stand the car on a flat surface and measure its real ride height.
  2. Enter it in `実際の車高` and press `ゼロ合わせ`.
  3. The page takes the mean of the valid distances of the last second (or of
     the last 10 timing budgets, if longer), needs enough of them (10 at
     100 Hz), and saves `offset = real ride height - that mean` with
     `{"cmd":"set_ride","offset_mm":...}`. It refuses if the measurements
     are not current.
  The offset and the averaging window can also be typed in and saved
  directly; `{"cmd":"set_ride","avg":N}` changes the window. The ESP32 keeps
  them in NVS across reboots.
- **Raw data.** The CSV keeps every measurement's distance, range status,
  signal rate and sigma (noise estimate), next to the ride height.
- **Missing sensor.** If the VL53L4CD does not answer at start-up, the page
  shows `車高: 未検出` and everything else keeps running. The sensor is not
  re-initialized while running; after a wiring problem, restart the ESP32.

| menuconfig option (`Ride height: VL53L4CD (phase 6)`) | Default | Meaning |
| --- | --- | --- |
| Read a VL53L4CD time-of-flight sensor | yes | |
| VL53L4CD I2C address | 0x29 | |
| Timing budget (ms) | 10 | 10-200; one measurement per budget |
| Moving average: measurements | 5 | Used until set on the page (1-64) |
| Offset added to the distance (mm) | 0 | Used until set on the page |

The range status codes are ST's: 0 valid; 1, 2 and 6 are warnings (sigma
above threshold, signal below threshold, no wrap-around check); 3, 4, 5 and
7-13 are errors; 255 means no target.

Checks on the car:

| Test | Expected |
| --- | --- |
| Car still on a flat floor | `車高: 稼働中`, status 0, the single values scatter by about 1 mm, the average much less |
| Zero adjustment with a measured height | the ride height reads that height |
| Press the body down by a known amount (gauge block) | the ride height drops by that amount |
| Lift the car | status changes or the distance jumps; the ride height follows after N measurements |

### Spur gear and motor speed (DRV5033)

A DRV5033 hall switch next to the spur gear gives one pulse each time a magnet
on the gear passes it (`main/spur_speed.c`, `main/rpm_meter.c`). The DRV5033
reacts to either pole, so each magnet gives one pulse.

- **Pulses.** A GPIO interrupt timestamps every falling edge with the
  `esp_timer` microsecond clock. An edge closer than 100 us to the previous one
  is treated as noise and ignored (counted in the diagnostics).
- **Spur gear speed.** Once per 10 ms tick:
  `spur rpm = 60e6 / (mean pulse interval [us] x pulses per revolution)`.
  The mean is over the pulse intervals that ended in that tick, so at high
  speed it averages all pulses of the tick and at low speed it holds the last
  interval. Without a new pulse, the reading falls as the time since the last
  pulse grows, because the gear cannot be turning faster than one pulse per
  that time. After 1 s without a pulse it is 0 and flagged stopped, so the
  slowest speed shown is 60 rpm with one magnet. The first pulse after a stop
  gives no speed yet; the second one does.
- **Motor speed** = spur rpm x primary reduction ratio (spur teeth / pinion
  teeth). Enter the number of magnets and the ratio in the
  `車高・回転数の設定（ESP32 に保存）` panel. `比を計算` fills in the ratio from the
  tooth counts. `保存` sends `{"cmd":"set_gear","ppr":...,"ratio":...}`; the
  ESP32 keeps both in NVS. Until then the page shows the ratio as `未設定`.
- **Raw data.** The CSV has the pulse count since boot in every row, so the
  speed can be recomputed over any interval.

| menuconfig option (`Spur gear speed: DRV5033 hall switch (phase 6)`) | Default | Meaning |
| --- | --- | --- |
| Count spur gear pulses from a DRV5033 | yes | |
| DRV5033 output GPIO | 4 | D3 |
| Enable the internal pull-up on that GPIO | yes | An external 10 kOhm is still recommended |
| Magnets on the spur gear | 1 | Used until set on the page (1-64) |
| Primary reduction ratio | 1.0 | Used until set on the page (0.1-100) |
| Stopped after no pulse for (ms) | 1000 | |
| Ignore an edge this soon after the previous one (us) | 100 | Noise filter |

Checks on the car:

| Test | Expected |
| --- | --- |
| Turn the spur gear one revolution by hand | `hall_pulses` grows by the number of magnets |
| Run the motor at a steady speed | spur rpm steady; motor rpm = spur rpm x ratio; compare with a tachometer |
| Stop the motor | rpm falls and reads 0 after 1 s; `回転: 停止` |

### Testing the yaw estimate and the trajectory on a PC

`test/host/test_yaw_estimator.c` checks `main/yaw_estimator.c` with a simulated
car. The simulation covers start-up calibration, right and left turns, stops,
lost IMU samples, a 10 s straight run, bias drift with the correction on and
off, slow rolling, a lifted sensor, a reset during a stop, turns beyond 360 deg,
a BMI270 clock 0.3 % fast or slow, and static tilts.

`test/host/test_trajectory.c` checks `main/trajectory.c` against exact
kinematics. The PAW3395 motion at its mounting point is integrated in 1 ms
steps and quantised to counts. The cases are straight and reverse runs, a
pivot on the spot (with and without the centre correction), a 90 deg turn then
straight, a 1 m-radius circle, a slalom, lateral slip, missing yaw and read
errors, a rotated axis mapping, a scale change and a reset. Any C11 compiler
works.

`test/host/test_chassis.c` checks `main/rpm_meter.c` and `main/ride_filter.c`.
For the rpm, a simulated gear delivers pulse times per 10 ms tick: steady
speeds, several pulses per tick, more pulses than the edge buffer holds, start
from standstill, the falling reading after the last pulse, the stop timeout,
and a change of the magnet count. For the ride height it covers the window,
the dropout restart and wrapping time.

~~~sh
gcc -std=c11 -O2 -Wall -Wextra -I main test/host/test_yaw_estimator.c main/yaw_estimator.c -lm && ./a.out
gcc -std=c11 -O2 -Wall -Wextra -I main test/host/test_trajectory.c main/trajectory.c -lm && ./a.out
gcc -std=c11 -O2 -Wall -Wextra -I main test/host/test_chassis.c main/rpm_meter.c main/ride_filter.c -lm && ./a.out
~~~

### Page additions

- Header chip `IMU`: running, test data, range saturated, no data, or not
  detected. Chip `ヨー`: uncalibrated, stopped (bias being corrected),
  measuring, or no IMU. Chips `車高` and `回転`: running, invalid
  measurement, stopped, no data, or not detected.
- Dashboard: IMU rate (including lost frames) with losses split into transport
  and sensor, the latest acceleration and angular rate in the vehicle frame,
  the yaw (wrapped, plus unwrapped and rate), the gyro-bias state, the
  body-centre position with the distance, the ride height with the raw
  distance and status, and the spur gear and motor speed.
- Charts: acceleration X/Y/Z [g], angular rate X/Y/Z [deg/s], yaw [deg],
  roll/pitch [deg], ride height [mm] (average and single measurements) and
  spur/motor speed [rpm], all on the same time axis as the PAW3395 charts.
- Fixed number formats: every number on the dashboard, in the chart readouts
  and on the axes has a fixed number of decimals per quantity, padded with its
  sign to a fixed width in a monospaced font. Values therefore do not change
  length, and the text around them does not move or wrap as they change. The
  axis grid is never finer than the last decimal shown. In the physical-value
  mode the decimals follow the slope (one count plus one digit).
- XY trajectory panel: a selector switches between `路面座標（ESP32）` and
  `センサ座標`. The road view (default) shows the body centre in orange and
  the PAW3395 in blue, joined by a grey line for the car. The arrow is the
  current heading. Screen up is road +X and right is road +Y.
- `距離校正（ESP32 に保存）` panel: the scale in use, the counts since
  `測定開始`, and saving a new scale.
- `車高・回転数の設定（ESP32 に保存）` panel: ride height zero adjustment, offset
  and moving-average window; magnets and primary reduction ratio.
- `YAW・XY 0` button: sets the yaw to 0 and the trajectory to its origin on the
  ESP32. START does the same.
- Diagnostics: IMU rate and maximum frames per tick, longest I2C read, read
  errors, lost and saturated frames, estimated time stamps, resyncs, partial
  frames, parse errors, the measured BMI270 clock against nominal in ppm, IMU
  backlog and ring losses, gyro bias X/Y/Z, stops detected and time since the
  last stop, IMU gap ticks and resets, yaw-record backlog and ring losses,
  reads not added to the trajectory, the VL53L4CD rate, longest read,
  measurements, invalid measurements and read errors, and the hall pulses,
  edges ignored as noise and ticks with more than 16 pulses.

### CSV (format version 5)

Phase 6 recordings add metadata lines and, after the 11 PAW3395 columns, 20 IMU
columns, 17 yaw/trajectory columns and 10 ride height/rpm columns. Phase 5
recordings are unchanged (format version 1). Version 2 had no yaw columns,
version 3 had no trajectory columns, and version 4 had no ride height/rpm
columns.

- New metadata: IMU chip, address, ODR, ranges, LSB scales, body axes, frame
  count, transport and sensor losses, and IMU rate. Also the stationary
  thresholds, the bias and tilt time constants, the yaw-record count, the
  records lost in transport, and the records without a PAW3395 row. For the
  trajectory: the PAW3395 scale at START and at export, whether it was
  calibrated, the menuconfig default, the axis mapping, the mounting offset
  and whether the centre correction is on. For the chassis sensors: VL53L4CD
  address and timing budget, the averaging window and offset at START and at
  export, whether the offset was saved, the hall GPIO, the magnets and gear
  ratio at START and at export, the stop timeout and the noise filter.
- Rows: there is one row per PAW3395 sample, and it carries the last IMU frame
  read in the same tick, together with the yaw record of that sample.
- Extra frames get their own rows with empty PAW3395 and yaw columns. This
  covers the occasional second frame in a tick, and frames from ticks whose
  PAW3395 sample was not received.
- A tick with no IMU frame leaves the IMU columns empty and has `imu_in_tick` = 0.
- Every recorded IMU frame appears exactly once, in order. Empty yaw columns on
  a PAW3395 row mean that its yaw record was not received.

| Column | Meaning |
| --- | --- |
| imu_sequence | IMU frame sequence since boot |
| imu_timestamp_us | sample time on the ESP32 clock (same as `timestamp_us`) |
| imu_elapsed_ms | time since the first recorded PAW3395 sample (may be negative) |
| imu_tick_sequence | PAW3395 `sequence` of the tick that read the frame |
| imu_sensortime | BMI270 sensortime of the sample (39.0625 us/LSB) |
| acc_x_raw ... gyr_z_raw | BMI270 sensor-frame raw LSB |
| accel_x_g, accel_y_g, accel_z_g | vehicle-frame acceleration [g] |
| gyro_x_dps, gyro_y_dps, gyro_z_dps | vehicle-frame angular rate [deg/s] |
| imu_flags | bit 0 time estimated, bit 1 gap before, bit 2 synthetic, bit 3 accel saturated, bit 4 gyro saturated, bit 5 config change, bit 6 no time base yet |
| imu_lost_before | BMI270 frames lost just before this frame |
| imu_in_tick | IMU frames read in this PAW3395 tick (empty on IMU-only rows) |
| yaw_deg | yaw wrapped to (-180, 180] [deg], positive clockwise seen from above |
| yaw_total_deg | yaw since the last reset, unwrapped [deg] |
| yaw_rate_dps | bias-corrected vehicle-Z rate [deg/s] |
| roll_deg, pitch_deg | reference only; right side down / nose up positive [deg] |
| gyro_bias_z_dps | gyro Z bias in use [deg/s] |
| nav_flags | bit 0 uncalibrated, bit 1 stationary (yaw held, bias updating), bit 2 stationary conditions met in this tick, bit 3 IMU gap (not integrated), bit 4 IMU stale, bit 5 no IMU, bit 6 first record after a reset, bit 7 gyro saturated, bit 8 roll/pitch from the gyro only, bit 9 PAW3395 read error or low SQUAL, bit 10 read not added to the trajectory |
| nav_reset_count | +1 per yaw/trajectory reset (wraps at 256) |
| nav_imu_sequence | newest IMU frame used for this record |
| nav_imu_gaps | IMU gaps since the last reset |
| world_dx_mm, world_dy_mm | PAW3395 displacement of this read, road frame [mm] |
| paw_x_mm, paw_y_mm | PAW3395 position, road frame [mm] |
| center_x_mm, center_y_mm | body-centre position, road frame [mm] |
| distance_mm | PAW3395 path length since the last reset [mm] |
| tof_distance_mm | newest VL53L4CD distance, raw [mm] (empty without the sensor) |
| tof_status | its range status (0 valid, see [Ride height](#ride-height-vl53l4cd)) |
| tof_new | 1 in the row whose tick read that measurement (each measurement once), 0 = repeated |
| tof_signal_kcps, tof_sigma_mm | its signal rate [kcps] and noise estimate [mm] |
| ride_height_mm | moving average of the valid distances + offset [mm]; empty = no recent valid measurement |
| hall_pulses | DRV5033 pulses since ESP32 boot |
| spur_rpm | spur gear speed [rpm] |
| motor_rpm | spur_rpm x gear ratio [rpm] |
| aux_flags | bit 0 new VL53L4CD measurement, bit 1 newest measurement valid, bit 2 VL53L4CD I2C error, bit 3 no VL53L4CD, bit 4 hall pulse in this tick, bit 5 gear stopped (timeout), bit 6 no hall input |

### WebSocket protocol v3

The same as v1 with these differences:

- `hello` has `"protocol":3` and four extra objects. The `imu` object holds
  present, synthetic, chip id, address, ODR, ranges, LSB scales, `body_axes`,
  `right_handed`, ring size and next sequence. The `nav` object holds the
  record size, ring size, next sequence, the yaw settings, the PAW3395 axes,
  the mounting offset and centre correction, and the scale. The `tof` object
  holds enabled, present, address, timing budget, averaging window and offset;
  the `hall` object holds enabled, present, GPIO, magnets, gear ratio, timeout
  and noise filter, each with the menuconfig defaults.
- `status` adds `imu_*`, `nav_*`, `tof_*` and `hall_*` fields;
  `nav_counts_per_m` and `nav_scale_saved`, `tof_offset_mm`/`tof_avg_window`,
  and `hall_pulses_per_rev`/`hall_gear_ratio` follow changes of the settings.
- The browser resumes with
  `{"cmd":"stream","from":<seq>,"imu_from":<imu seq>,"nav_from":<yaw seq>}`.
- `{"cmd":"reset_nav"}` resets the yaw and the trajectory.
  `{"cmd":"set_scale","counts_per_m":<value>}` sets and saves the PAW3395 scale
  (accepted range 100 to 10000000).
  `{"cmd":"set_ride","offset_mm":<mm>,"avg":<n>}` (either field) sets and
  saves the ride height offset (-1000 to 1000) and averaging window (1-64).
  `{"cmd":"set_gear","ppr":<n>,"ratio":<ratio>}` (either field) sets and saves
  the magnets on the spur gear (1-64) and the primary ratio (0.1-100).

The header is 20 bytes:

- Bytes 6 and 7 are the IMU frame size (32) and count (0-64).
- Bytes 16 and 17 are the yaw/trajectory record size (92) and count (0-64).
- Bytes 18-19 are reserved.
- The PAW3395 sample count may now be 0.

The IMU frames follow the PAW3395 samples, and the yaw/trajectory records
follow the IMU frames. Readers must step by the sizes in the header. Earlier
builds sent 40-byte records without the trajectory (offsets 0-39 below) and
68-byte records without the ride height and rpm (offsets 0-67), and version 2
had no records and a 16-byte header. The page still reads all of them.

| Offset | Type | IMU frame field (32 bytes each) |
| --- | --- | --- |
| 0 | uint32 | IMU frame sequence |
| 4 | uint32 | timestamp in us (low 32 bits, same clock as the samples) |
| 8 | uint32 | PAW3395 sequence of the tick that read it |
| 12 | uint32 | BMI270 sensortime (0 if unknown) |
| 16 | int16[3] | accelerometer X, Y, Z raw (sensor frame) |
| 22 | int16[3] | gyroscope X, Y, Z raw (sensor frame) |
| 28 | uint8 | flags |
| 29 | uint8 | reserved |
| 30 | uint16 | frames lost just before this one |

| Offset | Type | Yaw/trajectory record field (92 bytes each) |
| --- | --- | --- |
| 0 | uint32 | PAW3395 sample sequence (one record per sample) |
| 4 | uint32 | timestamp in us (that sample's) |
| 8 | uint32 | newest IMU frame sequence used |
| 12 | float32 | yaw [deg], unwrapped since the last reset |
| 16 | float32 | yaw rate [deg/s], bias removed |
| 20 | float32 | roll [deg] (reference) |
| 24 | float32 | pitch [deg] (reference) |
| 28 | float32 | gyro bias Z [deg/s] |
| 32 | uint16 | flags (`nav_flags` above) |
| 34 | uint16 | IMU gaps since the last reset |
| 36 | uint8 | reset count |
| 37 | uint8[3] | reserved |
| 40, 44 | float32 | PAW3395 displacement of this read, road X, Y [mm] |
| 48, 52 | float32 | PAW3395 position, road X, Y [mm] |
| 56, 60 | float32 | body-centre position, road X, Y [mm] |
| 64 | float32 | PAW3395 path length since the last reset [mm] |
| 68 | uint16 | VL53L4CD distance of the newest measurement [mm], raw |
| 70 | uint8 | its range status (255 = none) |
| 71 | uint8 | `aux_flags` above |
| 72 | uint16 | its signal rate [kcps] |
| 74 | uint16 | its sigma [1/4 mm] |
| 76 | float32 | ride height [mm] (NaN = no recent valid measurement) |
| 80 | uint32 | DRV5033 pulses since boot |
| 84 | float32 | spur gear speed [rpm] |
| 88 | float32 | motor speed [rpm] |

To test without hardware, run `python tools/mock_device.py --port 8080 --imu`.
The simulated car drives for 3 s with left and right turns, then stands still
for 3 s, so calibration, stops, the trajectory and `YAW・XY 0` can be seen. The
mock starts with 20000 counts/m, not calibrated; a calibration from the page
changes it until the mock is restarted. It also simulates a VL53L4CD at about
40 mm (100 Hz, with a short dropout every 4 s) and one magnet on a spur gear
that turns at up to 600 rpm while driving.
- `--imu-lose-every N` drops 3 "sensor" frames every N frames.
- `--imu-ppm P` changes the simulated clock error. The default of 3000 ppm makes
  some ticks carry 0 or 2 frames.
- `--no-tof` / `--no-hall` report the VL53L4CD / the hall input as absent.
- `--gzip` sends the page gzip-compressed, as the firmware does.

### Driver notes

- `main/bmi270.c` is a small driver on the ESP-IDF `i2c_master` API. It does a
  soft reset, checks the chip id (0x24), uploads the 8 KB Bosch configuration
  file in 256-byte bursts and waits for initialization status 1. It then
  configures ODR/range in performance mode, the header-mode FIFO with
  sensortime, and parses FIFO frames.
- `main/bmi270_config.c` is the configuration array from Bosch
  `BMI270_SensorAPI` v2.86.1 (BSD-3-Clause; the license text is in the file).
- `main/imu_logger.c` handles the per-tick FIFO poll, timestamp
  reconstruction, the frame ring buffer, statistics and the vehicle-axis
  mapping.
- `main/yaw_estimator.c` holds the yaw, bias and roll/pitch logic and
  `main/trajectory.c` the road-frame trajectory, both as plain C without
  ESP-IDF dependencies. `main/nav_logger.c` runs them in the sampling task,
  keeps the records for the web server and stores the PAW3395 scale in NVS.
- `main/vl53l4cd.c` is a small VL53L4CD driver on the same `i2c_master` bus.
  Its register sequence, default configuration table (registers 0x2D-0x87)
  and timing-budget encoding follow ST's VL53L4CD ultra-lite driver V1.0.0
  (BSD-3-Clause; the notice is in the file). `main/ride_height.c` reads it per
  tick and keeps the offset and window in NVS; `main/ride_filter.c` is the
  moving average (plain C).
- `main/spur_speed.c` owns the hall GPIO interrupt, a 16-entry ring of pulse
  times and the NVS settings; `main/rpm_meter.c` turns pulse times into rpm
  (plain C).
- The I2C bus is created once in `main.c` and shared by the BMI270 and the
  VL53L4CD drivers.

## Design notes

- SPI is Mode 0 at 1 MHz. PAW3395 samples MOSI on rising SCLK edges and presents MISO after falling edges.
- In Phase 4, the microSD card is added as a second SPI2 device. The SPI driver
  applies each device's speed and CS independently; PAW3395's manually timed
  NCS sequence remains unchanged.
- Reads keep NCS low across the PAW3395-required 2 us address-to-data delay. Auto-CS transactions alone would not meet that requirement.
- The 137-write power-up table, its 1 ms/60-attempt readiness polling, fallback, and final bank writes are transcribed from PAW3395DM-T6QU datasheet v0.8 section 6.2.
- The project disables rest mode after initialization (`Performance=0x80`) because the datasheet specifies that SQUAL is valid in run mode only.
- RAW capture follows the dedicated procedure in datasheet section 7.1. It is intentionally a separate test phase because it temporarily takes the sensor out of ordinary motion-read operation.
