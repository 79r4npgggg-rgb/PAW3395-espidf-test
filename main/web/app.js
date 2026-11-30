'use strict';

// ===================================================================
// Protocol v1/v2 (see main/motion_protocol.h; all fields little-endian)
// ===================================================================
const PROTOCOL_VERSION = 1;
const PROTOCOL_VERSION_IMU = 2;
const PROTOCOL_VERSION_NAV = 3;
const HEADER_SIZE = 16;
const HEADER_SIZE_NAV = 20;
const SAMPLE_SIZE = 16;
const IMU_FRAME_SIZE = 32;
const NAV_RECORD_SIZE = 40;
const NAV_RECORD_SIZE_TRAJ = 68; // with the road-frame trajectory
const NAV_RECORD_SIZE_AUX = 92; // with ride height (VL53L4CD) and spur gear speed (DRV5033)
const FLAG_READ_ERROR = 0x01;
const FLAG_SYNTHETIC = 0x02;
const FLAG_LATE = 0x04;
const IMU_FLAG_TIME_ESTIMATED = 0x01;
const IMU_FLAG_GAP_BEFORE = 0x02;
const IMU_FLAG_SYNTHETIC = 0x04;
const IMU_FLAG_ACC_SATURATED = 0x08;
const IMU_FLAG_GYR_SATURATED = 0x10;
const IMU_FLAG_NO_TIME_BASE = 0x40;
// Navigation record flags (main/yaw_estimator.h YAW_FLAG_*).
const NAV_FLAG_UNCALIBRATED = 0x0001;
const NAV_FLAG_STATIONARY = 0x0002;
const NAV_FLAG_STILL = 0x0004;
const NAV_FLAG_IMU_GAP = 0x0008;
const NAV_FLAG_IMU_STALE = 0x0010;
const NAV_FLAG_NO_IMU = 0x0020;
const NAV_FLAG_RESET = 0x0040;
const NAV_FLAG_GYRO_SATURATED = 0x0080;
const NAV_FLAG_TILT_GYRO_ONLY = 0x0100;
const NAV_FLAG_PAW_INVALID = 0x0200;
const NAV_FLAG_TRAJ_SKIPPED = 0x0400;
// Aux flags of the chassis sensors (main/ride_height.h RIDE_FLAG_*, main/spur_speed.h SPUR_FLAG_*).
const AUX_TOF_NEW = 0x01;
const AUX_TOF_VALID = 0x02;
const AUX_TOF_ERROR = 0x04;
const AUX_TOF_ABSENT = 0x08;
const AUX_HALL_PULSE = 0x10;
const AUX_HALL_STOPPED = 0x20;
const AUX_HALL_ABSENT = 0x40;
const U32 = 4294967296;

function decodePacket(buffer) {
  const view = new DataView(buffer);
  if (buffer.byteLength < HEADER_SIZE) throw new Error('packet too short');
  if (view.getUint8(0) !== 0x50 || view.getUint8(1) !== 0x57) throw new Error('bad magic');
  const version = view.getUint8(2);
  if (version !== PROTOCOL_VERSION && version !== PROTOCOL_VERSION_IMU && version !== PROTOCOL_VERSION_NAV) {
    throw new Error('unsupported protocol version ' + version);
  }
  const headerSize = view.getUint8(3);
  const sampleSize = view.getUint8(4);
  const count = view.getUint8(5);
  const imuSize = version >= PROTOCOL_VERSION_IMU ? view.getUint8(6) : 0;
  const imuCount = version >= PROTOCOL_VERSION_IMU ? view.getUint8(7) : 0;
  if (headerSize !== (version === PROTOCOL_VERSION_NAV ? HEADER_SIZE_NAV : HEADER_SIZE) || sampleSize !== SAMPLE_SIZE) {
    throw new Error('unexpected header/sample size');
  }
  if (buffer.byteLength < headerSize) throw new Error('packet too short');
  const navSize = version === PROTOCOL_VERSION_NAV ? view.getUint8(16) : 0;
  const navCount = version === PROTOCOL_VERSION_NAV ? view.getUint8(17) : 0;
  if (imuCount > 0 && imuSize < IMU_FRAME_SIZE) throw new Error('unexpected IMU frame size');
  if (navCount > 0 && navSize < NAV_RECORD_SIZE) throw new Error('unexpected navigation record size');
  if (buffer.byteLength !== headerSize + count * sampleSize + imuCount * imuSize + navCount * navSize) {
    throw new Error('length mismatch');
  }
  const packetSeq = view.getUint32(8, true);
  const periodUs = view.getUint32(12, true);
  const samples = new Array(count);
  let o = headerSize;
  for (let i = 0; i < count; i++, o += sampleSize) {
    samples[i] = {
      seq: view.getUint32(o, true),
      ts32: view.getUint32(o + 4, true),
      x: view.getInt16(o + 8, true),
      y: view.getInt16(o + 10, true),
      squal: view.getUint8(o + 12),
      motion: view.getUint8(o + 13),
      flags: view.getUint8(o + 14),
      packetSeq,
    };
  }
  const imu = new Array(imuCount);
  for (let i = 0; i < imuCount; i++, o += imuSize) {
    imu[i] = {
      seq: view.getUint32(o, true),
      ts32: view.getUint32(o + 4, true),
      tick: view.getUint32(o + 8, true),
      sensortime: view.getUint32(o + 12, true),
      acc: [view.getInt16(o + 16, true), view.getInt16(o + 18, true), view.getInt16(o + 20, true)],
      gyr: [view.getInt16(o + 22, true), view.getInt16(o + 24, true), view.getInt16(o + 26, true)],
      flags: view.getUint8(o + 28),
      lostBefore: view.getUint16(o + 30, true),
      packetSeq,
    };
  }
  const nav = new Array(navCount);
  for (let i = 0; i < navCount; i++, o += navSize) {
    const r = {
      seq: view.getUint32(o, true),
      ts32: view.getUint32(o + 4, true),
      imuSeq: view.getUint32(o + 8, true),
      yaw: view.getFloat32(o + 12, true),
      rate: view.getFloat32(o + 16, true),
      roll: view.getFloat32(o + 20, true),
      pitch: view.getFloat32(o + 24, true),
      biasZ: view.getFloat32(o + 28, true),
      flags: view.getUint16(o + 32, true),
      gaps: view.getUint16(o + 34, true),
      resetCount: view.getUint8(o + 36),
      traj: null,
      packetSeq,
    };
    if (navSize >= NAV_RECORD_SIZE_TRAJ) {
      r.traj = {
        dx: view.getFloat32(o + 40, true),
        dy: view.getFloat32(o + 44, true),
        sx: view.getFloat32(o + 48, true),
        sy: view.getFloat32(o + 52, true),
        cx: view.getFloat32(o + 56, true),
        cy: view.getFloat32(o + 60, true),
        dist: view.getFloat32(o + 64, true),
      };
    }
    r.aux = null;
    if (navSize >= NAV_RECORD_SIZE_AUX) {
      r.aux = {
        dist: view.getUint16(o + 68, true),
        status: view.getUint8(o + 70),
        flags: view.getUint8(o + 71),
        signal: view.getUint16(o + 72, true),
        sigma: view.getUint16(o + 74, true) / 4,
        height: view.getFloat32(o + 76, true), // NaN: no recent valid measurement
        pulses: view.getUint32(o + 80, true),
        spur: view.getFloat32(o + 84, true),
        motor: view.getFloat32(o + 88, true),
      };
    }
    nav[i] = r;
  }
  return { version, packetSeq, periodUs, samples, imu, nav };
}

// Angle in (-180, 180].
function wrapDeg(deg) {
  let w = deg % 360;
  if (w <= -180) w += 360;
  else if (w > 180) w -= 360;
  return w;
}

// Signed distance a - b between uint32 sequence numbers.
function seqDiff(a, b) {
  let d = (a - b) % U32;
  if (d > U32 / 2) d -= U32;
  if (d < -U32 / 2) d += U32;
  return d;
}

// ===================================================================
// Formatting: a fixed number of decimals (and, where given, a fixed width
// with the sign) for each quantity, so that values do not change length and
// the text around them does not move or wrap as they change.
// ===================================================================
function fmtNum(v, decimals, width = 0, signed = false) {
  if (v === null || v === undefined || !Number.isFinite(v)) return '-'.padStart(width);
  let text = v.toFixed(decimals);
  if (/^-[0.]+$/.test(text)) text = text.slice(1); // no "-0.00"
  if (signed && text[0] !== '-') text = '+' + text;
  return text.padStart(width);
}
function fmtFixed(v, digits) {
  return fmtNum(v, digits);
}
// Decimals and width for physical values of the PAW3395 axes: one count = |slope|.
function physDigits(slope, intercept) {
  const a = Math.abs(slope);
  const decimals = a > 0 && Number.isFinite(a) ? Math.min(6, Math.max(0, Math.ceil(-Math.log10(a) - 1e-9) + 1)) : 3;
  const width = fmtNum(a * 32768 + Math.abs(intercept || 0), decimals).length + 1;
  return { decimals, width };
}
function physFormatter(slope, intercept) {
  const { decimals, width } = physDigits(slope, intercept);
  return (v) => fmtNum(v, decimals, width, true);
}
// Grid steps (1, 2, 5 x 10^n) without trailing zeros.
function fmtAuto(v) {
  return String(Number(v.toPrecision(6)));
}
function fmtDuration(seconds) {
  if (!Number.isFinite(seconds) || seconds < 0) return '-';
  const s = Math.floor(seconds);
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const pad = (n) => String(n).padStart(2, '0');
  return (h > 0 ? h + ':' + pad(m) : m) + ':' + pad(s % 60);
}
const $ = (id) => document.getElementById(id);

// ===================================================================
// Physical-unit scaling (kept in this browser's localStorage)
// ===================================================================
const SCALING_KEY = 'paw3395.monitor.scaling.v1';
const scaling = { xSlope: 1, xIntercept: 0, ySlope: 1, yIntercept: 0, unit: 'counts', version: 0 };

function loadScaling() {
  try {
    const saved = JSON.parse(localStorage.getItem(SCALING_KEY) || 'null');
    if (saved) {
      for (const key of ['xSlope', 'xIntercept', 'ySlope', 'yIntercept']) {
        if (Number.isFinite(saved[key])) scaling[key] = saved[key];
      }
      if (typeof saved.unit === 'string') scaling.unit = saved.unit;
    }
  } catch (error) {
    logLine('変換設定を読み込めません: ' + error.message);
  }
}
function saveScaling() {
  const { xSlope, xIntercept, ySlope, yIntercept, unit } = scaling;
  localStorage.setItem(SCALING_KEY, JSON.stringify({ xSlope, xIntercept, ySlope, yIntercept, unit }));
}
const toPhysX = (raw) => raw * scaling.xSlope + scaling.xIntercept;
const toPhysY = (raw) => raw * scaling.ySlope + scaling.yIntercept;

// Unit of the time integral of the physical value (for the trajectory).
function integratedUnit() {
  const unit = scaling.unit.trim();
  if (/\/s$/.test(unit)) return unit.slice(0, -2);
  return unit ? unit + '·s' : '·s';
}

// ===================================================================
// Sequence tracking: duplicates, gaps, timestamp unwrapping
// ===================================================================
const tracker = {
  bootId: null,
  nextSeq: null,
  lastTs32: null,
  tsHigh: 0,
  nextPacketSeq: null,
  periodUs: 0,
  received: 0,
  packets: 0,
  lost: 0,
  lostPackets: 0,
  duplicates: 0,
  resetCounters() {
    this.received = 0;
    this.packets = 0;
    this.lost = 0;
    this.lostPackets = 0;
    this.duplicates = 0;
  },
  resetForBoot(bootId) {
    this.bootId = bootId;
    this.nextSeq = null;
    this.lastTs32 = null;
    this.tsHigh = 0;
  },
  unwrapTs(ts32) {
    if (this.lastTs32 !== null && ts32 < this.lastTs32 && this.lastTs32 - ts32 > U32 / 2) this.tsHigh += U32;
    this.lastTs32 = ts32;
    return this.tsHigh + ts32;
  },
  // Returns only new samples, each annotated with tsUs (unwrapped) and gapBefore.
  accept(packet) {
    this.packets++;
    if (this.nextPacketSeq !== null && packet.packetSeq !== this.nextPacketSeq) {
      const d = seqDiff(packet.packetSeq, this.nextPacketSeq);
      if (d > 0) {
        this.lostPackets += d;
        recorder.onPacketLoss(d);
      }
    }
    this.nextPacketSeq = (packet.packetSeq + 1) % U32;
    this.periodUs = packet.periodUs;
    const fresh = [];
    for (const s of packet.samples) {
      s.gapBefore = 0;
      if (this.nextSeq !== null) {
        const d = seqDiff(s.seq, this.nextSeq);
        if (d < 0) { this.duplicates++; continue; }
        if (d > 0) {
          this.lost += d;
          s.gapBefore = d;
          onGap(this.nextSeq, d);
        }
      }
      this.nextSeq = (s.seq + 1) % U32;
      s.tsUs = this.unwrapTs(s.ts32);
      this.received++;
      fresh.push(s);
    }
    return fresh;
  },
};

// ===================================================================
// Display ring buffer (newest samples for the time-series charts)
// ===================================================================
class SampleRing {
  constructor(capacity) {
    this.cap = capacity;
    this.t = new Float64Array(capacity);
    this.x = new Int16Array(capacity);
    this.y = new Int16Array(capacity);
    this.q = new Uint8Array(capacity);
    this.gap = new Uint8Array(capacity);
    this.clear();
  }
  clear() { this.start = 0; this.length = 0; }
  push(s) {
    let i;
    if (this.length < this.cap) {
      i = (this.start + this.length) % this.cap;
      this.length++;
    } else {
      i = this.start;
      this.start = (this.start + 1) % this.cap;
    }
    this.t[i] = s.tsUs;
    this.x[i] = s.x;
    this.y[i] = s.y;
    this.q[i] = s.squal;
    this.gap[i] = s.gapBefore > 0 ? 1 : 0;
  }
  idx(k) { return (this.start + k) % this.cap; }
  // First logical index whose timestamp is >= tMin (timestamps are increasing).
  lowerBound(tMin) {
    let lo = 0;
    let hi = this.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.t[this.idx(mid)] < tMin) lo = mid + 1; else hi = mid;
    }
    return lo;
  }
}
const ring = new SampleRing(32768);

// ===================================================================
// BMI270 IMU (protocol v2): sequence tracking, vehicle-frame conversion, display ring
// ===================================================================
// Vehicle frame (SAE): X forward, Y right, Z down.  hello.imu.body_axes says which
// BMI270 axis (with sign) is seen as vehicle X, Y and Z.
const imuConv = {
  present: false,
  info: null,
  accScale: 1 / 4096,
  gyrScale: 1 / 16.4,
  map: [[0, 1], [1, -1], [2, -1]],
  axesText: '+X -Y -Z',
  configure(info) {
    this.info = info || null;
    this.present = !!(info && info.present);
    if (!info) return;
    this.accScale = 1 / info.acc_lsb_per_g;
    this.gyrScale = 1 / info.gyr_lsb_per_dps;
    this.map = info.body_axes.map((text) => {
      const m = /^([+-]?)([XYZ])$/.exec(String(text).trim().toUpperCase());
      return m ? ['XYZ'.indexOf(m[2]), m[1] === '-' ? -1 : 1] : [0, 1];
    });
    this.axesText = info.body_axes.join(' ');
  },
  body(raw, scale) {
    return this.map.map(([axis, sign]) => sign * raw[axis] * scale);
  },
};

const imuTracker = {
  nextSeq: null,
  lastTs32: null,
  tsHigh: 0,
  received: 0,
  lost: 0,        // missing sequence numbers (transport or ESP32 ring overwrite)
  sensorLost: 0,  // lost inside the IMU path (FIFO overflow, I2C errors), from lost_before
  duplicates: 0,
  resetCounters() {
    this.received = 0;
    this.lost = 0;
    this.sensorLost = 0;
    this.duplicates = 0;
  },
  resetForBoot() {
    this.nextSeq = null;
    this.lastTs32 = null;
    this.tsHigh = 0;
  },
  unwrapTs(ts32) {
    if (this.lastTs32 !== null && ts32 < this.lastTs32 && this.lastTs32 - ts32 > U32 / 2) this.tsHigh += U32;
    this.lastTs32 = ts32;
    return this.tsHigh + ts32;
  },
  accept(frames) {
    const fresh = [];
    for (const f of frames) {
      f.gapBefore = f.lostBefore;
      if (this.nextSeq !== null) {
        const d = seqDiff(f.seq, this.nextSeq);
        if (d < 0) { this.duplicates++; continue; }
        if (d > 0) {
          this.lost += d;
          f.gapBefore += d;
          onImuGap(this.nextSeq, d);
        }
      }
      if (f.lostBefore > 0) {
        this.sensorLost += f.lostBefore;
        logLine('IMU 欠落（FIFO あふれ・I2C エラー）: ' + f.lostBefore + ' フレーム（seq ' + f.seq + ' の前）');
      }
      this.nextSeq = (f.seq + 1) % U32;
      f.tsUs = this.unwrapTs(f.ts32);
      f.accG = imuConv.body(f.acc, imuConv.accScale);
      f.gyrDps = imuConv.body(f.gyr, imuConv.gyrScale);
      this.received++;
      fresh.push(f);
    }
    return fresh;
  },
};

class ImuRing {
  constructor(capacity) {
    this.cap = capacity;
    this.t = new Float64Array(capacity);
    this.v = [];
    for (let k = 0; k < 6; k++) this.v.push(new Float32Array(capacity)); // acc X/Y/Z [g], gyr X/Y/Z [deg/s]
    this.gap = new Uint8Array(capacity);
    this.clear();
  }
  clear() { this.start = 0; this.length = 0; }
  push(f) {
    let i;
    if (this.length < this.cap) {
      i = (this.start + this.length) % this.cap;
      this.length++;
    } else {
      i = this.start;
      this.start = (this.start + 1) % this.cap;
    }
    this.t[i] = f.tsUs;
    for (let k = 0; k < 3; k++) {
      this.v[k][i] = f.accG[k];
      this.v[k + 3][i] = f.gyrDps[k];
    }
    this.gap[i] = f.gapBefore > 0 ? 1 : 0;
  }
  idx(k) { return (this.start + k) % this.cap; }
  lowerBound(tMin) {
    let lo = 0;
    let hi = this.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.t[this.idx(mid)] < tMin) lo = mid + 1; else hi = mid;
    }
    return lo;
  }
}
const imuRing = new ImuRing(32768);

// ===================================================================
// Navigation records (protocol v3): yaw computed on the ESP32, one record per PAW3395 sample
// ===================================================================
let navInfo = null; // hello.nav
let tofInfo = null; // hello.tof (ride height), with records of NAV_RECORD_SIZE_AUX bytes
let hallInfo = null; // hello.hall (spur gear speed)

const navTracker = {
  nextSeq: null,
  lastTs32: null,
  tsHigh: 0,
  received: 0,
  lost: 0,
  duplicates: 0,
  resetCounters() {
    this.received = 0;
    this.lost = 0;
    this.duplicates = 0;
  },
  resetForBoot() {
    this.nextSeq = null;
    this.lastTs32 = null;
    this.tsHigh = 0;
  },
  unwrapTs(ts32) {
    if (this.lastTs32 !== null && ts32 < this.lastTs32 && this.lastTs32 - ts32 > U32 / 2) this.tsHigh += U32;
    this.lastTs32 = ts32;
    return this.tsHigh + ts32;
  },
  accept(records) {
    const fresh = [];
    for (const r of records) {
      r.gapBefore = 0;
      if (this.nextSeq !== null) {
        const d = seqDiff(r.seq, this.nextSeq);
        if (d < 0) { this.duplicates++; continue; }
        if (d > 0) {
          this.lost += d;
          r.gapBefore = d;
          onNavGap(this.nextSeq, d);
        }
      }
      this.nextSeq = (r.seq + 1) % U32;
      r.tsUs = this.unwrapTs(r.ts32);
      this.received++;
      fresh.push(r);
    }
    return fresh;
  },
};

class NavRing {
  constructor(capacity) {
    this.cap = capacity;
    this.t = new Float64Array(capacity);
    this.v = [];
    // yaw, rate, roll, pitch, ride height (average), ride height (single measurement), spur rpm, motor rpm
    for (let k = 0; k < 8; k++) this.v.push(new Float32Array(capacity));
    this.gap = new Uint8Array(capacity);
    this.clear();
  }
  clear() { this.start = 0; this.length = 0; }
  push(r) {
    let i;
    if (this.length < this.cap) {
      i = (this.start + this.length) % this.cap;
      this.length++;
    } else {
      i = this.start;
      this.start = (this.start + 1) % this.cap;
    }
    this.t[i] = r.tsUs;
    this.v[0][i] = r.yaw;
    this.v[1][i] = r.rate;
    this.v[2][i] = r.roll;
    this.v[3][i] = r.pitch;
    const a = r.aux;
    const offset = tofInfo ? tofInfo.offset_mm : 0;
    this.v[4][i] = a ? a.height : NaN;
    this.v[5][i] = a && (a.flags & AUX_TOF_VALID) ? a.dist + offset : NaN;
    this.v[6][i] = a && !(a.flags & AUX_HALL_ABSENT) ? a.spur : NaN;
    this.v[7][i] = a && !(a.flags & AUX_HALL_ABSENT) ? a.motor : NaN;
    // A reset makes the yaw jump to 0; do not draw a line across it.
    this.gap[i] = r.gapBefore > 0 || (r.flags & NAV_FLAG_RESET) ? 1 : 0;
  }
  idx(k) { return (this.start + k) % this.cap; }
  lowerBound(tMin) {
    let lo = 0;
    let hi = this.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.t[this.idx(mid)] < tMin) lo = mid + 1; else hi = mid;
    }
    return lo;
  }
}
const navRing = new NavRing(32768);

// ===================================================================
// Trajectory: cumulative displacement in the sensor frame
// ===================================================================
// Raw: sum of Delta counts.  Physical: integral of (raw*slope + intercept) dt,
// stored as sum(raw*dt) and sum(dt) so any slope/intercept can be applied later.
const TRAJ_MAX_POINTS = 200000;
const traj = {
  t: new Float64Array(TRAJ_MAX_POINTS),
  sx: new Float64Array(TRAJ_MAX_POINTS),
  sy: new Float64Array(TRAJ_MAX_POINTS),
  sxdt: new Float64Array(TRAJ_MAX_POINTS),
  sydt: new Float64Array(TRAJ_MAX_POINTS),
  sdt: new Float64Array(TRAJ_MAX_POINTS),
  count: 0,
  stride: 1,
  counter: 0,
  cur: { t: 0, sx: 0, sy: 0, sxdt: 0, sydt: 0, sdt: 0 },
  lastTsUs: null,
  reset() {
    this.count = 0;
    this.stride = 1;
    this.counter = 0;
    this.cur = { t: 0, sx: 0, sy: 0, sxdt: 0, sydt: 0, sdt: 0 };
    this.lastTsUs = null;
  },
  store(p) {
    if (this.count === TRAJ_MAX_POINTS) {
      // Keep every other point and halve the storage rate from now on.
      let j = 0;
      for (let i = 0; i < this.count; i += 2, j++) {
        this.t[j] = this.t[i]; this.sx[j] = this.sx[i]; this.sy[j] = this.sy[i];
        this.sxdt[j] = this.sxdt[i]; this.sydt[j] = this.sydt[i]; this.sdt[j] = this.sdt[i];
      }
      this.count = j;
      this.stride *= 2;
    }
    const i = this.count++;
    this.t[i] = p.t; this.sx[i] = p.sx; this.sy[i] = p.sy;
    this.sxdt[i] = p.sxdt; this.sydt[i] = p.sydt; this.sdt[i] = p.sdt;
  },
  add(s) {
    // Delta covers the time since the previous read.  If that read was lost its
    // interval is unknown, so use the scheduled period.
    const nominal = (tracker.periodUs || 10000) / 1e6;
    const dt = this.lastTsUs !== null && !s.gapBefore ? (s.tsUs - this.lastTsUs) / 1e6 : nominal;
    this.lastTsUs = s.tsUs;
    const c = this.cur;
    c.t = s.tsUs;
    c.sx += s.x;
    c.sy += s.y;
    c.sxdt += s.x * dt;
    c.sydt += s.y * dt;
    c.sdt += dt;
    if (this.count === 0 || ++this.counter >= this.stride) {
      this.counter = 0;
      this.store(c);
    }
  },
};
function trajPoint(mode, sx, sy, sxdt, sydt, sdt) {
  if (mode === 'raw') return [sx, sy];
  return [scaling.xSlope * sxdt + scaling.xIntercept * sdt, scaling.ySlope * sydt + scaling.yIntercept * sdt];
}

// Road-frame trajectory computed on the ESP32 (protocol v3 records with 68 bytes):
// body centre and PAW3395 positions in mm.  A yaw/trajectory reset starts it again.
const roadTraj = {
  t: new Float64Array(TRAJ_MAX_POINTS),
  cx: new Float64Array(TRAJ_MAX_POINTS),
  cy: new Float64Array(TRAJ_MAX_POINTS),
  sx: new Float64Array(TRAJ_MAX_POINTS),
  sy: new Float64Array(TRAJ_MAX_POINTS),
  gap: new Uint8Array(TRAJ_MAX_POINTS),
  count: 0,
  stride: 1,
  counter: 0,
  pendingGap: false,
  resetCount: null,
  last: null, // newest record: { t, cx, cy, sx, sy, yaw, dist }
  reset() {
    this.count = 0;
    this.stride = 1;
    this.counter = 0;
    this.pendingGap = false;
    this.resetCount = null;
    this.last = null;
  },
  add(r) {
    if (!r.traj) return;
    // A new origin: the flagged first record, or a changed count if that record was lost.
    if ((r.flags & NAV_FLAG_RESET) || (this.resetCount !== null && r.resetCount !== this.resetCount)) this.reset();
    this.resetCount = r.resetCount;
    if (r.gapBefore > 0) this.pendingGap = true;
    const p = { t: r.tsUs, cx: r.traj.cx, cy: r.traj.cy, sx: r.traj.sx, sy: r.traj.sy, yaw: r.yaw, dist: r.traj.dist };
    this.last = p;
    if (this.count > 0 && ++this.counter < this.stride && !this.pendingGap) return;
    this.counter = 0;
    if (this.count === TRAJ_MAX_POINTS) {
      let j = 0;
      for (let i = 0; i < this.count; i += 2, j++) {
        this.t[j] = this.t[i]; this.cx[j] = this.cx[i]; this.cy[j] = this.cy[i];
        this.sx[j] = this.sx[i]; this.sy[j] = this.sy[i]; this.gap[j] = this.gap[i] | this.gap[i + 1];
      }
      this.count = j;
      this.stride *= 2;
    }
    const i = this.count++;
    this.t[i] = p.t; this.cx[i] = p.cx; this.cy[i] = p.cy; this.sx[i] = p.sx; this.sy[i] = p.sy;
    this.gap[i] = this.pendingGap ? 1 : 0;
    this.pendingGap = false;
  },
};

// ===================================================================
// Statistics since the last reset
// ===================================================================
class Running {
  constructor() { this.reset(); }
  reset() { this.n = 0; this.mean = 0; this.m2 = 0; this.min = Infinity; this.max = -Infinity; }
  add(v) {
    this.n++;
    const d = v - this.mean;
    this.mean += d / this.n;
    this.m2 += d * (v - this.mean);
    if (v < this.min) this.min = v;
    if (v > this.max) this.max = v;
  }
  get std() { return this.n > 1 ? Math.sqrt(this.m2 / (this.n - 1)) : 0; }
}
const stats = {
  x: new Running(),
  y: new Running(),
  q: new Running(),
  magRaw: new Running(),
  magPhys: new Running(),
  magPhysVersion: 0,
  firstTs: null,
  lastTs: null,
  lost: 0,
  since: null,
  reset() {
    for (const r of [this.x, this.y, this.q, this.magRaw, this.magPhys]) r.reset();
    this.magPhysVersion = scaling.version;
    this.firstTs = null;
    this.lastTs = null;
    this.lost = 0;
    this.since = new Date();
  },
  add(s) {
    if (s.flags & FLAG_READ_ERROR) return;
    this.x.add(s.x);
    this.y.add(s.y);
    this.q.add(s.squal);
    this.magRaw.add(Math.hypot(s.x, s.y));
    if (this.magPhysVersion !== scaling.version) {
      this.magPhys.reset();
      this.magPhysVersion = scaling.version;
    }
    this.magPhys.add(Math.hypot(toPhysX(s.x), toPhysY(s.y)));
    if (this.firstTs === null) { this.firstTs = s.tsUs; this.firstSeq = s.seq; }
    this.lastTs = s.tsUs;
    this.lastSeq = s.seq;
  },
  // Reads per second performed by the ESP32 during the statistics period.
  acquisitionHz() {
    const span = this.firstTs === null ? 0 : (this.lastTs - this.firstTs) / 1e6;
    return span > 0 ? seqDiff(this.lastSeq, this.firstSeq) / span : null;
  },
};

// ===================================================================
// Rates
// ===================================================================
const sampleTimes = []; // {ts, seq} of the last ~1 s of samples (ESP32 clock)
const packetTimes = []; // PC arrival times of the last ~2 s of packets
// Acquisition rate: reads performed by the ESP32 per second, from sequence
// numbers and ESP32 timestamps (unaffected by samples lost on the way).
function measuredHz() {
  if (sampleTimes.length < 2) return null;
  const first = sampleTimes[0];
  const last = sampleTimes[sampleTimes.length - 1];
  return seqDiff(last.seq, first.seq) / ((last.ts - first.ts) / 1e6);
}
// Received samples per second of ESP32 time (drops when samples are lost).
function receivedHz() {
  if (sampleTimes.length < 2) return null;
  return (sampleTimes.length - 1) / ((sampleTimes[sampleTimes.length - 1].ts - sampleTimes[0].ts) / 1e6);
}
function packetRate() {
  if (packetTimes.length < 2) return null;
  return (packetTimes.length - 1) / ((packetTimes[packetTimes.length - 1] - packetTimes[0]) / 1000);
}

// ===================================================================
// Recorder: every received sample from START to STOP, kept apart from the
// display buffers, in chunked typed arrays (about 23 bytes per sample)
// ===================================================================
const RECORD_CHUNK = 65536;
const RECORD_MAX_SAMPLES = 2000000; // about 5.5 h at 100 Hz, about 46 MB
const RECORD_BYTES_PER_SAMPLE = 23;
const MAX_GAPS_IN_CSV = 1000;

function newRecordChunk() {
  return {
    seq: new Uint32Array(RECORD_CHUNK),
    ts: new Float64Array(RECORD_CHUNK),
    x: new Int16Array(RECORD_CHUNK),
    y: new Int16Array(RECORD_CHUNK),
    q: new Uint8Array(RECORD_CHUNK),
    m: new Uint8Array(RECORD_CHUNK),
    f: new Uint8Array(RECORD_CHUNK),
    p: new Uint32Array(RECORD_CHUNK),
  };
}

function isoLocal(date) {
  const pad = (n, w = 2) => String(n).padStart(w, '0');
  const off = -date.getTimezoneOffset();
  return date.getFullYear() + '-' + pad(date.getMonth() + 1) + '-' + pad(date.getDate()) + 'T' +
    pad(date.getHours()) + ':' + pad(date.getMinutes()) + ':' + pad(date.getSeconds()) + '.' +
    pad(date.getMilliseconds(), 3) + (off >= 0 ? '+' : '-') + pad(Math.floor(Math.abs(off) / 60)) + ':' + pad(Math.abs(off) % 60);
}
function stampForFile(date) {
  const pad = (n) => String(n).padStart(2, '0');
  return date.getFullYear() + pad(date.getMonth() + 1) + pad(date.getDate()) + '_' +
    pad(date.getHours()) + pad(date.getMinutes()) + pad(date.getSeconds());
}
// Shortest decimal text that round-trips to 12 significant digits.
const csvNumber = (v) => String(Number(v.toPrecision(12)));

const RECORD_IMU_BYTES_PER_FRAME = 39;
function newImuChunk() {
  return {
    seq: new Uint32Array(RECORD_CHUNK),
    ts: new Float64Array(RECORD_CHUNK),
    tick: new Uint32Array(RECORD_CHUNK),
    st: new Uint32Array(RECORD_CHUNK),
    acc: new Int16Array(RECORD_CHUNK * 3),
    gyr: new Int16Array(RECORD_CHUNK * 3),
    f: new Uint8Array(RECORD_CHUNK),
    lb: new Uint16Array(RECORD_CHUNK),
    p: new Uint32Array(RECORD_CHUNK),
  };
}
const IMU_CSV_COLUMNS = 'imu_sequence,imu_timestamp_us,imu_elapsed_ms,imu_tick_sequence,imu_sensortime,' +
  'acc_x_raw,acc_y_raw,acc_z_raw,gyr_x_raw,gyr_y_raw,gyr_z_raw,' +
  'accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,imu_flags,imu_lost_before,imu_in_tick';
const PAW_CSV_EMPTY = ','.repeat(10); // 11 empty PAW3395 fields
const IMU_CSV_EMPTY = ','.repeat(18); // 19 empty IMU fields (all IMU columns except imu_in_tick)

const RECORD_NAV_BYTES_PER_RECORD = 83;
function newNavChunk() {
  return {
    seq: new Uint32Array(RECORD_CHUNK),
    yaw: new Float32Array(RECORD_CHUNK),
    rate: new Float32Array(RECORD_CHUNK),
    roll: new Float32Array(RECORD_CHUNK),
    pitch: new Float32Array(RECORD_CHUNK),
    bias: new Float32Array(RECORD_CHUNK),
    f: new Uint16Array(RECORD_CHUNK),
    reset: new Uint8Array(RECORD_CHUNK),
    imuSeq: new Uint32Array(RECORD_CHUNK),
    gaps: new Uint16Array(RECORD_CHUNK),
    // Road-frame trajectory [mm]: displacement, PAW3395, body centre, distance
    tdx: new Float32Array(RECORD_CHUNK),
    tdy: new Float32Array(RECORD_CHUNK),
    tsx: new Float32Array(RECORD_CHUNK),
    tsy: new Float32Array(RECORD_CHUNK),
    tcx: new Float32Array(RECORD_CHUNK),
    tcy: new Float32Array(RECORD_CHUNK),
    tdist: new Float32Array(RECORD_CHUNK),
    // Ride height (VL53L4CD) and spur gear speed (DRV5033)
    tofD: new Uint16Array(RECORD_CHUNK),
    tofS: new Uint8Array(RECORD_CHUNK),
    auxF: new Uint8Array(RECORD_CHUNK),
    tofSig: new Uint16Array(RECORD_CHUNK),
    tofSigma: new Uint16Array(RECORD_CHUNK), // 1/4 mm
    height: new Float32Array(RECORD_CHUNK),
    pulses: new Uint32Array(RECORD_CHUNK),
    spur: new Float32Array(RECORD_CHUNK),
    motor: new Float32Array(RECORD_CHUNK),
  };
}
const NAV_CSV_COLUMNS = 'yaw_deg,yaw_total_deg,yaw_rate_dps,roll_deg,pitch_deg,gyro_bias_z_dps,' +
  'nav_flags,nav_reset_count,nav_imu_sequence,nav_imu_gaps';
const TRAJ_CSV_COLUMNS = 'world_dx_mm,world_dy_mm,paw_x_mm,paw_y_mm,center_x_mm,center_y_mm,distance_mm';
const AUX_CSV_COLUMNS = 'tof_distance_mm,tof_status,tof_new,tof_signal_kcps,tof_sigma_mm,ride_height_mm,' +
  'hall_pulses,spur_rpm,motor_rpm,aux_flags';

const recorder = {
  state: 'idle', // idle | recording | stopped
  chunks: [],
  count: 0,
  exported: true,
  startedAt: null,
  stoppedAt: null,
  stopReason: '',
  bootId: null,
  periodUs: 0,
  firmware: '',
  lost: 0,
  lostPackets: 0,
  gaps: [],
  // BMI270 frames (protocol v2 only)
  imu: null, // {info, map, accScale, gyrScale} captured at START
  imuChunks: [],
  imuCount: 0,
  imuLost: 0,
  imuSensorLost: 0,
  // Navigation records (protocol v3 only), one per PAW3395 sample
  nav: null, // hello.nav captured at START
  navTraj: false, // records carry the road-frame trajectory
  navAux: false, // records carry ride height and spur gear speed
  tof: null, // hello.tof captured at START
  hall: null, // hello.hall captured at START
  navChunks: [],
  navCount: 0,
  navLost: 0,
  start() {
    this.chunks = [];
    this.count = 0;
    this.exported = false;
    this.startedAt = new Date();
    this.stoppedAt = null;
    this.stopReason = '';
    this.bootId = tracker.bootId;
    this.periodUs = tracker.periodUs;
    this.firmware = deviceInfo ? deviceInfo.firmware : '';
    this.protocol = deviceInfo && deviceInfo.protocol ? deviceInfo.protocol : PROTOCOL_VERSION;
    this.lost = 0;
    this.lostPackets = 0;
    this.gaps = [];
    this.imu = deviceInfo && deviceInfo.imu
      ? { info: deviceInfo.imu, map: imuConv.map, accScale: imuConv.accScale, gyrScale: imuConv.gyrScale }
      : null;
    this.imuChunks = [];
    this.imuCount = 0;
    this.imuLost = 0;
    this.imuSensorLost = 0;
    this.nav = this.imu && deviceInfo.nav ? deviceInfo.nav : null;
    this.navTraj = !!(this.nav && this.nav.record_size >= NAV_RECORD_SIZE_TRAJ);
    this.scaleAtStart = this.navTraj ? this.nav.counts_per_m : null;
    this.navAux = !!(this.nav && this.nav.record_size >= NAV_RECORD_SIZE_AUX && tofInfo && hallInfo);
    this.tof = this.navAux ? { ...tofInfo } : null;
    this.hall = this.navAux ? { ...hallInfo } : null;
    this.navChunks = [];
    this.navCount = 0;
    this.navLost = 0;
    this.state = 'recording';
  },
  stop(reason) {
    if (this.state !== 'recording') return;
    this.state = 'stopped';
    this.stoppedAt = new Date();
    this.stopReason = reason;
  },
  push(s) {
    if (this.state !== 'recording') return;
    if (this.count >= RECORD_MAX_SAMPLES) {
      this.stop('max_samples');
      logLine('記録上限 ' + RECORD_MAX_SAMPLES.toLocaleString() + ' サンプルに達したため記録を停止しました');
      updateButtons();
      return;
    }
    const ci = Math.floor(this.count / RECORD_CHUNK);
    if (ci === this.chunks.length) this.chunks.push(newRecordChunk());
    const c = this.chunks[ci];
    const i = this.count % RECORD_CHUNK;
    c.seq[i] = s.seq;
    c.ts[i] = s.tsUs;
    c.x[i] = s.x;
    c.y[i] = s.y;
    c.q[i] = s.squal;
    c.m[i] = s.motion;
    c.f[i] = s.flags;
    c.p[i] = s.packetSeq;
    this.count++;
  },
  onGap(fromSeq, count) {
    if (this.state !== 'recording' || this.count === 0) return;
    this.lost += count;
    this.gaps.push({ fromSeq, count });
  },
  pushImu(f) {
    if (this.state !== 'recording' || !this.imu) return;
    if (this.imuCount >= RECORD_MAX_SAMPLES) {
      this.stop('max_samples');
      logLine('IMU の記録上限 ' + RECORD_MAX_SAMPLES.toLocaleString() + ' フレームに達したため記録を停止しました');
      updateButtons();
      return;
    }
    const ci = Math.floor(this.imuCount / RECORD_CHUNK);
    if (ci === this.imuChunks.length) this.imuChunks.push(newImuChunk());
    const c = this.imuChunks[ci];
    const i = this.imuCount % RECORD_CHUNK;
    c.seq[i] = f.seq;
    c.ts[i] = f.tsUs;
    c.tick[i] = f.tick;
    c.st[i] = f.sensortime;
    for (let k = 0; k < 3; k++) {
      c.acc[i * 3 + k] = f.acc[k];
      c.gyr[i * 3 + k] = f.gyr[k];
    }
    c.f[i] = f.flags;
    c.lb[i] = f.lostBefore;
    c.p[i] = f.packetSeq;
    if (this.imuCount > 0) this.imuSensorLost += f.lostBefore;
    this.imuCount++;
  },
  onImuGap(count) {
    if (this.state === 'recording' && this.imuCount > 0) this.imuLost += count;
  },
  pushNav(r) {
    if (this.state !== 'recording' || !this.nav) return;
    if (this.navCount >= RECORD_MAX_SAMPLES) return; // the PAW3395 limit stops the recording
    const ci = Math.floor(this.navCount / RECORD_CHUNK);
    if (ci === this.navChunks.length) this.navChunks.push(newNavChunk());
    const c = this.navChunks[ci];
    const i = this.navCount % RECORD_CHUNK;
    c.seq[i] = r.seq;
    c.yaw[i] = r.yaw;
    c.rate[i] = r.rate;
    c.roll[i] = r.roll;
    c.pitch[i] = r.pitch;
    c.bias[i] = r.biasZ;
    c.f[i] = r.flags;
    c.reset[i] = r.resetCount;
    c.imuSeq[i] = r.imuSeq;
    c.gaps[i] = r.gaps;
    if (r.traj) {
      c.tdx[i] = r.traj.dx;
      c.tdy[i] = r.traj.dy;
      c.tsx[i] = r.traj.sx;
      c.tsy[i] = r.traj.sy;
      c.tcx[i] = r.traj.cx;
      c.tcy[i] = r.traj.cy;
      c.tdist[i] = r.traj.dist;
    }
    if (r.aux) {
      const a = r.aux;
      c.tofD[i] = a.dist;
      c.tofS[i] = a.status;
      c.auxF[i] = a.flags;
      c.tofSig[i] = a.signal;
      c.tofSigma[i] = Math.round(a.sigma * 4);
      c.height[i] = a.height;
      c.pulses[i] = a.pulses;
      c.spur[i] = a.spur;
      c.motor[i] = a.motor;
    }
    this.navCount++;
  },
  onNavGap(count) {
    if (this.state === 'recording' && this.navCount > 0) this.navLost += count;
  },
  navSeq(k) {
    return this.navChunks[Math.floor(k / RECORD_CHUNK)].seq[k % RECORD_CHUNK];
  },
  navCsv(k) {
    const c = this.navChunks[Math.floor(k / RECORD_CHUNK)];
    const i = k % RECORD_CHUNK;
    let text = wrapDeg(c.yaw[i]).toFixed(4) + ',' + c.yaw[i].toFixed(4) + ',' + c.rate[i].toFixed(3) + ',' +
      c.roll[i].toFixed(3) + ',' + c.pitch[i].toFixed(3) + ',' + c.bias[i].toFixed(5) + ',' + c.f[i] + ',' +
      c.reset[i] + ',' + c.imuSeq[i] + ',' + c.gaps[i];
    if (this.navTraj) {
      text += ',' + c.tdx[i].toFixed(4) + ',' + c.tdy[i].toFixed(4) + ',' + c.tsx[i].toFixed(3) + ',' +
        c.tsy[i].toFixed(3) + ',' + c.tcx[i].toFixed(3) + ',' + c.tcy[i].toFixed(3) + ',' + c.tdist[i].toFixed(3);
    }
    if (this.navAux) {
      const f = c.auxF[i];
      const tof = !(f & AUX_TOF_ABSENT);
      const hall = !(f & AUX_HALL_ABSENT);
      text += ',' + (tof ? c.tofD[i] + ',' + c.tofS[i] + ',' + (f & AUX_TOF_NEW ? 1 : 0) + ',' + c.tofSig[i] + ',' +
          (c.tofSigma[i] / 4) : ',,,,') + ',' +
        (Number.isFinite(c.height[i]) ? c.height[i].toFixed(2) : '') + ',' +
        (hall ? c.pulses[i] + ',' + c.spur[i].toFixed(1) + ',' + c.motor[i].toFixed(1) : ',,') + ',' + f;
    }
    return text;
  },
  imuAt(k) {
    return [this.imuChunks[Math.floor(k / RECORD_CHUNK)], k % RECORD_CHUNK];
  },
  imuTick(k) {
    return this.imuChunks[Math.floor(k / RECORD_CHUNK)].tick[k % RECORD_CHUNK];
  },
  // CSV columns of IMU frame k (raw sensor-frame LSB and vehicle-frame physical values).
  imuCsv(k, firstTs) {
    const [c, i] = this.imuAt(k);
    const { map, accScale, gyrScale } = this.imu;
    const acc = [c.acc[i * 3], c.acc[i * 3 + 1], c.acc[i * 3 + 2]];
    const gyr = [c.gyr[i * 3], c.gyr[i * 3 + 1], c.gyr[i * 3 + 2]];
    const body = (raw, scale) => map.map(([axis, sign]) => csvNumber(sign * raw[axis] * scale)).join(',');
    return c.seq[i] + ',' + c.ts[i] + ',' + ((c.ts[i] - firstTs) / 1000).toFixed(3) + ',' + c.tick[i] + ',' +
      c.st[i] + ',' + acc.join(',') + ',' + gyr.join(',') + ',' + body(acc, accScale) + ',' +
      body(gyr, gyrScale) + ',' + c.f[i] + ',' + c.lb[i];
  },
  imuSummary() {
    if (!this.imu || this.imuCount < 2) return null;
    const [c0, i0] = this.imuAt(0);
    const [c1, i1] = this.imuAt(this.imuCount - 1);
    const duration = (c1.ts[i1] - c0.ts[i0]) / 1e6;
    const produced = seqDiff(c1.seq[i1], c0.seq[i0]) + this.imuSensorLost;
    return { duration, rateHz: duration > 0 ? produced / duration : null };
  },
  onPacketLoss(count) {
    if (this.state === 'recording' && this.count > 0) this.lostPackets += count;
  },
  at(k) {
    return [this.chunks[Math.floor(k / RECORD_CHUNK)], k % RECORD_CHUNK];
  },
  summary() {
    if (this.count === 0) return null;
    const [c0, i0] = this.at(0);
    const [c1, i1] = this.at(this.count - 1);
    const duration = (c1.ts[i1] - c0.ts[i0]) / 1e6;
    const reads = seqDiff(c1.seq[i1], c0.seq[i0]);
    return {
      firstTs: c0.ts[i0],
      firstSeq: c0.seq[i0],
      lastSeq: c1.seq[i1],
      duration,
      acquisitionHz: duration > 0 ? reads / duration : null,
      receivedHz: duration > 0 ? (this.count - 1) / duration : null,
    };
  },
  buildCsv() {
    const sum = this.summary();
    if (!sum) return null;
    const imu = this.imu;
    const nav = this.nav;

    // Rows first: the metadata reports how many navigation records had no PAW3395 row.
    const { xSlope, xIntercept, ySlope, yIntercept } = scaling;
    const body = [];
    let rows = [];
    const flush = () => {
      if (rows.length >= 20000) {
        body.push(rows.join('\n') + '\n');
        rows = [];
      }
    };
    const navEmpty = nav ? ','.repeat(10 + (this.navTraj ? 7 : 0) + (this.navAux ? 10 : 0)) : '';
    let j = 0; // next IMU frame
    let n = 0; // next navigation record
    let navOrphans = 0;
    const emitImuOnly = (k) => { rows.push(PAW_CSV_EMPTY + ',' + this.imuCsv(k, sum.firstTs) + ',' + navEmpty); flush(); };
    const navColumns = (seq) => {
      if (!nav) return '';
      while (n < this.navCount && seqDiff(this.navSeq(n), seq) < 0) { n++; navOrphans++; }
      return n < this.navCount && this.navSeq(n) === seq ? ',' + this.navCsv(n++) : navEmpty;
    };
    for (let k = 0; k < this.count; k++) {
      const [c, i] = this.at(k);
      const x = c.x[i];
      const y = c.y[i];
      let row = c.seq[i] + ',' + c.ts[i] + ',' + ((c.ts[i] - sum.firstTs) / 1000).toFixed(3) + ',' + c.q[i] + ',' +
        x + ',' + y + ',' + csvNumber(x * xSlope + xIntercept) + ',' + csvNumber(y * ySlope + yIntercept) + ',' +
        c.p[i] + ',' + c.m[i] + ',' + c.f[i];
      if (imu) {
        // Frames read in earlier ticks that have no PAW3395 row, then this tick's frames.
        while (j < this.imuCount && this.imuTick(j) < c.seq[i]) emitImuOnly(j++);
        const first = j;
        while (j < this.imuCount && this.imuTick(j) === c.seq[i]) j++;
        for (let m = first; m < j - 1; m++) emitImuOnly(m);
        row += j > first ? ',' + this.imuCsv(j - 1, sum.firstTs) + ',' + (j - first) : ',' + IMU_CSV_EMPTY + ',0';
      }
      row += navColumns(c.seq[i]);
      rows.push(row);
      flush();
    }
    if (imu) {
      while (j < this.imuCount) emitImuOnly(j++);
    }
    navOrphans += this.navCount - n;
    if (rows.length) body.push(rows.join('\n') + '\n');

    const meta = [
      ['PAW3395 Wireless Monitor CSV'],
      ['csv_format_version', this.navAux ? 5 : this.navTraj ? 4 : nav ? 3 : imu ? 2 : 1],
      ['exported_at', isoLocal(new Date())],
      ['record_start_pc', isoLocal(this.startedAt)],
      ['record_stop_pc', this.stoppedAt ? isoLocal(this.stoppedAt) : ''],
      ['stop_reason', this.stopReason],
      ['firmware', this.firmware],
      ['protocol_version', this.protocol],
      ['device_boot_id', this.bootId],
      ['nominal_period_us', this.periodUs],
      ['samples', this.count],
      ['first_sequence', sum.firstSeq],
      ['last_sequence', sum.lastSeq],
      ['lost_samples', this.lost],
      ['lost_packets', this.lostPackets],
      ['duration_s', sum.duration.toFixed(6)],
      ['acquisition_rate_hz', sum.acquisitionHz === null ? '' : sum.acquisitionHz.toFixed(3)],
      ['received_rate_hz', sum.receivedHz === null ? '' : sum.receivedHz.toFixed(3)],
      ['x_slope', scaling.xSlope],
      ['x_intercept', scaling.xIntercept],
      ['y_slope', scaling.ySlope],
      ['y_intercept', scaling.yIntercept],
      ['unit', scaling.unit],
    ];
    if (imu) {
      const imuSum = this.imuSummary();
      meta.push(
        ['imu_present', imu.info.present],
        ['imu_synthetic', imu.info.synthetic],
        ['imu_chip_id', '0x' + Number(imu.info.chip_id).toString(16)],
        ['imu_i2c_address', '0x' + Number(imu.info.address).toString(16)],
        ['imu_odr_hz', imu.info.odr_hz],
        ['imu_acc_range_g', imu.info.acc_range_g],
        ['imu_gyr_range_dps', imu.info.gyr_range_dps],
        ['imu_acc_lsb_per_g', imu.info.acc_lsb_per_g],
        ['imu_gyr_lsb_per_dps', imu.info.gyr_lsb_per_dps],
        ['imu_body_axes', imu.info.body_axes.join(' ')],
        ['imu_frames', this.imuCount],
        ['imu_lost_frames_transport', this.imuLost],
        ['imu_lost_frames_sensor', this.imuSensorLost],
        ['imu_rate_hz', imuSum && imuSum.rateHz !== null ? imuSum.rateHz.toFixed(3) : ''],
      );
    }
    if (nav) {
      meta.push(
        ['nav_still_gyro_dps', nav.still_gyro_dps],
        ['nav_still_acc_g', nav.still_acc_g],
        ['nav_still_paw_counts', nav.still_paw_counts],
        ['nav_still_min_squal', nav.still_min_squal],
        ['nav_still_hold_ms', nav.still_hold_ms],
        ['nav_still_correction', nav.still_correction],
        ['nav_bias_tau_ms', nav.bias_tau_ms],
        ['nav_tilt_tau_ms', nav.tilt_tau_ms],
        ['nav_tilt_gate_g', nav.tilt_gate_g],
        ['nav_records', this.navCount],
        ['nav_lost_records_transport', this.navLost],
        ['nav_records_without_paw_row', navOrphans],
      );
    }
    if (this.navTraj) {
      meta.push(
        ['traj_counts_per_m_at_start', this.scaleAtStart],
        ['traj_counts_per_m_at_export', nav.counts_per_m],
        ['traj_scale_calibrated', nav.scale_saved],
        ['traj_default_counts_per_m', nav.default_counts_per_m],
        ['traj_paw_axes', nav.paw_axes.join(' ')],
        ['traj_mount_x_mm', nav.mount_x_mm],
        ['traj_mount_y_mm', nav.mount_y_mm],
        ['traj_offset_correction', nav.offset_correction],
      );
    }
    if (this.navAux) {
      const tofNow = tofInfo || this.tof;
      const hallNow = hallInfo || this.hall;
      meta.push(
        ['tof_enabled', this.tof.enabled],
        ['tof_present', this.tof.present],
        ['tof_synthetic', this.tof.synthetic],
        ['tof_i2c_address', '0x' + Number(this.tof.address).toString(16)],
        ['tof_timing_budget_ms', this.tof.timing_budget_ms],
        ['tof_avg_window_at_start', this.tof.avg_window],
        ['tof_avg_window_at_export', tofNow.avg_window],
        ['tof_offset_mm_at_start', this.tof.offset_mm],
        ['tof_offset_mm_at_export', tofNow.offset_mm],
        ['tof_offset_saved', tofNow.offset_saved],
        ['hall_enabled', this.hall.enabled],
        ['hall_present', this.hall.present],
        ['hall_synthetic', this.hall.synthetic],
        ['hall_gpio', this.hall.gpio],
        ['hall_pulses_per_rev_at_start', this.hall.pulses_per_rev],
        ['hall_pulses_per_rev_at_export', hallNow.pulses_per_rev],
        ['gear_ratio_at_start', this.hall.gear_ratio],
        ['gear_ratio_at_export', hallNow.gear_ratio],
        ['gear_settings_saved', hallNow.settings_saved],
        ['hall_timeout_ms', this.hall.timeout_ms],
        ['hall_min_interval_us', this.hall.min_interval_us],
      );
    }
    meta.push(
      ['note', 'timestamp_us = ESP32 esp_timer microseconds since boot (monotonic; not wall-clock time)'],
      ['note', 'x_raw/y_raw = PAW3395 Delta_X/Delta_Y int16 counts accumulated since the previous read (BLE 0003/0004; BLE 0006/0007 = raw + 32768)'],
      ['note', 'x_processed = x_raw * x_slope + x_intercept; y_processed = y_raw * y_slope + y_intercept [unit]'],
      ['note', 'flags bit0 = SPI read error; bit1 = synthetic test data; bit2 = read started late'],
      ['note', 'missing sequence numbers were not received; each is listed below as gap,<first missing sequence>,<count>'],
    );
    if (imu) {
      meta.push(
        ['note', 'IMU columns: one BMI270 FIFO frame; imu_timestamp_us = sample time on the same ESP32 clock (from the BMI270 sensortime)'],
        ['note', 'acc_*_raw/gyr_*_raw = BMI270 sensor-frame LSB; accel_*_g/gyro_*_dps = vehicle frame (SAE: X forward, Y right, Z down; at rest accel_z_g = -1)'],
        ['note', 'vehicle axis = sign * BMI270 axis per imu_body_axes (vehicle X Y Z); gyro positive = right-hand rotation about each vehicle axis (yaw: clockwise seen from above)'],
        ['note', 'each PAW3395 row carries the last IMU frame read in the same 10 ms tick; imu_in_tick = frames read in that tick; other frames are rows with empty PAW3395 columns'],
        ['note', 'imu_flags bit0 = time estimated (no sensortime frame); bit1 = gap before; bit2 = synthetic; bit3 = accel saturated; bit4 = gyro saturated; bit5 = config change; bit6 = no time base yet'],
        ['note', 'imu_lost_before = BMI270 frames lost just before this frame (FIFO overflow or I2C error)'],
      );
    }
    if (nav) {
      meta.push(
        ['note', 'yaw columns: computed on the ESP32 at this PAW3395 sample time; empty = navigation record not received'],
        ['note', 'yaw_total_deg = yaw since the last reset, unwrapped; yaw_deg = the same in (-180 180]; positive = clockwise seen from above (right turn); relative angle (the BMI270 has no magnetometer)'],
        ['note', 'yaw = time integral of the vehicle-Z rate minus the gyro bias; the bias is measured while stationary (PAW3395 |Delta| <= nav_still_paw_counts and SQUAL >= nav_still_min_squal; | |a| - 1 g | < nav_still_acc_g; |gyro - bias| < nav_still_gyro_dps; all for nav_still_hold_ms); the yaw is held while stationary'],
        ['note', 'roll_deg (right side down positive) and pitch_deg (nose up positive): complementary filter; reference only because cornering and braking accelerations disturb them'],
        ['note', 'nav_flags bit0 = uncalibrated (no stop yet); bit1 = stationary (yaw held; bias updating); bit2 = stationary conditions met in this tick; bit3 = IMU gap in this tick (not integrated); bit4 = IMU stale; bit5 = no IMU; bit6 = first record after a yaw reset; bit7 = gyro saturated; bit8 = roll/pitch from the gyro only; bit9 = PAW3395 read error or low SQUAL'],
        ['note', 'nav_reset_count = +1 per yaw/trajectory reset (START and YAW・XY 0); nav_imu_sequence = newest IMU frame used; nav_imu_gaps = IMU gaps since the last reset'],
      );
    }
    if (this.navTraj) {
      meta.push(
        ['note', 'trajectory (computed on the ESP32): road frame X/Y = vehicle forward/right at the last reset; origin = body centre at the last reset; mm'],
        ['note', 'vehicle-frame PAW3395 displacement = sign * Delta[axis] per traj_paw_axes (vehicle X Y) * 1000 / counts_per_m; rotated by the mean yaw over the read: [dX dY] = [cos -sin; sin cos][dx dy]'],
        ['note', 'world_dx_mm/world_dy_mm = PAW3395 displacement of this read; paw_x_mm/paw_y_mm = PAW3395 position; center_x_mm/center_y_mm = PAW3395 position - R(yaw) * (traj_mount_x_mm, traj_mount_y_mm); distance_mm = PAW3395 path length since the reset'],
        ['note', 'nav_flags bit10 = this read was not added to the trajectory (PAW3395 read error or no yaw)'],
      );
    }
    if (this.navAux) {
      meta.push(
        ['note', 'ride height and spur gear columns: read on the ESP32 in the same 10 ms tick as this PAW3395 sample'],
        ['note', 'tof_distance_mm/tof_status/tof_signal_kcps/tof_sigma_mm = newest VL53L4CD measurement, raw; tof_new = 1 in the tick that read it (each measurement once), 0 = repeated'],
        ['note', 'tof_status (ST ULD range status): 0 = valid; 1 = sigma above threshold, 2 = signal below threshold, 6 = no wrap-around check (warnings); 3, 4, 5, 7-13 = errors; 255 = no target'],
        ['note', 'ride_height_mm = mean of the newest valid (status 0) tof_distance_mm values (window = tof_avg_window) + tof_offset_mm; empty = no valid measurement in the last 200 ms or more'],
        ['note', 'hall_pulses = DRV5033 pulses (falling edges) since ESP32 boot; spur_rpm = 60e6 / (mean pulse interval [us] in this tick * hall_pulses_per_rev), held between pulses, falling with the time since the last pulse, 0 after hall_timeout_ms without a pulse'],
        ['note', 'motor_rpm = spur_rpm * gear_ratio (primary reduction: spur teeth / pinion teeth)'],
        ['note', 'aux_flags bit0 = new VL53L4CD measurement; bit1 = newest measurement valid; bit2 = VL53L4CD I2C error; bit3 = no VL53L4CD; bit4 = hall pulse in this tick; bit5 = gear stopped (timeout); bit6 = no hall input'],
      );
    }
    const head = [meta.map((row) => '# ' + row.join(',')).join('\n') + '\n'];
    const gapLines = this.gaps.slice(0, MAX_GAPS_IN_CSV).map((g) => '# gap,' + g.fromSeq + ',' + g.count);
    if (this.gaps.length > MAX_GAPS_IN_CSV) gapLines.push('# gap_list_truncated,' + this.gaps.length);
    if (gapLines.length) head.push(gapLines.join('\n') + '\n');
    head.push('sequence,timestamp_us,elapsed_ms,squal,x_raw,y_raw,x_processed,y_processed,packet_sequence,motion,flags' +
      (imu ? ',' + IMU_CSV_COLUMNS : '') + (nav ? ',' + NAV_CSV_COLUMNS : '') +
      (this.navTraj ? ',' + TRAJ_CSV_COLUMNS : '') + (this.navAux ? ',' + AUX_CSV_COLUMNS : '') + '\n');
    const parts = head.concat(body);

    const hz = sum.acquisitionHz === null ? 'NA' : sum.acquisitionHz.toFixed(2);
    const name = 'paw3395_' + stampForFile(this.startedAt) + '_N' + this.count + '_' + hz + 'Hz.csv';
    return { name, parts };
  },
  exportCsv() {
    const csv = this.buildCsv();
    if (!csv) return;
    const { name, parts } = csv;
    const url = URL.createObjectURL(new Blob(parts, { type: 'text/csv' }));
    const a = document.createElement('a');
    a.href = url;
    a.download = name;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 60000);
    this.exported = true;
    logLine('CSV 出力: ' + name + '（' + this.count.toLocaleString() + ' 行）');
  },
};

// ===================================================================
// Incoming data
// ===================================================================
let lastSample = null;
let lastSampleAt = 0;
let lastStatus = null;
let deviceInfo = null;

function onGap(fromSeq, count) {
  stats.lost += count;
  recorder.onGap(fromSeq, count);
  logLine('欠落検出: seq ' + fromSeq + ' から ' + count + ' サンプル');
}

function onPacket(packet) {
  const now = performance.now();
  packetTimes.push(now);
  while (packetTimes.length > 2 && now - packetTimes[0] > 2000) packetTimes.shift();
  for (const s of tracker.accept(packet)) onSample(s);
  if (packet.imu.length) {
    for (const f of imuTracker.accept(packet.imu)) onImuFrame(f);
  }
  if (packet.nav.length) {
    for (const r of navTracker.accept(packet.nav)) onNavRecord(r);
  }
}

function onNavGap(fromSeq, count) {
  recorder.onNavGap(count);
  logLine('ヨー記録の欠落（受信）: seq ' + fromSeq + ' から ' + count + ' 件（ESP32 側の計算は継続）');
}

let lastNav = null;
let lastNavAt = 0;
function onNavRecord(r) {
  if (lastNav && (r.flags & NAV_FLAG_RESET) && r.resetCount !== lastNav.resetCount) {
    logLine('ヨー角と軌跡を原点にリセットしました（reset_count ' + r.resetCount + '）');
  }
  if (lastNav && (lastNav.flags & NAV_FLAG_UNCALIBRATED) && !(r.flags & NAV_FLAG_UNCALIBRATED)) {
    logLine('ジャイロのゼロ点を測定しました（バイアス Z ' + r.biasZ.toFixed(3) + ' °/s）');
  }
  navRing.push(r);
  roadTraj.add(r);
  recorder.pushNav(r);
  if (r.aux) {
    const a = r.aux;
    if ((a.flags & AUX_TOF_NEW) && (a.flags & AUX_TOF_VALID)) rideRecent.push({ ts: r.tsUs, dist: a.dist });
    const keepUs = 2 * rideWindowUs();
    while (rideRecent.length && r.tsUs - rideRecent[0].ts > keepUs) rideRecent.shift();
  }
  lastNav = r;
  lastNavAt = performance.now();
}

// Valid VL53L4CD measurements of the recent past (ESP32 time), for the ride height zero adjustment.
const rideRecent = [];
// At least 1 s and 10 timing budgets.
function rideWindowUs() {
  return Math.max(1e6, 10 * (tofInfo ? tofInfo.timing_budget_ms : 10) * 1000);
}
// Mean of the valid measurements within windowUs before the newest record (not the newest measurement),
// so that a dropout leaves nothing to average.
function rideMean(windowUs) {
  if (!rideRecent.length || !lastNav) return null;
  const end = lastNav.tsUs;
  let sum = 0, n = 0;
  for (const m of rideRecent) {
    if (end - m.ts <= windowUs) { sum += m.dist; n++; }
  }
  return n ? { mean: sum / n, n } : null;
}

function onImuGap(fromSeq, count) {
  recorder.onImuGap(count);
  logLine('IMU 欠落検出（受信）: seq ' + fromSeq + ' から ' + count + ' フレーム');
}

let lastImu = null;
let lastImuAt = 0;
const imuTimes = []; // {ts, seq, lost} of the last ~1 s of IMU frames
function onImuFrame(f) {
  imuTimes.push({ ts: f.tsUs, seq: f.seq, lost: f.lostBefore });
  while (imuTimes.length > 2 && f.tsUs - imuTimes[0].ts > 1e6) imuTimes.shift();
  imuRing.push(f);
  recorder.pushImu(f);
  lastImu = f;
  lastImuAt = performance.now();
}
// BMI270 samples per second of ESP32 time, including samples lost inside the IMU path.
function imuHz() {
  if (imuTimes.length < 2) return null;
  const first = imuTimes[0];
  const last = imuTimes[imuTimes.length - 1];
  let lost = 0;
  for (let k = 1; k < imuTimes.length; k++) lost += imuTimes[k].lost;
  return (seqDiff(last.seq, first.seq) + lost) / ((last.ts - first.ts) / 1e6);
}

function onSample(s) {
  sampleTimes.push({ ts: s.tsUs, seq: s.seq });
  while (sampleTimes.length > 2 && s.tsUs - sampleTimes[0].ts > 1e6) sampleTimes.shift();
  ring.push(s);
  traj.add(s);
  stats.add(s);
  recorder.push(s);
  calib.add(s);
  lastSample = s;
  lastSampleAt = performance.now();
}

// Distance calibration: PAW3395 counts summed in the browser since "測定開始".
// Lost samples or read errors make the sum too small, so such a measurement is refused.
const calib = {
  active: false,
  sx: 0,
  sy: 0,
  problem: null,
  start() { this.active = true; this.sx = 0; this.sy = 0; this.problem = null; },
  cancel(reason) { if (this.active) this.problem = reason; },
  add(s) {
    if (!this.active) return;
    if (s.gapBefore > 0) this.problem = 'サンプル欠落（' + s.gapBefore + ' 件）';
    if (s.flags & FLAG_READ_ERROR) this.problem = 'PAW3395 読出しエラー';
    this.sx += s.x;
    this.sy += s.y;
  },
  counts() { return Math.hypot(this.sx, this.sy); },
};

function onHello(hello) {
  deviceInfo = hello;
  if (tracker.bootId !== null && tracker.bootId !== hello.boot_id) {
    if (recorder.state === 'recording') {
      recorder.stop('device_reboot');
      logLine('ESP32 の再起動を検出したため記録を停止しました（記録済みデータは CSV 出力できます）');
    }
    logLine('ESP32 の再起動を検出: 連番と時刻がリセットされたため表示をクリアします');
    calib.cancel('ESP32 の再起動');
    clearDisplay();
  }
  $('chipSynthetic').classList.toggle('hidden', !hello.synthetic);
  imuConv.configure(hello.imu);
  navInfo = hello.nav || null;
  const hasImu = !!hello.imu;
  const hasTraj = !!(navInfo && navInfo.record_size >= NAV_RECORD_SIZE_TRAJ);
  const hasAux = !!(navInfo && navInfo.record_size >= NAV_RECORD_SIZE_AUX && hello.tof && hello.hall);
  tofInfo = hasAux ? hello.tof : null;
  hallInfo = hasAux ? hello.hall : null;
  document.querySelectorAll('.imu-only').forEach((el) => el.classList.toggle('hidden', !hasImu));
  document.querySelectorAll('.nav-only').forEach((el) => el.classList.toggle('hidden', !navInfo));
  document.querySelectorAll('.traj-only').forEach((el) => el.classList.toggle('hidden', !hasTraj));
  document.querySelectorAll('.aux-only').forEach((el) => el.classList.toggle('hidden', !hasAux));
  document.querySelectorAll('.tof-only').forEach((el) => el.classList.toggle('hidden', !(tofInfo && tofInfo.enabled)));
  document.querySelectorAll('.hall-only').forEach((el) => el.classList.toggle('hidden', !(hallInfo && hallInfo.enabled)));
  if (hasAux) {
    showAuxSettings(true);
    const t = tofInfo;
    logLine(!t.enabled ? '車高: VL53L4CD は menuconfig で無効'
      : t.present ? '車高: ' + (t.synthetic ? 'テストデータ' : 'VL53L4CD (addr 0x' + t.address.toString(16) + ')') + '、' +
          Math.round(1000 / t.timing_budget_ms) + ' Hz、移動平均 ' + t.avg_window + ' 点、オフセット ' +
          fmtNum(t.offset_mm, 2, 0, true) + ' mm' + (t.offset_saved ? '' : '（未設定: ゼロ合わせしてください）')
      : '車高: VL53L4CD が応答しません（配線・アドレスを確認してください）');
    const h = hallInfo;
    logLine(!h.enabled ? '回転数: ホールセンサは menuconfig で無効'
      : h.present ? '回転数: ' + (h.synthetic ? 'テストデータ' : 'DRV5033 (GPIO' + h.gpio + ')') + '、磁石 ' + h.pulses_per_rev +
          ' 個、一次減速比 ' + fmtNum(h.gear_ratio, 3) + (h.settings_saved ? '' : '（未設定）')
      : '回転数: ホールセンサの入力を設定できませんでした（GPIO を確認してください）');
  }
  if (hasTraj) {
    showScale(navInfo.counts_per_m, navInfo.scale_saved);
    logLine('軌跡: PAW3395 軸 前=' + navInfo.paw_axes[0] + ' 右=' + navInfo.paw_axes[1] + '、取付位置 前 ' +
      navInfo.mount_x_mm + ' mm・右 ' + navInfo.mount_y_mm + ' mm（中心補正 ' + (navInfo.offset_correction ? 'あり' : 'なし') +
      '）、換算 ' + navInfo.counts_per_m.toFixed(1) + ' counts/m' + (navInfo.scale_saved ? '' : '（未校正: menuconfig の既定値）'));
  }
  if (hasImu) {
    const i = hello.imu;
    logLine(i.present
      ? 'IMU: ' + (i.synthetic ? 'テストデータ' : 'BMI270 (chip 0x' + i.chip_id.toString(16) + ', addr 0x' + i.address.toString(16) + ')') +
        '、' + i.odr_hz + ' Hz、±' + i.acc_range_g + ' g、±' + i.gyr_range_dps + ' °/s、車体軸 X/Y/Z = ' + i.body_axes.join(' ')
      : 'IMU: BMI270 が応答しません（配線・アドレスを確認してください）。PAW3395 のみ動作中');
    if (i.present && !i.right_handed) logLine('警告: IMU の軸設定が鏡像（左手系）です。menuconfig の軸設定を確認してください');
  }
}

function onStatus(status) {
  lastStatus = status;
  const hz = status.window_us > 0 ? status.window_samples * 1e6 / status.window_us : null;
  $('dRate').textContent = (hz === null ? '-' : hz.toFixed(2) + ' Hz') + ' / ' +
    status.min_period_us + '〜' + status.max_period_us + ' us';
  $('dRead').textContent = status.max_read_us + ' us';
  $('dMotion').textContent = status.window_samples > 0
    ? (100 * status.motion_samples / status.window_samples).toFixed(0) + ' %' : '-';
  $('dLate').textContent = status.late_reads + ' / ' + status.read_errors;
  $('dBacklog').textContent = status.backlog + ' / ' + status.ring_lost;
  $('dSent').textContent = status.packets + ' / ' + status.send_failures;
  $('dHeap').textContent = status.free_heap + ' (' + status.min_free_heap + ') bytes';
  $('mRssi').textContent = status.stations > 0 ? fmtNum(status.rssi_dbm, 0, 4) + ' dBm' : '-';
  $('mStations').textContent = 'ESP32 側 RSSI / 接続 ' + status.stations + ' 台';
  if (status.imu_present !== undefined) {
    const imuRate = status.imu_window_us > 0 ? status.imu_window_frames * 1e6 / status.imu_window_us : null;
    $('dImuRate').textContent = (imuRate === null ? '-' : imuRate.toFixed(2) + ' Hz') +
      ' / 最大 ' + status.imu_max_per_poll + ' フレーム/周期';
    $('dImuRead').textContent = status.imu_max_read_us + ' us';
    $('dImuErr').textContent = status.imu_read_errors + ' / ' + status.imu_lost + ' / ' + status.imu_saturated;
    $('dImuTime').textContent = status.imu_estimated + ' / ' + status.imu_resyncs + ' / ' + status.imu_partial +
      ' / ' + status.imu_parse_errors;
    $('dImuClock').textContent = status.imu_tick_ns.toFixed(1) + ' ns/LSB（公称 39062.5、' +
      ((status.imu_tick_ns / 39062.5 - 1) * 1e6).toFixed(0) + ' ppm）';
    $('dImuBacklog').textContent = status.imu_backlog + ' / ' + status.imu_ring_lost;
  }
  if (status.nav_next_seq !== undefined) {
    const b = status.nav_bias_dps;
    $('dNavBias').textContent = 'X ' + b[0].toFixed(3) + ' / Y ' + b[1].toFixed(3) + ' / Z ' + b[2].toFixed(3) + ' °/s' +
      (status.nav_calibrated ? '' : '（未測定）');
    $('dNavStill').textContent = status.nav_still_periods + ' 回 / ' +
      (status.nav_stationary ? '停止中' : status.nav_last_still_ms < 0 ? '未検出' : (status.nav_last_still_ms / 1000).toFixed(1) + ' s 前');
    $('dNavGaps').textContent = status.nav_gap_ticks + ' / ' + status.nav_resets;
    $('dNavBacklog').textContent = status.nav_backlog + ' / ' + status.nav_ring_lost;
    if (status.nav_counts_per_m !== undefined) {
      $('dTrajSkipped').textContent = String(status.nav_traj_skipped);
      if (navInfo && (status.nav_counts_per_m !== navInfo.counts_per_m || status.nav_scale_saved !== navInfo.scale_saved)) {
        navInfo.counts_per_m = status.nav_counts_per_m;
        navInfo.scale_saved = status.nav_scale_saved;
        logLine('ESP32 の換算係数: ' + status.nav_counts_per_m.toFixed(1) + ' counts/m' +
          (status.nav_scale_saved ? '（保存済み）' : '（未保存）'));
      }
      showScale(status.nav_counts_per_m, status.nav_scale_saved);
    }
  }
  if (status.tof_measurements !== undefined && tofInfo && hallInfo) {
    const hz = status.tof_window_us > 0 ? status.tof_window_measurements * 1e6 / status.tof_window_us : null;
    $('dTofRate').textContent = fmtNum(hz, 1, 5) + ' Hz / ' + status.tof_max_read_us + ' us';
    $('dTofErr').textContent = status.tof_measurements + ' / ' + status.tof_invalid + ' / ' + status.tof_read_errors;
    $('dHall').textContent = status.hall_pulses + ' / ' + status.hall_glitches + ' / ' + status.hall_overflows;
    let changed = false;
    if (status.tof_offset_mm !== tofInfo.offset_mm || status.tof_avg_window !== tofInfo.avg_window ||
        status.tof_offset_saved !== tofInfo.offset_saved) {
      tofInfo.offset_mm = status.tof_offset_mm;
      tofInfo.avg_window = status.tof_avg_window;
      tofInfo.offset_saved = status.tof_offset_saved;
      logLine('ESP32 の車高設定: オフセット ' + fmtNum(tofInfo.offset_mm, 2, 0, true) + ' mm、移動平均 ' +
        tofInfo.avg_window + ' 点' + (tofInfo.offset_saved ? '（保存済み）' : '（未保存）'));
      changed = true;
    }
    if (status.hall_pulses_per_rev !== hallInfo.pulses_per_rev || status.hall_gear_ratio !== hallInfo.gear_ratio ||
        status.hall_settings_saved !== hallInfo.settings_saved) {
      hallInfo.pulses_per_rev = status.hall_pulses_per_rev;
      hallInfo.gear_ratio = status.hall_gear_ratio;
      hallInfo.settings_saved = status.hall_settings_saved;
      logLine('ESP32 の回転数設定: 磁石 ' + hallInfo.pulses_per_rev + ' 個、一次減速比 ' + fmtNum(hallInfo.gear_ratio, 4) +
        (hallInfo.settings_saved ? '（保存済み）' : '（未保存）'));
      changed = true;
    }
    if (changed) showAuxSettings(true);
  }
}

// Settings of the chassis sensors on the page; the inputs are refilled only after a change on the ESP32.
function showAuxSettings(fillInputs) {
  if (!tofInfo || !hallInfo) return;
  $('cRide').textContent = '測距値の ' + tofInfo.avg_window + ' 点移動平均 ＋ オフセット ' +
    fmtNum(tofInfo.offset_mm, 2, 0, true) + ' mm' + (tofInfo.offset_saved ? '' : '（未設定）');
  $('cRide').classList.toggle('warn-text', !tofInfo.offset_saved);
  $('cGear').textContent = '磁石 ' + hallInfo.pulses_per_rev + ' 個 / 一次減速比 ' + fmtNum(hallInfo.gear_ratio, 4) +
    (hallInfo.settings_saved ? '' : '（未設定）');
  $('cGear').classList.toggle('warn-text', !hallInfo.settings_saved);
  if (fillInputs) {
    $('inRideOffset').value = fmtNum(tofInfo.offset_mm, 2);
    $('inRideAvg').value = String(tofInfo.avg_window);
    $('inGearPpr').value = String(hallInfo.pulses_per_rev);
    $('inGearRatio').value = fmtNum(hallInfo.gear_ratio, 4);
  }
}

function showScale(countsPerM, saved) {
  $('cScale').textContent = countsPerM.toFixed(1) + ' counts/m（' + (countsPerM / 1000).toFixed(3) + ' counts/mm）' +
    (saved ? '' : ' 未校正');
  $('cScale').classList.toggle('warn-text', !saved);
}

// ===================================================================
// WebSocket link: automatic reconnect and resume from the ESP32 ring buffer
// ===================================================================
const STALL_TIMEOUT_MS = 3000;
const link = {
  ws: null,
  wanted: false,
  state: 'disconnected',
  lastMessageAt: 0,
  reconnectTimer: null,
  connect() {
    this.wanted = true;
    this.open();
  },
  disconnect() {
    if (recorder.state === 'recording') {
      if (!confirm('記録中です。切断すると記録を停止します。切断しますか？')) return;
      recorder.stop('user_disconnect');
      logLine('切断のため記録を停止しました');
    }
    this.wanted = false;
    clearTimeout(this.reconnectTimer);
    if (this.ws) { this.ws.onclose = null; this.ws.close(); this.ws = null; }
    this.setState('disconnected');
    logLine('切断しました');
  },
  open() {
    clearTimeout(this.reconnectTimer);
    if (this.ws) { this.ws.onclose = null; this.ws.close(); }
    this.setState('connecting');
    const ws = new WebSocket('ws://' + location.host + '/ws');
    ws.binaryType = 'arraybuffer';
    this.ws = ws;
    ws.onopen = () => { this.lastMessageAt = performance.now(); this.setState('waiting'); };
    ws.onmessage = (event) => { this.lastMessageAt = performance.now(); this.onMessage(event.data); };
    ws.onerror = () => {};
    ws.onclose = () => {
      this.ws = null;
      if (this.wanted) {
        this.setState('reconnecting');
        this.reconnectTimer = setTimeout(() => this.open(), 1000);
      } else {
        this.setState('disconnected');
      }
    };
  },
  onMessage(data) {
    if (typeof data === 'string') {
      let message;
      try { message = JSON.parse(data); } catch (error) { logLine('不正な JSON: ' + data.slice(0, 80)); return; }
      if (message.type === 'hello') this.onHello(message);
      else if (message.type === 'status') onStatus(message);
      return;
    }
    let packet;
    try {
      packet = decodePacket(data);
    } catch (error) {
      logLine('パケット破棄: ' + error.message);
      return;
    }
    onPacket(packet);
  },
  onHello(hello) {
    onHello(hello);
    tracker.nextPacketSeq = 0;
    let from = null;
    if (tracker.bootId === hello.boot_id && tracker.nextSeq !== null) {
      from = tracker.nextSeq;
      logLine('再接続: seq ' + from + ' から再開を要求（ESP32 の保持範囲内なら欠落なし）');
    } else {
      tracker.resetForBoot(hello.boot_id);
      imuTracker.resetForBoot();
      navTracker.resetForBoot();
      logLine('接続: boot_id=' + hello.boot_id + '、周期 ' + hello.period_us + ' us、' +
        hello.packet_samples + ' サンプル/パケット、ESP32 保持 ' + hello.ring_samples + ' サンプル');
    }
    const command = { cmd: 'stream' };
    if (from !== null) {
      command.from = from;
      if (hello.imu && imuTracker.nextSeq !== null) command.imu_from = imuTracker.nextSeq;
      if (hello.nav && navTracker.nextSeq !== null) command.nav_from = navTracker.nextSeq;
    }
    this.ws.send(JSON.stringify(command));
    this.setState('open');
  },
  send(command) {
    if (this.ws && this.state === 'open') this.ws.send(JSON.stringify(command));
  },
  setState(state) {
    this.state = state;
    const labels = {
      disconnected: ['WebSocket: 未接続', ''],
      connecting: ['WebSocket: 接続中…', 'warn'],
      waiting: ['WebSocket: 応答待ち…', 'warn'],
      open: ['WebSocket: 受信中', 'ok'],
      reconnecting: ['WebSocket: 再接続中…', 'bad'],
    };
    const [text, cls] = labels[state];
    $('chipWs').textContent = text;
    $('chipWs').className = 'chip ' + cls;
    updateButtons();
  },
};

// A silent connection is closed so that it reconnects and resumes.
setInterval(() => {
  if (link.ws && link.state === 'open' && performance.now() - link.lastMessageAt > STALL_TIMEOUT_MS) {
    logLine((STALL_TIMEOUT_MS / 1000) + ' 秒間受信なし: 再接続します');
    link.open();
  }
}, 500);

// ESP32 reachability over HTTP while the WebSocket is not receiving.
async function pollInfo() {
  const chip = $('chipEsp');
  if (link.state === 'open') {
    chip.textContent = 'ESP32: 接続中';
    chip.className = 'chip ok';
    return;
  }
  try {
    const response = await fetch('/api/info', { cache: 'no-store' });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const info = await response.json();
    chip.textContent = 'ESP32: 応答あり (' + info.ssid + ')';
    chip.className = 'chip ok';
  } catch (error) {
    chip.textContent = 'ESP32: 応答なし';
    chip.className = 'chip bad';
  }
}

// ===================================================================
// Charts
// ===================================================================
function niceStep(range, targetCount) {
  const raw = range / Math.max(1, targetCount);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 5 ? 5 : 10) * p;
}
const NUMBER_FONT = '"Consolas", "Cascadia Mono", "Yu Gothic UI", monospace';
function fitCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

class TimeSeriesChart {
  constructor(canvas, color) {
    this.canvas = canvas;
    this.color = color;
  }
  // source: ring with t/gap/length/idx/lowerBound; series: [{ value(i), color, label }].
  // decimals: fixed number of decimals of the axis labels (the grid step is never finer);
  // format: fixed-width text of the newest values.  Non-finite values are drawn as gaps.
  draw({ title, unit, value, windowS, zeroLine, format, decimals = 0, source = ring, series = null, tEnd = null }) {
    const lines = series || [{ value, color: this.color, label: '' }];
    const { ctx, w, h } = fitCanvas(this.canvas);
    const L = 64, R = 12, T = 24, B = 22;
    const pw = w - L - R;
    const ph = h - T - B;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#10141a';
    ctx.fillRect(L, T, pw, ph);

    const windowUs = windowS * 1e6;
    const end = tEnd !== null ? tEnd : source.length ? source.t[source.idx(source.length - 1)] : 0;
    const tStart = end - windowUs;
    const k0 = source.length ? source.lowerBound(tStart) : 0;
    const n = source.length - k0;

    let lo = Infinity;
    let hi = -Infinity;
    for (const line of lines) {
      for (let k = k0; k < source.length; k++) {
        const v = line.value(source.idx(k));
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
    if (zeroLine) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
    const minStep = Math.pow(10, -decimals);
    if (hi - lo < minStep * 2) { const mid = (hi + lo) / 2; lo = mid - minStep; hi = mid + minStep; }
    const span = hi - lo;
    lo -= span * 0.08;
    hi += span * 0.08;
    const yOf = (v) => T + ph - (v - lo) / (hi - lo) * ph;
    const xOf = (t) => L + (t - tStart) / windowUs * pw;

    ctx.font = '11px ' + NUMBER_FONT;
    ctx.lineWidth = 1;
    const ys = Math.max(niceStep(hi - lo, 5), minStep);
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let m = Math.ceil(lo / ys - 1e-9); m * ys <= hi + 1e-9 * ys; m++) {
      const v = m * ys;
      const y = Math.round(yOf(v)) + 0.5;
      ctx.strokeStyle = '#262c35';
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
      ctx.fillStyle = '#8b949e';
      ctx.fillText(fmtNum(v, decimals), L - 6, y);
    }
    const ts = windowS <= 1 ? 0.2 : windowS <= 5 ? 1 : windowS <= 10 ? 2 : 5;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let s = 0; s <= windowS + 1e-9; s += ts) {
      const x = Math.round(L + pw - s / windowS * pw) + 0.5;
      ctx.strokeStyle = '#262c35';
      ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
      ctx.fillStyle = '#8b949e';
      ctx.fillText(s === 0 ? '0 s' : '-' + fmtNum(s, windowS <= 1 ? 1 : 0) + ' s', x, T + ph + 4);
    }
    if (zeroLine && lo < 0 && hi > 0) {
      const y = Math.round(yOf(0)) + 0.5;
      ctx.strokeStyle = '#6e7681';
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
    }

    ctx.save();
    ctx.beginPath();
    ctx.rect(L, T, pw, ph);
    ctx.clip();
    // Above ~2 points per pixel, draw the min/max of each bucket so peaks stay visible.
    const bucket = Math.max(1, Math.floor(n / (pw * 2)));
    for (const line of lines) {
      ctx.strokeStyle = line.color;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      let penDown = false;
      for (let k = k0; k < source.length; k += bucket) {
        const stop = Math.min(source.length, k + bucket);
        let bmin = Infinity, bmax = -Infinity, gap = false;
        for (let j = k; j < stop; j++) {
          const i = source.idx(j);
          const v = line.value(i);
          if (!Number.isFinite(v)) { gap = true; continue; }
          if (v < bmin) bmin = v;
          if (v > bmax) bmax = v;
          if (source.gap[i]) gap = true;
        }
        if (!Number.isFinite(bmin)) { penDown = false; continue; }
        const x = xOf(source.t[source.idx(k)]);
        if (gap || !penDown) { ctx.moveTo(x, yOf(bmin)); penDown = true; } else { ctx.lineTo(x, yOf(bmin)); }
        if (bmax !== bmin) ctx.lineTo(x, yOf(bmax));
      }
      ctx.stroke();
    }
    ctx.restore();

    ctx.fillStyle = '#e6e6e6';
    ctx.font = '12px "Yu Gothic UI", "Segoe UI", sans-serif';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText(title + (unit ? '  [' + unit + ']' : ''), L, 4);
    if (source.length) {
      ctx.textAlign = 'right';
      ctx.font = '12px ' + NUMBER_FONT;
      const latest = source.idx(source.length - 1);
      let x = L + pw;
      for (let m = lines.length - 1; m >= 0; m--) {
        const text = (lines[m].label ? lines[m].label + ' ' : '最新 ') + format(lines[m].value(latest));
        ctx.fillStyle = lines[m].color;
        ctx.fillText(text, x, 4);
        x -= ctx.measureText(text).width + 12;
      }
    }
  }
}

class TrajectoryView {
  constructor(canvas) {
    this.canvas = canvas;
    this.fit = true;
    this.scale = 1; // pixels per unit
  }
  zoom(factor) {
    this.fit = false;
    this.scale *= factor;
  }
  // Sensor-frame trajectory accumulated in the browser (phase 5, and phase 6 on request).
  draw({ mode, hold, windowS, unit }) {
    const c = traj.cur;
    const current = trajPoint(mode, c.sx, c.sy, c.sxdt, c.sydt, c.sdt);
    let i0 = 0;
    if (!hold && traj.count) i0 = lowerBoundT(traj.t, traj.count, c.t - windowS * 1e6);
    const stride = Math.max(1, Math.floor((traj.count - i0) / 20000));
    const pts = [];
    for (let i = i0; i < traj.count; i += stride) {
      pts.push(trajPoint(mode, traj.sx[i], traj.sy[i], traj.sxdt[i], traj.sydt[i], traj.sdt[i]));
    }
    pts.push(current);
    const f = mode === 'raw' ? (v) => fmtNum(v, 0, 9, true) : (v) => fmtNum(v, 3, 11, true);
    this.render({
      paths: [{ pts, gaps: null, color: '#58a6ff' }],
      current, heading: null, sensor: null, unit,
      legend: '↑ +X 前後   → +Y 左右   原点 ＋',
      readout: 'X ' + f(current[0]) + '  Y ' + f(current[1]) + ' ' + unit,
    });
  }
  // Road-frame trajectory computed on the ESP32: body centre and PAW3395, in mm.
  drawRoad({ hold, windowS }) {
    const r = roadTraj;
    const last = r.last;
    let i0 = 0;
    if (!hold && r.count && last) i0 = lowerBoundT(r.t, r.count, last.t - windowS * 1e6);
    const stride = Math.max(1, Math.floor((r.count - i0) / 20000));
    const center = [], sensor = [], gaps = [];
    for (let i = i0; i < r.count; i += stride) {
      center.push([r.cx[i], r.cy[i]]);
      sensor.push([r.sx[i], r.sy[i]]);
      gaps.push(r.gap[i] === 1);
    }
    if (last) {
      center.push([last.cx, last.cy]);
      sensor.push([last.sx, last.sy]);
      gaps.push(false);
    }
    const current = last ? [last.cx, last.cy] : [0, 0];
    this.render({
      paths: [
        { pts: sensor, gaps, color: '#58a6ff', width: 1 },
        { pts: center, gaps, color: '#f0883e', width: 1.8 },
      ],
      current, heading: last ? last.yaw : null, sensor: last ? [last.sx, last.sy] : null, unit: 'mm',
      legend: '↑ +X 前（リセット時）  → +Y 右   ● 車体中心  ● PAW3395',
      readout: last
        ? '中心 X ' + fmtNum(last.cx, 1, 9, true) + '  Y ' + fmtNum(last.cy, 1, 9, true) + ' mm / 距離 ' +
          fmtNum(last.dist / 1000, 3, 8) + ' m'
        : 'データなし',
    });
  }
  render({ paths, current, heading, sensor, unit, legend, readout }) {
    const { ctx, w, h } = fitCanvas(this.canvas);
    ctx.clearRect(0, 0, w, h);
    // Screen: +X (front/back) points up, +Y (left/right) points right.
    let cx = current[0], cy = current[1];
    if (this.fit) {
      let minX = 0, maxX = 0, minY = 0, maxY = 0; // always include the origin
      for (const path of paths) {
        for (const [x, y] of path.pts) {
          if (x < minX) minX = x; if (x > maxX) maxX = x;
          if (y < minY) minY = y; if (y > maxY) maxY = y;
        }
      }
      const span = Math.max(maxX - minX, maxY - minY, 1e-9);
      this.scale = Math.min(w, h) * 0.85 / span;
      cx = (minX + maxX) / 2;
      cy = (minY + maxY) / 2;
    }
    const s = this.scale;
    const sx = (y) => w / 2 + (y - cy) * s;
    const sy = (x) => h / 2 - (x - cx) * s;

    const step = niceStep(Math.min(w, h) / s, 6);
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#222831';
    for (let v = Math.floor((cy - w / 2 / s) / step) * step; v <= cy + w / 2 / s; v += step) {
      const x = Math.round(sx(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
    }
    for (let v = Math.floor((cx - h / 2 / s) / step) * step; v <= cx + h / 2 / s; v += step) {
      const y = Math.round(sy(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    }
    const ox = sx(0), oy = sy(0);
    ctx.strokeStyle = '#6e7681';
    ctx.beginPath(); ctx.moveTo(ox - 10, oy); ctx.lineTo(ox + 10, oy); ctx.moveTo(ox, oy - 10); ctx.lineTo(ox, oy + 10); ctx.stroke();

    for (const path of paths) {
      if (!path.pts.length) continue;
      ctx.strokeStyle = path.color;
      ctx.lineWidth = path.width || 1.5;
      ctx.beginPath();
      path.pts.forEach(([x, y], k) => (k && !(path.gaps && path.gaps[k]) ? ctx.lineTo(sx(y), sy(x)) : ctx.moveTo(sx(y), sy(x))));
      ctx.stroke();
      ctx.fillStyle = '#3fb950';
      ctx.beginPath(); ctx.arc(sx(path.pts[0][1]), sy(path.pts[0][0]), 3.5, 0, Math.PI * 2); ctx.fill();
    }
    if (sensor) {
      // The car body from the centre to the PAW3395.
      ctx.strokeStyle = '#8b949e';
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(sx(current[1]), sy(current[0])); ctx.lineTo(sx(sensor[1]), sy(sensor[0])); ctx.stroke();
      ctx.fillStyle = '#58a6ff';
      ctx.beginPath(); ctx.arc(sx(sensor[1]), sy(sensor[0]), 4, 0, Math.PI * 2); ctx.fill();
    }
    if (heading !== null) {
      // Heading arrow: forward = (cos yaw, sin yaw) in road X/Y (yaw positive clockwise).
      const a = heading * Math.PI / 180;
      const px = sx(current[1]), py = sy(current[0]);
      const fx = Math.sin(a), fy = -Math.cos(a); // screen direction of road (cos a, sin a)
      ctx.fillStyle = '#ff7b72';
      ctx.beginPath();
      ctx.moveTo(px + fx * 14, py + fy * 14);
      ctx.lineTo(px - fy * 6 - fx * 6, py + fx * 6 - fy * 6);
      ctx.lineTo(px + fy * 6 - fx * 6, py - fx * 6 - fy * 6);
      ctx.closePath();
      ctx.fill();
    } else {
      ctx.fillStyle = '#ff7b72';
      ctx.beginPath(); ctx.arc(sx(current[1]), sy(current[0]), 5, 0, Math.PI * 2); ctx.fill();
    }

    ctx.font = '11px "Yu Gothic UI", "Segoe UI", sans-serif';
    ctx.fillStyle = '#8b949e';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText(legend, 6, 6);
    ctx.textBaseline = 'bottom';
    // The grid line sits above the readout so that the two never overlap in a narrow view.
    ctx.fillText('グリッド ' + fmtAuto(step) + ' ' + unit + (this.fit ? '（自動）' : ''), 6, h - 22);
    ctx.textAlign = 'right';
    ctx.font = '11px ' + NUMBER_FONT;
    ctx.fillText(readout, w - 6, h - 6);
  }
}
// First index whose time is >= tMin in an increasing time array.
function lowerBoundT(t, count, tMin) {
  let lo = 0, hi = count;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (t[mid] < tMin) lo = mid + 1; else hi = mid; }
  return lo;
}

// ===================================================================
// UI
// ===================================================================
const charts = {
  x: new TimeSeriesChart($('cvX'), '#58a6ff'),
  y: new TimeSeriesChart($('cvY'), '#d2a8ff'),
  q: new TimeSeriesChart($('cvSqual'), '#3fb950'),
  acc: new TimeSeriesChart($('cvAcc'), '#58a6ff'),
  gyr: new TimeSeriesChart($('cvGyr'), '#58a6ff'),
  yaw: new TimeSeriesChart($('cvYaw'), '#f0883e'),
  tilt: new TimeSeriesChart($('cvTilt'), '#58a6ff'),
  ride: new TimeSeriesChart($('cvRide'), '#f0883e'),
  rpm: new TimeSeriesChart($('cvRpm'), '#58a6ff'),
};
const AXIS_COLORS = ['#ff7b72', '#3fb950', '#58a6ff'];
const trajView = new TrajectoryView($('cvXY'));
const ui = { mode: 'raw', windowS: 5, trajFrame: 'road' };

function logLine(text) {
  const log = $('log');
  const time = new Date().toLocaleTimeString();
  log.textContent = (time + '  ' + text + '\n' + log.textContent).split('\n').slice(0, 300).join('\n');
}

function clearDisplay() {
  ring.clear();
  imuRing.clear();
  navRing.clear();
  roadTraj.reset();
  traj.reset();
  stats.reset();
  sampleTimes.length = 0;
  imuTimes.length = 0;
  rideRecent.length = 0;
  lastSample = null;
  lastImu = null;
  lastNav = null;
}

function unitLabels() {
  return ui.mode === 'raw'
    ? { xy: 'counts/サンプル', traj: 'counts' }
    : { xy: scaling.unit || '-', traj: integratedUnit() };
}

function drawCharts() {
  const units = unitLabels();
  const raw = ui.mode === 'raw';
  const rawFormat = (v) => fmtNum(v, 0, 6, true);
  const xPhys = physDigits(scaling.xSlope, scaling.xIntercept);
  const yPhys = physDigits(scaling.ySlope, scaling.yIntercept);
  // With an IMU, all charts share the newest time of either sensor so that they line up.
  let tEnd = null;
  if (imuConv.info) {
    const tp = ring.length ? ring.t[ring.idx(ring.length - 1)] : -Infinity;
    const ti = imuRing.length ? imuRing.t[imuRing.idx(imuRing.length - 1)] : -Infinity;
    if (Number.isFinite(Math.max(tp, ti))) tEnd = Math.max(tp, ti);
  }
  charts.x.draw({
    title: 'X（前後） 0006 ' + (raw ? '生データ' : '物理量'), unit: units.xy, windowS: ui.windowS, zeroLine: true, tEnd,
    value: raw ? (i) => ring.x[i] : (i) => toPhysX(ring.x[i]),
    format: raw ? rawFormat : physFormatter(scaling.xSlope, scaling.xIntercept), decimals: raw ? 0 : xPhys.decimals,
  });
  charts.y.draw({
    title: 'Y（左右） 0007 ' + (raw ? '生データ' : '物理量'), unit: units.xy, windowS: ui.windowS, zeroLine: true, tEnd,
    value: raw ? (i) => ring.y[i] : (i) => toPhysY(ring.y[i]),
    format: raw ? rawFormat : physFormatter(scaling.ySlope, scaling.yIntercept), decimals: raw ? 0 : yPhys.decimals,
  });
  charts.q.draw({
    title: 'SQUAL 0005', unit: '', windowS: ui.windowS, zeroLine: false, tEnd, value: (i) => ring.q[i],
    format: (v) => fmtNum(v, 0, 3), decimals: 0,
  });
  if (imuConv.info) {
    const axisSeries = (offset) => ['X', 'Y', 'Z'].map((label, k) => ({
      label, color: AXIS_COLORS[k], value: (i) => imuRing.v[offset + k][i],
    }));
    charts.acc.draw({
      title: '加速度（車体座標 X前 Y右 Z下）', unit: 'g', windowS: ui.windowS, zeroLine: true, tEnd,
      source: imuRing, series: axisSeries(0), format: (v) => fmtNum(v, 3, 7, true), decimals: 2,
    });
    charts.gyr.draw({
      title: '角速度（Z = ヨー、右旋回が正）', unit: '°/s', windowS: ui.windowS, zeroLine: true, tEnd,
      source: imuRing, series: axisSeries(3), format: (v) => fmtNum(v, 1, 7, true), decimals: 1,
    });
  }
  if (navInfo) {
    charts.yaw.draw({
      title: 'ヨー角（リセットからの累積、右旋回が正）', unit: '°', windowS: ui.windowS, zeroLine: true, tEnd,
      source: navRing, series: [{ label: 'ヨー', color: '#f0883e', value: (i) => navRing.v[0][i] }],
      format: (v) => fmtNum(v, 2, 9, true), decimals: 1,
    });
    charts.tilt.draw({
      title: 'ロール・ピッチ（参考値：旋回・加減速中は不正確）', unit: '°', windowS: ui.windowS, zeroLine: true, tEnd,
      source: navRing,
      series: [
        { label: 'ロール', color: AXIS_COLORS[0], value: (i) => navRing.v[2][i] },
        { label: 'ピッチ', color: AXIS_COLORS[1], value: (i) => navRing.v[3][i] },
      ],
      format: (v) => fmtNum(v, 2, 7, true), decimals: 1,
    });
  }
  if (tofInfo && tofInfo.enabled) {
    charts.ride.draw({
      title: '車高（VL53L4CD：移動平均 ＋ オフセット）', unit: 'mm', windowS: ui.windowS, zeroLine: false, tEnd,
      source: navRing,
      series: [
        { label: '1 回値', color: '#6e7681', value: (i) => navRing.v[5][i] },
        { label: '車高', color: '#f0883e', value: (i) => navRing.v[4][i] },
      ],
      format: (v) => fmtNum(v, 1, 7), decimals: 1,
    });
  }
  if (hallInfo && hallInfo.enabled) {
    charts.rpm.draw({
      title: '回転数（DRV5033：スパー、モーター = スパー × 一次減速比）', unit: 'rpm', windowS: ui.windowS, zeroLine: true, tEnd,
      source: navRing,
      series: [
        { label: 'スパー', color: '#3fb950', value: (i) => navRing.v[6][i] },
        { label: 'モーター', color: '#58a6ff', value: (i) => navRing.v[7][i] },
      ],
      format: (v) => fmtNum(v, 0, 6), decimals: 0,
    });
  }
}

function drawTrajectory() {
  const hold = $('chkHold').checked;
  if (roadView()) {
    trajView.drawRoad({ hold, windowS: ui.windowS });
  } else {
    trajView.draw({ mode: ui.mode, hold, windowS: ui.windowS, unit: unitLabels().traj });
  }
}
// The ESP32 sends the road-frame trajectory (phase 6) and the road view is selected.
function roadView() {
  return !!(navInfo && navInfo.record_size >= NAV_RECORD_SIZE_TRAJ && ui.trajFrame === 'road');
}

function statCells(prefix, r, slope, intercept) {
  const phys = slope !== null;
  const tf = (v) => (phys ? v * slope + intercept : v);
  let min = r.min, max = r.max;
  if (phys && slope < 0) [min, max] = [max, min];
  const decimals = phys ? physDigits(slope, intercept).decimals : 0;
  const f = (v) => fmtNum(v, decimals);
  const fm = phys ? f : (v) => fmtNum(v, 2);
  $(prefix + 'max').textContent = r.n ? f(tf(max)) : '-';
  $(prefix + 'min').textContent = r.n ? f(tf(min)) : '-';
  $(prefix + 'mean').textContent = r.n ? fm(tf(r.mean)) : '-';
  $(prefix + 'std').textContent = r.n ? (phys ? fmtNum(r.std * Math.abs(slope), decimals + 1) : fmtNum(r.std, 2)) : '-';
}

function updateDom() {
  const hz = measuredHz();
  const rxHz = receivedHz();
  const nominal = tracker.periodUs ? 1e6 / tracker.periodUs : null;
  $('mHz').textContent = hz === null ? '-' : fmtNum(hz, 1, 5) + ' Hz';
  $('mHz').parentElement.classList.toggle('alert', hz !== null && nominal !== null && hz < nominal * 0.95);
  $('mHzNote').textContent = (nominal === null ? '' : '目標 ' + fmtNum(nominal, 1, 5) + ' Hz / ') +
    '受信 ' + fmtNum(rxHz, 1, 5) + ' Hz';
  $('mReceived').textContent = tracker.received.toLocaleString();
  const pr = packetRate();
  $('mPackets').textContent = 'パケット ' + tracker.packets.toLocaleString() + (pr === null ? '' : '（' + fmtNum(pr, 1, 4) + '/s）');
  $('mLost').textContent = tracker.lost.toLocaleString();
  $('mLost').parentElement.classList.toggle('alert', tracker.lost > 0);
  $('mLostPackets').textContent = '欠落パケット ' + tracker.lostPackets + ' / 重複 ' + tracker.duplicates;

  const units = unitLabels();
  $('mXUnit').textContent = units.xy;
  $('mYUnit').textContent = units.xy;
  const s = lastSample;
  if (s) {
    $('mSqual').textContent = fmtNum(s.squal, 0, 3);
    $('mX').textContent = ui.mode === 'raw' ? fmtNum(s.x, 0, 6, true) : physFormatter(scaling.xSlope, scaling.xIntercept)(toPhysX(s.x));
    $('mY').textContent = ui.mode === 'raw' ? fmtNum(s.y, 0, 6, true) : physFormatter(scaling.ySlope, scaling.yIntercept)(toPhysY(s.y));
  } else {
    $('mSqual').textContent = $('mX').textContent = $('mY').textContent = '-';
  }

  const chip = $('chipSensor');
  if (!s || performance.now() - lastSampleAt > 2000) {
    chip.textContent = 'センサ: データなし';
    chip.className = 'chip';
  } else if (s.flags & FLAG_READ_ERROR) {
    chip.textContent = 'センサ: 読出しエラー';
    chip.className = 'chip bad';
  } else if (s.flags & FLAG_SYNTHETIC) {
    chip.textContent = 'センサ: テストデータ';
    chip.className = 'chip warn';
  } else {
    chip.textContent = 'センサ: 稼働中';
    chip.className = 'chip ok';
  }
  if (imuConv.info) updateImuDom();
  if (navInfo) updateNavDom();
  if (tofInfo && hallInfo) updateAuxDom();

  const phys = ui.mode === 'phys';
  statCells('sX', stats.x, phys ? scaling.xSlope : null, scaling.xIntercept);
  statCells('sY', stats.y, phys ? scaling.ySlope : null, scaling.yIntercept);
  statCells('sS', stats.q, null, 0);
  const mag = phys ? stats.magPhys : stats.magRaw;
  const magDecimals = phys ? physDigits(Math.hypot(scaling.xSlope, scaling.ySlope), 0).decimals : 2;
  $('sMag').textContent = mag.n
    ? '平均 ' + fmtNum(mag.mean, magDecimals) + ' / 最大 ' + fmtNum(mag.max, phys ? magDecimals : 0) + ' ' + units.xy
    : '-';
  $('sCount').textContent = stats.x.n.toLocaleString();
  const span = stats.firstTs !== null ? (stats.lastTs - stats.firstTs) / 1e6 : 0;
  const statsHz = stats.acquisitionHz();
  $('sHz').textContent = statsHz === null ? '-' : fmtNum(statsHz, 2) + ' Hz（' + fmtDuration(span) + '）';
  $('sLost').textContent = stats.lost.toLocaleString();
  $('statsSince').textContent = stats.since ? stats.since.toLocaleTimeString() + ' から' : '';
  updateRecordingMetric();
  updateButtons();
  $('xyNote').textContent = roadView()
    ? '路面座標系（リセット時の車体の前が +X、右が +Y、原点はリセット時の車体中心）。ESP32 が PAW3395 の移動量をヨー角で回転して積算。橙 = 車体中心、青 = PAW3395、▲ = 現在の向き。換算係数が未校正の間は長さが正しくありません。'
    : ui.mode === 'raw'
      ? 'センサ座標系の累積変位（Delta の総和、counts）。車体のヨー角は補正していないため、旋回すると実際の走行軌跡とは異なります。軸の向き・符号は未確認の仮定です。'
      : 'センサ座標系での物理量の時間積分 ∫(X, Y) dt。単位が「…/s」なら「…」の移動量です。ヨー角は補正していません。';
  if (calib.active) {
    $('cCounts').textContent = 'X ' + calib.sx + ' / Y ' + calib.sy + '（合成 ' + Math.round(calib.counts()) + '） counts' +
      (calib.problem ? ' — ' + calib.problem + 'のため無効' : '');
    $('cCounts').classList.toggle('warn-text', !!calib.problem);
  }
}

let lastChartDraw = 0;
let lastTrajDraw = 0;
let lastDom = 0;
function updateNavDom() {
  const r = lastNav;
  const fresh = r && performance.now() - lastNavAt <= 2000;
  if (r && r.traj) {
    $('mPos').textContent = fmtNum(r.traj.cx, 0, 6, true) + ' / ' + fmtNum(r.traj.cy, 0, 6, true);
    $('mPosNote').textContent = 'mm（車体中心）/ 距離 ' + fmtNum(r.traj.dist / 1000, 2, 6) + ' m' +
      (r.flags & NAV_FLAG_TRAJ_SKIPPED ? ' / 積算停止中' : '');
    $('mPos').parentElement.classList.toggle('alert', !!(r.flags & NAV_FLAG_TRAJ_SKIPPED) || !navInfo.scale_saved);
  }
  $('mYaw').textContent = r ? fmtNum(wrapDeg(r.yaw), 1, 6, true) + '°' : '-';
  $('mYawNote').textContent = r
    ? '累積 ' + fmtNum(r.yaw, 1, 7, true) + '° / ' + fmtNum(r.rate, 1, 7, true) + ' °/s'
    : '右旋回が正、リセットで 0°';
  $('mCal').textContent = !r ? '-'
    : r.flags & NAV_FLAG_NO_IMU ? 'IMU なし'
    : r.flags & NAV_FLAG_UNCALIBRATED ? '未測定'
    : r.flags & NAV_FLAG_STATIONARY ? '停止中・補正' : '測定済';
  $('mCal').parentElement.classList.toggle('alert', !!r && !!(r.flags & (NAV_FLAG_UNCALIBRATED | NAV_FLAG_NO_IMU)));
  $('mCalNote').textContent = r
    ? 'バイアス Z ' + fmtNum(r.biasZ, 3, 6, true) + ' °/s / 欠落 ' + r.gaps + (r.flags & NAV_FLAG_STILL ? ' / 静止条件 OK' : '')
    : 'ジャイロのゼロ点';

  const chip = $('chipYaw');
  if (!fresh) {
    chip.textContent = 'ヨー: データなし';
    chip.className = 'chip nav-only';
  } else if (r.flags & NAV_FLAG_NO_IMU) {
    chip.textContent = 'ヨー: IMU なし';
    chip.className = 'chip nav-only bad';
  } else if (r.flags & NAV_FLAG_UNCALIBRATED) {
    chip.textContent = 'ヨー: 未校正（車を静止させてください）';
    chip.className = 'chip nav-only warn';
  } else if (r.flags & NAV_FLAG_STATIONARY) {
    chip.textContent = 'ヨー: 停止中（ゼロ点補正）';
    chip.className = 'chip nav-only ok';
  } else {
    chip.textContent = 'ヨー: 計測中';
    chip.className = 'chip nav-only ok';
  }
}
function updateImuDom() {
  const hz = imuHz();
  const odr = imuConv.info.odr_hz;
  $('mImuHz').textContent = hz === null ? '-' : fmtNum(hz, 1, 5) + ' Hz';
  $('mImuHz').parentElement.classList.toggle('alert', hz !== null && hz < odr * 0.95);
  $('mImuNote').textContent = '目標 ' + odr + ' Hz / 欠落 ' + (imuTracker.lost + imuTracker.sensorLost) +
    '（受信 ' + imuTracker.lost + '、センサ ' + imuTracker.sensorLost + '）';
  const f = lastImu;
  const fmtVec = (v, d, w) => v.map((x) => fmtNum(x, d, w, true)).join(' ');
  $('mAcc').textContent = f ? fmtVec(f.accG, 3, 7) : '-';
  $('mGyr').textContent = f ? fmtVec(f.gyrDps, 1, 7) : '-';

  const chip = $('chipImu');
  if (!imuConv.present) {
    chip.textContent = 'IMU: 未検出';
    chip.className = 'chip imu-only bad';
  } else if (!f || performance.now() - lastImuAt > 2000) {
    chip.textContent = 'IMU: データなし';
    chip.className = 'chip imu-only';
  } else if (f.flags & IMU_FLAG_SYNTHETIC) {
    chip.textContent = 'IMU: テストデータ';
    chip.className = 'chip imu-only warn';
  } else if (f.flags & (IMU_FLAG_ACC_SATURATED | IMU_FLAG_GYR_SATURATED)) {
    chip.textContent = 'IMU: レンジ飽和';
    chip.className = 'chip imu-only bad';
  } else {
    chip.textContent = 'IMU: 稼働中';
    chip.className = 'chip imu-only ok';
  }
}
// Ride height (VL53L4CD) and spur gear speed (DRV5033) from the newest record.
function updateAuxDom() {
  const r = lastNav;
  const a = r && performance.now() - lastNavAt <= 2000 ? r.aux : null;
  if (tofInfo.enabled) {
    const valid = a && (a.flags & AUX_TOF_VALID);
    $('mRide').textContent = a ? fmtNum(a.height, 1, 6) : '-';
    $('mRideNote').textContent = a && !(a.flags & AUX_TOF_ABSENT)
      ? 'mm / 測距 ' + fmtNum(a.dist, 0, 4) + ' mm・状態 ' + fmtNum(a.status, 0, 3)
      : 'mm（移動平均 ＋ オフセット）';
    $('mRide').parentElement.classList.toggle('alert', !!a && !Number.isFinite(a.height));
    const chip = $('chipTof');
    if (!tofInfo.present) {
      chip.textContent = '車高: 未検出';
      chip.className = 'chip tof-only bad';
    } else if (!a) {
      chip.textContent = '車高: データなし';
      chip.className = 'chip tof-only';
    } else if (a.flags & AUX_TOF_ERROR) {
      chip.textContent = '車高: 読出しエラー';
      chip.className = 'chip tof-only bad';
    } else if (!valid) {
      chip.textContent = '車高: 測定無効（状態 ' + a.status + '）';
      chip.className = 'chip tof-only warn';
    } else {
      chip.textContent = tofInfo.synthetic ? '車高: テストデータ' : '車高: 稼働中';
      chip.className = 'chip tof-only ' + (tofInfo.synthetic ? 'warn' : 'ok');
    }
  }
  if (hallInfo.enabled) {
    const present = a && !(a.flags & AUX_HALL_ABSENT);
    $('mSpur').textContent = present ? fmtNum(a.spur, 0, 6) : '-';
    $('mSpurNote').textContent = present
      ? 'rpm / パルス ' + a.pulses + ' / 磁石 ' + hallInfo.pulses_per_rev + ' 個'
      : 'rpm';
    $('mMotor').textContent = present ? fmtNum(a.motor, 0, 6) : '-';
    $('mMotorNote').textContent = 'rpm / 一次減速比 ' + fmtNum(hallInfo.gear_ratio, 3) + (hallInfo.settings_saved ? '' : ' 未設定');
    $('mMotor').parentElement.classList.toggle('alert', !hallInfo.settings_saved);
    const chip = $('chipHall');
    if (!hallInfo.present) {
      chip.textContent = '回転: 入力なし';
      chip.className = 'chip hall-only bad';
    } else if (!present) {
      chip.textContent = '回転: データなし';
      chip.className = 'chip hall-only';
    } else if (a.flags & AUX_HALL_STOPPED) {
      chip.textContent = '回転: 停止';
      chip.className = 'chip hall-only';
    } else {
      chip.textContent = hallInfo.synthetic ? '回転: テストデータ' : '回転: 回転中';
      chip.className = 'chip hall-only ' + (hallInfo.synthetic ? 'warn' : 'ok');
    }
  }
  const m = rideMean(rideWindowUs());
  $('cRideMean').textContent = m
    ? fmtNum(m.mean, 2) + ' mm（' + m.n + ' 点 / ' + fmtNum(rideWindowUs() / 1e6, 1) + ' 秒）'
    : '-';
}
function frame(now) {
  requestAnimationFrame(frame);
  if (now - lastChartDraw >= 33) { lastChartDraw = now; drawCharts(); }
  if (now - lastTrajDraw >= 66) { lastTrajDraw = now; drawTrajectory(); }
  if (now - lastDom >= 200) { lastDom = now; updateDom(); }
}

function bindScalingInputs() {
  const fields = [
    ['inXSlope', 'xSlope'], ['inXIntercept', 'xIntercept'], ['inYSlope', 'ySlope'], ['inYIntercept', 'yIntercept'],
  ];
  for (const [id, key] of fields) {
    const input = $(id);
    input.value = String(scaling[key]);
    input.addEventListener('input', () => {
      const text = input.value.trim();
      const v = Number(text);
      const ok = text !== '' && Number.isFinite(v);
      input.classList.toggle('invalid', !ok);
      if (!ok || v === scaling[key]) return;
      scaling[key] = v;
      scaling.version++;
      saveScaling();
    });
  }
  const unit = $('inUnit');
  unit.value = scaling.unit;
  unit.addEventListener('input', () => { scaling.unit = unit.value; saveScaling(); });
}

function updateButtons() {
  const recording = recorder.state === 'recording';
  $('btnConnect').disabled = link.wanted;
  $('btnDisconnect').disabled = !link.wanted;
  $('btnStart').disabled = recording || link.state !== 'open';
  $('btnStop').disabled = !recording;
  $('btnExport').disabled = recorder.state !== 'stopped' || recorder.count === 0;
  $('btnYawReset').disabled = link.state !== 'open';
  for (const id of ['btnRideZero', 'btnRideSet', 'btnGearSet']) $(id).disabled = link.state !== 'open';
  $('chipRec').classList.toggle('hidden', !recording);
}

function updateRecordingMetric() {
  const sum = recorder.summary();
  const time = $('mRecTime');
  const info = $('mRecInfo');
  if (recorder.state === 'idle') {
    time.textContent = '-';
    info.textContent = '未記録';
    return;
  }
  time.textContent = sum ? fmtDuration(sum.duration) : '0:00';
  const bytes = recorder.count * RECORD_BYTES_PER_SAMPLE + recorder.imuCount * RECORD_IMU_BYTES_PER_FRAME +
    recorder.navCount * RECORD_NAV_BYTES_PER_RECORD;
  const mb = (bytes / 1048576).toFixed(1);
  const state = recorder.state === 'recording' ? '記録中' : '停止' + (recorder.exported ? '（CSV 出力済）' : '（未出力）');
  info.textContent = state + ' ' + recorder.count.toLocaleString() + ' 件' +
    (recorder.imu ? '（IMU ' + recorder.imuCount.toLocaleString() + '）' : '') + ' / ' + mb + ' MB / 欠落 ' + recorder.lost +
    (recorder.imu ? '（IMU ' + (recorder.imuLost + recorder.imuSensorLost) + '）' : '');
  time.parentElement.classList.toggle('alert', recorder.lost > 0 || recorder.imuLost + recorder.imuSensorLost > 0);
}

$('btnConnect').onclick = () => link.connect();
$('btnDisconnect').onclick = () => link.disconnect();
$('btnStart').onclick = () => {
  if (recorder.state === 'stopped' && !recorder.exported &&
      !confirm('前回の記録（' + recorder.count.toLocaleString() + ' 件）はまだ CSV 出力されていません。破棄して新しく記録しますか？')) {
    return;
  }
  stats.reset();
  traj.reset();
  recorder.start();
  if (navInfo) link.send({ cmd: 'reset_nav' });
  updateButtons();
  logLine('START: 記録開始（統計と軌跡' + (navInfo ? '、ESP32 のヨー角・軌跡原点' : '') + 'をリセット）');
};
$('btnStop').onclick = () => {
  recorder.stop('user');
  updateButtons();
  const sum = recorder.summary();
  logLine('STOP: ' + recorder.count.toLocaleString() + ' サンプル、' + (sum ? fmtDuration(sum.duration) : '0:00') +
    '、欠落 ' + recorder.lost + ' サンプル');
};
$('btnExport').onclick = () => {
  recorder.exportCsv();
  updateButtons();
};
$('btnReset').onclick = () => {
  clearDisplay();
  tracker.resetCounters();
  imuTracker.resetCounters();
  navTracker.resetCounters();
  logLine('RESET: グラフ・軌跡・統計・欠落カウンタをクリアしました（記録データは保持）');
};
$('btnYawReset').onclick = () => {
  link.send({ cmd: 'reset_nav' });
  logLine('YAW・XY 0: ESP32 のヨー角と軌跡原点のリセットを要求しました');
};
$('selTrajFrame').onchange = (e) => { ui.trajFrame = e.target.value; trajView.fit = true; };
$('btnCalStart').onclick = () => {
  calib.start();
  logLine('距離校正: カウントの積算を開始しました。車をまっすぐ既知の距離だけ動かしてください');
};
$('btnCalApply').onclick = () => {
  const distance = Number($('inCalDist').value.trim());
  const counts = calib.counts();
  if (calib.problem) {
    logLine('距離校正: 測定中に' + calib.problem + 'があったため使えません。「測定開始」からやり直してください');
    return;
  }
  if (!calib.active || !(distance > 0) || counts <= 0) {
    logLine('距離校正: 「測定開始」のあと車を動かし、実際の移動距離 [mm] を入力してください');
    return;
  }
  sendScale(counts / (distance / 1000), '測定 ' + Math.round(counts) + ' counts / ' + distance + ' mm');
};
$('btnCalSet').onclick = () => {
  sendScale(Number($('inCountsPerM').value.trim()), '直接入力');
};
function sendScale(countsPerM, how) {
  if (!(countsPerM >= 100 && countsPerM <= 1e7)) {
    logLine('換算係数が範囲外です（100〜10000000 counts/m）: ' + countsPerM);
    return;
  }
  if (!confirm('PAW3395 の換算係数を ' + countsPerM.toFixed(1) + ' counts/m（' + how + '）にして ESP32 に保存しますか？')) return;
  link.send({ cmd: 'set_scale', counts_per_m: Number(countsPerM.toFixed(3)) });
  logLine('換算係数の保存を要求しました: ' + countsPerM.toFixed(1) + ' counts/m（' + how + '）。次の読み取りから有効');
}

// Ride height: zero adjustment with the measured ride height, or offset and window entered directly.
const numberIn = (id) => {
  const text = $(id).value.trim();
  return text === '' ? NaN : Number(text);
};
$('btnRideZero').onclick = () => {
  const actual = numberIn('inRideActual');
  const windowUs = rideWindowUs();
  const m = performance.now() - lastNavAt <= 1000 ? rideMean(windowUs) : null;
  const expected = windowUs / ((tofInfo ? tofInfo.timing_budget_ms : 10) * 1000);
  const needed = Math.min(10, Math.max(5, Math.round(0.8 * expected)));
  if (!Number.isFinite(actual)) {
    logLine('車高ゼロ合わせ: 実際の車高 [mm] を入力してください');
    return;
  }
  if (!m || m.n < needed) {
    logLine('車高ゼロ合わせ: 直近 ' + fmtNum(windowUs / 1e6, 1) + ' 秒の有効な測距値が足りません（' + (m ? m.n : 0) + ' 点、' +
      needed + ' 点以上必要）。センサと路面を確認してください');
    return;
  }
  sendRide(actual - m.mean, null, '実車高 ' + fmtNum(actual, 2) + ' mm − 測距平均 ' + fmtNum(m.mean, 2) + ' mm（' + m.n + ' 点）');
};
$('btnRideSet').onclick = () => {
  const offset = numberIn('inRideOffset');
  const avg = numberIn('inRideAvg');
  sendRide(offset, avg, '直接入力');
};
function sendRide(offset, avg, how) {
  const command = { cmd: 'set_ride' };
  if (offset !== null) {
    if (!(offset >= -1000 && offset <= 1000)) {
      logLine('車高オフセットが範囲外です（-1000〜1000 mm）: ' + offset);
      return;
    }
    command.offset_mm = Number(offset.toFixed(3));
  }
  if (avg !== null) {
    if (!(Number.isInteger(avg) && avg >= 1 && avg <= 64)) {
      logLine('移動平均の点数は 1〜64 の整数です: ' + $('inRideAvg').value);
      return;
    }
    command.avg = avg;
  }
  const text = (command.offset_mm !== undefined ? 'オフセット ' + fmtNum(command.offset_mm, 2, 0, true) + ' mm' : '') +
    (command.avg !== undefined ? '、移動平均 ' + command.avg + ' 点' : '');
  if (!confirm('車高の設定を ' + text + '（' + how + '）にして ESP32 に保存しますか？')) return;
  link.send(command);
  logLine('車高設定の保存を要求しました: ' + text + '（' + how + '）');
}

// Spur gear: magnets and primary reduction ratio (optionally from the tooth counts).
$('btnGearCalc').onclick = () => {
  const spur = numberIn('inSpurTeeth');
  const pinion = numberIn('inPinionTeeth');
  if (!(spur > 0 && pinion > 0)) {
    logLine('一次減速比: スパーとピニオンの歯数を入力してください');
    return;
  }
  $('inGearRatio').value = fmtNum(spur / pinion, 4);
  logLine('一次減速比 = ' + spur + ' ÷ ' + pinion + ' = ' + fmtNum(spur / pinion, 4) + '（「保存」で ESP32 に保存）');
};
$('btnGearSet').onclick = () => {
  const ppr = numberIn('inGearPpr');
  const ratio = numberIn('inGearRatio');
  if (!(Number.isInteger(ppr) && ppr >= 1 && ppr <= 64)) {
    logLine('磁石の数は 1〜64 の整数です: ' + $('inGearPpr').value);
    return;
  }
  if (!(ratio >= 0.1 && ratio <= 100)) {
    logLine('一次減速比が範囲外です（0.1〜100）: ' + $('inGearRatio').value);
    return;
  }
  if (!confirm('磁石 ' + ppr + ' 個、一次減速比 ' + fmtNum(ratio, 4) + ' を ESP32 に保存しますか？')) return;
  link.send({ cmd: 'set_gear', ppr, ratio: Number(ratio.toFixed(6)) });
  logLine('回転数設定の保存を要求しました: 磁石 ' + ppr + ' 個、一次減速比 ' + fmtNum(ratio, 4));
};
window.addEventListener('beforeunload', (event) => {
  if (recorder.state === 'recording' || (recorder.state === 'stopped' && !recorder.exported)) {
    event.preventDefault();
    event.returnValue = '';
  }
});
$('selMode').onchange = (e) => { ui.mode = e.target.value; };
$('selWindow').onchange = (e) => { ui.windowS = Number(e.target.value); };
$('btnZoomIn').onclick = () => trajView.zoom(1.5);
$('btnZoomOut').onclick = () => trajView.zoom(1 / 1.5);
$('btnFit').onclick = () => { trajView.fit = true; };
$('btnTrajReset').onclick = () => {
  if (roadView()) {
    link.send({ cmd: 'reset_nav' });
    logLine('軌跡リセット: ESP32 のヨー角と軌跡原点のリセットを要求しました');
  } else {
    traj.reset();
    logLine('軌跡をリセットしました');
  }
};

loadScaling();
bindScalingInputs();
stats.reset();
link.setState('disconnected');
pollInfo();
setInterval(pollInfo, 2000);
requestAnimationFrame(frame);
