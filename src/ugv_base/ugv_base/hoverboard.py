"""Hoverboard mainboard over UART: protocol, wheel speed loop and battery guard.

Speaks the USART protocol of a hoverboard mainboard flashed with
hoverboard-firmware-hack-FOC (VARIANT_USART). The T3 Gemstone O1 sits where a
PC serial port (or an ESP32) would: it sends wheel setpoints, reads the
feedback, and turns it into robot-frame wheel speed and travel.

    O1 -> board  command   8 bytes  0xABCD  every cmd_period
    board -> O1  feedback 18/22/26  0xABCD  every ~10 ms
    board -> O1  IMU      18 bytes  0xACDC  gen2.x boards only (skipped)

Every frame is little-endian 16-bit words; the last word is the XOR of the others.

What the mainboard firmware does (and this module depends on):

* Command {start, steer, speed, checksum}: steer comes FIRST. The board mixes
      cmdL = speed * SPEED_COEFFICIENT + steer * STEER_COEFFICIENT
      cmdR = speed * SPEED_COEFFICIENT - steer * STEER_COEFFICIENT
  each clamped to +/-1000 (VARIANT_USART defaults: 1.0 and 0.5). This module
  solves the general form, so non-default coefficients still come out right.
* Units. EmanuelFeru's upstream defaults to VLT_MODE: the command is a motor
  VOLTAGE (1000 = full battery), so a fixed number gives a load-dependent
  speed. The hoverboard-robotics fork builds SPD_MODE: one unit is one RPM
  (N_MOT_MAX = 1000). speed_loop: true closes the loop here, per wheel, on the
  RPM the board reports (VLT_MODE); speed_loop: false sends RPM (SPD_MODE).
* The right motor is mirrored in software (pwmr = -cmdR), so going forward
  speedL_meas > 0 and speedR_meas < 0. Undone here, keeping the measured sign.
* Wheel counters count hall transitions (90 per turn), both increasing forward,
  wrapping modulo 9000 (100 turns). Upstream has them only when built with
  ENABLE_ODOMETRY (Inc/config.h, merged 2026-07, PR #599; 22-byte feedback,
  any control mode); the hoverboard-robotics fork always has them. Without
  them travel is the integral of the measured RPM, which drifts.
* The measured RPM is whole rpm only, and reads 0 below ~5 rpm (hall edges
  more than 125 ms apart, BLDC_controller z_maxCntRst). With counters, slow
  wheels are measured from the counters instead (see slow_rpm); without them,
  min_rpm lifts small non-zero targets above that blind spot.
* The board zeroes its command after 0.8 s without a valid frame and refuses
  to arm until it sees a command near zero. Hence a frame every cmd_period,
  zeros included, from the moment the link opens.

Which firmware is on the board decides the feedback size, and guessing wrong
makes every checksum fail. The parser probes 18, 22 and 26 bytes and locks
onto whichever validates twice in a row:
    18 B  upstream: no wheel counters
    22 B  hoverboard-robotics fork: wheel counters
    26 B  counters + two DC-link currents (hoverboard-driver's protocol.hpp)

Wiring: board GND <-> O1 GND, board TX -> O1 RX, board RX <- O1 TX. Never
connect the board's VCC (up to 15 V on some boards). The fork's USART2 (left
sensor cable) is 3.3 V and NOT 5 V tolerant; the O1 header is 3.3 V.

Pure logic (FrameParser, WheelSpeedLoop, BatteryGuard, HoverboardLink.process)
needs no ROS and no hardware; FakeMainboard stands in for the serial port in
tests and with backend: mock.
"""

from collections import deque
from dataclasses import dataclass, field
import math
import struct
import threading
import time

START_FRAME = 0xABCD
START_FRAME_IMU = 0xACDC
LEN_UPSTREAM = 18
LEN_FORK = 22
LEN_DRIVER = 26
LEN_IMU = 18
LEN_MAX = LEN_DRIVER
LAYOUTS = (LEN_UPSTREAM, LEN_FORK, LEN_DRIVER)
CMD_LIMIT = 1000
LEFT, RIGHT = 0, 1

LAYOUT_NAMES = {
    LEN_UPSTREAM: 'upstream FOC, NO wheel counters: odometry integrates RPM and drifts',
    LEN_FORK: 'hoverboard-robotics fork, wheel counters',
    LEN_DRIVER: 'wheel counters + DC current',
}


def _words(buf: bytes):
    return struct.unpack(f'<{len(buf) // 2}H', buf)


def _signed(word: int) -> int:
    return word - 0x10000 if word & 0x8000 else word


def frame_valid(buf: bytes) -> bool:
    words = _words(buf)
    x = 0
    for w in words[:-1]:
        x ^= w
    return x == words[-1]


def encode_command(steer: int, speed: int) -> bytes:
    steer &= 0xFFFF
    speed &= 0xFFFF
    return struct.pack('<4H', START_FRAME, steer, speed, START_FRAME ^ steer ^ speed)


def encode_feedback(layout: int, speed_l: int, speed_r: int, cnt_l: int = 0, cnt_r: int = 0,
                    battery_v: float = 36.0, temp_c: float = 25.0, cmd1: int = 0, cmd2: int = 0,
                    cur_l: float = 0.0, cur_r: float = 0.0) -> bytes:
    """Builds a feedback frame as the mainboard sends it (board frame, board units)."""
    words = [START_FRAME, cmd1, cmd2, speed_r, speed_l]
    if layout != LEN_UPSTREAM:
        words += [cnt_r, cnt_l]
        if layout == LEN_DRIVER:
            words += [round(cur_l * 100), round(cur_r * 100)]
    words += [round(battery_v * 100), round(temp_c * 10), 0]     # ..., cmdLed
    words = [w & 0xFFFF for w in words]
    x = 0
    for w in words:
        x ^= w
    return struct.pack(f'<{len(words) + 1}H', *words, x)


def mix_command(cmd_l: float, cmd_r: float, speed_coeff: float = 1.0, steer_coeff: float = 0.5):
    """Board-frame wheel commands -> (steer, speed) on the wire.

    The board clamps speed/steer, and then cmdL/cmdR, to +/-1000 each,
    independently, which changes the turn radius. The pair is scaled together
    at both stages instead, so saturation only ever slows the robot down along
    the path it was asked to follow.
    """
    big = max(abs(cmd_l), abs(cmd_r))
    if big > CMD_LIMIT:
        cmd_l, cmd_r = cmd_l * CMD_LIMIT / big, cmd_r * CMD_LIMIT / big
    speed = (cmd_l + cmd_r) / (2.0 * speed_coeff)
    steer = (cmd_l - cmd_r) / (2.0 * steer_coeff)
    big = max(abs(speed), abs(steer))
    if big > CMD_LIMIT:
        speed, steer = speed * CMD_LIMIT / big, steer * CMD_LIMIT / big
    return int(round(steer)), int(round(speed))


@dataclass
class Feedback:
    layout: int
    cmd1: int               # steer the board received, after its own filter
    cmd2: int               # speed the board received
    speed: tuple            # (left, right) board frame, board sign [rpm]
    counts: tuple = None    # (left, right) raw 0..wrap-1, None on upstream
    current: tuple = (0.0, 0.0)
    battery_v: float = 0.0
    temp_c: float = 0.0


class FrameParser:
    """Byte stream -> Feedback frames, with feedback-size probing."""

    FRAME_TIMEOUT = 0.02     # a 26-byte frame takes 2.3 ms at 115200

    def __init__(self, layout: int = 0):
        self.layout = layout          # 0 = probe
        self.checksum_errors = 0
        self.imu_frames = 0
        self._buf = bytearray()
        self._prev = None
        self._is_imu = False
        self._started = 0.0
        self._candidate = 0
        self._candidate_run = 0
        self.locked_note = None       # set once, when the layout locks

    def feed(self, data: bytes, now: float = 0.0):
        frames = []
        if self._buf and now - self._started > self.FRAME_TIMEOUT:
            self._buf.clear()         # stalled half-frame: hunt again
        for b in data:
            frame = self._byte(b, now)
            if frame is not None:
                frames.append(frame)
        return frames

    def _byte(self, b: int, now: float):
        if not self._buf:
            if self._prev is not None:
                start = (b << 8) | self._prev
                if start in (START_FRAME, START_FRAME_IMU):
                    self._buf += bytes((self._prev, b))
                    self._is_imu = start == START_FRAME_IMU
                    self._started = now
            self._prev = b
            return None
        self._buf.append(b)
        self._prev = b
        if self._is_imu:
            # Shares the stream; consumed whole so it is never mistaken for a start.
            if len(self._buf) >= LEN_IMU:
                if frame_valid(bytes(self._buf[:LEN_IMU])):
                    self.imu_frames += 1
                self._buf.clear()
            return None
        return self._frame()

    def _frame(self):
        n = len(self._buf)
        if self.layout:
            if n < self.layout:
                return None
            buf = bytes(self._buf)
            self._buf.clear()
            if frame_valid(buf):
                return _decode(buf)
            self.checksum_errors += 1
            return None
        # Probing. A longer frame validating at a shorter length is a 1-in-65536
        # accident, and frames seen while probing are never acted on.
        if n in LAYOUTS and frame_valid(bytes(self._buf)):
            self._buf.clear()
            self._note_candidate(n)
            return None
        if n >= LEN_MAX:
            self.checksum_errors += 1
            self._buf.clear()
        return None

    def _note_candidate(self, n: int):
        if self._candidate != n:
            self._candidate, self._candidate_run = n, 1
            return
        self._candidate_run += 1
        if self._candidate_run >= 2:
            self.layout = n
            self.locked_note = f'locked onto {n}-byte feedback ({LAYOUT_NAMES[n]})'


def _decode(buf: bytes) -> Feedback:
    w = [_signed(x) for x in _words(buf)]
    n = len(buf)
    fb = Feedback(layout=n, cmd1=w[1], cmd2=w[2], speed=(w[4], w[3]))
    if n == LEN_UPSTREAM:
        bat, temp = w[5], w[6]
    else:
        fb.counts = (w[6], w[5])
        if n == LEN_DRIVER:
            fb.current = (w[7] * 0.01, w[8] * 0.01)
            bat, temp = w[9], w[10]
        else:
            bat, temp = w[7], w[8]
    fb.battery_v = bat * 0.01
    fb.temp_c = temp * 0.1
    return fb


@dataclass
class LoopGains:
    """Per-wheel speed loop for a VLT_MODE board, in board command units.

    u = static*sign(target) + kff*target + kp*error + integral

    static/kff get the wheel moving at once; the integral finds whatever the
    load really needs. Tuned on the hoverboard robot (36 V pack, 19.2 cm hub-motor wheels).
    """
    static: float = 60.0           # breakaway push
    kff: float = 1.0               # per target rpm
    kp: float = 2.0                # per rpm error
    ki: float = 8.0                # per rpm*s
    i_max: float = 300.0
    u_max: float = 500.0           # 50% of battery voltage
    over_decay: float = 0.85       # integral factor per frame while over target
    breakaway_keep: float = 0.3    # integral kept when a stuck wheel starts
    target_min: float = 0.5        # |rpm| below this is "stop"
    stall_s: float = 1.5
    stall_rpm: float = 3.0
    wrongway_s: float = 0.3
    wrongway_rpm: float = 8.0


STALLED, WRONG_WAY = 1, 2


class WheelSpeedLoop:
    """One wheel. Two cutouts latch the output to zero until the target returns
    to zero (the base node sends that whenever /cmd_vel stops):
      stall     - pushing at the limit, wheel not turning, for stall_s
      wrong way - wheel turning against the target for wrongway_s: a sign error,
                  and a PI loop on a flipped sign runs away
    """

    def __init__(self, gains: LoopGains):
        self.g = gains
        self.u = 0.0
        self.fault = 0
        self._integ = 0.0
        self._stall = 0.0
        self._wrong = 0.0
        self._sign = 0
        self._moving = False

    def update(self, target: float, measured: float, dt: float) -> float:
        g = self.g
        if abs(target) < g.target_min:
            # Stop request: output off, and the only thing that clears a fault.
            self.u = self._integ = self._stall = self._wrong = 0.0
            self.fault = 0
            self._sign = 0
            self._moving = False
            return 0.0
        sg = 1 if target > 0.0 else -1
        if sg != self._sign:                  # new direction: start clean
            self._integ = self._stall = self._wrong = 0.0
            self._sign = sg
            self._moving = False
        if self.fault:
            self.u = 0.0
            return 0.0

        e = target - measured
        ff = g.static * sg + g.kff * target
        trial = ff + g.kp * e + self._integ
        # Anti-windup: no integration while saturated, unless the error pulls
        # the output back off the limit.
        if abs(trial) < g.u_max or (e > 0.0) != (trial > 0.0):
            self._integ = max(-g.i_max, min(g.i_max, self._integ + g.ki * e * dt))
        # Stiction: the push that breaks a wheel free is far more than the push
        # that keeps it rolling. Unwind that push fast once the wheel runs over...
        # (only the push: a negative integral is what lets a rolling wheel crawl
        # below the static feedforward, and decaying it would pin the speed up)
        if measured * sg > abs(target) and self._integ * sg > 0.0:
            self._integ *= g.over_decay
        # ...and drop most of it the moment it breaks free (once per command).
        if not self._moving and measured * sg > g.stall_rpm:
            self._integ *= g.breakaway_keep
            self._moving = True
        u = max(-g.u_max, min(g.u_max, ff + g.kp * e + self._integ))
        if u * sg < 0.0:
            u = 0.0                           # never drive against the request
        self.u = u

        maxed = abs(self._integ) >= 0.99 * g.i_max or abs(u) >= 0.99 * g.u_max
        self._stall = self._stall + dt if maxed and abs(measured) < g.stall_rpm else 0.0
        self._wrong = self._wrong + dt if measured * sg < -g.wrongway_rpm else 0.0
        if self._stall > g.stall_s or self._wrong > g.wrongway_s:
            self.fault = STALLED if self._stall > g.stall_s else WRONG_WAY
            self.u = self._integ = 0.0
        return self.u


@dataclass
class BatterySettings:
    protect: bool = True
    cells: int = 10                  # must match the mainboard's BAT_CELLS
    low: float = 3.55                # V/cell: limit speed
    critical: float = 3.45           # V/cell: stop the wheels (above BAT_DEAD 3.37)
    recover: float = 3.70            # V/cell: back to ok (charged)
    low_speed_scale: float = 0.5
    filter_s: float = 5.0            # low-pass time constant (sag under load)
    confirm_s: float = 10.0          # past a threshold this long


UNKNOWN, OK, LOW, CRITICAL = 'unknown', 'ok', 'low', 'critical'


class BatteryGuard:
    """Low-battery protection on the mainboard's own voltage reading.

    Going down needs the filtered voltage past the threshold for confirm_s, so
    one hard launch does not trip it. Coming back needs `recover`, well above
    both: a stopped pack recovers a volt by itself, and a robot that stops,
    recovers, drives, sags and stops again forever is worse than one that waits
    for the charger. Until the board reports a voltage the state is unknown and
    nothing is limited.
    """

    def __init__(self, s: BatterySettings):
        self.s = s
        self.state = UNKNOWN
        self.volts = 0.0               # filtered
        self._pending = UNKNOWN
        self._pending_since = 0.0
        self._last = None

    def _target(self, v):
        """Where the filtered voltage points: down one or two steps freely, up
        only past `recover`, and then straight to ok."""
        s = self.s
        if v < s.critical * s.cells:
            return CRITICAL
        if self.state == CRITICAL:
            return OK if v > s.recover * s.cells else CRITICAL
        if v < s.low * s.cells:
            return LOW
        if self.state == LOW:
            return OK if v > s.recover * s.cells else LOW
        return OK

    def update(self, v: float, now: float):
        """Returns the new state on a change, else None."""
        s = self.s
        if not s.protect or v < s.cells * 2.5 or v > s.cells * 4.5:
            return None
        dt = 0.0 if self._last is None else now - self._last
        self._last = now
        if self.state == UNKNOWN:      # first reading: start from it, no wait
            self.volts = v
            self.state = self._pending = (
                CRITICAL if v < s.critical * s.cells else LOW if v < s.low * s.cells else OK)
            return self.state
        self.volts += (v - self.volts) * min(1.0, dt / s.filter_s)
        want = self._target(self.volts)
        if want == self.state:
            self._pending = self.state
            return None
        if want != self._pending:
            self._pending, self._pending_since = want, now
            return None
        if now - self._pending_since >= s.confirm_s:
            self.state = want
            return want
        return None

    def speed_scale(self) -> float:
        return {LOW: self.s.low_speed_scale, CRITICAL: 0.0}.get(self.state, 1.0)


@dataclass
class LinkSettings:
    speed_loop: bool = True              # true: VLT_MODE board; false: SPD_MODE fork
    ticks_per_rev: int = 90              # 15 pole pairs x 6 hall states
    encoder_wrap: int = 9000
    swap_wheels: bool = False            # the board's left is the robot's right
    invert_left: bool = False            # robot wheel runs backwards (command and feedback)
    invert_right: bool = False
    mb_invert_left: bool = False         # the board's INVERT_L_DIRECTION
    mb_invert_right: bool = False        # the board's INVERT_R_DIRECTION
    speed_coeff: float = 1.0             # the board's SPEED_COEFFICIENT
    steer_coeff: float = 0.5             # the board's STEER_COEFFICIENT
    n_mot_max: float = 1000.0            # rpm that cmd 1000 means in SPD_MODE
    counter_invert_left: bool = False    # hall counter counts against the wheel
    counter_invert_right: bool = False
    min_rpm: float = 0.0                 # non-zero targets lifted to at least this; 0 = off
    slow_rpm: float = 10.0               # below this |rpm|, measure from the counters
    counter_window: float = 0.25         # [s] counter speed window
    cmd_period: float = 0.05
    cmd_timeout: float = 1.0             # no set_wheel_rpm this long -> stop
    feedback_timeout: float = 0.5        # "disconnected" after this much silence
    restart_gap: float = 0.2             # a gap this long may be a board reboot
    gains: LoopGains = field(default_factory=LoopGains)
    battery: BatterySettings = field(default_factory=BatterySettings)


@dataclass
class LinkState:
    connected: bool = False
    layout: int = 0
    rpm: tuple = (0.0, 0.0)              # board's RPM, robot frame, forward positive
    speed: tuple = (0.0, 0.0)            # best wheel speed [rpm]: counters when slow
    counters: bool = False               # the board sends wheel counters
    revs: tuple = (0.0, 0.0)             # accumulated wheel revolutions
    target_rpm: tuple = (0.0, 0.0)       # request after battery scaling
    output: tuple = (0.0, 0.0)           # what goes to the board, cmd units
    faults: tuple = (0, 0)
    battery_v: float = 0.0               # raw, from the board
    battery_filtered: float = 0.0
    battery_state: str = UNKNOWN
    temp_c: float = 0.0
    current: tuple = (0.0, 0.0)
    board_cmd: tuple = (0, 0)            # (steer, speed) the board says it received
    frames: int = 0
    checksum_errors: int = 0
    timed_out: bool = True


class HoverboardLink:
    """Owns the serial port: parses feedback, runs the speed loop on every
    frame, sends the command every cmd_period. Robot frame throughout: wheel 0
    is the robot's left, positive is forward for both wheels.

    process(now) does one step and is what the tests call; start() runs it in
    a background thread. set_wheel_rpm() / state() are thread-safe.
    """

    def __init__(self, port, settings: LinkSettings = None, clock=time.monotonic):
        self.port = port
        self.s = settings or LinkSettings()
        self.clock = clock
        self.parser = FrameParser()
        self.loops = [WheelSpeedLoop(self.s.gains) for _ in range(2)]
        self.battery = BatteryGuard(self.s.battery)
        self.events = deque(maxlen=50)   # log lines for the node
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()

        self._request = [0.0, 0.0]
        self._request_time = None
        self._target = [0.0, 0.0]
        self._rpm = [0.0, 0.0]
        self._speed = [0.0, 0.0]
        self._revs = [0.0, 0.0]
        self._history = deque()          # (time, revs) for the counter speed
        self._mismatch = [0.0, 0.0]
        self._mismatch_told = [False, False]
        self._last_cnt = [0, 0]
        self._output = [0.0, 0.0]
        self._fb = None
        self._frames = 0
        self._last_frame = None
        self._period = 0.01              # FOC nominal until measured
        self._last_sent = None
        self._was_connected = False

    # --- public, thread-safe -----------------------------------------------------
    def set_wheel_rpm(self, left: float, right: float):
        with self._lock:
            self._request = [float(left), float(right)]
            self._request_time = self.clock()

    def state(self) -> LinkState:
        with self._lock:
            return self._state()

    def start(self):
        self._send(self.clock())         # zeros, so the board can arm at once
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        with self._lock:
            self._request = [0.0, 0.0]
            self._output = [0.0, 0.0]
            for loop in self.loops:
                loop.update(0.0, 0.0, 0.0)
        try:
            for _ in range(3):           # the board must see zeros, not a timeout beep
                self.port.write(self._command_bytes(zero=True))
            self.port.close()
        except OSError:
            pass

    # --- the step ---------------------------------------------------------------------
    def process(self, now: float = None):
        now = self.clock() if now is None else now
        try:
            waiting = self.port.in_waiting
            data = self.port.read(waiting) if waiting else b''
        except OSError as e:
            self.events.append(f'serial read failed: {e}')
            data = b''
        frames = self.parser.feed(data, now)
        with self._lock:
            if self.parser.locked_note:
                self.events.append(self.parser.locked_note)
                self.parser.locked_note = None
            for fb in frames:
                self._handle(fb, now)
            self._watchdog(now)
            connected = self._connected(now)
            if connected != self._was_connected:
                self._was_connected = connected
                self.events.append('mainboard connected' if connected else
                                   'mainboard feedback lost (power, wiring, baud?)')
            if self._last_sent is None or now - self._last_sent >= self.s.cmd_period:
                self._send(now)

    def _run(self):
        while not self._stop.is_set():
            self.process()
            self._stop.wait(0.002)

    # --- internals (called with the lock held) ---------------------------------------
    def _connected(self, now):
        limit = max(self.s.feedback_timeout, 4.0 * self._period)
        return self._last_frame is not None and now - self._last_frame < limit

    def _watchdog(self, now):
        timed_out = (self._request_time is None or
                     now - self._request_time > self.s.cmd_timeout)
        request = [0.0, 0.0] if timed_out else self._request
        scale = self.battery.speed_scale()
        self._target = [self._lift(r * scale) for r in request]

    def _lift(self, rpm):
        floor = self.s.min_rpm
        if floor > 0.0 and 0.0 < abs(rpm) < floor:
            return math.copysign(floor, rpm)
        return rpm

    def _board_side(self, w):
        return 1 - w if self.s.swap_wheels else w

    def _robot_sign(self, w):
        return -1.0 if (self.s.invert_left if w == LEFT else self.s.invert_right) else 1.0

    def _rpm_sign(self, side):
        if side == LEFT:
            return -1.0 if self.s.mb_invert_left else 1.0
        return 1.0 if self.s.mb_invert_right else -1.0          # pwmr = -cmdR

    def _tick_sign(self, side):
        # The firmware already negates odom_r, so both counters share the cmd sign.
        if side == LEFT:
            sign = -1 if self.s.mb_invert_left else 1
            return -sign if self.s.counter_invert_left else sign
        sign = -1 if self.s.mb_invert_right else 1
        return -sign if self.s.counter_invert_right else sign

    def _handle(self, fb: Feedback, now: float):
        dt = 0.0 if self._last_frame is None else now - self._last_frame
        learning = self._frames < 4
        gap = (self._frames > 0 and not learning and
               dt > max(self.s.restart_gap, 3.0 * self._period))
        if gap:
            self.events.append(f'{dt * 1000:.0f} ms feedback gap: re-baselined the counters')
            self._history.clear()
        elif self._frames > 0:
            self._period = dt if learning else 0.9 * self._period + 0.1 * dt

        for w in range(2):
            side = self._board_side(w)
            rs = self._robot_sign(w)
            self._rpm[w] = rs * self._rpm_sign(side) * fb.speed[side]
            if fb.counts is None:
                # No counters on the wire: integrate the RPM (drifts).
                if self._frames > 0 and not gap:
                    self._revs[w] += self._rpm[w] / 60.0 * dt
                continue
            cnt = fb.counts[side]
            if self._frames > 0 and not gap:
                d = cnt - self._last_cnt[w]
                wrap = self.s.encoder_wrap
                if d > wrap // 2:
                    d -= wrap
                elif d < -(wrap // 2):
                    d += wrap
                self._revs[w] += rs * self._tick_sign(side) * d / self.s.ticks_per_rev
            self._last_cnt[w] = cnt

        self._measure_speed(fb, now, dt)

        if self.s.speed_loop and self._frames > 0:
            loop_dt = 0.0 if gap else min(dt, 0.5)
            for w in range(2):
                before = self.loops[w].fault
                self.loops[w].update(self._target[w], self._speed[w], loop_dt)
                if self.loops[w].fault and not before:
                    self.events.append(
                        f"{'LEFT' if w == LEFT else 'RIGHT'} wheel "
                        + ('STALLED (pushing at the limit, not turning)'
                           if self.loops[w].fault == STALLED else
                           'turning AGAINST the command (sign error? see hw_check hoverboard)')
                        + f': output cut until the command returns to zero '
                          f'(target {self._target[w]:.0f} rpm, measured {self._rpm[w]:.0f})')

        change = self.battery.update(fb.battery_v, now)
        if change is not None:
            note = {LOW: ' - speed limited', CRITICAL: ' - WHEELS STOPPED, charge the battery'}
            self.events.append(f'battery {change} at {self.battery.volts:.2f} V '
                               f'({self.battery.volts / self.s.battery.cells:.2f} V/cell)'
                               + note.get(change, ''))
        self._fb = fb
        self._last_frame = now
        self._frames += 1

    def _measure_speed(self, fb: Feedback, now: float, dt: float):
        """Best wheel speed: the board's RPM, or the counter rate when the wheel is
        slow enough for the RPM to be coarse or blind (0 below ~5 rpm)."""
        if fb.counts is None:
            self._speed = list(self._rpm)
            return
        self._history.append((now, tuple(self._revs)))
        while len(self._history) > 2 and now - self._history[1][0] >= self.s.counter_window:
            self._history.popleft()
        t0, revs0 = self._history[0]
        span = now - t0
        for w in range(2):
            counted = (self._revs[w] - revs0[w]) / span * 60.0 if span > 0.0 else 0.0
            self._speed[w] = counted if abs(self._rpm[w]) < self.s.slow_rpm else self._rpm[w]
            # The counter must agree with the RPM in sign when the wheel clearly turns.
            disagree = abs(self._rpm[w]) > 15.0 and counted * self._rpm[w] < 0.0
            self._mismatch[w] = self._mismatch[w] + dt if disagree else 0.0
            if self._mismatch[w] > 0.5 and not self._mismatch_told[w]:
                self._mismatch_told[w] = True
                name = 'left' if w == LEFT else 'right'
                self.events.append(
                    f'{name.upper()} wheel counter counts against its measured speed: '
                    f'flip hoverboard.mainboard.counter_invert_{name} (see hw_check hoverboard)')

    def _command_bytes(self, zero=False, connected=True):
        cmd_b = [0.0, 0.0]
        for w in range(2):
            if zero:
                value = 0.0
            elif self.s.speed_loop:
                value = self.loops[w].u if connected else 0.0
            else:
                value = self._target[w] * (1000.0 / self.s.n_mot_max)
            self._output[w] = value
            cmd_b[self._board_side(w)] = self._robot_sign(w) * value
        steer, speed = mix_command(cmd_b[LEFT], cmd_b[RIGHT],
                                   self.s.speed_coeff, self.s.steer_coeff)
        return encode_command(steer, speed)

    def _send(self, now):
        data = self._command_bytes(connected=self._connected(now))
        try:
            self.port.write(data)
        except OSError as e:
            self.events.append(f'serial write failed: {e}')
        self._last_sent = now

    def _state(self) -> LinkState:
        fb = self._fb
        now = self.clock()
        return LinkState(
            connected=self._connected(now),
            layout=self.parser.layout,
            rpm=tuple(self._rpm),
            speed=tuple(self._speed),
            counters=fb is not None and fb.counts is not None,
            revs=tuple(self._revs),
            target_rpm=tuple(self._target),
            output=tuple(self._output),
            faults=tuple(loop.fault for loop in self.loops),
            battery_v=fb.battery_v if fb else 0.0,
            battery_filtered=self.battery.volts,
            battery_state=self.battery.state,
            temp_c=fb.temp_c if fb else 0.0,
            current=fb.current if fb else (0.0, 0.0),
            board_cmd=(fb.cmd1, fb.cmd2) if fb else (0, 0),
            frames=self._frames,
            checksum_errors=self.parser.checksum_errors,
            timed_out=self._request_time is None or
            now - self._request_time > self.s.cmd_timeout,
        )


class FakeMainboard:
    """A serial-port stand-in that behaves like the mainboard: decodes commands,
    mixes them, runs a first-order motor per wheel and streams feedback frames
    at `period` of the given clock.

    mode 'vlt': the command is a voltage; the wheel needs `dead` units to move
                and then runs at `gain` rpm per unit (load-dependent in reality).
    mode 'spd': the command is rpm (N_MOT_MAX 1000).
    right_gain < 1 makes the right motor weaker, so the speed loop has work to do.
    """

    def __init__(self, layout=LEN_UPSTREAM, mode='vlt', clock=time.monotonic, period=0.01,
                 tau=0.15, dead=40.0, gain=0.8, right_gain=0.9, battery_v=38.0,
                 speed_coeff=1.0, steer_coeff=0.5, timeout=0.8, counter_sign=(1, 1)):
        self.layout = layout
        self.mode = mode
        self.clock = clock
        self.period = period
        self.tau = tau
        self.dead = dead
        self.gain = (gain, gain * right_gain)
        self.battery_v = battery_v
        self.speed_coeff = speed_coeff
        self.steer_coeff = steer_coeff
        self.timeout = timeout
        self.counter_sign = counter_sign
        self.rpm = [0.0, 0.0]           # board frame, forward positive
        self.ticks = [0.0, 0.0]
        self.cmd = (0, 0)               # (steer, speed)
        self.commands = 0
        self.closed = False
        self._rx = bytearray()
        self._tx = bytearray()
        self._last_cmd = None
        self._t = None

    @property
    def in_waiting(self):
        self._advance()
        return len(self._tx)

    def read(self, n=1):
        self._advance()
        out = bytes(self._tx[:n])
        del self._tx[:n]
        return out

    def write(self, data):
        self._rx += data
        while len(self._rx) >= 8:
            i = self._rx.find(struct.pack('<H', START_FRAME))
            if i < 0:
                self._rx.clear()
                break
            del self._rx[:i]
            if len(self._rx) < 8:
                break
            frame = bytes(self._rx[:8])
            del self._rx[:8]
            if frame_valid(frame):
                _, steer, speed, _ = struct.unpack('<HhhH', frame)
                self.cmd = (steer, speed)
                self.commands += 1
                self._last_cmd = self.clock()
        return len(data)

    def close(self):
        self.closed = True

    def _advance(self):
        now = self.clock()
        if self._t is None:
            self._t = now
            return
        while now - self._t >= self.period:
            self._t += self.period
            self._step(self.period)
            self._emit()

    def _step(self, dt):
        steer, speed = self.cmd
        if self._last_cmd is None or self._t - self._last_cmd > self.timeout:
            steer, speed = 0, 0
        cmds = [speed * self.speed_coeff + steer * self.steer_coeff,
                speed * self.speed_coeff - steer * self.steer_coeff]
        for w in range(2):
            c = max(-1000.0, min(1000.0, cmds[w]))
            if self.mode == 'spd':
                target = c
            else:
                target = math.copysign(max(0.0, abs(c) - self.dead) * self.gain[w], c)
            self.rpm[w] += (target - self.rpm[w]) * min(1.0, dt / self.tau)
            self.ticks[w] += self.rpm[w] / 60.0 * 90.0 * dt

    BLIND_RPM = 5.3        # hall edges > 125 ms apart: the board reports 0

    def _measured(self, w):
        rpm = self.rpm[w]
        return 0 if abs(rpm) < self.BLIND_RPM else int(rpm)     # whole rpm, like n_mot

    def _emit(self):
        speed_l, speed_r = self._measured(0), -self._measured(1)   # pwmr = -cmdR
        cnt = [int(math.floor(t * self.counter_sign[i])) % 9000 for i, t in enumerate(self.ticks)]
        self._tx += encode_feedback(self.layout, speed_l, speed_r, cnt[0], cnt[1],
                                    battery_v=self.battery_v, cmd1=self.cmd[0],
                                    cmd2=self.cmd[1])
