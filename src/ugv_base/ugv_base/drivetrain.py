"""Puts the motor + encoder hardware behind a single interface.

    dt = build_drivetrain(cfg)      # cfg: dict in config.DEFAULTS format
    dt.set_duty(left, right)        # -100..100
    dt.step(dt_s)                   # only does work in simulation
    dt.counts()                     # (left, right) cumulative encoder counts or None
    dt.close()

GpioDrivetrain drives the real hardware; SimDrivetrain (backend: mock) generates
encoder counts from a simple motor model. The layer above treats them the same.

HoverboardDrivetrain (drive: hoverboard) is speed-controlled instead: the
mainboard link closes the wheel loop itself, so it takes wheel speeds and
reports travel and measured speed directly:

    dt.velocity_control             # True
    dt.set_speed(left, right)       # [m/s], forward positive
    dt.travel()                     # (left, right) [m] since the last call
    dt.speeds()                     # (left, right) measured [m/s]
"""

import math

from ugv_base import hoverboard as hb
from ugv_base.encoder import EncoderReader, multiplier
from ugv_hal.gpio import open_chip, resolve_pin
from ugv_hal.pwm import open_pwm


class HBridgeMotor:
    """in_in_pwm: IN1/IN2 direction, PWM on the EN line (L298N, TB6612, ...)
    dir_pwm:   single DIR line + PWM (in2 unused)
    Without PWM (EN jumpered) the motor only runs at full speed / stop."""

    def __init__(self, in1, in2, pwm, mode='in_in_pwm', invert=False, brake=False):
        if mode not in ('in_in_pwm', 'dir_pwm'):
            raise ValueError(f"motor_driver must be in_in_pwm or dir_pwm, got: {mode!r}")
        if in1 is None or (mode == 'in_in_pwm' and in2 is None):
            raise ValueError(f'direction pins must be defined for {mode}')
        self._in1 = in1      # (request, offset)
        self._in2 = in2
        self._pwm = pwm
        self._mode = mode
        self._invert = invert
        self._brake = brake

    @staticmethod
    def _set(pin, value):
        if pin is not None:
            pin[0].set(pin[1], value)

    def drive(self, duty: float):
        if self._invert:
            duty = -duty
        if self._pwm is None:
            duty = math.copysign(100.0, duty) if abs(duty) >= 20.0 else 0.0
        forward, backward = duty > 0.0, duty < 0.0
        if self._mode == 'dir_pwm':
            self._set(self._in1, 1 if forward else 0)
        elif forward or backward:
            self._set(self._in1, 1 if forward else 0)
            self._set(self._in2, 1 if backward else 0)
        else:
            self._set(self._in1, 1 if self._brake else 0)
            self._set(self._in2, 1 if self._brake else 0)
        if self._pwm is not None:
            self._pwm.set_duty_percent(abs(duty))

    def close(self):
        self.drive(0.0)
        if self._pwm is not None:
            self._pwm.release()


class GpioDrivetrain:

    def __init__(self, cfg: dict, backend: str = 'gpiod'):
        self._chips = {}
        self._requests = []
        self.encoders = None
        self.motors = []

        pins = {key: resolve_pin(cfg[key], backend) for key in (
            'left.in1', 'left.in2', 'right.in1', 'right.in2',
            'left.enc_a', 'left.enc_b', 'right.enc_a', 'right.enc_b')}
        used = [p for p in pins.values() if p]
        if len(set(used)) != len(used):
            raise ValueError(f'the same GPIO line is used twice: {pins}')

        # Collect all outputs into a single request per chip.
        outputs = {}
        for side in ('left', 'right'):
            for key in ('in1', 'in2'):
                pin = pins[f'{side}.{key}']
                if pin:
                    outputs.setdefault(pin[0], []).append(pin[1])
        out_req = {}
        for chip_name, offsets in outputs.items():
            req = self._chip(chip_name, backend).request_outputs(offsets, consumer='ugv_base')
            self._requests.append(req)
            out_req[chip_name] = req

        def out_pin(key):
            pin = pins[key]
            return (out_req[pin[0]], pin[1]) if pin else None

        self.notes = []
        for side in ('left', 'right'):
            pwm = open_pwm(cfg[f'{side}.pwm'], cfg['pwm_period_ns'], backend)
            if pwm is not None and pwm.note:
                self.notes.append(f'{side}: {pwm.note}')
            self.motors.append(HBridgeMotor(
                out_pin(f'{side}.in1'), out_pin(f'{side}.in2'), pwm,
                mode=cfg['motor_driver'], invert=cfg[f'{side}.invert'],
                brake=cfg['brake_on_stop']))

        if cfg['encoder.mode'] != 'none':
            encoders = []
            for side in ('left', 'right'):
                a, b = pins[f'{side}.enc_a'], pins[f'{side}.enc_b']
                if a is None or b is None:
                    raise ValueError(f'{side} encoder pins (enc_a / enc_b) must be defined '
                                     "or encoder.mode set to none")
                encoders.append((a, b, cfg[f'{side}.enc_invert']))
            self.encoders = EncoderReader(
                lambda name: self._chip(name, backend), encoders,
                mode=cfg['encoder.mode'], bias=cfg['encoder.bias'])

    def _chip(self, name, backend):
        if name not in self._chips:
            self._chips[name] = open_chip(name, backend)
        return self._chips[name]

    def set_duty(self, left: float, right: float):
        self.motors[0].drive(left)
        self.motors[1].drive(right)

    def step(self, dt: float):
        pass

    def counts(self):
        return tuple(self.encoders.counts()) if self.encoders else None

    def encoder_errors(self):
        return tuple(self.encoders.errors()) if self.encoders else (0, 0)

    def close(self):
        for motor in self.motors:
            motor.close()
        if self.encoders:
            self.encoders.close()
        for req in self._requests:
            req.release()


class SimDrivetrain:
    """Hardware-free simulation: wheel speed follows the duty with a first-order
    response (tau), plus a small dead band and a left/right efficiency difference,
    so the PID actually has something to correct."""

    def __init__(self, cfg: dict, tau: float = 0.12, dead_duty: float = 8.0,
                 right_gain: float = 0.93):
        self._max_speed = cfg['max_wheel_speed']
        self._cpr = cfg['encoder.ppr'] * multiplier(cfg['encoder.mode']) or 1000.0
        self._radius = cfg['wheel_radius']
        self._tau = tau
        self._dead = dead_duty
        self._gains = (1.0, right_gain)
        self._duty = [0.0, 0.0]
        self._speed = [0.0, 0.0]
        self._pos = [0.0, 0.0]
        self.counts_per_rev = self._cpr

    def set_duty(self, left: float, right: float):
        self._duty = [left, right]

    def step(self, dt: float):
        for i in range(2):
            duty = self._duty[i]
            effective = 0.0 if abs(duty) < self._dead else duty
            target = effective / 100.0 * self._max_speed * self._gains[i]
            self._speed[i] += (target - self._speed[i]) * min(1.0, dt / self._tau)
            self._pos[i] += self._speed[i] * dt

    def counts(self):
        per_m = self._cpr / (2.0 * math.pi * self._radius)
        return int(self._pos[0] * per_m), int(self._pos[1] * per_m)

    def encoder_errors(self):
        return (0, 0)

    def close(self):
        pass


def link_settings(cfg: dict) -> hb.LinkSettings:
    p = 'hoverboard.'
    return hb.LinkSettings(
        speed_loop=bool(cfg[p + 'speed_loop']),
        ticks_per_rev=int(cfg[p + 'ticks_per_rev']),
        encoder_wrap=int(cfg[p + 'encoder_wrap']),
        swap_wheels=bool(cfg[p + 'swap_wheels']),
        invert_left=bool(cfg[p + 'invert_left']),
        invert_right=bool(cfg[p + 'invert_right']),
        mb_invert_left=bool(cfg[p + 'mainboard.invert_left']),
        mb_invert_right=bool(cfg[p + 'mainboard.invert_right']),
        speed_coeff=float(cfg[p + 'mainboard.speed_coeff']),
        steer_coeff=float(cfg[p + 'mainboard.steer_coeff']),
        n_mot_max=float(cfg[p + 'mainboard.n_mot_max']),
        counter_invert_left=bool(cfg[p + 'mainboard.counter_invert_left']),
        counter_invert_right=bool(cfg[p + 'mainboard.counter_invert_right']),
        min_rpm=float(cfg[p + 'min_rpm']),
        slow_rpm=float(cfg[p + 'slow_rpm']),
        cmd_period=float(cfg[p + 'cmd_period']),
        cmd_timeout=float(cfg[p + 'cmd_timeout']),
        gains=hb.LoopGains(**{k: float(cfg[f'{p}loop.{k}']) for k in (
            'static', 'kff', 'kp', 'ki', 'i_max', 'u_max')}),
        battery=hb.BatterySettings(
            protect=bool(cfg[p + 'battery.protect']),
            cells=int(cfg[p + 'battery.cells']),
            low=float(cfg[p + 'battery.low']),
            critical=float(cfg[p + 'battery.critical']),
            recover=float(cfg[p + 'battery.recover']),
            low_speed_scale=float(cfg[p + 'battery.low_speed_scale'])),
    )


def open_hoverboard_port(cfg: dict):
    if cfg['backend'] == 'mock':
        layout = int(cfg['hoverboard.mock_layout'])
        return hb.FakeMainboard(layout=layout, mode='vlt' if layout == hb.LEN_UPSTREAM else 'spd')
    import serial    # python3-serial; only needed on the robot
    return serial.Serial(cfg['hoverboard.port'], int(cfg['hoverboard.baudrate']), timeout=0,
                         write_timeout=0.1)


class HoverboardDrivetrain:
    """Hoverboard mainboard on a UART. Wheel speed control runs in the link
    (hoverboard.py), in its own thread, on every feedback frame."""

    velocity_control = True

    def __init__(self, cfg: dict, port=None, start: bool = True):
        self._radius = cfg['wheel_radius']
        if self._radius <= 0.0:
            raise ValueError('wheel_radius must be positive')
        self._max_speed = cfg['max_wheel_speed']
        settings = link_settings(cfg)
        if cfg['backend'] == 'mock' and port is None:
            # The fake board must match the mode the link expects.
            settings.speed_loop = int(cfg['hoverboard.mock_layout']) == hb.LEN_UPSTREAM
        self.link = hb.HoverboardLink(port or open_hoverboard_port(cfg), settings)
        self._last_revs = None
        self.notes = []
        if start:
            self.link.start()

    def _rpm(self, speed):
        return speed / (2.0 * math.pi * self._radius) * 60.0

    def _mps(self, rpm):
        return rpm / 60.0 * 2.0 * math.pi * self._radius

    def set_speed(self, left: float, right: float):
        self.link.set_wheel_rpm(self._rpm(left), self._rpm(right))

    def set_duty(self, left: float, right: float):
        """Duty-style interface for tools: percent of max_wheel_speed."""
        self.set_speed(left / 100.0 * self._max_speed, right / 100.0 * self._max_speed)

    def travel(self):
        revs = self.link.state().revs
        if self._last_revs is None:
            self._last_revs = revs
        delta = tuple((revs[i] - self._last_revs[i]) * 2.0 * math.pi * self._radius
                      for i in range(2))
        self._last_revs = revs
        return delta

    def speeds(self):
        rpm = self.link.state().speed
        return self._mps(rpm[0]), self._mps(rpm[1])

    def state(self) -> hb.LinkState:
        return self.link.state()

    def drain_events(self):
        events = []
        while self.link.events:
            events.append(self.link.events.popleft())
        return events

    def step(self, dt: float):
        pass

    def counts(self):
        return None

    def encoder_errors(self):
        return (0, 0)

    def close(self):
        self.link.close()


def build_drivetrain(cfg: dict):
    if cfg.get('drive', 'hbridge') == 'hoverboard':
        return HoverboardDrivetrain(cfg)
    if cfg.get('drive', 'hbridge') != 'hbridge':
        raise ValueError(f"drive must be hbridge or hoverboard, got: {cfg['drive']!r}")
    if cfg['backend'] == 'mock':
        return SimDrivetrain(cfg)
    return GpioDrivetrain(cfg, cfg['backend'])
