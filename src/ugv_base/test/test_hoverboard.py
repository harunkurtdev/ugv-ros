import math
import struct

import pytest

from ugv_base import hoverboard as hb
from ugv_base.config import DEFAULTS
from ugv_base.drivetrain import HoverboardDrivetrain, build_drivetrain


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _run(link, board, clock, seconds, step=0.005, rpm=None):
    for _ in range(int(round(seconds / step))):
        clock.t += step
        if rpm is not None:
            link.set_wheel_rpm(*rpm)
        link.process(clock.t)


def _pair(layout=hb.LEN_UPSTREAM, mode='vlt', **settings):
    clock = Clock()
    board = hb.FakeMainboard(layout=layout, mode=mode, clock=clock)
    s = hb.LinkSettings(speed_loop=(mode == 'vlt'), **settings)
    link = hb.HoverboardLink(board, s, clock=clock)
    return link, board, clock


# --- wire format ------------------------------------------------------------------------

def test_command_frame_matches_the_firmware_layout():
    frame = hb.encode_command(steer=-200, speed=300)
    start, steer, speed, check = struct.unpack('<HhhH', frame)
    assert (start, steer, speed) == (0xABCD, -200, 300)
    assert check == (0xABCD ^ (-200 & 0xFFFF) ^ 300)
    assert hb.frame_valid(frame)


@pytest.mark.parametrize('cmd_l, cmd_r', [(100, 100), (150, 50), (-80, 80), (0, 0)])
def test_mixer_inverts_the_mainboard_mixer(cmd_l, cmd_r):
    steer, speed = hb.mix_command(cmd_l, cmd_r)
    assert speed * 1.0 + steer * 0.5 == pytest.approx(cmd_l, abs=1)
    assert speed * 1.0 - steer * 0.5 == pytest.approx(cmd_r, abs=1)


def test_mixer_saturation_keeps_the_turn_ratio():
    steer, speed = hb.mix_command(1500.0, 750.0)
    cmd_l, cmd_r = speed + steer * 0.5, speed - steer * 0.5
    assert max(abs(cmd_l), abs(cmd_r)) <= 1000 + 1
    assert cmd_l / cmd_r == pytest.approx(2.0, rel=0.01)


@pytest.mark.parametrize('layout', hb.LAYOUTS)
def test_parser_probes_and_locks_every_layout(layout):
    parser = hb.FrameParser()
    frames = [hb.encode_feedback(layout, 30, -30, 100, 200, battery_v=37.5)
              for _ in range(4)]
    out = parser.feed(b'\x00\x13' + b''.join(frames))      # garbage first
    assert parser.layout == layout
    assert 'locked' in parser.locked_note
    assert len(out) >= 1                                    # probing frames are not acted on
    fb = out[-1]
    assert fb.speed == (30, -30)
    assert fb.battery_v == pytest.approx(37.5)
    assert fb.counts == (None if layout == hb.LEN_UPSTREAM else (100, 200))


def test_parser_counts_checksum_errors_and_skips_imu_frames():
    parser = hb.FrameParser(layout=hb.LEN_FORK)
    good = hb.encode_feedback(hb.LEN_FORK, 10, -10)
    bad = bytearray(good)
    bad[6] ^= 0xFF
    imu = struct.pack('<9H', 0xACDC, *([1] * 7), 0xACDC ^ 0 ^ 1)   # 7 ones xor to 1
    out = parser.feed(bytes(bad) + imu + good)
    assert len(out) == 1
    assert parser.checksum_errors == 1
    assert parser.imu_frames == 1


# --- link: signs, travel, timeouts -----------------------------------------------------

def test_spd_board_forward_is_positive_on_both_wheels_and_counts_travel():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd')
    _run(link, board, clock, 2.0, rpm=(30.0, 30.0))
    state = link.state()
    assert state.connected and state.layout == hb.LEN_FORK
    assert state.rpm[0] == pytest.approx(30, abs=1.5)
    assert state.rpm[1] == pytest.approx(30, abs=1.5)
    # ~1.7 s at speed out of 2 s: about 0.85 revolutions each, counted from hall ticks.
    assert 0.7 < state.revs[0] < 1.0 and 0.7 < state.revs[1] < 1.0
    # The board really is mirrored: what it measured on the right is negative.
    assert board.rpm[1] > 0


def test_turning_left_slows_the_left_wheel():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd')
    _run(link, board, clock, 1.5, rpm=(-20.0, 20.0))
    state = link.state()
    assert state.rpm[0] < -15 and state.rpm[1] > 15
    assert state.revs[0] < 0 < state.revs[1]


def test_counter_wrap_does_not_jump():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd')
    board.ticks = [8990.0, 8990.0]
    _run(link, board, clock, 1.0, rpm=(60.0, 60.0))
    revs = link.state().revs
    assert 0.0 < revs[0] < 1.0       # crossed 8999 -> 0 without a 100-turn jump


def test_upstream_board_closes_the_speed_loop_despite_a_weak_wheel():
    link, board, clock = _pair()                  # 18 B, VLT, right motor 10% weaker
    _run(link, board, clock, 4.0, rpm=(40.0, 40.0))
    state = link.state()
    assert state.layout == hb.LEN_UPSTREAM
    assert state.rpm[0] == pytest.approx(40, abs=3)
    assert state.rpm[1] == pytest.approx(40, abs=3)
    assert state.output[1] > state.output[0]      # the weak wheel needs more voltage
    assert state.revs[0] > 1.5                    # travel integrated from rpm


def test_swap_and_invert_map_robot_wheels_to_board_sides():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd', swap_wheels=True,
                               invert_right=True)
    _run(link, board, clock, 1.0, rpm=(20.0, 0.0))
    # Robot left -> board right; robot right is inverted but idle.
    assert abs(board.rpm[0]) < 1 and board.rpm[1] > 15
    assert link.state().rpm[0] > 15


def test_stops_when_requests_stop_and_board_goes_quiet():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd', cmd_timeout=0.3)
    _run(link, board, clock, 1.0, rpm=(30.0, 30.0))
    _run(link, board, clock, 1.0)                 # nobody calls set_wheel_rpm
    assert link.state().timed_out
    assert board.cmd == (0, 0)
    assert abs(board.rpm[0]) < 1


def test_commands_are_sent_even_before_feedback_so_the_board_can_arm():
    clock = Clock()
    board = hb.FakeMainboard(clock=clock, period=10.0)   # silent board
    link = hb.HoverboardLink(board, hb.LinkSettings(), clock=clock)
    _run(link, board, clock, 0.5, rpm=(50.0, 50.0))
    assert board.commands >= 9
    assert board.cmd == (0, 0)             # speed loop output stays 0 while disconnected
    assert not link.state().connected


def test_feedback_loss_is_reported():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd')
    _run(link, board, clock, 0.5)
    board.period = 100.0
    board._t = clock.t
    _run(link, board, clock, 1.0)
    events = list(link.events)
    assert 'mainboard connected' in events
    assert any('feedback lost' in e for e in events)


# --- speed loop cutouts ------------------------------------------------------------------

def test_speed_loop_latches_a_stalled_wheel_until_the_target_returns_to_zero():
    loop = hb.WheelSpeedLoop(hb.LoopGains())
    for _ in range(300):
        loop.update(30.0, 0.0, 0.01)             # wheel blocked
    assert loop.fault == hb.STALLED and loop.u == 0.0
    loop.update(30.0, 0.0, 0.01)
    assert loop.u == 0.0                         # still latched
    loop.update(0.0, 0.0, 0.01)
    assert loop.fault == 0


def test_speed_loop_cuts_a_wheel_running_the_wrong_way():
    loop = hb.WheelSpeedLoop(hb.LoopGains())
    for _ in range(40):
        loop.update(30.0, -20.0, 0.01)
    assert loop.fault == hb.WRONG_WAY


def test_speed_loop_never_drives_against_the_request():
    loop = hb.WheelSpeedLoop(hb.LoopGains())
    assert loop.update(10.0, 80.0, 0.01) >= 0.0


# --- battery -----------------------------------------------------------------------------

def test_battery_needs_confirmation_and_recovers_only_when_charged():
    guard = hb.BatteryGuard(hb.BatterySettings())
    assert guard.update(37.0, 0.0) == hb.OK
    t = 0.0
    for _ in range(40):                    # 4 s of sag: not long enough
        t += 0.1
        guard.update(34.0, t)
    assert guard.state == hb.OK
    for _ in range(400):
        t += 0.1
        guard.update(34.0, t)
    assert guard.state == hb.CRITICAL and guard.speed_scale() == 0.0
    for _ in range(400):                   # recovers to 36 V at rest: stays stopped
        t += 0.1
        guard.update(36.0, t)
    assert guard.state == hb.CRITICAL
    for _ in range(400):                   # charger
        t += 0.1
        guard.update(39.0, t)
    assert guard.state == hb.OK


def test_low_battery_halves_the_wheel_targets():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd')
    board.battery_v = 35.0                 # 3.5 V/cell: low from the first reading
    _run(link, board, clock, 1.5, rpm=(40.0, 40.0))
    state = link.state()
    assert state.battery_state == hb.LOW
    assert state.target_rpm == (20.0, 20.0)
    assert state.rpm[0] == pytest.approx(20, abs=1.5)


# --- drivetrain --------------------------------------------------------------------------

def _cfg(**overrides):
    cfg = dict(DEFAULTS)
    cfg.update({'backend': 'mock', 'drive': 'hoverboard', 'wheel_radius': 0.09615,
                'wheel_separation': 0.40})
    cfg.update(overrides)
    return cfg


def test_build_drivetrain_picks_the_hoverboard():
    dt = build_drivetrain(_cfg())
    try:
        assert isinstance(dt, HoverboardDrivetrain) and dt.velocity_control
    finally:
        dt.close()


def test_unknown_drive_rejected():
    with pytest.raises(ValueError):
        build_drivetrain(_cfg(drive='tank'))


def test_drivetrain_converts_metres_and_rpm():
    clock = Clock()
    board = hb.FakeMainboard(layout=hb.LEN_FORK, mode='spd', clock=clock)
    dt = HoverboardDrivetrain(_cfg(**{'hoverboard.speed_loop': False}), port=board,
                              start=False)
    dt.link.clock = clock
    speed = 0.3
    rpm = speed / (2 * math.pi * 0.09615) * 60
    dt.travel()                                  # baseline
    for _ in range(400):
        clock.t += 0.005
        dt.set_speed(speed, speed)
        dt.link.process(clock.t)
    left, right = dt.speeds()
    assert left == pytest.approx(speed, abs=0.02)
    assert board.rpm[0] == pytest.approx(rpm, abs=1.5)
    d_left, d_right = dt.travel()
    assert 0.45 < d_left < 0.6 and 0.45 < d_right < 0.6     # ~0.3 m/s for 2 s, minus spin-up
    assert dt.travel() == (0.0, 0.0)
    dt.close()
    assert board.closed and board.cmd == (0, 0)


# --- low speed: the board's RPM is blind below ~5 rpm -------------------------------------

def test_slow_wheel_is_measured_from_the_counters():
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='spd')
    _run(link, board, clock, 2.0, rpm=(3.0, 3.0))
    state = link.state()
    assert state.counters
    assert state.rpm == (0.0, 0.0)                 # what the board reports at 3 rpm
    assert state.speed[0] == pytest.approx(3.0, abs=1.0)
    assert state.speed[1] == pytest.approx(3.0, abs=1.0)


def test_closed_loop_holds_a_crawl_inside_the_blind_spot_with_counters():
    # VLT board with hall counters (upstream + ENABLE_ODOMETRY): the loop closes on
    # the counter rate, where the RPM alone would read 0 and wind the integral up.
    link, board, clock = _pair(layout=hb.LEN_FORK, mode='vlt')
    _run(link, board, clock, 3.0, rpm=(4.0, 4.0))
    start = list(board.ticks)
    _run(link, board, clock, 3.0, rpm=(4.0, 4.0))
    for w in range(2):
        crawl = (board.ticks[w] - start[w]) / 90.0 / 3.0 * 60.0
        assert crawl == pytest.approx(4.0, abs=1.5), w
    assert link.state().faults == (0, 0)


def test_min_rpm_lifts_small_targets_without_counters():
    link, board, clock = _pair(min_rpm=6.0)          # 18-byte board
    _run(link, board, clock, 0.5, rpm=(2.0, -3.0))
    assert link.state().target_rpm == (6.0, -6.0)
    _run(link, board, clock, 0.5, rpm=(0.0, 20.0))
    assert link.state().target_rpm == (0.0, 20.0)  # zero stays zero


def test_a_counter_counting_backwards_is_reported_and_fixed_by_counter_invert():
    clock = Clock()
    board = hb.FakeMainboard(layout=hb.LEN_FORK, mode='spd', clock=clock, counter_sign=(1, -1))
    link = hb.HoverboardLink(board, hb.LinkSettings(speed_loop=False), clock=clock)
    _run(link, board, clock, 2.0, rpm=(30.0, 30.0))
    assert any('RIGHT wheel counter counts against' in e for e in link.events)

    clock = Clock()
    board = hb.FakeMainboard(layout=hb.LEN_FORK, mode='spd', clock=clock, counter_sign=(1, -1))
    link = hb.HoverboardLink(board, hb.LinkSettings(speed_loop=False, counter_invert_right=True),
                             clock=clock)
    _run(link, board, clock, 2.0, rpm=(30.0, 30.0))
    assert not any('counts against' in e for e in link.events)
    assert link.state().revs[1] > 0.5
