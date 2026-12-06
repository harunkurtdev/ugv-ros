// See link.hpp. Mirrors ugv_base/ugv_base/hoverboard.py line for line where it can.

#include "ugv_hoverboard_hardware/link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ugv_hoverboard_hardware
{

namespace
{

uint16_t word_at(const uint8_t * buf, size_t i)
{
  return static_cast<uint16_t>(buf[2 * i] | (buf[2 * i + 1] << 8));
}

int16_t signed_at(const uint8_t * buf, size_t i)
{
  return static_cast<int16_t>(word_at(buf, i));
}

void put_word(std::vector<uint8_t> & out, uint16_t w)
{
  out.push_back(static_cast<uint8_t>(w & 0xFF));
  out.push_back(static_cast<uint8_t>(w >> 8));
}

Feedback decode(const uint8_t * buf, int n)
{
  Feedback fb;
  fb.layout = n;
  fb.cmd1 = signed_at(buf, 1);
  fb.cmd2 = signed_at(buf, 2);
  fb.speed = {signed_at(buf, 4), signed_at(buf, 3)};     // (left, right)
  int16_t bat, temp;
  if (n == kLenUpstream) {
    bat = signed_at(buf, 5);
    temp = signed_at(buf, 6);
  } else {
    fb.has_counts = true;
    fb.counts = {signed_at(buf, 6), signed_at(buf, 5)};
    if (n == kLenDriver) {
      fb.current = {signed_at(buf, 7) * 0.01, signed_at(buf, 8) * 0.01};
      bat = signed_at(buf, 9);
      temp = signed_at(buf, 10);
    } else {
      bat = signed_at(buf, 7);
      temp = signed_at(buf, 8);
    }
  }
  fb.battery_v = bat * 0.01;
  fb.temp_c = temp * 0.1;
  return fb;
}

const char * layout_name(int n)
{
  switch (n) {
    case kLenUpstream:
      return "upstream FOC, NO wheel counters: odometry integrates RPM and drifts";
    case kLenFork:
      return "hall wheel counters";
    default:
      return "wheel counters + DC current";
  }
}

}  // namespace

bool frame_valid(const uint8_t * buf, size_t len)
{
  const size_t words = len / 2;
  uint16_t x = 0;
  for (size_t i = 0; i + 1 < words; ++i) {
    x ^= word_at(buf, i);
  }
  return x == word_at(buf, words - 1);
}

std::array<uint8_t, 8> encode_command(int16_t steer, int16_t speed)
{
  const uint16_t s = static_cast<uint16_t>(steer);
  const uint16_t v = static_cast<uint16_t>(speed);
  const uint16_t c = static_cast<uint16_t>(kStartFrame ^ s ^ v);
  return {
    static_cast<uint8_t>(kStartFrame & 0xFF), static_cast<uint8_t>(kStartFrame >> 8),
    static_cast<uint8_t>(s & 0xFF), static_cast<uint8_t>(s >> 8),
    static_cast<uint8_t>(v & 0xFF), static_cast<uint8_t>(v >> 8),
    static_cast<uint8_t>(c & 0xFF), static_cast<uint8_t>(c >> 8)};
}

std::pair<int, int> mix_command(double cmd_l, double cmd_r, double speed_coeff, double steer_coeff)
{
  double big = std::max(std::fabs(cmd_l), std::fabs(cmd_r));
  if (big > kCmdLimit) {
    cmd_l *= kCmdLimit / big;
    cmd_r *= kCmdLimit / big;
  }
  double speed = (cmd_l + cmd_r) / (2.0 * speed_coeff);
  double steer = (cmd_l - cmd_r) / (2.0 * steer_coeff);
  big = std::max(std::fabs(speed), std::fabs(steer));
  if (big > kCmdLimit) {
    speed *= kCmdLimit / big;
    steer *= kCmdLimit / big;
  }
  return {static_cast<int>(std::lround(steer)), static_cast<int>(std::lround(speed))};
}

std::vector<uint8_t> encode_feedback(
  int layout, int16_t speed_l, int16_t speed_r, int16_t cnt_l, int16_t cnt_r,
  double battery_v, double temp_c, int16_t cmd1, int16_t cmd2)
{
  std::vector<uint16_t> words = {kStartFrame, static_cast<uint16_t>(cmd1),
    static_cast<uint16_t>(cmd2), static_cast<uint16_t>(speed_r), static_cast<uint16_t>(speed_l)};
  if (layout != kLenUpstream) {
    words.push_back(static_cast<uint16_t>(cnt_r));
    words.push_back(static_cast<uint16_t>(cnt_l));
    if (layout == kLenDriver) {
      words.push_back(0);
      words.push_back(0);
    }
  }
  words.push_back(static_cast<uint16_t>(std::lround(battery_v * 100)));
  words.push_back(static_cast<uint16_t>(std::lround(temp_c * 10)));
  words.push_back(0);   // cmdLed
  uint16_t x = 0;
  std::vector<uint8_t> out;
  for (uint16_t w : words) {
    x ^= w;
    put_word(out, w);
  }
  put_word(out, x);
  return out;
}

// ------------------------------------------------------------------ FrameParser
std::vector<Feedback> FrameParser::feed(const uint8_t * data, size_t n, double now)
{
  std::vector<Feedback> frames;
  if (!buf_.empty() && now - started_ > 0.02) {
    buf_.clear();     // stalled half-frame (26 bytes take 2.3 ms): hunt again
  }
  for (size_t i = 0; i < n; ++i) {
    Feedback fb;
    if (byte(data[i], now, fb)) {
      frames.push_back(fb);
    }
  }
  return frames;
}

std::string FrameParser::take_note()
{
  std::string note;
  note.swap(note_);
  return note;
}

bool FrameParser::byte(uint8_t b, double now, Feedback & out)
{
  if (buf_.empty()) {
    if (prev_ >= 0) {
      const uint16_t start = static_cast<uint16_t>((b << 8) | prev_);
      if (start == kStartFrame || start == kStartFrameImu) {
        buf_ = {static_cast<uint8_t>(prev_), b};
        is_imu_ = start == kStartFrameImu;
        started_ = now;
      }
    }
    prev_ = b;
    return false;
  }
  buf_.push_back(b);
  prev_ = b;
  if (is_imu_) {
    if (static_cast<int>(buf_.size()) >= kLenImu) {
      if (frame_valid(buf_.data(), kLenImu)) {
        ++imu_frames_;
      }
      buf_.clear();
    }
    return false;
  }
  return frame(out);
}

bool FrameParser::frame(Feedback & out)
{
  const int n = static_cast<int>(buf_.size());
  if (layout_) {
    if (n < layout_) {
      return false;
    }
    const bool ok = frame_valid(buf_.data(), n);
    if (ok) {
      out = decode(buf_.data(), n);
    } else {
      ++checksum_errors_;
    }
    buf_.clear();
    return ok;
  }
  // Probing: lock onto the size that validates twice in a row.
  if ((n == kLenUpstream || n == kLenFork || n == kLenDriver) && frame_valid(buf_.data(), n)) {
    buf_.clear();
    note_candidate(n);
    return false;
  }
  if (n >= kLenMax) {
    ++checksum_errors_;
    buf_.clear();
  }
  return false;
}

void FrameParser::note_candidate(int n)
{
  if (candidate_ != n) {
    candidate_ = n;
    candidate_run_ = 1;
    return;
  }
  if (++candidate_run_ >= 2) {
    layout_ = n;
    note_ = "locked onto " + std::to_string(n) + "-byte feedback (" + layout_name(n) + ")";
  }
}

// --------------------------------------------------------------- WheelSpeedLoop
double WheelSpeedLoop::update(double target, double measured, double dt)
{
  if (std::fabs(target) < g_.target_min) {
    u_ = integ_ = stall_ = wrong_ = 0.0;
    fault_ = Fault::kNone;
    sign_ = 0;
    moving_ = false;
    return 0.0;
  }
  const int sg = target > 0.0 ? 1 : -1;
  if (sg != sign_) {
    integ_ = stall_ = wrong_ = 0.0;
    sign_ = sg;
    moving_ = false;
  }
  if (fault_ != Fault::kNone) {
    u_ = 0.0;
    return 0.0;
  }
  const double e = target - measured;
  const double ff = g_.static_push * sg + g_.kff * target;
  const double trial = ff + g_.kp * e + integ_;
  if (std::fabs(trial) < g_.u_max || (e > 0.0) != (trial > 0.0)) {
    integ_ = std::clamp(integ_ + g_.ki * e * dt, -g_.i_max, g_.i_max);
  }
  // Unwind only the stiction push; a negative integral lets a rolling wheel crawl.
  if (measured * sg > std::fabs(target) && integ_ * sg > 0.0) {
    integ_ *= g_.over_decay;
  }
  if (!moving_ && measured * sg > g_.stall_rpm) {
    integ_ *= g_.breakaway_keep;
    moving_ = true;
  }
  double u = std::clamp(ff + g_.kp * e + integ_, -g_.u_max, g_.u_max);
  if (u * sg < 0.0) {
    u = 0.0;
  }
  u_ = u;
  const bool maxed = std::fabs(integ_) >= 0.99 * g_.i_max || std::fabs(u) >= 0.99 * g_.u_max;
  stall_ = (maxed && std::fabs(measured) < g_.stall_rpm) ? stall_ + dt : 0.0;
  wrong_ = (measured * sg < -g_.wrongway_rpm) ? wrong_ + dt : 0.0;
  if (stall_ > g_.stall_s || wrong_ > g_.wrongway_s) {
    fault_ = stall_ > g_.stall_s ? Fault::kStalled : Fault::kWrongWay;
    u_ = integ_ = 0.0;
  }
  return u_;
}

// ----------------------------------------------------------------- BatteryGuard
const char * to_string(Battery state)
{
  switch (state) {
    case Battery::kOk: return "ok";
    case Battery::kLow: return "low";
    case Battery::kCritical: return "critical";
    default: return "unknown";
  }
}

Battery BatteryGuard::target(double v) const
{
  if (v < s_.critical * s_.cells) {return Battery::kCritical;}
  if (state_ == Battery::kCritical) {
    return v > s_.recover * s_.cells ? Battery::kOk : Battery::kCritical;
  }
  if (v < s_.low * s_.cells) {return Battery::kLow;}
  if (state_ == Battery::kLow) {
    return v > s_.recover * s_.cells ? Battery::kOk : Battery::kLow;
  }
  return Battery::kOk;
}

bool BatteryGuard::update(double v, double now)
{
  if (!s_.protect || v < s_.cells * 2.5 || v > s_.cells * 4.5) {
    return false;
  }
  const double dt = last_ < 0.0 ? 0.0 : now - last_;
  last_ = now;
  if (state_ == Battery::kUnknown) {
    volts_ = v;
    state_ = pending_ = v < s_.critical * s_.cells ? Battery::kCritical :
      (v < s_.low * s_.cells ? Battery::kLow : Battery::kOk);
    return true;
  }
  volts_ += (v - volts_) * std::min(1.0, dt / s_.filter_s);
  const Battery want = target(volts_);
  if (want == state_) {
    pending_ = state_;
    return false;
  }
  if (want != pending_) {
    pending_ = want;
    pending_since_ = now;
    return false;
  }
  if (now - pending_since_ >= s_.confirm_s) {
    state_ = want;
    return true;
  }
  return false;
}

double BatteryGuard::speed_scale() const
{
  switch (state_) {
    case Battery::kLow: return s_.low_speed_scale;
    case Battery::kCritical: return 0.0;
    default: return 1.0;
  }
}

// ------------------------------------------------------------------------- Link
Link::Link(Port & port, const LinkSettings & settings)
: port_(port), s_(settings), loops_{WheelSpeedLoop(settings.gains),
    WheelSpeedLoop(settings.gains)}, battery_(settings.battery)
{
}

void Link::set_wheel_rpm(double left, double right, double now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  request_ = {left, right};
  request_time_ = now;
}

std::vector<std::string> Link::take_events()
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> out(events_.begin(), events_.end());
  events_.clear();
  return out;
}

void Link::event(std::string text)
{
  if (events_.size() >= 50) {
    events_.pop_front();
  }
  events_.push_back(std::move(text));
}

void Link::process(double now)
{
  uint8_t buf[512];
  std::vector<Feedback> frames;
  for (;;) {
    const long n = port_.read(buf, sizeof(buf));
    if (n < 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      event("serial read failed");
      break;
    }
    if (n == 0) {
      break;
    }
    auto got = parser_.feed(buf, static_cast<size_t>(n), now);
    frames.insert(frames.end(), got.begin(), got.end());
    if (n < static_cast<long>(sizeof(buf))) {
      break;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  std::string note = parser_.take_note();
  if (!note.empty()) {
    event(note);
  }
  for (const auto & fb : frames) {
    handle(fb, now);
  }
  watchdog(now);
  const bool is_connected = connected(now);
  if (is_connected != was_connected_) {
    was_connected_ = is_connected;
    event(is_connected ? "mainboard connected" :
      "mainboard feedback lost (power, wiring, baud?)");
  }
  if (last_sent_ < 0.0 || now - last_sent_ >= s_.cmd_period) {
    send(now);
  }
}

void Link::send_zeros()
{
  std::lock_guard<std::mutex> lock(mutex_);
  request_ = {0.0, 0.0};
  for (auto & loop : loops_) {
    loop.update(0.0, 0.0, 0.0);
  }
  const auto frame = command_bytes(true, false);
  for (int i = 0; i < 3; ++i) {   // the board must see zeros, not a timeout beep
    port_.write(frame.data(), frame.size());
  }
}

bool Link::connected(double now) const
{
  const double limit = std::max(s_.feedback_timeout, 4.0 * period_);
  return last_frame_ >= 0.0 && now - last_frame_ < limit;
}

double Link::lift(double rpm) const
{
  if (s_.min_rpm > 0.0 && rpm != 0.0 && std::fabs(rpm) < s_.min_rpm) {
    return std::copysign(s_.min_rpm, rpm);
  }
  return rpm;
}

void Link::watchdog(double now)
{
  const bool timed_out = request_time_ < 0.0 || now - request_time_ > s_.cmd_timeout;
  const double scale = battery_.speed_scale();
  for (int w = 0; w < 2; ++w) {
    target_[w] = lift((timed_out ? 0.0 : request_[w]) * scale);
  }
}

double Link::robot_sign(int w) const
{
  return (w == kLeft ? s_.invert_left : s_.invert_right) ? -1.0 : 1.0;
}

double Link::rpm_sign(int side) const
{
  if (side == kLeft) {
    return s_.mb_invert_left ? -1.0 : 1.0;
  }
  return s_.mb_invert_right ? 1.0 : -1.0;   // pwmr = -cmdR
}

int Link::tick_sign(int side) const
{
  // The firmware already negates odom_r, so both counters share the cmd sign.
  int sign = (side == kLeft ? s_.mb_invert_left : s_.mb_invert_right) ? -1 : 1;
  if (side == kLeft ? s_.counter_invert_left : s_.counter_invert_right) {
    sign = -sign;
  }
  return sign;
}

void Link::handle(const Feedback & fb, double now)
{
  const double dt = last_frame_ < 0.0 ? 0.0 : now - last_frame_;
  const bool learning = frames_ < 4;
  const bool gap = frames_ > 0 && !learning && dt > std::max(s_.restart_gap, 3.0 * period_);
  if (gap) {
    char text[96];
    std::snprintf(text, sizeof(text), "%.0f ms feedback gap: re-baselined the counters",
      dt * 1000.0);
    event(text);
    history_.clear();
  } else if (frames_ > 0) {
    period_ = learning ? dt : 0.9 * period_ + 0.1 * dt;
  }

  for (int w = 0; w < 2; ++w) {
    const int side = board_side(w);
    const double rs = robot_sign(w);
    rpm_[w] = rs * rpm_sign(side) * fb.speed[side];
    if (!fb.has_counts) {
      if (frames_ > 0 && !gap) {
        revs_[w] += rpm_[w] / 60.0 * dt;     // no counters: integrate (drifts)
      }
      continue;
    }
    const int cnt = fb.counts[side];
    if (frames_ > 0 && !gap) {
      int d = cnt - last_cnt_[w];
      const int wrap = s_.encoder_wrap;
      if (d > wrap / 2) {
        d -= wrap;
      } else if (d < -(wrap / 2)) {
        d += wrap;
      }
      revs_[w] += rs * tick_sign(side) * d / static_cast<double>(s_.ticks_per_rev);
    }
    last_cnt_[w] = cnt;
  }

  measure_speed(fb, now, dt);

  if (s_.speed_loop && frames_ > 0) {
    const double loop_dt = gap ? 0.0 : std::min(dt, 0.5);
    for (int w = 0; w < 2; ++w) {
      const Fault before = loops_[w].fault();
      loops_[w].update(target_[w], speed_[w], loop_dt);
      if (loops_[w].fault() != Fault::kNone && before == Fault::kNone) {
        char text[200];
        std::snprintf(text, sizeof(text),
          "%s wheel %s: output cut until the command returns to zero "
          "(target %.0f rpm, measured %.0f)", w == kLeft ? "LEFT" : "RIGHT",
          loops_[w].fault() == Fault::kStalled ?
          "STALLED (pushing at the limit, not turning)" :
          "turning AGAINST the command (sign error? see hw_check hoverboard)",
          target_[w], speed_[w]);
        event(text);
      }
    }
  }

  if (battery_.update(fb.battery_v, now)) {
    char text[160];
    const Battery st = battery_.state();
    std::snprintf(text, sizeof(text), "battery %s at %.2f V (%.2f V/cell)%s", to_string(st),
      battery_.volts(), battery_.volts() / s_.battery.cells,
      st == Battery::kLow ? " - speed limited" :
      st == Battery::kCritical ? " - WHEELS STOPPED, charge the battery" : "");
    event(text);
  }
  fb_ = fb;
  have_fb_ = true;
  last_frame_ = now;
  ++frames_;
}

void Link::measure_speed(const Feedback & fb, double now, double dt)
{
  if (!fb.has_counts) {
    speed_ = rpm_;
    return;
  }
  history_.emplace_back(now, revs_);
  while (history_.size() > 2 && now - history_[1].first >= s_.counter_window) {
    history_.pop_front();
  }
  const double span = now - history_.front().first;
  for (int w = 0; w < 2; ++w) {
    const double counted =
      span > 0.0 ? (revs_[w] - history_.front().second[w]) / span * 60.0 : 0.0;
    speed_[w] = std::fabs(rpm_[w]) < s_.slow_rpm ? counted : rpm_[w];
    const bool disagree = std::fabs(rpm_[w]) > 15.0 && counted * rpm_[w] < 0.0;
    mismatch_[w] = disagree ? mismatch_[w] + dt : 0.0;
    if (mismatch_[w] > 0.5 && !mismatch_told_[w]) {
      mismatch_told_[w] = true;
      const char * name = w == kLeft ? "left" : "right";
      event(std::string(w == kLeft ? "LEFT" : "RIGHT") +
        " wheel counter counts against its measured speed: flip "
        "hoverboard.mainboard.counter_invert_" + name + " (see hw_check hoverboard)");
    }
  }
}

std::array<uint8_t, 8> Link::command_bytes(bool zero, bool is_connected)
{
  std::array<double, 2> cmd_b{};
  for (int w = 0; w < 2; ++w) {
    double value = 0.0;
    if (!zero) {
      value = s_.speed_loop ? (is_connected ? loops_[w].output() : 0.0) :
        target_[w] * (1000.0 / s_.n_mot_max);
    }
    output_[w] = value;
    cmd_b[board_side(w)] = robot_sign(w) * value;
  }
  const auto [steer, speed] = mix_command(cmd_b[kLeft], cmd_b[kRight], s_.speed_coeff,
      s_.steer_coeff);
  return encode_command(static_cast<int16_t>(steer), static_cast<int16_t>(speed));
}

void Link::send(double now)
{
  const auto frame = command_bytes(false, connected(now));
  if (!port_.write(frame.data(), frame.size())) {
    event("serial write failed");
  }
  last_sent_ = now;
}

LinkState Link::state(double now) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  LinkState st;
  st.connected = connected(now);
  st.layout = parser_.layout();
  st.counters = have_fb_ && fb_.has_counts;
  st.rpm = rpm_;
  st.speed = speed_;
  st.revs = revs_;
  st.target_rpm = target_;
  st.output = output_;
  st.faults = {loops_[0].fault(), loops_[1].fault()};
  st.battery_v = have_fb_ ? fb_.battery_v : 0.0;
  st.battery_filtered = battery_.volts();
  st.battery_state = battery_.state();
  st.temp_c = have_fb_ ? fb_.temp_c : 0.0;
  st.frames = frames_;
  st.checksum_errors = parser_.checksum_errors();
  st.timed_out = request_time_ < 0.0 || now - request_time_ > s_.cmd_timeout;
  return st;
}

}  // namespace ugv_hoverboard_hardware
