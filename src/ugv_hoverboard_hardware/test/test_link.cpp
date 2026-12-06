// Same scenarios as ugv_base/test/test_hoverboard.py, against the C++ Link.

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "ugv_hoverboard_hardware/link.hpp"

using namespace ugv_hoverboard_hardware;  // NOLINT

namespace
{

// Behaves like the mainboard: decodes commands, mixes them, first-order motor per
// wheel, whole-rpm feedback that reads 0 below 5.3 rpm, every `period` seconds.
class FakeBoard : public Port
{
public:
  FakeBoard(int layout, bool vlt, double * clock)
  : layout_(layout), vlt_(vlt), clock_(clock) {}

  long read(uint8_t * buf, size_t len) override
  {
    advance();
    const size_t n = std::min(len, tx_.size());
    std::memcpy(buf, tx_.data(), n);
    tx_.erase(tx_.begin(), tx_.begin() + n);
    return static_cast<long>(n);
  }

  bool write(const uint8_t * buf, size_t len) override
  {
    rx_.insert(rx_.end(), buf, buf + len);
    while (rx_.size() >= 8) {
      if (!(rx_[0] == 0xCD && rx_[1] == 0xAB)) {
        rx_.erase(rx_.begin());
        continue;
      }
      if (frame_valid(rx_.data(), 8)) {
        steer = static_cast<int16_t>(rx_[2] | (rx_[3] << 8));
        speed = static_cast<int16_t>(rx_[4] | (rx_[5] << 8));
        ++commands;
        last_cmd_ = *clock_;
      }
      rx_.erase(rx_.begin(), rx_.begin() + 8);
    }
    return true;
  }

  double rpm[2] = {0.0, 0.0};
  double ticks[2] = {0.0, 0.0};
  int16_t steer = 0, speed = 0;
  int commands = 0;
  double battery_v = 38.0;
  double period = 0.01;
  int counter_sign[2] = {1, 1};

private:
  void advance()
  {
    if (t_ < 0.0) {t_ = *clock_; return;}
    while (*clock_ - t_ >= period) {
      t_ += period;
      step(period);
      const auto frame = encode_feedback(layout_, measured(0), static_cast<int16_t>(-measured(1)),
          cnt(0), cnt(1), battery_v, 25.0, steer, speed);
      tx_.insert(tx_.end(), frame.begin(), frame.end());
    }
  }
  void step(double dt)
  {
    double s = speed, st = steer;
    if (last_cmd_ < 0.0 || t_ - last_cmd_ > 0.8) {s = st = 0.0;}
    const double cmds[2] = {s + 0.5 * st, s - 0.5 * st};
    for (int w = 0; w < 2; ++w) {
      const double c = std::clamp(cmds[w], -1000.0, 1000.0);
      const double gain = w == 0 ? 0.8 : 0.72;    // right motor 10% weaker
      const double target = vlt_ ? std::copysign(std::max(0.0, std::fabs(c) - 40.0) * gain, c) : c;
      rpm[w] += (target - rpm[w]) * std::min(1.0, dt / 0.15);
      ticks[w] += rpm[w] / 60.0 * 90.0 * dt;
    }
  }
  int16_t measured(int w) const
  {
    return std::fabs(rpm[w]) < 5.3 ? 0 : static_cast<int16_t>(rpm[w]);
  }
  int16_t cnt(int w) const
  {
    const long t = static_cast<long>(std::floor(ticks[w] * counter_sign[w]));
    return static_cast<int16_t>(((t % 9000) + 9000) % 9000);
  }

  int layout_;
  bool vlt_;
  double * clock_;
  double t_ = -1.0;
  double last_cmd_ = -1.0;
  std::vector<uint8_t> rx_, tx_;
};

struct Rig
{
  explicit Rig(int layout = kLenUpstream, bool vlt = true, LinkSettings s = LinkSettings())
  : board(layout, vlt, &clock)
  {
    s.speed_loop = vlt;
    link = std::make_unique<Link>(board, s);
  }
  void run(double seconds, double left = NAN, double right = NAN)
  {
    for (int i = 0; i < std::lround(seconds / 0.005); ++i) {
      clock += 0.005;
      if (!std::isnan(left)) {link->set_wheel_rpm(left, right, clock);}
      link->process(clock);
    }
  }
  LinkState state() {return link->state(clock);}

  double clock = 100.0;
  FakeBoard board;
  std::unique_ptr<Link> link;
};

bool has_event(const std::vector<std::string> & events, const std::string & text)
{
  for (const auto & e : events) {
    if (e.find(text) != std::string::npos) {return true;}
  }
  return false;
}

}  // namespace

TEST(Protocol, CommandFrameMatchesTheFirmware)
{
  const auto f = encode_command(-200, 300);
  EXPECT_EQ(f[0], 0xCD);
  EXPECT_EQ(f[1], 0xAB);
  EXPECT_EQ(static_cast<int16_t>(f[2] | (f[3] << 8)), -200);
  EXPECT_EQ(static_cast<int16_t>(f[4] | (f[5] << 8)), 300);
  EXPECT_TRUE(frame_valid(f.data(), f.size()));
}

TEST(Protocol, MixerInvertsTheBoardMixerAndKeepsTheTurnWhenSaturated)
{
  auto [steer, speed] = mix_command(150, 50);
  EXPECT_NEAR(speed + 0.5 * steer, 150, 1);
  EXPECT_NEAR(speed - 0.5 * steer, 50, 1);
  std::tie(steer, speed) = mix_command(1500, 750);
  const double l = speed + 0.5 * steer, r = speed - 0.5 * steer;
  EXPECT_LE(std::max(std::fabs(l), std::fabs(r)), 1001);
  EXPECT_NEAR(l / r, 2.0, 0.02);
}

TEST(Protocol, ParserLocksOntoEveryLayout)
{
  for (int layout : {kLenUpstream, kLenFork, kLenDriver}) {
    FrameParser parser;
    std::vector<uint8_t> data = {0x00, 0x13};
    for (int i = 0; i < 4; ++i) {
      const auto f = encode_feedback(layout, 30, -30, 100, 200, 37.5);
      data.insert(data.end(), f.begin(), f.end());
    }
    const auto out = parser.feed(data.data(), data.size(), 0.0);
    EXPECT_EQ(parser.layout(), layout);
    ASSERT_FALSE(out.empty());
    EXPECT_EQ(out.back().speed[0], 30);
    EXPECT_EQ(out.back().speed[1], -30);
    EXPECT_NEAR(out.back().battery_v, 37.5, 1e-9);
    EXPECT_EQ(out.back().has_counts, layout != kLenUpstream);
    if (layout != kLenUpstream) {
      EXPECT_EQ(out.back().counts[0], 100);
      EXPECT_EQ(out.back().counts[1], 200);
    }
  }
}

TEST(Link, SpdBoardForwardIsPositiveAndCountsTravel)
{
  Rig rig(kLenFork, false);
  rig.run(2.0, 30, 30);
  const auto st = rig.state();
  EXPECT_TRUE(st.connected);
  EXPECT_TRUE(st.counters);
  EXPECT_NEAR(st.speed[0], 30, 1.5);
  EXPECT_NEAR(st.speed[1], 30, 1.5);
  EXPECT_GT(st.revs[0], 0.7);
  EXPECT_LT(st.revs[0], 1.0);
  EXPECT_GT(rig.board.rpm[1], 0.0);   // the board mirrors the right wheel; we undo it
}

TEST(Link, CounterWrapDoesNotJump)
{
  Rig rig(kLenFork, false);
  rig.board.ticks[0] = rig.board.ticks[1] = 8990.0;
  rig.run(1.0, 60, 60);
  EXPECT_GT(rig.state().revs[0], 0.0);
  EXPECT_LT(rig.state().revs[0], 1.0);
}

TEST(Link, UpstreamBoardClosesTheSpeedLoopDespiteAWeakWheel)
{
  Rig rig;
  rig.run(4.0, 40, 40);
  const auto st = rig.state();
  EXPECT_EQ(st.layout, kLenUpstream);
  EXPECT_NEAR(st.rpm[0], 40, 3);
  EXPECT_NEAR(st.rpm[1], 40, 3);
  EXPECT_GT(st.output[1], st.output[0]);
}

TEST(Link, CrawlInsideTheBlindSpotWithCounters)
{
  Rig rig(kLenFork, true);
  rig.run(3.0, 4, 4);
  const double start[2] = {rig.board.ticks[0], rig.board.ticks[1]};
  rig.run(3.0, 4, 4);
  for (int w = 0; w < 2; ++w) {
    EXPECT_NEAR((rig.board.ticks[w] - start[w]) / 90.0 / 3.0 * 60.0, 4.0, 1.5) << w;
  }
  EXPECT_EQ(rig.state().faults[0], Fault::kNone);
}

TEST(Link, MinRpmLiftsSmallTargets)
{
  LinkSettings s;
  s.min_rpm = 6.0;
  Rig rig(kLenUpstream, true, s);
  rig.run(0.5, 2, -3);
  EXPECT_EQ(rig.state().target_rpm[0], 6.0);
  EXPECT_EQ(rig.state().target_rpm[1], -6.0);
}

TEST(Link, StopsWhenRequestsStop)
{
  LinkSettings s;
  s.cmd_timeout = 0.3;
  Rig rig(kLenFork, false, s);
  rig.run(1.0, 30, 30);
  rig.run(1.0);
  EXPECT_TRUE(rig.state().timed_out);
  EXPECT_EQ(rig.board.speed, 0);
  EXPECT_LT(std::fabs(rig.board.rpm[0]), 1.0);
}

TEST(Link, SendsZerosBeforeFeedbackSoTheBoardArms)
{
  Rig rig;
  rig.board.period = 10.0;   // silent board
  rig.run(0.5, 50, 50);
  EXPECT_GE(rig.board.commands, 9);
  EXPECT_EQ(rig.board.speed, 0);
  EXPECT_EQ(rig.board.steer, 0);
  EXPECT_FALSE(rig.state().connected);
}

TEST(Link, BackwardCounterIsReported)
{
  Rig rig(kLenFork, false);
  rig.board.counter_sign[1] = -1;
  rig.run(2.0, 30, 30);
  EXPECT_TRUE(has_event(rig.link->take_events(), "RIGHT wheel counter counts against"));
}

TEST(Link, LowBatteryHalvesTheTargets)
{
  Rig rig(kLenFork, false);
  rig.board.battery_v = 35.0;
  rig.run(1.5, 40, 40);
  EXPECT_EQ(rig.state().battery_state, Battery::kLow);
  EXPECT_EQ(rig.state().target_rpm[0], 20.0);
}

TEST(SpeedLoop, LatchesAStalledWheelUntilTheTargetReturnsToZero)
{
  WheelSpeedLoop loop{LoopGains()};
  for (int i = 0; i < 300; ++i) {loop.update(30, 0, 0.01);}
  EXPECT_EQ(loop.fault(), Fault::kStalled);
  EXPECT_EQ(loop.update(30, 0, 0.01), 0.0);
  loop.update(0, 0, 0.01);
  EXPECT_EQ(loop.fault(), Fault::kNone);
}

TEST(SpeedLoop, CutsAWheelRunningTheWrongWay)
{
  WheelSpeedLoop loop{LoopGains()};
  for (int i = 0; i < 40; ++i) {loop.update(30, -20, 0.01);}
  EXPECT_EQ(loop.fault(), Fault::kWrongWay);
}

TEST(Battery, NeedsConfirmationAndRecoversOnlyWhenCharged)
{
  BatteryGuard guard{BatterySettings()};
  EXPECT_TRUE(guard.update(37.0, 0.0));
  double t = 0.0;
  for (int i = 0; i < 40; ++i) {guard.update(34.0, t += 0.1);}
  EXPECT_EQ(guard.state(), Battery::kOk);
  for (int i = 0; i < 400; ++i) {guard.update(34.0, t += 0.1);}
  EXPECT_EQ(guard.state(), Battery::kCritical);
  for (int i = 0; i < 400; ++i) {guard.update(36.0, t += 0.1);}
  EXPECT_EQ(guard.state(), Battery::kCritical);
  for (int i = 0; i < 400; ++i) {guard.update(39.0, t += 0.1);}
  EXPECT_EQ(guard.state(), Battery::kOk);
}
