// Hoverboard mainboard link: protocol, wheel speed loop and battery guard.
//
// The C++ twin of ugv_base/ugv_base/hoverboard.py (same behaviour, same names);
// read that file's header for what the mainboard firmware does. No ROS here:
// HoverboardSystem (ros2_control) wraps it, and the tests drive it with a fake
// board.
//
//   O1 -> board  command   8 bytes  0xABCD  every cmd_period
//   board -> O1  feedback 18/22/26  0xABCD  every ~10 ms
//   board -> O1  IMU      18 bytes  0xACDC  (skipped)

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace ugv_hoverboard_hardware
{

constexpr uint16_t kStartFrame = 0xABCD;
constexpr uint16_t kStartFrameImu = 0xACDC;
constexpr int kLenUpstream = 18;   // no wheel counters
constexpr int kLenFork = 22;       // hall counters (ENABLE_ODOMETRY / hoverboard-robotics fork)
constexpr int kLenDriver = 26;     // counters + DC currents
constexpr int kLenImu = 18;
constexpr int kLenMax = kLenDriver;
constexpr int kCmdLimit = 1000;
constexpr int kLeft = 0;
constexpr int kRight = 1;

bool frame_valid(const uint8_t * buf, size_t len);
std::array<uint8_t, 8> encode_command(int16_t steer, int16_t speed);
// Board-frame wheel commands -> {steer, speed}, the pair scaled together so
// saturation slows the robot along its path instead of changing the turn.
std::pair<int, int> mix_command(
  double cmd_l, double cmd_r, double speed_coeff = 1.0, double steer_coeff = 0.5);
std::vector<uint8_t> encode_feedback(
  int layout, int16_t speed_l, int16_t speed_r, int16_t cnt_l = 0, int16_t cnt_r = 0,
  double battery_v = 36.0, double temp_c = 25.0, int16_t cmd1 = 0, int16_t cmd2 = 0);

struct Feedback
{
  int layout = 0;
  int16_t cmd1 = 0;                       // steer the board received
  int16_t cmd2 = 0;                       // speed the board received
  std::array<int16_t, 2> speed{};         // (left, right) board frame, board sign [rpm]
  bool has_counts = false;
  std::array<int16_t, 2> counts{};        // (left, right) raw 0..wrap-1
  std::array<double, 2> current{};
  double battery_v = 0.0;
  double temp_c = 0.0;
};

class FrameParser
{
public:
  explicit FrameParser(int layout = 0) : layout_(layout) {}
  std::vector<Feedback> feed(const uint8_t * data, size_t n, double now);
  int layout() const {return layout_;}
  uint32_t checksum_errors() const {return checksum_errors_;}
  uint32_t imu_frames() const {return imu_frames_;}
  // Set once, when the layout locks; empty afterwards.
  std::string take_note();

private:
  bool byte(uint8_t b, double now, Feedback & out);
  bool frame(Feedback & out);
  void note_candidate(int n);

  int layout_;
  std::vector<uint8_t> buf_;
  int prev_ = -1;
  bool is_imu_ = false;
  double started_ = 0.0;
  int candidate_ = 0;
  int candidate_run_ = 0;
  uint32_t checksum_errors_ = 0;
  uint32_t imu_frames_ = 0;
  std::string note_;
};

struct LoopGains
{
  double static_push = 60.0;     // breakaway push, board command units
  double kff = 1.0;              // per target rpm
  double kp = 2.0;               // per rpm error
  double ki = 8.0;               // per rpm*s
  double i_max = 300.0;
  double u_max = 500.0;          // 50% of battery voltage
  double over_decay = 0.85;
  double breakaway_keep = 0.3;
  double target_min = 0.5;       // |rpm| below this is "stop"
  double stall_s = 1.5;
  double stall_rpm = 3.0;
  double wrongway_s = 0.3;
  double wrongway_rpm = 8.0;
};

enum class Fault { kNone = 0, kStalled = 1, kWrongWay = 2 };

// One wheel, for a board in VLT_MODE. Stall / wrong-way cutouts latch the
// output to zero until the target returns to zero.
class WheelSpeedLoop
{
public:
  explicit WheelSpeedLoop(const LoopGains & gains) : g_(gains) {}
  double update(double target, double measured, double dt);
  double output() const {return u_;}
  Fault fault() const {return fault_;}

private:
  LoopGains g_;
  double u_ = 0.0;
  double integ_ = 0.0;
  double stall_ = 0.0;
  double wrong_ = 0.0;
  int sign_ = 0;
  bool moving_ = false;
  Fault fault_ = Fault::kNone;
};

struct BatterySettings
{
  bool protect = true;
  int cells = 10;
  double low = 3.55;             // V/cell: limit speed
  double critical = 3.45;        // V/cell: stop (above the board's BAT_DEAD 3.37)
  double recover = 3.70;         // V/cell: back to ok
  double low_speed_scale = 0.5;
  double filter_s = 5.0;
  double confirm_s = 10.0;
};

enum class Battery { kUnknown, kOk, kLow, kCritical };
const char * to_string(Battery state);

class BatteryGuard
{
public:
  explicit BatteryGuard(const BatterySettings & s) : s_(s) {}
  // Returns true when the state changed.
  bool update(double volts, double now);
  Battery state() const {return state_;}
  double volts() const {return volts_;}
  double speed_scale() const;

private:
  Battery target(double v) const;
  BatterySettings s_;
  Battery state_ = Battery::kUnknown;
  Battery pending_ = Battery::kUnknown;
  double pending_since_ = 0.0;
  double volts_ = 0.0;
  double last_ = -1.0;
};

struct LinkSettings
{
  bool speed_loop = true;        // true: VLT_MODE board; false: SPD_MODE
  int ticks_per_rev = 90;
  int encoder_wrap = 9000;
  bool swap_wheels = false;
  bool invert_left = false;
  bool invert_right = false;
  bool mb_invert_left = false;
  bool mb_invert_right = false;
  bool counter_invert_left = false;
  bool counter_invert_right = false;
  double speed_coeff = 1.0;
  double steer_coeff = 0.5;
  double n_mot_max = 1000.0;
  double cmd_period = 0.05;
  double cmd_timeout = 1.0;
  double feedback_timeout = 0.5;
  double restart_gap = 0.2;
  double min_rpm = 0.0;
  double slow_rpm = 10.0;
  double counter_window = 0.25;
  LoopGains gains;
  BatterySettings battery;
};

struct LinkState
{
  bool connected = false;
  int layout = 0;
  bool counters = false;
  std::array<double, 2> rpm{};          // board's RPM, robot frame, forward positive
  std::array<double, 2> speed{};        // best wheel speed [rpm]
  std::array<double, 2> revs{};         // accumulated wheel revolutions
  std::array<double, 2> target_rpm{};
  std::array<double, 2> output{};
  std::array<Fault, 2> faults{Fault::kNone, Fault::kNone};
  double battery_v = 0.0;
  double battery_filtered = 0.0;
  Battery battery_state = Battery::kUnknown;
  double temp_c = 0.0;
  uint32_t frames = 0;
  uint32_t checksum_errors = 0;
  bool timed_out = true;
};

class Port
{
public:
  virtual ~Port() = default;
  // Non-blocking: returns the bytes read (0 if none), -1 on error.
  virtual long read(uint8_t * buf, size_t len) = 0;
  virtual bool write(const uint8_t * buf, size_t len) = 0;
};

// Owns the protocol state: parses feedback, runs the speed loop on every frame,
// sends the command every cmd_period. Robot frame throughout. process() does one
// step; set_wheel_rpm()/state()/take_events() are thread-safe.
class Link
{
public:
  Link(Port & port, const LinkSettings & settings);
  void set_wheel_rpm(double left, double right, double now);
  void process(double now);
  void send_zeros();
  LinkState state(double now) const;
  std::vector<std::string> take_events();

private:
  bool connected(double now) const;
  void watchdog(double now);
  double lift(double rpm) const;
  int board_side(int w) const {return s_.swap_wheels ? 1 - w : w;}
  double robot_sign(int w) const;
  double rpm_sign(int side) const;
  int tick_sign(int side) const;
  void handle(const Feedback & fb, double now);
  void measure_speed(const Feedback & fb, double now, double dt);
  std::array<uint8_t, 8> command_bytes(bool zero, bool is_connected);
  void send(double now);
  void event(std::string text);

  Port & port_;
  LinkSettings s_;
  FrameParser parser_;
  std::array<WheelSpeedLoop, 2> loops_;
  BatteryGuard battery_;
  mutable std::mutex mutex_;
  std::deque<std::string> events_;

  std::array<double, 2> request_{};
  double request_time_ = -1.0;
  std::array<double, 2> target_{};
  std::array<double, 2> rpm_{};
  std::array<double, 2> speed_{};
  std::array<double, 2> revs_{};
  std::array<int, 2> last_cnt_{};
  std::array<double, 2> output_{};
  std::deque<std::pair<double, std::array<double, 2>>> history_;
  std::array<double, 2> mismatch_{};
  std::array<bool, 2> mismatch_told_{};
  Feedback fb_;
  bool have_fb_ = false;
  uint32_t frames_ = 0;
  double last_frame_ = -1.0;
  double period_ = 0.01;
  double last_sent_ = -1.0;
  bool was_connected_ = false;
};

}  // namespace ugv_hoverboard_hardware
