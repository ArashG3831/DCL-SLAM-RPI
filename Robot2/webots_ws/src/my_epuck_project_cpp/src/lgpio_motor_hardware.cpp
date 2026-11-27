#include "my_epuck_project_cpp/lgpio_motor_hardware.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace my_epuck_project_cpp {

namespace {
constexpr int kRightPwm = 18, kRightIn1 = 23, kRightIn2 = 24;
constexpr int kRightA = 17, kRightB = 27;
constexpr int kLeftPwm = 13, kLeftIn1 = 5, kLeftIn2 = 6;
constexpr int kLeftA = 22, kLeftB = 26;
constexpr int kPwmHz = 1000;
constexpr int kMotorM1Sign = 1;
constexpr int kMotorM2Sign = -1;
}

LgpioMotorHardware::LgpioMotorHardware(QuadratureDecoder & left, QuadratureDecoder & right)
{
  for (auto & value : raw_edge_events_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : raw_edge_timestamp_ns_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : raw_edge_level_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : last_sampled_gpio_level_) {value.store(-1, std::memory_order_relaxed);}
  for (auto & value : gpio_sampled_level_transitions_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : gpio_live_read_errors_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : requested_signed_command_) {value.store(0.0, std::memory_order_relaxed);}
  for (auto & value : requested_duty_percent_) {value.store(0.0, std::memory_order_relaxed);}
  for (auto & value : in1_write_rc_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : in2_write_rc_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : pwm_write_rc_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : output_write_steady_ns_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : output_write_count_) {value.store(0, std::memory_order_relaxed);}
  for (auto & value : output_write_errors_) {value.store(0, std::memory_order_relaxed);}
  left_a_ = {&left, 'A', kLeftA}; left_b_ = {&left, 'B', kLeftB};
  right_a_ = {&right, 'A', kRightA}; right_b_ = {&right, 'B', kRightB};
  handle_ = lgGpiochipOpen(0);
  if (handle_ < 0) throw std::runtime_error("lgGpiochipOpen(0) failed");
  try {
    // Match Python's gpiozero construction order.  All four inputs are
    // claimed first, then their electrical levels are sampled, and only then
    // are edge alerts enabled.  The previous C++ order enabled alerts before
    // the initial phase was established, allowing startup events to be
    // decoded against state zero.
    claim_encoder_input(kLeftA); claim_encoder_input(kLeftB);
    claim_encoder_input(kRightA); claim_encoder_input(kRightB);
    const int left_a_level = lgGpioRead(handle_, kLeftA);
    const int left_b_level = lgGpioRead(handle_, kLeftB);
    const int right_a_level = lgGpioRead(handle_, kRightA);
    const int right_b_level = lgGpioRead(handle_, kRightB);
    if (left_a_level < 0 || left_b_level < 0 ||
        right_a_level < 0 || right_b_level < 0) {
      throw std::runtime_error("failed to read initial encoder levels");
    }
    // Match gpiozero's startup behavior: establish the four-bit phase before
    // counting events.  The initial electrical state is not wheel motion.
    left.initialize_state(static_cast<std::uint8_t>((left_a_level << 1) | left_b_level));
    right.initialize_state(static_cast<std::uint8_t>((right_a_level << 1) | right_b_level));

    // gpiozero/lgpio delivers all four encoder lines through one notification
    // stream.  Use lgGpioSetSamplesFunc rather than four independent callback
    // registrations so A/B events retain the kernel delivery order across
    // channels, exactly as the Python reference does.
    lgGpioSetSamplesFunc(&LgpioMotorHardware::samples_callback, this);
    claim_encoder_alert(kLeftA); claim_encoder_alert(kLeftB);
    claim_encoder_alert(kRightA); claim_encoder_alert(kRightB);
    claim_output(kLeftPwm); claim_output(kLeftIn1); claim_output(kLeftIn2);
    claim_output(kRightPwm); claim_output(kRightIn1); claim_output(kRightIn2);
    stop_all();
  } catch (...) {
    // The global samples callback carries this object's address; unregister it
    // before releasing GPIOs if construction fails part-way through.
    lgGpioSetSamplesFunc(nullptr, nullptr);
    stop_all();
    for (std::size_t i = 0; i < claimed_count_; ++i) lgGpioFree(handle_, claimed_lines_[i]);
    lgGpiochipClose(handle_); handle_ = -1; throw;
  }
}

void LgpioMotorHardware::claim_output(int gpio)
{
  if (lgGpioClaimOutput(handle_, 0, gpio, 0) < 0) throw std::runtime_error("failed to claim GPIO output");
  claimed_lines_[claimed_count_++] = gpio;
}

void LgpioMotorHardware::claim_encoder_input(int gpio)
{
  if (lgGpioClaimInput(handle_, LG_SET_PULL_UP, gpio) < 0) throw std::runtime_error("failed to claim encoder input");
  claimed_lines_[claimed_count_++] = gpio;
}

void LgpioMotorHardware::claim_encoder_alert(int gpio)
{
  // Preserve the pull-up bias used by Python's gpiozero LGPIO backend.
  if (lgGpioClaimAlert(handle_, LG_SET_PULL_UP, LG_BOTH_EDGES, gpio, -1) < 0) {
    throw std::runtime_error("failed to claim encoder alert");
  }
}

void LgpioMotorHardware::samples_callback(int count, lgGpioAlertPtr alerts, void * userdata)
{
  auto * hardware = static_cast<LgpioMotorHardware *>(userdata);
  for (int i = 0; i < count; ++i) {
    const auto & report = alerts[i].report;
    std::size_t index = 4;
    const Binding * binding = nullptr;
    if (report.gpio == hardware->left_a_.gpio) {index = 0; binding = &hardware->left_a_;}
    else if (report.gpio == hardware->left_b_.gpio) {index = 1; binding = &hardware->left_b_;}
    else if (report.gpio == hardware->right_a_.gpio) {index = 2; binding = &hardware->right_a_;}
    else if (report.gpio == hardware->right_b_.gpio) {index = 3; binding = &hardware->right_b_;}
    if (index == 4) {
      hardware->unknown_gpio_reports_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }

    hardware->raw_edge_events_[index].fetch_add(1, std::memory_order_relaxed);
    hardware->raw_edge_timestamp_ns_[index].store(report.timestamp, std::memory_order_relaxed);
    hardware->raw_edge_level_[index].store(report.level, std::memory_order_relaxed);
    if (report.flags != 0) {
      hardware->flagged_gpio_reports_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }
    if (report.level > 1) {
      hardware->invalid_gpio_levels_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }
    binding->decoder->process_edge(binding->channel, report.level, report.timestamp);
  }
}

void LgpioMotorHardware::set_motor(double logical_command, int motor_sign,
                                   int enable_gpio, int in1_gpio, int in2_gpio)
{
  const double command = std::clamp(logical_command, -1.0, 1.0) * motor_sign;
  int in1_rc = 0, in2_rc = 0, pwm_rc = 0;
  const float duty_percent = static_cast<float>(std::abs(command) * 100.0);
  if (command > 0.0) {
    in1_rc = lgGpioWrite(handle_, in1_gpio, 1);
    in2_rc = lgGpioWrite(handle_, in2_gpio, 0);
    pwm_rc = lgTxPwm(handle_, enable_gpio, kPwmHz, duty_percent, 0, 0);
  } else if (command < 0.0) {
    in1_rc = lgGpioWrite(handle_, in1_gpio, 0);
    in2_rc = lgGpioWrite(handle_, in2_gpio, 1);
    pwm_rc = lgTxPwm(handle_, enable_gpio, kPwmHz, duty_percent, 0, 0);
  } else {
    pwm_rc = lgTxPwm(handle_, enable_gpio, 0.0F, 0.0F, 0, 0);
    in1_rc = lgGpioWrite(handle_, in1_gpio, 0);
    in2_rc = lgGpioWrite(handle_, in2_gpio, 0);
  }

  const std::size_t index = enable_gpio == kLeftPwm ? 0 : 1;
  requested_signed_command_[index].store(command, std::memory_order_relaxed);
  requested_duty_percent_[index].store(command == 0.0 ? 0.0 : duty_percent, std::memory_order_relaxed);
  in1_write_rc_[index].store(in1_rc, std::memory_order_relaxed);
  in2_write_rc_[index].store(in2_rc, std::memory_order_relaxed);
  pwm_write_rc_[index].store(pwm_rc, std::memory_order_relaxed);
  output_write_steady_ns_[index].store(
    static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count()),
    std::memory_order_relaxed);
  output_write_count_[index].fetch_add(1, std::memory_order_relaxed);
  if (in1_rc < 0 || in2_rc < 0 || pwm_rc < 0) {
    output_write_errors_[index].fetch_add(1, std::memory_order_relaxed);
  }
}

LgpioTelemetrySnapshot LgpioMotorHardware::telemetry_snapshot()
{
  LgpioTelemetrySnapshot out;
  const int gpio_numbers[4] = {kLeftA, kLeftB, kRightA, kRightB};
  out.gpio_live_sample_steady_ns = static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
  for (std::size_t i = 0; i < 4; ++i) {
    errno = 0;
    const int sampled_level = lgGpioRead(handle_, gpio_numbers[i]);
    out.gpio_live_read_result[i] = sampled_level;
    out.gpio_live_read_errno[i] = errno;
    if (sampled_level < 0) {
      gpio_live_read_errors_[i].fetch_add(1, std::memory_order_relaxed);
    } else {
      const int previous = last_sampled_gpio_level_[i].exchange(
        sampled_level, std::memory_order_relaxed);
      if (previous >= 0 && previous != sampled_level) {
        gpio_sampled_level_transitions_[i].fetch_add(1, std::memory_order_relaxed);
      }
    }
    out.gpio_sampled_level_transitions[i] =
      gpio_sampled_level_transitions_[i].load(std::memory_order_relaxed);
    out.gpio_live_read_errors[i] =
      gpio_live_read_errors_[i].load(std::memory_order_relaxed);
    out.raw_edge_events[i] = raw_edge_events_[i].load(std::memory_order_relaxed);
    out.raw_edge_timestamp_ns[i] = raw_edge_timestamp_ns_[i].load(std::memory_order_relaxed);
    out.raw_edge_level[i] = raw_edge_level_[i].load(std::memory_order_relaxed);
  }
  out.flagged_gpio_reports = flagged_gpio_reports_.load(std::memory_order_relaxed);
  out.invalid_gpio_levels = invalid_gpio_levels_.load(std::memory_order_relaxed);
  out.unknown_gpio_reports = unknown_gpio_reports_.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < 2; ++i) {
    out.requested_signed_command[i] = requested_signed_command_[i].load(std::memory_order_relaxed);
    out.requested_duty_percent[i] = requested_duty_percent_[i].load(std::memory_order_relaxed);
    out.in1_write_rc[i] = in1_write_rc_[i].load(std::memory_order_relaxed);
    out.in2_write_rc[i] = in2_write_rc_[i].load(std::memory_order_relaxed);
    out.pwm_write_rc[i] = pwm_write_rc_[i].load(std::memory_order_relaxed);
    out.output_write_steady_ns[i] = output_write_steady_ns_[i].load(std::memory_order_relaxed);
    out.output_write_count[i] = output_write_count_[i].load(std::memory_order_relaxed);
    out.output_write_errors[i] = output_write_errors_[i].load(std::memory_order_relaxed);
  }
  return out;
}

void LgpioMotorHardware::stop_all()
{
  if (handle_ < 0) return;
  set_motor(0.0, kMotorM2Sign, kLeftPwm, kLeftIn1, kLeftIn2);
  set_motor(0.0, kMotorM1Sign, kRightPwm, kRightIn1, kRightIn2);
}

LgpioMotorHardware::~LgpioMotorHardware()
{
  if (handle_ < 0) return;
  lgGpioSetSamplesFunc(nullptr, nullptr);
  stop_all();
  for (std::size_t i = 0; i < claimed_count_; ++i) lgGpioFree(handle_, claimed_lines_[i]);
  lgGpiochipClose(handle_);
}

}  // namespace my_epuck_project_cpp
