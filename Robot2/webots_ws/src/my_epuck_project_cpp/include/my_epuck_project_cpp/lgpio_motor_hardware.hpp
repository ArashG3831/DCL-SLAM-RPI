#pragma once

#include "my_epuck_project_cpp/lgpio_compat.hpp"
#include "my_epuck_project_cpp/quadrature_decoder.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace my_epuck_project_cpp {

struct LgpioTelemetrySnapshot {
  // GPIO alert records: left A/B, right A/B. Times use the monotonic
  // timestamp supplied by liblgpio, the same clock used for encoder ages.
  std::array<std::uint64_t, 4> raw_edge_events{};
  std::array<std::uint64_t, 4> raw_edge_timestamp_ns{};
  std::array<std::uint8_t, 4> raw_edge_level{};
  // Current input samples use GPIO_V2_LINE_GET_VALUES on the claimed request fd.
  // They are snapshots, not an edge counter; only observed level changes prove
  // at least one transition between adjacent samples.
  std::array<int, 4> gpio_live_read_result{};
  std::array<int, 4> gpio_live_read_errno{};
  std::array<std::uint64_t, 4> gpio_sampled_level_transitions{};
  std::array<std::uint64_t, 4> gpio_live_read_errors{};
  std::uint64_t gpio_live_sample_steady_ns{0};
  std::uint64_t flagged_gpio_reports{0};
  std::uint64_t invalid_gpio_levels{0};
  std::uint64_t unknown_gpio_reports{0};

  // Last software-requested output and liblgpio call status, indexed left/right.
  // This confirms API call results, not electrical pin voltage or motor current.
  std::array<double, 2> requested_signed_command{};
  std::array<double, 2> requested_duty_percent{};
  std::array<int, 2> in1_write_rc{};
  std::array<int, 2> in2_write_rc{};
  std::array<int, 2> pwm_write_rc{};
  std::array<std::uint64_t, 2> output_write_steady_ns{};
  std::array<std::uint64_t, 2> output_write_count{};
  std::array<std::uint64_t, 2> output_write_errors{};
};

class LgpioMotorHardware {
public:
  LgpioMotorHardware(QuadratureDecoder & left, QuadratureDecoder & right);
  ~LgpioMotorHardware();
  LgpioMotorHardware(const LgpioMotorHardware &) = delete;
  LgpioMotorHardware & operator=(const LgpioMotorHardware &) = delete;

  void set_motor(double logical_command, int motor_sign, int enable_gpio,
                 int in1_gpio, int in2_gpio);
  void stop_all();
  LgpioTelemetrySnapshot telemetry_snapshot();
  bool valid() const { return handle_ >= 0; }

private:
  struct Binding { QuadratureDecoder * decoder; char channel; int gpio; };
  static void samples_callback(int count, lgGpioAlertPtr alerts, void * userdata);
  void claim_encoder_input(int gpio);
  void claim_encoder_alert(int gpio);
  void claim_output(int gpio);

  int handle_{-1};
  std::array<int, 8> claimed_lines_{};
  std::size_t claimed_count_{0};
  Binding left_a_{}, left_b_{}, right_a_{}, right_b_{};

  std::array<std::atomic<std::uint64_t>, 4> raw_edge_events_{};
  std::array<std::atomic<std::uint64_t>, 4> raw_edge_timestamp_ns_{};
  std::array<std::atomic<std::uint8_t>, 4> raw_edge_level_{};
  std::array<std::atomic<int>, 4> last_sampled_gpio_level_{};
  std::array<std::atomic<std::uint64_t>, 4> gpio_sampled_level_transitions_{};
  std::array<std::atomic<std::uint64_t>, 4> gpio_live_read_errors_{};
  std::atomic<std::uint64_t> flagged_gpio_reports_{0};
  std::atomic<std::uint64_t> invalid_gpio_levels_{0};
  std::atomic<std::uint64_t> unknown_gpio_reports_{0};

  std::array<std::atomic<double>, 2> requested_signed_command_{};
  std::array<std::atomic<double>, 2> requested_duty_percent_{};
  std::array<std::atomic<int>, 2> in1_write_rc_{};
  std::array<std::atomic<int>, 2> in2_write_rc_{};
  std::array<std::atomic<int>, 2> pwm_write_rc_{};
  std::array<std::atomic<std::uint64_t>, 2> output_write_steady_ns_{};
  std::array<std::atomic<std::uint64_t>, 2> output_write_count_{};
  std::array<std::atomic<std::uint64_t>, 2> output_write_errors_{};
};

}  // namespace my_epuck_project_cpp
