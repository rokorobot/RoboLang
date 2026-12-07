/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Modified by RoboLang from Isaac OS applications/wbc_g1/real/main.cc at a4ab23f (v0.11.0): the teleop input is
 * replaced by a ROS 2 bridge on /cmd_vel behind a watchdog, the start-up enables itself after its hold, and
 * SIGINT/SIGTERM stop it.
 */

#include <CLI/CLI.hpp>
#include <array>
#include <cstddef>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include <cuda_runtime.h>
#include <holoscan/config/document.hpp>
#include <holoscan/config/io.hpp>
#include <holoscan/core/compile.hpp>
#include <holoscan/core/diagnostic.hpp>
#include <holoscan/core/errors.hpp>
#include <holoscan/core/managed_shutdown_signals.hpp>
#include <holoscan/core/run.hpp>
#include <holoscan/logger/logger.hpp>
#include <holoscan/params/config.hpp>
#include <holoscan/time/realtime_clock.hpp>
#include <csignal>
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <thread>

#include <holoscan/core/execution_context.hpp>
#include <holoscan/core/operator.hpp>
#include <holoscan/core/operator_spec.hpp>
#include <holoscan/core/sample.hpp>
#include <holoscan/core/temporal_contract.hpp>

#include "common/ros2_bridge/ros2_bridge.h"
#include "operators/agile_wbc/agile_wbc_op.h"
// Supplies ConfigCodec<HistoryTerm> for WbcParams::history_terms.
#include "operators/agile_wbc/history_term_config_codec.h"
#include "operators/g1_low_level/g1_low_level_joint_command_publisher.h"
#include "operators/g1_low_level/g1_low_level_joint_state_subscriber.h"
#include "operators/g1_low_level/mode_machine.h"
#include "operators/start_up/start_up_op.h"
#include "operators/start_up/start_up_params_config_codec.h"
#include "operators/teleop/teleop_params_config_codec.h"
#include "operators/teleop/teleop_twist_command_op.h"

namespace isaac::os {

namespace {

std::atomic<bool> g_stop{false};
extern "C" void on_signal(int) { g_stop = true; }

/// RoboLang's /cmd_vel watchdog (docs/evidence/isaac-backend-phase2.md, H30). The WBC takes the latest velocity at any
/// age (LatestWithin with an unlimited max_age), so if the program commanding it stops, the robot would keep walking.
/// This sits between the ROS 2 bridge and the WBC: at 50 Hz it passes on the latest command, and once none has arrived
/// for kQuietTicks periods it sends zero until one arrives again.
class CmdVelWatchdogOp final : public holoscan::Operator<> {
 public:
  static constexpr int kQuietTicks = 12;  // 12 x 20 ms: RoboLang publishes at 50 Hz, so 11 messages in a row lost
  static constexpr std::chrono::nanoseconds kPeriod{20'000'000};

  void setup(holoscan::OperatorSpec& spec) override {
    spec.input(in_twist, "in_twist").queue_depth(1U);
    spec.output(out_twist, "out_twist");
  }

  [[nodiscard]] holoscan::Contract contract() const override {
    holoscan::Contract contract;
    contract.trigger(holoscan::OnClock{.period = kPeriod});
    contract.input(in_twist, holoscan::LatestWithin{.max_age = std::chrono::nanoseconds::max()});
    contract.on_missing(in_twist, holoscan::SafeDefault{});
    return contract;
  }

  holoscan::expected<void, holoscan::Error> compute(holoscan::ExecutionContext& context) override {
    if (!in_twist.is_missing()) {
      auto selected = in_twist.receive();
      if (!selected) {
        return holoscan::make_unexpected(std::move(selected).error());
      }
      last_linear_ = selected->data.linear;
      last_angular_ = selected->data.angular;
      quiet_ticks_ = 0;
      if (zeroed_) {
        HOLOSCAN_LOG_INFO("RoboLang: /cmd_vel is back; the watchdog passes it on again.");
        zeroed_ = false;
      }
    } else if (quiet_ticks_ < kQuietTicks) {
      ++quiet_ticks_;
    }
    auto now = context.clock().now();
    if (!now) {
      return holoscan::make_unexpected(std::move(now).error());
    }
    isaac::TwistCpuT twist;
    twist.linear = holoscan::schema::Vector3d{0.0F, 0.0F, 0.0F};
    twist.angular = holoscan::schema::Vector3d{0.0F, 0.0F, 0.0F};
    if (quiet_ticks_ < kQuietTicks) {
      twist.linear = last_linear_;
      twist.angular = last_angular_;
    } else if (!zeroed_) {
      HOLOSCAN_LOG_WARN("RoboLang: no /cmd_vel for {} ms; the watchdog sends zero velocity.",
                        kQuietTicks * 20);
      zeroed_ = true;
    }
    return out_twist.emit(std::move(twist), holoscan::EmitOptions{.capture_time = *now});
  }

  holoscan::Input<isaac::TwistCpuT> in_twist;
  holoscan::Output<isaac::TwistCpuT> out_twist;

 private:
  holoscan::schema::Vector3d last_linear_{0.0F, 0.0F, 0.0F};
  holoscan::schema::Vector3d last_angular_{0.0F, 0.0F, 0.0F};
  int quiet_ticks_{kQuietTicks};  // zero until the first command
  bool zeroed_{true};
};

/// Applies the command-line DDS domain to the loaded document, so every consumer of the
/// `unitree_g1_robot` section sees one value rather than a struct patched after binding.
holoscan::config::Document with_domain_override(const holoscan::config::Document& document,
                                                int domain_id) {
  return document.patched(holoscan::config::Edit::add(
      "/unitree_g1_robot/dds_domain_id", holoscan::config::ConfigValue::signed_integer(domain_id)));
}

struct Options {
  std::filesystem::path config_path;
  std::optional<int> domain_id;
  std::optional<std::size_t> message_count;
  bool gamepad{};
};

void parse_options(CLI::App& app, Options& options, int argc, char** argv) {
  app.add_option("--config-path", options.config_path, "Application YAML configuration")
      ->required();
  app.add_option("--domain-id", options.domain_id,
                 "Unitree DDS domain; overrides the configured value")
      ->check(CLI::NonNegativeNumber);
  app.add_option("--message-count", options.message_count, "Stop after this many messages")
      ->check(CLI::PositiveNumber);
  app.add_flag("--gamepad", options.gamepad, "Enable keyboard/gamepad velocity input");
  app.parse(argc, argv);
}

bool has_cuda_device() {
  int count = 0;
  return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

int run(const Options& options) {
  if (!has_cuda_device()) {
    std::cerr << "No CUDA device is available; the Unitree G1 WBC policy cannot run.\n";
    return 1;
  }

  // Parse operator parameters.
  auto loaded = holoscan::config_io::load(options.config_path, holoscan::config_io::Format::kYaml);
  const holoscan::config::Document application_config =
      options.domain_id ? with_domain_override(loaded, *options.domain_id) : std::move(loaded);
  // StartUpParams carries the waypoint routine itself, so the file named by `config_file` is
  // merged into the section and the path key removed before decoding.
  const auto startup_routine =
      holoscan::config_io::load(application_config.get<std::string>("/start_up/config_file"),
                                holoscan::config_io::Format::kYaml);
  const holoscan::config::Document config =
      application_config.patched(holoscan::config::Edit::remove("/start_up/config_file"))
          .patched(
              holoscan::config::Edit::merge_object("/start_up", startup_routine.root().to_value()));
  auto dds_params = holoscan::params::decode<ops::G1DdsParams>(config, "/unitree_g1_robot");
  auto wbc_params = holoscan::params::decode<ops::WbcParams>(config, "/gr00t_wbc");
  auto startup_params = holoscan::params::decode<ops::StartUpParams>(config, "/start_up");

  // The DDS operators size their motor arrays in start(), so their count must match the policy.
  if (wbc_params->sdk_joint_order.size() != static_cast<std::size_t>(dds_params->g1_num_motors)) {
    throw std::runtime_error("The WBC configuration lists " +
                             std::to_string(wbc_params->sdk_joint_order.size()) +
                             " joints but the Unitree G1 DDS configuration expects " +
                             std::to_string(dds_params->g1_num_motors) + ".");
  }

  // Instantiate operators.
  holoscan::Graph graph{"unitree-g1-wbc"};
  auto mode_machine = std::make_shared<ModeMachine>();
  auto subscriber = graph.op<ops::G1JointStateSubscriberOp>("joint_state_subscriber", mode_machine);
  auto wbc = graph.op<ops::AgileWbcOp>("agile_wbc", /*velocity_from_teleop=*/true);
  auto start_up = graph.op<ops::StartUpOp>("start_up", /*enable_signal_connected=*/false);
  auto publisher = graph.op<ops::G1JointCommandPublisherOp>("joint_command_publisher", mode_machine,
                                                            options.message_count.value_or(0U));

  // Set operator parameters.
  subscriber.set_params(dds_params);
  publisher.set_params(dds_params);
  wbc.set_params(std::move(wbc_params));
  start_up.set_params(std::move(startup_params));

  // Define graph connections.
  const holoscan::ConnectionOptions latest_sample{
      .queue_policy = holoscan::QueuePolicy::kDropOldest,
      .queue_depth = 1U,
  };
  graph.add_flow(subscriber->joint_state, wbc->joint_state);
  graph.add_flow(subscriber->imu, wbc->imu);
  // The startup ramp sits between the policy and the robot: it slews from the measured pose to
  // the routine's final pose before handing the joints over to the policy.
  graph.add_flow(subscriber->joint_state, start_up->joint_state, latest_sample);
  graph.add_flow(wbc->command, start_up->joint_command);
  graph.add_flow(start_up->command, publisher->command, latest_sample);

  // RoboLang (decision 0051, spec/isaac-backend-v0.1.md): the walking velocity comes from ROS 2. Joint states are read
  // by RoboLang from rt/lowstate directly (exporting them with to_ros2 stops the graph: kInvalidArgument).
  // The WBC reads its velocity by capture time, so the ROS 2 input carries one. A Twist has no header, so the bridge
  // stamps it on arrival in ROS time (since the epoch); the graph's clock must count the same time, or the WBC's
  // LatestWithin never selects it (the bridge's documentation).
  const holoscan::ClockKey clock = graph.add_clock<holoscan::RealtimeClock>(
      "clock", holoscan::RealtimeClock::Config{.use_time_since_epoch = true});
  graph.set_default_clock(clock);
  // The watchdog between the bridge and the WBC: zero velocity when /cmd_vel goes quiet (see CmdVelWatchdogOp).
  auto watchdog = graph.op<CmdVelWatchdogOp>("cmd_vel_watchdog");
  graph.add_flow(watchdog->out_twist, wbc->velocity_commands, latest_sample);
  isaac::os::ros2_bridge::Ros2Bridge<> bridge("wbc_g1_ros2_bridge");
  bridge.from_ros2<geometry_msgs::msg::Twist, isaac::TwistCpuT>(
      graph, watchdog->in_twist,
      {.port_name = "cmd_vel", .ros2_topic = "/cmd_vel", .capture_time_clock = clock});

  const holoscan::ExecutionPlan plan = holoscan::compile(graph);
  if (!plan.ok()) {
    HOLOSCAN_LOG_ERROR("Unable to compile the Unitree G1 WBC graph.");
    for (const holoscan::Diagnostic& diagnostic : plan.diagnostics()) {
      HOLOSCAN_LOG_ERROR("{}", holoscan::format_diagnostic(diagnostic, plan.graph()));
    }
    return 1;
  }
  HOLOSCAN_LOG_INFO("RoboLang: the graph compiled (plan.ok, {} diagnostics).", plan.diagnostics().size());
  bridge.start(plan.endpoint_catalog());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // ROS 2 discovery, as the reference app
  holoscan::RunSession session = holoscan::run_async(plan);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  while (!g_stop) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  session.request_stop();
  session.wait();
  bridge.stop();
  return 0;
}

}  // namespace
}  // namespace isaac::os

int main(int argc, char** argv) {
  // CLI11 keeps references to option values, so they must outlive the parser.
  isaac::os::Options options;
  CLI::App app{"Run the Unitree G1 whole-body control application with a ROS 2 bridge (RoboLang Isaac OS backend)"};
  try {
    isaac::os::parse_options(app, options, argc, argv);
    return isaac::os::run(options);
  } catch (const CLI::ParseError& error) {
    return app.exit(error);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
