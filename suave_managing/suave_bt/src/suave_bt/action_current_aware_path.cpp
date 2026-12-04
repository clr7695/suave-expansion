// Copyright 2026 KAS Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "suave_bt/action_current_aware_path.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcl_interfaces/msg/parameter.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"

namespace suave_bt
{
using namespace std::placeholders;
using namespace std::chrono_literals;

CurrentAwarePath::CurrentAwarePath(
  const std::string & name, const BT::NodeConfig & conf)
: BT::SyncActionNode(name, conf)
{
  node_ = config().blackboard->get<std::shared_ptr<suave_bt::SuaveMission>>("node");
  diagnostics_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, std::bind(&CurrentAwarePath::diagnostics_cb, this, _1));
  set_params_cli_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
    "f_follow_pipeline_node/set_parameters");
}

void CurrentAwarePath::diagnostics_cb(
  diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg)
{
  std::optional<double> speed_mps;
  std::optional<double> direction;
  for (const auto & status : msg->status) {
    if (status.message != "QA status") {
      continue;
    }
    for (const auto & value : status.values) {
      if (value.key != "current_speed_mps" &&
        value.key != "ocean_current_speed_mps" &&
        value.key != "current_direction" &&
        value.key != "ocean_current_direction")
      {
        continue;
      }

      try {
        std::size_t parsed_characters = 0;
        const double parsed_value = std::stod(value.value, &parsed_characters);
        if (parsed_characters != value.value.size() || !std::isfinite(parsed_value)) {
          RCLCPP_WARN(node_->get_logger(), "Ignoring invalid ocean-current diagnostic");
          return;
        }
        if (value.key == "current_speed_mps" ||
          value.key == "ocean_current_speed_mps")
        {
          speed_mps = parsed_value;
        } else {
          direction = parsed_value;
        }
      } catch (const std::invalid_argument &) {
        RCLCPP_WARN(node_->get_logger(), "Ignoring invalid ocean-current diagnostic");
        return;
      } catch (const std::out_of_range &) {
        RCLCPP_WARN(node_->get_logger(), "Ignoring out-of-range ocean-current diagnostic");
        return;
      }
    }
  }

  if (speed_mps && direction && *speed_mps < 0.0) {
    RCLCPP_WARN(node_->get_logger(), "Ignoring negative ocean-current speed");
    return;
  }
  if (speed_mps && direction) {
    std::lock_guard<std::mutex> lock(current_mutex_);
    current_speed_mps_ = speed_mps;
    current_direction_ = direction;
    current_received_at_ = std::chrono::steady_clock::now();
  }
}

BT::NodeStatus CurrentAwarePath::tick()
{
  if (configured_) {
    return BT::NodeStatus::SUCCESS;
  }
  if (failed_) {
    return BT::NodeStatus::FAILURE;
  }

  std::optional<double> speed_mps;
  std::optional<double> direction;
  {
    std::lock_guard<std::mutex> lock(current_mutex_);
    speed_mps = current_speed_mps_;
    direction = current_direction_;
    if (
      current_received_at_ &&
      std::chrono::steady_clock::now() - *current_received_at_ >
      std::chrono::milliseconds(2500))
    {
      speed_mps.reset();
      direction.reset();
    }
  }

  bool adaptation_enabled = true;
  node_->get_parameter("current_adaptation_enabled", adaptation_enabled);
  if (!adaptation_enabled) {
    speed_mps = 0.0;
    direction = 0.0;
  }

  if (!speed_mps || !direction) {
    if (!warned_missing_current_) {
      RCLCPP_WARN(
        node_->get_logger(),
        "Ocean-current diagnostics are unavailable; leaving pipeline path unchanged");
      warned_missing_current_ = true;
    }
    speed_mps = 0.0;
    direction = 0.0;
  }

  if (!set_params_cli_->service_is_ready()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Pipeline follower parameter service is unavailable for current-aware path");
    failed_ = true;
    return BT::NodeStatus::FAILURE;
  }

  std::vector<rcl_interfaces::msg::Parameter> parameters(4);
  parameters[0].name = "current_aware_path";
  parameters[0].value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
  parameters[0].value.bool_value = adaptation_enabled && *speed_mps > 0.0;
  parameters[1].name = "current_speed_mps";
  parameters[1].value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  parameters[1].value.double_value =
    adaptation_enabled ? *speed_mps : 0.0;
  parameters[2].name = "current_direction";
  parameters[2].value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  parameters[2].value.double_value =
    adaptation_enabled ? *direction : 0.0;
  parameters[3].name = "current_aware_speed";
  parameters[3].value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
  parameters[3].value.bool_value = adaptation_enabled;

  auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  request->parameters = std::move(parameters);
  auto future = set_params_cli_->async_send_request(request);
  if (future.wait_for(1s) != std::future_status::ready) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Timed out configuring the pipeline follower's current-aware path");
    failed_ = true;
    return BT::NodeStatus::FAILURE;
  }

  const auto response = future.get();
  if (response->results.size() != request->parameters.size()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Pipeline follower returned an incomplete current-aware path parameter response");
    failed_ = true;
    return BT::NodeStatus::FAILURE;
  }
  for (const auto & result : response->results) {
    if (!result.successful) {
      RCLCPP_ERROR(
        node_->get_logger(), "Could not configure current-aware path: %s",
        result.reason.c_str());
      failed_ = true;
      return BT::NodeStatus::FAILURE;
    }
  }

  configured_ = true;
  if (!adaptation_enabled) {
    RCLCPP_INFO(
      node_->get_logger(),
      "Current adaptation disabled; using baseline pipeline path and setpoints");
    return BT::NodeStatus::SUCCESS;
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "Configured pipeline traversal using current speed %.3f m/s and bearing %.1f degrees",
    *speed_mps, *direction);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace suave_bt
