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

#ifndef SUAVE_BT__ACTION_CURRENT_AWARE_PATH_HPP_
#define SUAVE_BT__ACTION_CURRENT_AWARE_PATH_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "suave_bt/suave_mission.hpp"

namespace suave_bt
{

class CurrentAwarePath : public BT::SyncActionNode
{
public:
  CurrentAwarePath(const std::string & name, const BT::NodeConfig & conf);

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {};
  }

private:
  void diagnostics_cb(
    diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg);

  std::shared_ptr<suave_bt::SuaveMission> node_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_params_cli_;
  std::mutex current_mutex_;
  std::optional<double> current_speed_mps_;
  std::optional<double> current_direction_;
  std::optional<std::chrono::steady_clock::time_point> current_received_at_;
  bool configured_{false};
  bool failed_{false};
  bool warned_missing_current_{false};
};

}  // namespace suave_bt

#endif  // SUAVE_BT__ACTION_CURRENT_AWARE_PATH_HPP_
