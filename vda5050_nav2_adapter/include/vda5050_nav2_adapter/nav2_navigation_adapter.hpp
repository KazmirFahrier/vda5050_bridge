// Copyright 2026 vda5050_bridge contributors
// SPDX-License-Identifier: Apache-2.0
//
// NavigationPort implemented with Nav2's NavigateToPose action.

#ifndef VDA5050_NAV2_ADAPTER__NAV2_NAVIGATION_ADAPTER_HPP_
#define VDA5050_NAV2_ADAPTER__NAV2_NAVIGATION_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "vda5050_core/ports.hpp"

namespace vda5050_nav2_adapter
{

class Nav2NavigationAdapter : public vda5050_core::NavigationPort
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  /// Called exactly once per navigate_to(): success, or failure with a reason.
  using ResultCallback = std::function<void (bool success, const std::string & reason)>;
  /// Returns the robot's current (x, y) in the global frame, or nothing if it
  /// is not localised.
  using PositionProvider = std::function<std::optional<std::pair<double, double>>()>;

  /// `server_timeout`: how long the action server may be gone while a goal is
  /// open before the goal is reported as failed; see check_server().
  Nav2NavigationAdapter(
    rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name,
    const std::string & global_frame, ResultCallback on_result,
    PositionProvider current_position, std::chrono::steady_clock::duration server_timeout);

  void navigate_to(const vda5050_core::Node & target, const vda5050_core::Edge & via) override;
  void cancel() override;
  void pause() override;
  void resume() override;

  /// Whether the Nav2 action server can currently be reached.
  bool server_available() const {return client_->action_server_is_ready();}

  /// Call regularly. A Nav2 that dies takes the result of the open goal with
  /// it, and an action client is not told: without this check the vehicle
  /// would report "driving" for ever. It does not notice a Nav2 that is there
  /// but does nothing; that is what Nav2's own progress checker is for.
  void check_server(std::chrono::steady_clock::time_point now);

private:
  void send_goal();
  void cancel_goal(const GoalHandle::SharedPtr & handle);
  void finish(bool success, const std::string & reason);

  rclcpp_lifecycle::LifecycleNode & node_;
  std::string global_frame_;
  ResultCallback on_result_;
  PositionProvider current_position_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;

  std::optional<vda5050_core::Node> target_;
  std::optional<vda5050_core::NodePosition> previous_position_;
  GoalHandle::SharedPtr goal_handle_;
  bool goal_open_{false};  ///< A goal has been sent and neither ended nor been paused.

  std::chrono::steady_clock::duration server_timeout_;
  std::optional<std::chrono::steady_clock::time_point> server_missing_since_;
  /// The goal that was given up when the server disappeared.
  GoalHandle::SharedPtr abandoned_goal_;

  // Every goal sent gets a new generation number. Callbacks capture theirs, so
  // a result from a goal that was replaced or paused can never be mistaken for
  // the result of the live one, and a goal that Nav2 accepts after it was
  // cancelled or paused here is cancelled as soon as that becomes known.
  std::uint64_t generation_{0};
};

}  // namespace vda5050_nav2_adapter

#endif  // VDA5050_NAV2_ADAPTER__NAV2_NAVIGATION_ADAPTER_HPP_
