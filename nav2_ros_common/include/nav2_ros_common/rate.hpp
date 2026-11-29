// Copyright (c) 2026 Dexory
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

#ifndef NAV2_ROS_COMMON__RATE_HPP_
#define NAV2_ROS_COMMON__RATE_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "rclcpp/clock.hpp"
#include "rclcpp/rate.hpp"
#include "rclcpp/create_timer.hpp"

namespace nav2
{

/**
 * @brief Select the appropriate clock for rate-limiting or timers.
 *
 * When use_sim_time is true, returns the node's ROS clock (simulation time).
 * When use_sim_time is false, returns a steady (monotonic) clock to avoid
 * issues with system clock jumps (e.g. NTP corrections).
 *
 * @param node Any ROS node pointer or shared_ptr
 * @return The appropriate clock
 */
template<typename NodeT>
rclcpp::Clock::SharedPtr selectSteadyOrSimClock(NodeT node)
{
  bool use_sim_time = false;
  auto params = node->get_node_parameters_interface();
  if (params->has_parameter("use_sim_time")) {
    use_sim_time = params->get_parameter("use_sim_time").as_bool();
  }
  if (use_sim_time) {
    return node->get_clock();
  }
  return std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
}

/**
 * @brief A sim-time-aware, interruptible rate for Nav2 loops.
 *
 * When use_sim_time is true, the rate is governed by the node's ROS clock
 * (simulation time). When use_sim_time is false, a steady (monotonic) clock
 * is used to avoid issues with system clock jumps (e.g. NTP corrections).
 *
 * A blocked sleep() can be woken from another thread with interrupt(). This matters
 * with simulation time: a sleep on the ROS clock only ends when a new /clock sample
 * arrives, so if the simulator stops publishing (e.g. during shutdown) the sleeping
 * loop would otherwise never observe a deactivation request.
 */
class Rate : public rclcpp::Rate
{
public:
  /**
   * @brief Construct a Rate from a node and frequency.
   * @param node Any ROS node pointer or shared_ptr (used to check use_sim_time and obtain clock)
   * @param rate Desired frequency in Hz
   */
  template<typename NodeT>
  explicit Rate(NodeT node, double rate)
  : Rate(selectSteadyOrSimClock(node), rate)
  {}

  /**
   * @brief Sleep until the next cycle, or until interrupt() is called
   * @return true if the full period was slept, false if the cycle was missed or interrupted
   */
  bool sleep() override
  {
    const rclcpp::Time now = clock_->now();
    rclcpp::Time next_interval = last_interval_ + period_;
    // Detect backwards time flow
    if (now < last_interval_) {
      next_interval = now + period_;
    }
    last_interval_ += period_;
    if (next_interval <= now) {
      // If an entire cycle was missed then reset next interval
      if (now > next_interval + period_) {
        last_interval_ = now + period_;
      }
      return false;
    }

    std::unique_lock<std::mutex> lock(cv_->mutex());
    if (interrupted_) {
      return false;
    }
    try {
      // Also returns early if the context is shut down
      cv_->wait_until(lock, next_interval, [this]() {return interrupted_;});
    } catch (const std::runtime_error &) {
      return false;
    }
    return !interrupted_ && clock_->now() >= next_interval;
  }

  /**
   * @brief Restart the cycle from the current time
   */
  void reset() override
  {
    last_interval_ = clock_->now();
  }

  /**
   * @brief Wake a blocked sleep() and make all further sleeps return immediately.
   * Thread-safe; meant to be called when the loop owner is being deactivated.
   */
  void interrupt()
  {
    {
      std::lock_guard<std::mutex> lock(cv_->mutex());
      interrupted_ = true;
    }
    cv_->notify_one();
  }

private:
  Rate(const rclcpp::Clock::SharedPtr & clock, double rate)
  : rclcpp::Rate(rate, clock),
    clock_(clock),
    period_(rclcpp::Duration::from_seconds(1.0 / rate)),
    last_interval_(clock->now()),
    cv_(std::make_unique<rclcpp::ClockConditionalVariable>(clock))
  {}

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Duration period_;
  rclcpp::Time last_interval_;
  std::unique_ptr<rclcpp::ClockConditionalVariable> cv_;
  bool interrupted_{false};  // guarded by cv_->mutex()
};

}  // namespace nav2

#endif  // NAV2_ROS_COMMON__RATE_HPP_
