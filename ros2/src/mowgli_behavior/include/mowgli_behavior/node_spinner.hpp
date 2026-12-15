// Copyright 2026 Mowgli Project
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <thread>

#include "rclcpp/rclcpp.hpp"

namespace mowgli_behavior
{

/// Spin the BT node on the calling thread and the helper node on a second one
/// until the context shuts down. Both executors have stopped and joined on return.
///
/// The helper node MUST keep its own thread: a BT tick blocks on service futures
/// of clients created on it (PreFlightCheck, Nav2Active, RecordArea), and the
/// tick runs on the BT node's only thread. Putting both nodes on one
/// single-threaded executor makes those futures time out, every time.
///
/// Conversely, a tick must never block on a future of a client created on the
/// BT node itself; that was already impossible under a MultiThreadedExecutor,
/// because every callback of this node shares its one MutuallyExclusive group.
/// Callbacks of one MutuallyExclusive group never ran in parallel anyway, so
/// this runs the same work the MultiThreadedExecutor ran, without its idle
/// workers re-building the wait set (~140 entities) after every callback: that
/// was most of this process's CPU. A Reentrant or additional callback
/// group on either node would NOT run in parallel here.
inline void spinBehaviorNodes(const rclcpp::Node::SharedPtr& bt_node,
                              const rclcpp::Node::SharedPtr& helper_node)
{
  rclcpp::ExecutorOptions options;
  options.context = bt_node->get_node_base_interface()->get_context();
  // Shut down before spinning began: an executor cannot even be built on an
  // invalid context (its guard condition throws), so leave cleanly instead.
  if (!options.context->is_valid())
  {
    return;
  }
  rclcpp::executors::SingleThreadedExecutor bt_executor(options);
  rclcpp::executors::SingleThreadedExecutor helper_executor(options);
  bt_executor.add_node(bt_node);
  helper_executor.add_node(helper_node);

  std::thread helper_thread(
      [&helper_executor]()
      {
        helper_executor.spin();
      });
  bt_executor.spin();
  // Returns only once the context is shut down, which also ends the helper's
  // spin (even one that has not started yet).
  helper_thread.join();
}

}  // namespace mowgli_behavior
