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

// spinBehaviorNodes: the executor arrangement of behavior_tree_node. A tick that
// blocks on a helper-node service future must see it complete, the BT node's
// callbacks must stay serialized, no reliable message may be lost behind a busy
// tick, and a shutdown must end both threads.

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

#include "mowgli_behavior/node_spinner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <gtest/gtest.h>

using namespace std::chrono_literals;

namespace
{

using Trigger = std_srvs::srv::Trigger;

class NodeSpinnerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    options.context(context);
    bt = std::make_shared<rclcpp::Node>("spinner_bt", options);
    helper = std::make_shared<rclcpp::Node>("spinner_helper", options);
    peer = std::make_shared<rclcpp::Node>("spinner_peer", options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    peer_executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    peer_executor->add_node(peer);
    peer_thread = std::thread(
        [this]()
        {
          peer_executor->spin();
        });
  }

  void TearDown() override
  {
    context->shutdown("test done");
    peer_thread.join();
    if (spin.valid())
    {
      spin.wait();
    }
  }

  void startSpinning()
  {
    spin = std::async(std::launch::async,
                      [this]()
                      {
                        mowgli_behavior::spinBehaviorNodes(bt, helper);
                      });
  }

  template <typename PredicateT>
  static bool waitFor(PredicateT predicate, std::chrono::milliseconds timeout = 10s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
      if (predicate())
      {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return predicate();
  }

  rclcpp::Context::SharedPtr context;
  rclcpp::NodeOptions options;
  rclcpp::Node::SharedPtr bt;
  rclcpp::Node::SharedPtr helper;
  rclcpp::Node::SharedPtr peer;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> peer_executor;
  std::thread peer_thread;
  std::future<void> spin;
};

TEST_F(NodeSpinnerTest, TickBlockingOnAHelperFutureCompletesWithoutLosingMessages)
{
  constexpr int kMessages = 8;
  auto service = peer->create_service<Trigger>("/spinner_probe",
                                               [](const Trigger::Request::SharedPtr,
                                                  Trigger::Response::SharedPtr response)
                                               {
                                                 std::this_thread::sleep_for(100ms);
                                                 response->success = true;
                                               });
  auto publisher = peer->create_publisher<std_msgs::msg::Int32>("/spinner_events", 10);

  std::mutex mutex;
  std::set<std::thread::id> threads;
  std::vector<int> received;
  std::atomic<bool> inside{false};
  std::atomic<bool> overlapped{false};
  std::atomic<int> blocked_ticks{0};
  std::atomic<int> completed{0};
  std::atomic<int> missed{0};
  auto enter = [&]()
  {
    overlapped = overlapped || inside.exchange(true);
    std::lock_guard<std::mutex> lock(mutex);
    threads.insert(std::this_thread::get_id());
  };

  auto events =
      bt->create_subscription<std_msgs::msg::Int32>("/spinner_events",
                                                    10,
                                                    [&](std_msgs::msg::Int32::ConstSharedPtr msg)
                                                    {
                                                      enter();
                                                      received.push_back(msg->data);
                                                      inside = false;
                                                    });
  rclcpp::Client<Trigger>::SharedPtr client;
  auto tick = bt->create_wall_timer(20ms,
                                    [&]()
                                    {
                                      enter();
                                      // Created from inside a tick, like the BT nodes do, then
                                      // polled like PreFlightCheck: the BT node's only thread is
                                      // blocked meanwhile.
                                      if (!client)
                                      {
                                        client = helper->create_client<Trigger>("/spinner_probe");
                                      }
                                      if (completed + missed < 3 && client->wait_for_service(5s))
                                      {
                                        ++blocked_ticks;
                                        auto future = client->async_send_request(
                                            std::make_shared<Trigger::Request>());
                                        const bool ready =
                                            future.wait_for(5s) == std::future_status::ready;
                                        ++(ready ? completed : missed);
                                      }
                                      inside = false;
                                    });

  startSpinning();
  ASSERT_TRUE(waitFor(
      [&]()
      {
        return publisher->get_subscription_count() == 1 && blocked_ticks > 0;
      }));
  for (int i = 0; i < kMessages; ++i)
  {
    std_msgs::msg::Int32 msg;
    msg.data = i;
    publisher->publish(msg);
  }
  ASSERT_TRUE(waitFor(
      [&]()
      {
        return completed + missed >= 3;
      },
      20s));
  EXPECT_EQ(missed, 0);
  std::this_thread::sleep_for(300ms);

  context->shutdown("spinner test");
  ASSERT_EQ(spin.wait_for(5s), std::future_status::ready);
  EXPECT_FALSE(overlapped);
  EXPECT_EQ(threads.size(), 1u);
  EXPECT_EQ(received, (std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7}));
}

TEST_F(NodeSpinnerTest, ShutdownBeforeSpinningReturns)
{
  context->shutdown("before spin");
  startSpinning();
  ASSERT_EQ(spin.wait_for(5s), std::future_status::ready);
  EXPECT_NO_THROW(spin.get());
}

TEST_F(NodeSpinnerTest, ShutdownWhileIdleReturns)
{
  startSpinning();
  EXPECT_EQ(spin.wait_for(200ms), std::future_status::timeout);
  context->shutdown("while idle");
  EXPECT_EQ(spin.wait_for(5s), std::future_status::ready);
}

}  // namespace
