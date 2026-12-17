// Copyright 2026 The Openbot Authors
#include <future>

#include "automanip/motion/servo/cartesian_servo.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace servo {
namespace {
using namespace std::chrono_literals;

class TestServo : public CartesianServo {
 public:
  bool Init() override { return true; }
  bool Update(const automsgs::msgs::geometry_msgs::Twist&,
              automsgs::msgs::sensor_msgs::JointState* output) override {
    output->add_position(1.0);
    return true;
  }
  void Stop() override {}
};

TEST(ServoWatchdog, TimeoutStopsOnceAndRequiresNewInput) {
  std::atomic<int> commands{0};
  std::atomic<int> stops{0};
  std::promise<void> stopped;
  std::promise<void> resumed;
  bool notified = false;
  CartesianServoNode node;
  node.SetServo(std::make_shared<TestServo>());
  node.SetCommandPublisher([&](const auto&) {
    ++commands;
    if (stops == 1 && !notified) {
      notified = true;
      resumed.set_value();
    }
  });
  node.SetWatchdog([] { return true; },
                   [&] {
                     if (++stops == 1) stopped.set_value();
                   });
  node.Start();
  node.SetCommand({});
  const auto result = stopped.get_future().wait_for(1s);
  EXPECT_EQ(result, std::future_status::ready);
  const int count = commands;
  EXPECT_GT(count, 0);
  std::this_thread::sleep_for(40ms);
  EXPECT_EQ(commands, count);
  EXPECT_EQ(stops, 1);
  node.SetCommand({});
  EXPECT_EQ(resumed.get_future().wait_for(1s), std::future_status::ready);
  node.Stop();
}

TEST(ServoWatchdog, MissingFeedbackDiscardsCommandEvenAfterRecovery) {
  std::atomic<bool> ready{false};
  std::atomic<int> commands{0};
  std::promise<void> stale;
  CartesianServoNode node;
  node.SetServo(std::make_shared<TestServo>());
  node.SetWatchdog([&] { return ready.load(); }, [] {});
  node.SetCommandPublisher([&](const auto&) { ++commands; });
  node.SetStatusPublisher([&](CartesianServoStatus status) {
    if (status == CartesianServoStatus::kStateStale) stale.set_value();
  });
  node.Start();
  node.SetCommand({});
  EXPECT_EQ(stale.get_future().wait_for(1s), std::future_status::ready);
  ready = true;
  std::this_thread::sleep_for(40ms);
  node.Stop();
  EXPECT_EQ(commands, 0);
}

}  // namespace
}  // namespace servo
}  // namespace automanip
