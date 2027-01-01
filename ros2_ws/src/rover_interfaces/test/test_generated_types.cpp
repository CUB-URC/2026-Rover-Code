// Check generated C++ types without ROS discovery or any device endpoints.
#include <gtest/gtest.h>

#include "rover_interfaces/action/execute_task.hpp"
#include "rover_interfaces/action/manipulate.hpp"
#include "rover_interfaces/msg/decision.hpp"
#include "rover_interfaces/msg/feedback.hpp"
#include "rover_interfaces/msg/intent.hpp"
#include "rover_interfaces/msg/mission_state.hpp"
#include "rover_interfaces/msg/observation.hpp"
#include "rover_interfaces/msg/task_evidence.hpp"

namespace msg = rover_interfaces::msg;
namespace action = rover_interfaces::action;

TEST(Contracts, DefaultMessagesDoNotClaimSuccess) {
  EXPECT_EQ(msg::Observation{}.quality, msg::Observation::INVALID);
  EXPECT_EQ(msg::Feedback{}.provenance, msg::Feedback::UNKNOWN);
  EXPECT_FALSE(msg::Feedback{}.valid);
  EXPECT_FALSE(msg::MissionState{}.arrival_verified);
  EXPECT_FALSE(msg::TaskEvidence{}.verified);
  EXPECT_EQ(msg::Decision{}.state, msg::Decision::BLOCKED);
  EXPECT_EQ(msg::Intent{}.permit_generation, 0u);
  EXPECT_EQ(action::ExecuteTask::Result{}.outcome, action::ExecuteTask::Result::BLOCKED);
  EXPECT_EQ(action::Manipulate::Result{}.outcome, action::Manipulate::Result::BLOCKED);
}

TEST(Contracts, ObservationKeepsIdentityAndUncertainty) {
  msg::Observation target;
  target.sequence = 1ULL << 40;
  target.header.frame_id = "fixture_optical";
  target.quality = msg::Observation::METRIC_POSITION;
  EXPECT_TRUE(target.estimate.empty());
  target.estimate.resize(1);
  target.estimate.front().pose.position.z = 2.0;
  target.estimate.front().covariance[14] = 0.0025;
  const auto copy = target;
  EXPECT_EQ(copy.sequence, 1ULL << 40);
  EXPECT_EQ(copy.header.frame_id, "fixture_optical");
  EXPECT_EQ(copy.quality, msg::Observation::METRIC_POSITION);
  EXPECT_NE(copy.quality, msg::Observation::METRIC_POSE);
  EXPECT_DOUBLE_EQ(copy.estimate.front().covariance[14], 0.0025);
}

TEST(Contracts, UninitializedBoundsAreUnknown) {
  EXPECT_FALSE(msg::Decision{}.source_age_known);
  EXPECT_FALSE(msg::Decision{}.coverage_age_known);
  EXPECT_FALSE(msg::Observation{}.pair_skew_known);
  EXPECT_FALSE(msg::Observation{}.clock_uncertainty_known);
  EXPECT_EQ(action::ExecuteTask::Goal{}.header.stamp.sec, 0);
  EXPECT_EQ(action::Manipulate::Goal{}.header.stamp.sec, 0);
}
