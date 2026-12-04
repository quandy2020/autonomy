/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef AUTONOMY_PERCEPTION_UAST_TRACKER_COMPONENT_HPP_
#define AUTONOMY_PERCEPTION_UAST_TRACKER_COMPONENT_HPP_

#include "autonomy/perception/uast_tracker/uast_tracker.hpp"
#include "autonomy/perception/uast_tracker/uast_target_branch.hpp"
#include "autonomy/perception/uast_tracker/proto/uast_tracker_component_config.pb.h"

#include "autolink/component/component.hpp"

#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/sensor_msgs/image.pb.h>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace autonomy {
namespace perception {
namespace uast {

// Apollo-style perception component: two AutoLink readers (depth image and
// odometry), an optional target odometry reader, one control command writer
// sampled at a fixed rate, plus trajectory / preview / occupancy debugging
// channels.
class UastTrackerComponent final
    : public autolink::Component<automsgs::msgs::sensor_msgs::Image,
                                 automsgs::msgs::nav_msgs::Odometry> {
public:
    using Image = automsgs::msgs::sensor_msgs::Image;
    using Odometry = automsgs::msgs::nav_msgs::Odometry;

    UastTrackerComponent() = default;
    ~UastTrackerComponent() override;

    bool Init() override;
    bool Proc(const std::shared_ptr<Image>& depth,
              const std::shared_ptr<Odometry>& odom) override;

protected:
    void Clear() override;

private:
    void OnTarget(const std::shared_ptr<Odometry>& target);
    void OnRgb(const std::shared_ptr<Image>& rgb);
    void ControlLoop();
    void PublishControl(const ControlCommand& command, uint64_t stamp_ns);
    void PublishDebug(const OdometryState& odom, uint64_t stamp_ns);

    proto::UastTrackerComponentConfig options_;
    std::unique_ptr<UastTracker> tracker_;
    std::shared_ptr<autolink::Writer<proto::UastControlCommand>> control_writer_;
    std::shared_ptr<autolink::Writer<proto::UastTrajectory>> trajectory_writer_;
    std::shared_ptr<autolink::Writer<Image>> preview_writer_;
    std::shared_ptr<autolink::Writer<Image>> occupancy_writer_;
    std::shared_ptr<autolink::Reader<Odometry>> target_reader_;
    std::shared_ptr<autolink::Reader<Image>> rgb_reader_;
    TemplateTargetBranch target_branch_;
    bool target_branch_ready_ = false;
    std::mutex rgb_mutex_;
    cv::Mat latest_rgb_;

    std::thread control_thread_;
    std::atomic<bool> running_{false};
    std::mutex target_mutex_;
    Eigen::Vector3f pending_target_ = Eigen::Vector3f::Zero();
    bool has_pending_target_ = false;
    uint64_t last_update_stamp_ns_ = 0;
    int frame_count_ = 0;
    std::string frame_id_;
};

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_UAST_TRACKER_COMPONENT_HPP_
