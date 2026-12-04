/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_MINICPM_TRACKER_COMPONENT_HPP_
#define AUTONOMY_PERCEPTION_MINICPM_TRACKER_COMPONENT_HPP_

#include "autonomy/perception/minicpm_tracker/minicpm_native.hpp"
#include "autonomy/perception/minicpm_tracker/minicpm_tracker_http.hpp"
#include "autonomy/perception/minicpm_tracker/proto/minicpm_tracker_component_config.pb.h"

#include "autolink/component/component.hpp"

#include <automsgs/msgs/sensor_msgs/image.pb.h>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace autonomy {
namespace perception {
namespace minicpm {

class MiniCpmTrackerComponent final
    : public autolink::Component<automsgs::msgs::sensor_msgs::Image> {
public:
    using Image = automsgs::msgs::sensor_msgs::Image;

    ~MiniCpmTrackerComponent() override;
    bool Init() override;
    bool Proc(const std::shared_ptr<Image>& rgb) override;

protected:
    void Clear() override;

private:
    void ControlLoop();
    void Publish(const MiniCpmResult& result, uint64_t stamp_ns);

    proto::MiniCpmTrackerComponentConfig options_;
    std::unique_ptr<MiniCpmHttpClient> client_;
    std::unique_ptr<MiniCpmNativeTracker> native_;
    std::shared_ptr<autolink::Writer<proto::MiniCpmControlCommand>> control_writer_;
    std::shared_ptr<autolink::Writer<proto::MiniCpmTrackerState>> state_writer_;
    std::shared_ptr<autolink::Writer<Image>> preview_writer_;
    std::thread control_thread_;
    std::atomic<bool> running_{false};
    std::mutex result_mutex_;
    MiniCpmResult latest_;
    uint64_t latest_stamp_ns_ = 0;
    uint64_t last_request_ns_ = 0;
    std::string frame_id_;
    int frame_count_ = 0;
};

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_MINICPM_TRACKER_COMPONENT_HPP_
