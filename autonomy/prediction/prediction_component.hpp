/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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

/**
 * @file prediction_component.hpp
 * @brief Autolink Component wrapper for autonomy::prediction::PredictionServer.
 */

#pragma once

#include <atomic>
#include <memory>

#include "autolink/component/component.hpp"
#include "automsgs/msgs/nav_msgs/agents.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "automsgs/msgs/visualization_msgs/marker_array.pb.h"
#include "autonomy/prediction/prediction_server.hpp"
#include "autonomy/prediction/proto/prediction_options.pb.h"

namespace autonomy {
namespace prediction {

/**
 * @class autonomy::prediction::PredictionComponent
 * @brief Autolink component that ingests synchronized nav_msgs::Agents and
 *        nav_msgs::Odometry messages, runs PredictionServer, and publishes
 *        multi-modal predicted agents and autoviz MarkerArray overlays.
 */
class PredictionComponent final
    : public autolink::Component<automsgs::msgs::nav_msgs::Agents>
{
public:
    /** @brief Destructor releasing Autolink readers/writers and server. */
    ~PredictionComponent() override;

    /**
     * @brief Load PredictionOptions from DAG config, initialize
     *        PredictionServer, and create Autolink readers and writers.
     * @return True on successful initialization.
     */
    bool Init() override;

    /**
     * @brief Process one synchronized nav_msgs::Agents observation.
     * @param[in] agents Incoming dynamic agent batch.
     * @return True when processed cleanly.
     */
    bool Proc(
        const std::shared_ptr<automsgs::msgs::nav_msgs::Agents>& agents)
        override;

protected:
    /** @brief Release readers, writers, and internal PredictionServer. */
    void Clear() override;

private:
    proto::PredictionOptions options_;
    std::unique_ptr<PredictionServer> server_;

    std::atomic<double> ego_x_{0.0};
    std::atomic<double> ego_y_{0.0};

    std::shared_ptr<autolink::Reader<automsgs::msgs::nav_msgs::Odometry>>
        odom_reader_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::nav_msgs::Agents>>
        predicted_agents_writer_;
    std::shared_ptr<
        autolink::Writer<automsgs::msgs::visualization_msgs::MarkerArray>>
        markers_writer_;
};

}  // namespace prediction
}  // namespace autonomy
