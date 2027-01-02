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
 * @file prediction_component.cpp
 * @brief Autolink Component wrapper for autonomy::prediction::PredictionServer
 *        (implementation).
 */

#include "autonomy/prediction/prediction_component.hpp"

#include <chrono>
#include <cmath>

#include "autonomy/common/logging.hpp"
#include "autonomy/prediction/common/prediction_types.hpp"
#include "autonomy/prediction/common/prediction_visualizer.hpp"

namespace autonomy {
namespace prediction {
namespace {

double StampToSeconds(const automsgs::msgs::std_msgs::Header& header) {
    const double t = static_cast<double>(header.stamp().sec()) +
                     static_cast<double>(header.stamp().nanosec()) * 1e-9;
    if (std::isfinite(t) && t > 0.0) {
        return t;
    }
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration<double>(now).count();
}

}  // namespace

PredictionComponent::~PredictionComponent() {
    Clear();
}

bool PredictionComponent::Init() {
    proto::PredictionOptions raw_options;
    if (!ConfigFilePath().empty()) {
        if (!GetProtoConfig(&raw_options)) {
            AERROR << "Prediction component failed to load config from '"
                   << ConfigFilePath() << "'.";
            return false;
        }
    }
    options_ = ResolvePredictionOptions(raw_options);
    server_ = std::make_unique<PredictionServer>(options_);

    if (!options_.odom_topic().empty()) {
        odom_reader_ = node_->CreateReader<automsgs::msgs::nav_msgs::Odometry>(
            options_.odom_topic(),
            [this](const std::shared_ptr<automsgs::msgs::nav_msgs::Odometry>&
                       odom) {
                if (odom == nullptr) {
                    return;
                }
                const double x = odom->pose().pose().pose().position().x();
                const double y = odom->pose().pose().pose().position().y();
                if (std::isfinite(x) && std::isfinite(y)) {
                    ego_x_.store(x, std::memory_order_relaxed);
                    ego_y_.store(y, std::memory_order_relaxed);
                }
            });
        if (!odom_reader_) {
            AERROR << "Prediction component failed to create odom reader on "
                   << options_.odom_topic();
            Clear();
            return false;
        }
    }

    if (!options_.predicted_agents_topic().empty()) {
        predicted_agents_writer_ =
            node_->CreateWriter<automsgs::msgs::nav_msgs::Agents>(
                options_.predicted_agents_topic());
        if (!predicted_agents_writer_) {
            AERROR << "Prediction component failed to create writer on "
                   << options_.predicted_agents_topic();
            Clear();
            return false;
        }
    }

    if (!options_.markers_topic().empty()) {
        markers_writer_ = node_->CreateWriter<
            automsgs::msgs::visualization_msgs::MarkerArray>(
            options_.markers_topic());
        if (!markers_writer_) {
            AERROR << "Prediction component failed to create markers writer on "
                   << options_.markers_topic();
            Clear();
            return false;
        }
    }

    AINFO << "Prediction component ready: in=" << options_.agents_topic()
          << " odom=" << options_.odom_topic()
          << " out=" << options_.predicted_agents_topic()
          << " markers=" << options_.markers_topic();
    return true;
}

bool PredictionComponent::Proc(
    const std::shared_ptr<automsgs::msgs::nav_msgs::Agents>& agents) {
    if (agents == nullptr || server_ == nullptr) {
        return false;
    }

    if (!server_->UpdateAgents(*agents)) {
        return true;
    }

    const double query_time = StampToSeconds(agents->header());
    const double ego_x = ego_x_.load(std::memory_order_relaxed);
    const double ego_y = ego_y_.load(std::memory_order_relaxed);

    PredictionSnapshot snapshot;
    if (!server_->Predict(query_time, ego_x, ego_y, snapshot)) {
        return true;
    }

    if (predicted_agents_writer_) {
        automsgs::msgs::nav_msgs::Agents out;
        out.mutable_header()->CopyFrom(agents->header());
        if (out.header().frame_id().empty()) {
            out.mutable_header()->set_frame_id(snapshot.frame_id);
        }
        for (const auto& agent_pred : snapshot.agents) {
            for (std::size_t i = 0; i < agent_pred.modes.size(); ++i) {
                auto* out_agent = out.add_agents();
                *out_agent = agent_pred.modes[i];
                if (i < agent_pred.weights.size() &&
                    agent_pred.weights[i] > 0.0) {
                    out_agent->set_probability(
                        static_cast<float>(agent_pred.weights[i]));
                }
            }
        }
        if (!predicted_agents_writer_->Write(out)) {
            AWARN << "Prediction component failed to publish predicted agents.";
        }
    }

    if (markers_writer_) {
        const double horizon = options_.visualization_horizon_sec() > 0.0
                                   ? options_.visualization_horizon_sec()
                                   : 3.0;
        const auto markers =
            PredictionVisualizer::ToMarkerArray(snapshot, horizon);
        if (!markers_writer_->Write(markers)) {
            AWARN << "Prediction component failed to publish markers.";
        }
    }

    return true;
}

void PredictionComponent::Clear() {
    markers_writer_.reset();
    predicted_agents_writer_.reset();
    odom_reader_.reset();
    server_.reset();
}

}  // namespace prediction
}  // namespace autonomy

AUTOLINK_REGISTER_COMPONENT(autonomy::prediction::PredictionComponent)
