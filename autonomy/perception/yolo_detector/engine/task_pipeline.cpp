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

/**
 * @file model.cpp
 * @brief Loads one YOLO26 graph and dispatches to the task decoder.
 */

#include "autonomy/perception/yolo_detector/engine/binding.hpp"

#include "autonomy/perception/yolo_detector/engine/task_pipeline.hpp"

#include "autonomy/perception/yolo_detector/models/model_registry.hpp"
#include "autonomy/perception/yolo_detector/tasks/task_registry.hpp"
#include "autonomy/perception/yolo_detector/engine/options.hpp"
#include "autonomy/perception/yolo_detector/tasks/classification/classification_task.hpp"
#include "autonomy/perception/yolo_detector/tasks/depth/depth_task.hpp"
#include "autonomy/perception/yolo_detector/tasks/detection/detection_task.hpp"
#include "autonomy/perception/yolo_detector/tasks/obb/obb_task.hpp"
#include "autonomy/perception/yolo_detector/tasks/keypoint/keypoint_task.hpp"
#include "autonomy/perception/yolo_detector/tasks/instance_seg/instance_seg_task.hpp"
#include "autonomy/perception/yolo_detector/tracking/association.hpp"

#include "autonomy/perception/yolo_detector/tasks/semantic_seg/semantic_seg_task.hpp"

#include <algorithm>
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <future>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "autonomy/common/logging.hpp"
#include "autonomy/common/network/backend/engine.hpp"
#include "autonomy/common/thread_pool.hpp"

namespace autonomy {
namespace perception {
namespace base {
namespace {

class Model
{
public:
    using Sessions = ModelSessions;

    static std::unique_ptr<Model> Create(Task task,
                                         const proto::BaseOptions& options,
                                         std::string* error = nullptr, Sessions* sessions = nullptr);

    Model(const Model&) = delete;
    Model& operator=(const Model&) = delete;
    ~Model();

    bool SharesDetectionWith(const Model& detector) const;
    void Associate(const Outputs& detections, Outputs* outputs);

    Task task() const { return task_; }
    const common::network::Engine* engine() const { return engine_.get(); }
    const std::string& path() const { return path_; }

    /**
     * @brief Runs the loaded graph and fills the matching output field.
     *
     * Input: RGB uint8, `images` `[1,3,H,W]` in `[0,1]`, letterboxed to
     * `input_width` x `input_height`. Decode lives under `tasks/<name>/`.
     */
    bool Run(const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
             std::string* error = nullptr);

private:
    Model(Task task, std::string path, proto::BaseOptions options,
          std::shared_ptr<common::network::Engine> engine);

    track::Associator tracker_;
    Task task_;
    std::string path_;
    proto::BaseOptions options_;
    std::shared_ptr<common::network::Engine> engine_;
};

}  // namespace

Model::Model(Task task, std::string path, proto::BaseOptions options,
             std::shared_ptr<common::network::Engine> engine)
    : task_(task),
      path_(std::move(path)),
      options_(std::move(options)),
      engine_(std::move(engine)) {}

Model::~Model() = default;

std::unique_ptr<Model> Model::Create(Task task, const proto::BaseOptions& options,
                                     std::string* error, Sessions* sessions) {
    const auto* entry = FindTask(options, TaskKindFor(task));
    if (!entry)
        return nullptr;
    const auto binding = ResolveBinding(options, *entry);
    if (!binding) {
        SetTaskError(error, "unknown model_id: " + entry->model_id());
        return nullptr;
    }
    auto engine = LoadRegisteredModel(binding->id, binding->path,
                                      BackendId(binding->backend), sessions, error);
    if (!engine)
        return nullptr;

    auto effective = options;
    effective.set_input_width(binding->width);
    effective.set_input_height(binding->height);
    if (binding->model && !binding->model->class_names().empty()) {
        effective.mutable_class_names()->CopyFrom(binding->model->class_names());
    } else if (binding->model && !binding->model->class_names_file().empty()) {
        const auto& path = binding->model->class_names_file();
        std::ifstream class_file(path);
        effective.clear_class_names();
        for (std::string line; std::getline(class_file, line);) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) {
                SetTaskError(error, "empty class name in " + path);
                return nullptr;
            }
            effective.add_class_names(std::move(line));
        }
        if (!class_file.eof() || effective.class_names().empty()) {
            SetTaskError(error, "cannot read class names from " + path);
            return nullptr;
        }
    }
    return std::unique_ptr<Model>(
        new Model(task, binding->path, std::move(effective), std::move(engine)));
}

bool Model::SharesDetectionWith(const Model& detector) const {
    return task_ == Task::Track && detector.task_ == Task::Detect &&
           engine_ == detector.engine_ &&
           OutputName(options_, proto::TASK_TRACK, "output0") ==
               OutputName(detector.options_, proto::TASK_DETECT, "output0") &&
           options_.input_width() == detector.options_.input_width() &&
           options_.input_height() == detector.options_.input_height();
}

void Model::Associate(const Outputs& detections, Outputs* outputs) {
    tracker_.Update(detections.detections, &outputs->tracks);
}

bool Model::Run(const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
                std::string* error) {
    if (outputs == nullptr) {
        SetTaskError(error, "outputs must not be null.");
        return false;
    }
    if (engine_ == nullptr) {
        SetTaskError(error,
                     std::string(TaskName(task_)) + " engine is not loaded.");
        return false;
    }
    if (rgb.width() == 0 || rgb.height() == 0 || rgb.data().empty()) {
        SetTaskError(error, "RGB image is empty.");
        return false;
    }
    if (rgb.encoding() != "rgb8" && rgb.encoding() != "bgr8") {
        SetTaskError(error, "RGB encoding must be rgb8 or bgr8.");
        return false;
    }

    switch (task_) {
        case Task::Detect:
            return detect::Decode(*engine_, options_, rgb, outputs, error);
        case Task::Segment:
            return segment::Decode(*engine_, options_, rgb, outputs, error);
        case Task::Classify:
            return classify::Decode(*engine_, options_, rgb, outputs, error);
        case Task::Pose:
            return pose::Decode(*engine_, options_, rgb, outputs, error);
        case Task::Obb:
            return obb::Decode(*engine_, options_, rgb, outputs, error);
        case Task::Track:
            return track::Decode(*engine_, options_, rgb, &tracker_, outputs, error);
        case Task::Depth:
            return depth::Decode(*engine_, options_, rgb, outputs, error);
        case Task::Semantic:
            return semantic::Decode(*engine_, options_, rgb, outputs, error);
    }
    SetTaskError(error, "unknown task.");
    return false;
}

namespace {

class TaskPipeline final : public Pipeline {
public:
    bool Load(const proto::BaseOptions& options, std::string* error) {
        const char* provider = std::getenv("AUTONOMY_PERCEPTION_ONNX_EP");
        int workers = provider && std::string_view(provider) == "cuda" ? 3 : 1;
        if (const char* count = std::getenv("AUTONOMY_PERCEPTION_ONNX_WORKERS")) {
            const std::string_view value(count);
            const auto end = value.data() + value.size();
            const auto [ptr, ec] = std::from_chars(value.data(), end, workers);
            if (ec != std::errc{} || ptr != end || workers < 1 || workers > 8) {
                SetTaskError(error, "AUTONOMY_PERCEPTION_ONNX_WORKERS must be an integer in [1, 8].");
                return false;
            }
        }
        Model::Sessions sessions;
        Model* detector = nullptr;
        std::unordered_set<const common::network::Engine*> engines;
        bool independent_onnx = true;
        // Run detection before association, independent of declaration order.
        for (const auto task : RegisteredTasks()) {
            const auto kind = TaskKindFor(task);
            if (!TaskEnabled(options, kind))
                continue;
            auto model = Model::Create(task, options, error, &sessions);
            if (!model)
                return false;
            if (task == Task::Detect) detector = model.get();
            if (detector && model->SharesDetectionWith(*detector)) {
                shared_tracker_ = model.get();
            } else if (model->engine()->backend_id() != "onnx" ||
                       !engines.insert(model->engine()).second) {
                // Do not call Run concurrently on a shared Engine instance.
                independent_onnx = false;
            }
            models_.push_back(std::move(model));
        }
        if (independent_onnx && workers > 1 && engines.size() > 1) {
            for (const auto& model : models_)
                if (model.get() != shared_tracker_) parallel_jobs_.push_back(model.get());
            // Put the usually longest jobs in the queue first, so short heads
            // can overlap their kernels instead of delaying the critical path.
            const auto rank = [](Task task) {
                return task == Task::Depth || task == Task::Semantic || task == Task::Obb ? 0 : 1;
            };
            std::stable_sort(parallel_jobs_.begin(), parallel_jobs_.end(),
                             [&](const auto* a, const auto* b) { return rank(a->task()) < rank(b->task()); });
            pool_ = std::make_unique<common::ThreadPool>(std::min(workers, static_cast<int>(engines.size())));
        }
        return true;
    }

    bool Run(const automsgs::msgs::sensor_msgs::Image& rgb,
             Outputs* outputs, std::string* error) override {
        if (!outputs) {
            SetTaskError(error, "Missing task outputs.");
            return false;
        }
        if (pool_) {
            if (!RunParallel(rgb, outputs, error)) return false;
            if (shared_tracker_) shared_tracker_->Associate(*outputs, outputs);
            return true;
        }
        for (const auto& model : models_) {
            if (model.get() == shared_tracker_) {
                model->Associate(*outputs, outputs);
            } else if (!RunHead(*model, rgb, outputs, error)) {
                return false;
            }
        }
        return true;
    }

private:
    using Image = automsgs::msgs::sensor_msgs::Image;

    static bool RunHead(Model& model, const Image& rgb, Outputs* outputs, std::string* error) {
        if (model.task() != Task::Semantic)
            return model.Run(rgb, outputs, error);
        std::string semantic_error;
        if (!model.Run(rgb, outputs, &semantic_error)) {
            outputs->semantic.Clear();
            AERROR << "Base semantic inference failed: " << semantic_error;
        }
        return true;
    }

    bool RunParallel(const Image& rgb, Outputs* outputs, std::string* error) {
        std::vector<std::future<std::string>> jobs;
        jobs.reserve(parallel_jobs_.size());
        std::string failed;
        try {
            // Each head writes only its own Outputs members; association reads
            // detection only after all workers have finished the input frame.
            for (const auto model : parallel_jobs_) {
                auto run = std::make_shared<std::packaged_task<std::string()>>([&, model] {
                    std::string task_error;
                    if (RunHead(*model, rgb, outputs, &task_error)) return std::string{};
                    return task_error.empty() ? std::string(TaskName(model->task())) + " inference failed."
                                              : task_error;
                });
                auto task = std::make_unique<common::Task>();
                task->SetWorkItem([run] { (*run)(); });
                auto future = run->get_future();
                pool_->Schedule(std::move(task));
                jobs.push_back(std::move(future));
            }
        } catch (const std::exception& e) {
            failed = e.what();
        }
        // Wait even if a head failed: the jobs borrow rgb and outputs.
        for (auto& job : jobs) {
            try {
                auto failure = job.get();
                if (failed.empty()) failed = std::move(failure);
            } catch (const std::exception& e) {
                if (failed.empty()) failed = e.what();
            }
        }
        if (failed.empty()) return true;
        SetTaskError(error, failed);
        return false;
    }

    std::vector<std::unique_ptr<Model>> models_;
    Model* shared_tracker_ = nullptr;
    std::vector<Model*> parallel_jobs_;
    std::unique_ptr<common::ThreadPool> pool_;
};

}  // namespace

std::unique_ptr<Pipeline> CreateTaskPipeline(
    const proto::BaseOptions& options, std::string* error) {
    auto pipeline = std::make_unique<TaskPipeline>();
    if (!pipeline->Load(options, error))
        return nullptr;
    return pipeline;
}

}  // namespace base
}  // namespace perception
}  // namespace autonomy
