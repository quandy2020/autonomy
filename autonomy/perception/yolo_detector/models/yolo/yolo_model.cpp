#include "autonomy/perception/yolo_detector/models/yolo/yolo_model.hpp"

#include "autonomy/perception/yolo_detector/models/model_ports.hpp"

#include <utility>

namespace autonomy::perception::models {

std::unique_ptr<ModelBase> LoadYoloModel(
    std::string name, const std::string& path, const std::string& backend,
    const std::vector<std::string>& inputs,
    const std::vector<std::string>& outputs, std::string* error) {
    if (!CheckPortCount({1, 1}, inputs, outputs)) {
        if (error)
            *error = "Yolo graph stage requires named input and output bindings.";
        return nullptr;
    }
    return LoadGraphModel(std::move(name), path, backend, inputs, outputs, error);
}

}  // namespace autonomy::perception::models
