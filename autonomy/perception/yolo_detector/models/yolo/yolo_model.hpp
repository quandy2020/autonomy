#ifndef AUTONOMY_PERCEPTION_MODELS_YOLO_MODEL_HPP_
#define AUTONOMY_PERCEPTION_MODELS_YOLO_MODEL_HPP_

#include "autonomy/perception/yolo_detector/models/model_registry.hpp"

namespace autonomy::perception::models {

std::unique_ptr<ModelBase> LoadYoloModel(
    std::string name, const std::string& path, const std::string& backend,
    const std::vector<std::string>& inputs,
    const std::vector<std::string>& outputs, std::string* error);

}  // namespace autonomy::perception::models

#endif
