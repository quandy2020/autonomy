#ifndef AUTONOMY_PERCEPTION_ENGINE_TASK_PREVIEW_HPP_
#define AUTONOMY_PERCEPTION_ENGINE_TASK_PREVIEW_HPP_

#include "autonomy/perception/yolo_detector/engine/observation.hpp"

namespace autonomy::perception::base {

// Draw an optional display image without changing the task's native result.
// The preview has source-pixel geometry and the source image's header.
bool RenderTaskPreview(proto::TaskKind kind,
                       const automsgs::msgs::sensor_msgs::Image& source,
                       const Outputs& outputs,
                       automsgs::msgs::sensor_msgs::Image* preview);

}  // namespace autonomy::perception::base

#endif  // AUTONOMY_PERCEPTION_ENGINE_TASK_PREVIEW_HPP_
