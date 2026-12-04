/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_POSTPROCESS_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_POSTPROCESS_HPP_

#include "autonomy/perception/center_point_detector/center_point_config.hpp"
#include "autonomy/perception/center_point_detector/center_point_network.hpp"

#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

// CPU port of generateBoxes3D_kernel + circle NMS.
class CenterPointPostprocess
{
public:
    explicit CenterPointPostprocess(const CenterPointConfig& config);

    bool Run(const HeadOutputs& outputs, std::vector<CenterPointBox>* boxes,
             int* raw_count, std::string* error) const;

    static void CircleNms(std::vector<CenterPointBox>* boxes, float threshold);

private:
    CenterPointConfig config_;
};

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_POSTPROCESS_HPP_
