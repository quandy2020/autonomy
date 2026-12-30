/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/plugins/displays/common/ogre_overlay_draw.hpp"

#include <algorithm>
#include <QtMath>

#include <cmath>

#include "autoviz/common/display_context.hpp"
#include "autoviz/plugins/displays/common/arrow_mesh_utils.hpp"
#include "autoviz/plugins/displays/common/ogre_colored_points_draw.hpp"
#include "autoviz/plugins/displays/common/ogre_mesh_draw.hpp"
#include "autoviz/rendering/scene_overlay.hpp"

#include "autoviz/rendering/ogre_scene_host.hpp"

namespace autoviz {
namespace display {
namespace {

void syncOgreDisplayVisibility(common::DisplayContext* context,
                               const std::string& display_name) {
  if (context != nullptr && context->ogre_scene_host != nullptr &&
      context->active_display_visibility_bits != nullptr) {
    context->ogre_scene_host->setDisplayVisibilityBits(
        display_name, *context->active_display_visibility_bits);
  }
}

}  // namespace

bool drawLineSegmentsOgreOrGl(common::DisplayContext* context,
                              rendering::SceneOverlay& scene,
                              const std::string& display_name,
                              const std::vector<LineSegment3D>& segments) {
  if (context != nullptr && context->ogre_scene_host != nullptr) {
    std::vector<rendering::OgreColoredLineSegment> ogre_segments;
    ogre_segments.reserve(segments.size());
    for (const auto& segment : segments) {
      ogre_segments.push_back({segment.a, segment.b, segment.color});
    }
    syncOgreDisplayVisibility(context, display_name);
    context->ogre_scene_host->setDisplayLines(display_name, ogre_segments);
    return true;
  }

  for (const auto& segment : segments) {
    scene.addLine(segment.a, segment.b, segment.color);
  }
  return false;
}

bool drawArrowOgreOrGl(common::DisplayContext* context,
                       rendering::SceneOverlay& scene,
                       const std::string& display_name, const QVector3D& start,
                       const QVector3D& end, const QColor& color,
                       float head_fraction, float shaft_diameter,
                       float head_diameter) {
  if (context != nullptr && context->ogre_scene_host != nullptr) {
    std::vector<ColoredMeshInstance> meshes;
    appendSolidArrowMeshes(&meshes, start, end, color, head_fraction,
                           shaft_diameter, head_diameter);
    drawMeshesOgreOrGl(context, scene, display_name, meshes);
    return true;
  }

  // GL fallback: render the same solid cylinder-shaft + cone-head meshes
  // used by the Ogre path so the arrow looks identical to RViz2 in all backends.
  std::vector<ColoredMeshInstance> meshes;
  appendSolidArrowMeshes(&meshes, start, end, color, head_fraction,
                         shaft_diameter, head_diameter);
  for (const auto& m : meshes) {
    if (m.mesh == nullptr) {
      continue;
    }
    scene.addTriangleMeshSolid(*m.mesh, m.transform, m.color);
  }
  return false;
}

bool drawBillboardStripOgreOrGl(common::DisplayContext* context,
                                rendering::SceneOverlay& scene,
                                const std::string& display_name,
                                const std::vector<QVector3D>& points,
                                const QColor& color, float line_width) {
  if (context != nullptr && context->ogre_scene_host != nullptr &&
      line_width > 0.f) {
    syncOgreDisplayVisibility(context, display_name);
    context->ogre_scene_host->setDisplayBillboardStrip(display_name, points,
                                                       color, line_width);
    return true;
  }

  if (points.size() < 2) {
    return false;
  }
  if (line_width > 0.f) {
    scene.addViewFacingPolylineStrip(points, line_width, color);
    return false;
  }
  for (std::size_t i = 1; i < points.size(); ++i) {
    scene.addLine(points[i - 1], points[i], color);
  }
  return false;
}

bool drawColoredBillboardStripOgreOrGl(
    common::DisplayContext* context, rendering::SceneOverlay& scene,
    const std::string& display_name, const std::vector<QVector3D>& points,
    const std::vector<QColor>& colors, const std::vector<float>& widths) {
  if (context != nullptr && context->ogre_scene_host != nullptr) {
    syncOgreDisplayVisibility(context, display_name);
    context->ogre_scene_host->setDisplayColoredBillboardStrip(
        display_name, points, colors, widths);
    return true;
  }

  if (points.size() < 2 || colors.size() != points.size() ||
      widths.size() != points.size()) {
    return false;
  }
  float width_sum = 0.f;
  int r = 0;
  int g = 0;
  int b = 0;
  int a = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    width_sum += widths[i];
    r += colors[i].red();
    g += colors[i].green();
    b += colors[i].blue();
    a += colors[i].alpha();
  }
  const float inv = 1.f / static_cast<float>(points.size());
  QColor avg(r / static_cast<int>(points.size()),
             g / static_cast<int>(points.size()),
             b / static_cast<int>(points.size()),
             a / static_cast<int>(points.size()));
  scene.addViewFacingPolylineStrip(points, width_sum * inv, avg);
  return false;
}

bool drawVectorArrowOgreOrGl(common::DisplayContext* context,
                             rendering::SceneOverlay& scene,
                             const std::string& display_name,
                             const QVector3D& origin, const QVector3D& vector,
                             const QColor& color, float min_length,
                             float scale, float shaft_diameter,
                             float head_diameter) {
  const float length = std::max(min_length, vector.length() * scale);
  if (length <= 1e-5f) {
    drawColoredPointsOgreOrGl(context, scene, display_name + "/origin",
                              "VectorArrow", 4.f, rendering::PointCloudStyle::kSquares,
                              {{origin, color}}, false);
    return true;
  }
  const QVector3D end = origin + vector.normalized() * length;
  return drawArrowOgreOrGl(context, scene, display_name, origin, end, color,
                           0.2f, shaft_diameter, head_diameter);
}

bool drawWrenchOgreOrGl(common::DisplayContext* context,
                        rendering::SceneOverlay& scene,
                        const std::string& display_name, const QVector3D& origin,
                        const QVector3D& force, const QVector3D& torque,
                        const QColor& force_color, const QColor& torque_color,
                        float force_scale, float torque_scale, float width) {
  if (context != nullptr && context->ogre_scene_host != nullptr) {
    syncOgreDisplayVisibility(context, display_name);
    context->ogre_scene_host->setDisplayWrench(
        display_name, origin, force, torque, force_color, torque_color,
        force_scale, torque_scale, width);
    return true;
  }

  drawVectorArrowOgreOrGl(context, scene, display_name + "/force", origin, force,
                          force_color, 0.f, force_scale);
  drawVectorArrowOgreOrGl(context, scene, display_name + "/torque", origin,
                          torque, torque_color, 0.f, torque_scale);
  return false;
}

bool drawScrewOgreOrGl(common::DisplayContext* context,
                       rendering::SceneOverlay& scene,
                       const std::string& display_name, const QVector3D& origin,
                       const QVector3D& linear, const QVector3D& angular,
                       const QColor& linear_color, const QColor& angular_color,
                       float linear_scale, float angular_scale, float width,
                       bool hide_small_values) {
  if (context != nullptr && context->ogre_scene_host != nullptr) {
    syncOgreDisplayVisibility(context, display_name);
    context->ogre_scene_host->setDisplayScrew(
        display_name, origin, linear, angular, linear_color, angular_color,
        linear_scale, angular_scale, width, hide_small_values);
    return true;
  }

  drawVectorArrowOgreOrGl(context, scene, display_name + "/linear", origin,
                          linear, linear_color, 0.f, linear_scale);
  drawVectorArrowOgreOrGl(context, scene, display_name + "/angular", origin,
                          angular, angular_color, 0.f, angular_scale);
  return false;
}

bool drawCovarianceOgreOrGl(
    common::DisplayContext* context, rendering::SceneOverlay& scene,
    const std::string& display_name, const QVector3D& position,
    const QQuaternion& pose_orientation, const QQuaternion& frame_orientation,
    const std::array<double, 36>& covariance, const QColor& position_color,
    float position_scale, float orientation_scale, float orientation_offset,
    bool visible) {
  if (context != nullptr && context->ogre_scene_host != nullptr) {
    syncOgreDisplayVisibility(context, display_name);
    context->ogre_scene_host->setDisplayCovariance(
        display_name, position, pose_orientation, frame_orientation, covariance,
        position_color, position_scale, orientation_scale, orientation_offset,
        visible);
    return true;
  }

  if (!visible) {
    return false;
  }
  const float cov_x =
      covariance[0] > 0.0 ? static_cast<float>(std::sqrt(covariance[0])) : 0.f;
  const float cov_y =
      covariance[7] > 0.0 ? static_cast<float>(std::sqrt(covariance[7])) : 0.f;
  if (cov_x > 1e-4f || cov_y > 1e-4f) {
    scene.addEllipsoidWireframe(position, cov_x * position_scale,
                                cov_y * position_scale, 0.02f, position_color);
  }
  return false;
}

}  // namespace display
}  // namespace autoviz
