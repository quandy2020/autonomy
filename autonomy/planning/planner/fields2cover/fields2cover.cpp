/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file fields2cover.cpp
 * @brief Fields2Cover fields2cover implementation.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */



#include <algorithm>
#include <cmath>
#include <utility>
#include "autonomy/planning/planner/fields2cover/fields2cover.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace fields2cover {


std::unique_ptr<autonomy::planning::planner::fields2cover::decomp::DecompositionBase> GetDecompPtr(const Options& opt) {
  std::unique_ptr<autonomy::planning::planner::fields2cover::decomp::DecompositionBase> ptr;
  switch (opt.decomp_alg) {
    case DecompAlg::TRAPEZOIDAL: {
      auto trap_decomp = std::make_unique<decomp::TrapezoidalDecomp>();
      trap_decomp->SetSplitAngle(opt.decomp_angle);
      ptr = std::move(trap_decomp);
      break;
    }
    case DecompAlg::BOUSTROPHEDON: {
      auto boustrophedon_decomp = std::make_unique<decomp::BoustrophedonDecomp>();
      boustrophedon_decomp->SetSplitAngle(opt.decomp_angle);
      ptr = std::move(boustrophedon_decomp);
      break;
    }
    case DecompAlg::NONE:
    default:
      break;
  }
  return ptr;
}

std::unique_ptr<obj::SGObjective> GetSGObjPtr(const Options& opt) {
  std::unique_ptr<obj::SGObjective> ptr;
  switch (opt.sg_obj) {
    case SGObjFunc::N_SWATH_MOD:
      ptr = std::make_unique<obj::NSwathModified>();
      break;
    case SGObjFunc::N_SWATH:
      ptr = std::make_unique<obj::NSwath>();
      break;
    case SGObjFunc::SWATH_LENGTH:
      ptr = std::make_unique<obj::SwathLength>();
      break;
    case SGObjFunc::FIELD_COV:
      ptr = std::make_unique<obj::FieldCoverage>();
      break;
    case SGObjFunc::BALANCED:
      ptr = std::make_unique<obj::Balanced>();
      break;
    case SGObjFunc::OVERLAPS:
      ptr = std::make_unique<obj::Overlaps>();
      break;
    default:
      ptr = std::make_unique<obj::NSwathModified>();
      break;
  }
  return ptr;
}

std::unique_ptr<autonomy::planning::planner::fields2cover::pp::TurningBase> GetPPTurningBasePtr(const Options& opt) {
  std::unique_ptr<autonomy::planning::planner::fields2cover::pp::TurningBase> turn_planner;
  switch (opt.pp_alg) {
    case PPAlg::DUBINS:
      turn_planner = std::make_unique<autonomy::planning::planner::fields2cover::pp::DubinsCurves>();
      break;
    case PPAlg::DUBINS_CC:
      turn_planner = std::make_unique<autonomy::planning::planner::fields2cover::pp::DubinsCurvesCC>();
      break;
    case PPAlg::REEDS_SHEPP:
      turn_planner = std::make_unique<autonomy::planning::planner::fields2cover::pp::ReedsSheppCurves>();
      break;
    case PPAlg::REEDS_SHEPP_HC:
      turn_planner = std::make_unique<autonomy::planning::planner::fields2cover::pp::ReedsSheppCurvesHC>();
      break;
    case PPAlg::DIFF_DRIVE:
      turn_planner = std::make_unique<autonomy::planning::planner::fields2cover::pp::DiffDriveTurn>();
      break;
    default:
      turn_planner = std::make_unique<autonomy::planning::planner::fields2cover::pp::DubinsCurves>();
      break;
  }
  return turn_planner;
}





F2CRoute PlanCovRoute(const F2CRobot& robot, const F2CCell& cell,
    const Options& opt) {
  return PlanCovRoute(robot, F2CCells(cell), opt);
}

F2CRoute PlanCovRoute(const F2CRobot& robot, const F2CCells& cells,
    const Options& opt) {
  F2CCells work_cells = cells;
  if (auto decomp_ptr = GetDecompPtr(opt)) {
    obj::DecompObjective decomp_obj;
    F2CCells decomposed = decomp_ptr->decompose(cells, decomp_obj);
    if (!decomposed.IsEmpty()) {
      work_cells = std::move(decomposed);
    }
  }

  F2CCells mainland;
  F2CCells fast_hl_rings;
  switch (opt.hg_alg) {
    case HGAlg::NONE:
      mainland = work_cells;
      fast_hl_rings = work_cells;
      break;
    case HGAlg::CONST: {
      if (opt.hg_swaths <= 0) {
        mainland = work_cells;
        fast_hl_rings = work_cells;
        break;
      }
      hg::ConstHL const_hl;
      mainland = const_hl.GenerateHeadlandArea(
          work_cells, robot.GetWidth(), opt.hg_swaths);
      auto hl_swaths = const_hl.GenerateHeadlandSwaths(
          work_cells, robot.GetWidth(), opt.hg_swaths);
      if (hl_swaths.empty()) {
        fast_hl_rings = work_cells;
      } else {
        const size_t ring_idx = std::min(
            static_cast<size_t>(std::floor(0.5 * opt.hg_swaths)),
            hl_swaths.size() - 1);
        fast_hl_rings = hl_swaths[ring_idx];
      }
      break;
    }
    case HGAlg::CORRIDOR: {
      if (opt.hg_swaths <= 0) {
        mainland = work_cells;
        fast_hl_rings = work_cells;
        break;
      }
      hg::CorridorHL corridor_hl;
      mainland = corridor_hl.GenerateHeadlandArea(
          work_cells, robot.GetWidth(), opt.hg_swaths);
      auto hl_swaths = corridor_hl.GenerateHeadlandSwaths(
          work_cells, robot.GetWidth(), opt.hg_swaths);
      if (hl_swaths.empty()) {
        fast_hl_rings = work_cells;
      } else {
        const size_t ring_idx = std::min(
            static_cast<size_t>(std::floor(0.5 * opt.hg_swaths)),
            hl_swaths.size() - 1);
        fast_hl_rings = hl_swaths[ring_idx];
      }
      break;
    }
    case HGAlg::REQUIRED: {
      hg::ReqHL req_hl;
      const std::vector<double> angs(work_cells.size(), opt.sg_angle);
      mainland = req_hl.GenerateHeadlands(work_cells, robot, angs);
      if (opt.hg_swaths <= 0) {
        fast_hl_rings = work_cells;
      } else {
        auto hl_swaths = req_hl.GenerateHeadlandSwaths(
            work_cells, robot.GetWidth(), opt.hg_swaths);
        if (hl_swaths.empty()) {
          fast_hl_rings = work_cells;
        } else {
          const size_t ring_idx = std::min(
              static_cast<size_t>(std::floor(0.5 * opt.hg_swaths)),
              hl_swaths.size() - 1);
          fast_hl_rings = hl_swaths[ring_idx];
        }
      }
      break;
    }
  }

  if (mainland.IsEmpty()) {
    F2CRoute empty_route;
    empty_route.SetField(cells);
    return empty_route;
  }

  const double overlap = std::clamp(opt.overlap_ratio, 0.0, 0.9);
  const double effective_width = robot.GetCovWidth() * (1.0 - overlap);

  sg::BruteForce bf;
  F2CSwathsByCells swaths;
  switch (opt.sg_alg) {
    case SGAlg::BRUTE_FORCE:
      swaths = bf.GenerateBestSwaths(
          *GetSGObjPtr(opt), effective_width, mainland);
      break;
    case SGAlg::GIVEN_ANGLE:
      swaths = bf.GenerateSwaths(
          opt.sg_angle, effective_width, mainland);
      break;
  }

  rp::RoutePlannerBase rp;
  auto route = rp.GenRoute(fast_hl_rings, swaths);

  // Plan the orthogonal cross-hatch pass on its own coverage graph so
  // crossing swaths that share a midpoint (e.g. square center) cannot collide
  // in Graph2D's point-keyed node table.
  if (opt.double_pass && swaths.size() > 0) {
    F2CSwathsByCells cross_swaths;
    for (size_t i = 0; i < mainland.size(); ++i) {
      // Automatic orientation is optimized independently for each cell.
      const double base_angle =
          opt.sg_alg == SGAlg::GIVEN_ANGLE || swaths[i].size() == 0
              ? opt.sg_angle
              : swaths[i][0].GetInAngle();
      cross_swaths.emplace_back(bf.GenerateSwaths(
          base_angle + 0.5 * M_PI, effective_width, mainland.GetGeometry(i)));
    }
    if (cross_swaths.SizeTotal() > 0) {
      rp::RoutePlannerBase cross_rp;
      auto cross_route = cross_rp.GenRoute(fast_hl_rings, cross_swaths);
      for (size_t i = 0; i < cross_route.SizeVectorSwaths(); ++i) {
        const F2CMultiPoint conn = (i < cross_route.SizeConnections()) ?
            cross_route.GetConnection(i) : F2CMultiPoint();
        route.AddConnectedSwaths(conn, cross_route.GetSwaths(i));
      }
    }
  }

  route.SetField(cells);
  return route;
}

F2CRoute PlanCovRoute(const F2CRobot& robot, const F2CField& field,
    bool local_crs) {
  return PlanCovRoute(robot, field, Options(), local_crs);
}

F2CRoute PlanCovRoute(const F2CRobot& robot, const F2CField& field,
    const Options& opt, bool local_crs) {
  F2CField field_c = field.Clone();
  if (!local_crs) {
    autonomy::planning::planner::fields2cover::Transform::TransformToUTM(field_c);
  }
  F2CRoute route = PlanCovRoute(robot, field_c.GetField(), opt);
  return local_crs ? route : autonomy::planning::planner::fields2cover::Transform::TransformToPrevCRS(route, field_c);
}

F2CPath PlanCovPath(const F2CRobot& robot, const F2CCell& cell,
    const Options& opt) {
  return autonomy::planning::planner::fields2cover::pp::PathPlanning::PlanPath(
      robot, PlanCovRoute(robot, cell, opt), *GetPPTurningBasePtr(opt),
      opt.robot_clearance);
}

F2CPath PlanCovPath(const F2CRobot& robot, const F2CCells& cells,
    const Options& opt) {
  return autonomy::planning::planner::fields2cover::pp::PathPlanning::PlanPath(
      robot, PlanCovRoute(robot, cells, opt), *GetPPTurningBasePtr(opt),
      opt.robot_clearance);
}

F2CPath PlanCovPath(const F2CRobot& robot, const F2CField& field,
    bool local_crs) {
  return PlanCovPath(robot, field, Options(), local_crs);
}


F2CPath PlanCovPath(const F2CRobot& robot, const F2CField& field,
    const Options& opt, bool local_crs) {
  F2CField field_c = field.Clone();
  if (!local_crs) {
    autonomy::planning::planner::fields2cover::Transform::TransformToUTM(field_c);
  }
  F2CPath path = autonomy::planning::planner::fields2cover::pp::PathPlanning::PlanPath(
      robot, PlanCovRoute(robot, field_c.GetField(), opt),
      *GetPPTurningBasePtr(opt), opt.robot_clearance);
  return local_crs ? path : autonomy::planning::planner::fields2cover::Transform::TransformToPrevCRS(path, field_c);
}



}  // namespace fields2cover
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

