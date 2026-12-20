/*
 * Copyright 2026 The Openbot Authors
 *
 * OMPL joint-space planner (RRTConnect / RRT / PRM / RRTstar / KPIECE) +
 * path constraints, goal tolerance, dense validity.
 */

#include "automanip/planner/ompl/ompl_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <type_traits>
#include <random>
#include <string>
#include <vector>

#include <ompl/base/ConstrainedSpaceInformation.h>
#include <ompl/base/Constraint.h>
#include <ompl/base/PlannerData.h>
#include <ompl/base/PlannerTerminationCondition.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/spaces/constraint/ProjectedStateSpace.h>
#include <ompl/geometric/PathSimplifier.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/est/EST.h>
#include <ompl/geometric/planners/kpiece/KPIECE1.h>
#include <ompl/geometric/planners/prm/LazyPRM.h>
#include <ompl/geometric/planners/prm/LazyPRMstar.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/prm/PRMstar.h>
#include <ompl/geometric/planners/rrt/BiTRRT.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/tools/multiplan/ParallelPlan.h>

#include <Eigen/Core>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/constraints/constraint_sampler_manager.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/planner/ompl/ompl_planning_config.hpp"
#include "automanip/planner/ompl/persistent_roadmap.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace planner {
namespace {

namespace ob = ompl::base;
namespace og = ompl::geometric;
namespace ot = ompl::tools;

double GetJointLowerBound(const MotionPlanRequest& request, const std::string& name) {
  if (request.model) {
    if (const auto* lim = request.model->GetJointLimits(name)) {
      if (!lim->has_position_limits()) {
        return -1e6;  // continuous
      }
      return lim->min_position();
    }
    for (const auto& jm : request.model->Joints()) {
      if (jm.name() == name &&
          (jm.type() == "continuous" || !jm.limits().has_position_limits())) {
        return -1e6;
      }
    }
  }
  return -3.141592653589793;
}

double GetJointUpperBound(const MotionPlanRequest& request, const std::string& name) {
  if (request.model) {
    if (const auto* lim = request.model->GetJointLimits(name)) {
      if (!lim->has_position_limits()) {
        return 1e6;
      }
      return lim->max_position();
    }
    for (const auto& jm : request.model->Joints()) {
      if (jm.name() == name &&
          (jm.type() == "continuous" || !jm.limits().has_position_limits())) {
        return 1e6;
      }
    }
  }
  return 3.141592653589793;
}

automsgs::msgs::sensor_msgs::JointState StateToJoint(const ob::State* state,
                              const std::vector<std::string>& names,
                              std::size_t dof, bool constrained = false) {
  const double* vals = nullptr;
  if (constrained) {
    const auto* cst = state->as<ob::ConstrainedStateSpace::StateType>();
    vals = cst->getState()->as<ob::RealVectorStateSpace::StateType>()->values;
  } else {
    vals = state->as<ob::RealVectorStateSpace::StateType>()->values;
  }
  std::vector<double> positions(dof);
  for (std::size_t i = 0; i < dof; ++i) {
    positions[i] = vals[i];
  }
  automsgs::msgs::sensor_msgs::JointState js;
  SetJointState(&js, names, positions);
  return js;
}

// Integrate over intermediate states, so an edge crossing a narrow gap
// pays for its interior even when both endpoints have ample clearance.
class ProximityObjective final : public ob::StateCostIntegralObjective {
 public:
  ProximityObjective(const ob::SpaceInformationPtr& si,
                     const scene::PlanningScene& scene,
                     const std::vector<std::string>& names, bool constrained,
                     double threshold)
      : ob::StateCostIntegralObjective(si, true),
        scene_(scene),
        names_(names),
        constrained_(constrained),
        threshold_(threshold) {}

  ob::Cost stateCost(const ob::State* state) const override {
    const auto q = StateToJoint(state, names_, names_.size(), constrained_);
    const auto distance = scene_.DistanceRobotWorld(q);
    if (distance.collision()) return infiniteCost();
    return ob::Cost(ClearancePenalty(distance.distance(), threshold_));
  }

 private:
  const scene::PlanningScene& scene_;
  const std::vector<std::string>& names_;
  bool constrained_;
  double threshold_;
};

bool StateValid(const MotionPlanRequest& request, const automsgs::msgs::sensor_msgs::JointState& js) {
  if (!constraints::SatisfiesJointConstraints(request, js)) {
    return false;
  }
  if (request.kinematics &&
      (!(request.pb.position_constraints_size() == 0) ||
       !(request.pb.orientation_constraints_size() == 0))) {
    automsgs::msgs::geometry_msgs::Pose tip;
    if (request.kinematics->GetPositionFK(js, &tip)) {
      for (const auto& c : request.pb.position_constraints()) {
        if (!constraints::SatisfiesPositionConstraint(c, tip)) {
          return false;
        }
      }
      for (const auto& c : request.pb.orientation_constraints()) {
        if (!constraints::SatisfiesOrientationConstraint(c, tip)) {
          return false;
        }
      }
    } else if (!(request.pb.position_constraints_size() == 0) ||
               !(request.pb.orientation_constraints_size() == 0)) {
      return false;
    }
  }
  if (request.scene) {
    return request.scene->IsStateValid(js);
  }
  return true;
}

bool HasCartesianConstraints(const MotionPlanRequest& request) {
  return request.kinematics &&
         (!(request.pb.position_constraints_size() == 0) ||
          !(request.pb.orientation_constraints_size() == 0));
}

unsigned ConstraintManifoldDim(const MotionPlanRequest& request) {
  unsigned m = 0;
  m += 3u * static_cast<unsigned>(request.pb.position_constraints_size());
  // Orientation residual as 3-vector (scaled angle-axis lite).
  m += 3u * static_cast<unsigned>(request.pb.orientation_constraints_size());
  return std::max(1u, m);
}

/**
 * OMPL Constraint: tip pose residual (MoveIt ProjectedStateSpace manifold lite).
 */
class TipPoseConstraint : public ob::Constraint {
 public:
  TipPoseConstraint(const MotionPlanRequest* request,
                    const std::vector<std::string>* names, unsigned dof)
      : ob::Constraint(dof, ConstraintManifoldDim(*request)),
        request_(request),
        names_(names),
        dof_(dof) {}

  void function(const Eigen::Ref<const Eigen::VectorXd>& x,
                Eigen::Ref<Eigen::VectorXd> out) const override {
    out.setZero();
    if (!request_ || !request_->kinematics || !names_) {
      return;
    }
    std::vector<double> positions(dof_);
    for (unsigned i = 0; i < dof_; ++i) {
      positions[i] = x[static_cast<Eigen::Index>(i)];
    }
    automsgs::msgs::sensor_msgs::JointState js;
    SetJointState(&js, *names_, positions);
    automsgs::msgs::geometry_msgs::Pose tip;
    if (!request_->kinematics->GetPositionFK(js, &tip)) {
      out.setConstant(1.0);
      return;
    }
    Eigen::Index row = 0;
    for (const auto& c : request_->pb.position_constraints()) {
      const double tol = std::max(1e-6, c.tolerance());
      out[row++] = (tip.position().x() - c.target().pose().position().x()) / tol;
      out[row++] = (tip.position().y() - c.target().pose().position().y()) / tol;
      out[row++] = (tip.position().z() - c.target().pose().position().z()) / tol;
    }
    for (const auto& c : request_->pb.orientation_constraints()) {
      const double tol = std::max(1e-6, c.tolerance());
      const double dot =
          std::abs(tip.orientation().w() * c.target().pose().orientation().w() +
                   tip.orientation().x() * c.target().pose().orientation().x() +
                   tip.orientation().y() * c.target().pose().orientation().y() +
                   tip.orientation().z() * c.target().pose().orientation().z());
      const double angle =
          2.0 * std::acos(std::min(1.0, std::max(0.0, dot)));
      // Spread scalar angle into 3 equal residuals for manifold dim.
      const double r = angle / tol / std::sqrt(3.0);
      out[row++] = r;
      out[row++] = r;
      out[row++] = r;
    }
  }

 private:
  const MotionPlanRequest* request_;
  const std::vector<std::string>* names_;
  unsigned dof_;
};

void CopyJointsIntoState(ob::State* state, const automsgs::msgs::sensor_msgs::JointState& js,
                         std::size_t dof, bool constrained) {
  double* vals = nullptr;
  if (constrained) {
    vals = state->as<ob::ConstrainedStateSpace::StateType>()
               ->getState()
               ->as<ob::RealVectorStateSpace::StateType>()
               ->values;
  } else {
    vals = state->as<ob::RealVectorStateSpace::StateType>()->values;
  }
  for (std::size_t i = 0; i < dof; ++i) {
    vals[i] = static_cast<int>(i) < js.position_size() ? js.position(static_cast<int>(i)) : 0.0;
  }
}

/**
 * OMPL sampler that draws from joint / IK constraint regions when present
 * (MoveIt JointConstraintSampler + IKConstraintSampler lite), else uniform
 * + Cartesian projection.
 */
class CartesianProjectingSampler : public ob::StateSampler {
 public:
  CartesianProjectingSampler(const ob::StateSpace* space,
                             const MotionPlanRequest* request,
                             const std::vector<std::string>* names,
                             std::size_t dof, bool constrained)
      : ob::StateSampler(space),
        request_(request),
        names_(names),
        dof_(dof),
        constrained_(constrained),
        default_(space->allocDefaultStateSampler()),
        rng_(42) {}

  void sampleUniform(ob::State* state) override {
    if (TryConstrainedSample(state)) {
      return;
    }
    default_->sampleUniform(state);
    Project(state);
  }

  void sampleUniformNear(ob::State* state, const ob::State* near,
                         double distance) override {
    default_->sampleUniformNear(state, near, distance);
    Project(state);
  }

  void sampleGaussian(ob::State* state, const ob::State* mean,
                      double stdDev) override {
    default_->sampleGaussian(state, mean, stdDev);
    Project(state);
  }

 private:
  bool TryConstrainedSample(ob::State* state) {
    const bool has_cart = HasCartesianConstraints(*request_);
    const bool has_joint = !(request_->pb.joint_constraints_size() == 0);
    if (!has_cart && !has_joint) {
      return false;
    }
    automsgs::msgs::sensor_msgs::JointState seed;
    SetJointState(&seed, *names_, std::vector<double>(dof_, 0.0));
    if (request_->pb.start_state().position_size() > 0 &&
        static_cast<std::size_t>(request_->pb.start_state().position_size()) ==
            dof_) {
      seed = request_->pb.start_state();
      seed.clear_name();
      for (const auto& n : *names_) {
        seed.add_name(n);
      }
    }
    automsgs::msgs::sensor_msgs::JointState js;
    if (has_cart) {
      if (!constraints::SampleIkConstrainedState(*request_, seed, &js,
                                                         &rng_, 8)) {
        return false;
      }
    } else {
      js = seed;
      if (!constraints::SampleJointConstrainedState(*request_, &js,
                                                            &rng_)) {
        return false;
      }
    }
    auto* rv_unused = state;  // silence — write via helper
    (void)rv_unused;
    CopyJointsIntoState(state, js, dof_, constrained_);
    return true;
  }

  void Project(ob::State* state) {
    if (!HasCartesianConstraints(*request_)) {
      return;
    }
    automsgs::msgs::sensor_msgs::JointState js = StateToJoint(state, *names_, dof_, constrained_);
    if (!constraints::ProjectOntoCartesianConstraints(*request_,
                                                              &js)) {
      return;
    }
    CopyJointsIntoState(state, js, dof_, constrained_);
  }

  const MotionPlanRequest* request_;
  const std::vector<std::string>* names_;
  std::size_t dof_;
  bool constrained_ = false;
  ob::StateSamplerPtr default_;
  std::mt19937 rng_;
};

template <typename Planner>
ob::PlannerPtr ImportLazyGraph(const ob::PlannerData& data) {
  if constexpr (std::is_constructible_v<Planner, const ob::PlannerData&>) {
    auto planner = std::make_shared<Planner>(data);
    planner->clearValidity();
    return planner;
  }
  return nullptr;
}

// LazyPRM imports vertices and edges with unknown validity. Its query checks
// candidate paths against this request's SI, including changed obstacles.
ob::PlannerPtr RestoreRoadmap(const RoadmapFile& file,
                              const ob::SpaceInformationPtr& si,
                              const ob::OptimizationObjectivePtr& objective,
                              const std::function<double()>& remaining,
                              std::string* error) {
  PersistentRoadmap graph;
  if (!file.Load(&graph, error)) return nullptr;
  if (graph.vertices.empty()) return nullptr;
  si->setup();
  std::vector<ob::ScopedState<>> states;
  states.reserve(graph.vertices.size());
  ob::PlannerData data(si);
  std::vector<int> indices(graph.vertices.size(), -1);
  for (std::size_t i = 0; i < graph.vertices.size(); ++i) {
    if (remaining() <= 0) return nullptr;
    states.emplace_back(si->getStateSpace());
    auto* state = states.back().get();
    const auto& q = graph.vertices[i];
    std::copy(q.begin(), q.end(),
              state->as<ob::RealVectorStateSpace::StateType>()->values);
    // Continuous joint charts move with the start state.
    if (si->satisfiesBounds(state))
      indices[i] = data.addVertex(ob::PlannerDataVertex(state));
  }
  if (!data.numVertices()) return nullptr;
  for (const auto& [a, b] : graph.edges) {
    if (remaining() <= 0) return nullptr;
    if (indices[a] < 0 || indices[b] < 0) continue;
    const auto* from = states[a].get();
    const auto* to = states[b].get();
    const auto cost = objective ? objective->motionCost(from, to)
                                : ob::Cost(si->distance(from, to));
    if (!std::isfinite(cost.value())) continue;
    data.addEdge(indices[a], indices[b], ob::PlannerDataEdge(), cost);
  }
  return file.planner == "LazyPRMstar" ? ImportLazyGraph<og::LazyPRMstar>(data)
                                       : ImportLazyGraph<og::LazyPRM>(data);
}

bool SaveRoadmap(const RoadmapFile& file, const ob::PlannerPtr& planner,
                 std::string* error) {
  ob::PlannerData data(planner->getSpaceInformation());
  planner->getPlannerData(data);
  PersistentRoadmap graph;
  graph.vertices.reserve(data.numVertices());
  std::vector<unsigned> neighbors;
  for (unsigned i = 0; i < data.numVertices(); ++i) {
    const auto* state = data.getVertex(i).getState();
    const auto* q = state->as<ob::RealVectorStateSpace::StateType>()->values;
    graph.vertices.emplace_back(q, q + file.joints.size());
    neighbors.clear();
    data.getEdges(i, neighbors);
    // OMPL exports both directions of each undirected edge.
    std::sort(neighbors.begin(), neighbors.end());
    for (unsigned j : neighbors)
      if (i < j) graph.edges.emplace_back(i, j);
  }
  return file.Store(graph, error);
}

}  // namespace

bool OmplPlanner::Init(const std::string& planner_id) {
  planner_id_ = planner_id.empty() ? "ompl" : planner_id;
  configs_.clear();
  by_name_.clear();
  const auto conf_path = OmplConfigPath();
  if (!conf_path.empty()) {
    std::string error;
    if (!LoadOmplPlannerConfigsFile(conf_path, &configs_, &error)) {
      AERROR << error;
      return false;
    }
  } else {
    configs_ = DefaultOmplPlannerConfigs();
  }
  for (const auto& c : configs_) by_name_[c.name] = c;
  if (!by_name_.count(planner_id_) && CanonicalOmplPlanner(planner_id_).empty())
    return false;
  sampler_manager_.LoadExternalPluginDescriptions("");
  return true;
}

::automanip::proto::MotionPlanResponse OmplPlanner::Plan(const MotionPlanRequest& request_in) {
  const auto started = std::chrono::steady_clock::now();
  MotionPlanRequest request = request_in;
  if (!std::isfinite(request.pb.planning_time()) || request.pb.planning_time() < 0) {
    proto::MotionPlanResponse invalid;
    invalid.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    invalid.set_error("Invalid OMPL planning time");
    return invalid;
  }
  proto::MotionPlanResponse response;
  const auto id =
      request.pb.planner_id().empty() ? planner_id_ : request.pb.planner_id();
  const auto found = by_name_.find(id);
  const auto* config = request.ompl_config.get();
  if (!config && found != by_name_.end()) config = &found->second;
  const auto type = CanonicalOmplPlanner(config ? config->planner_id : id);
  const bool wrong_group =
      config && !request.pb.group().empty() &&
      config->name.find('[') != std::string::npos &&
      config->name.substr(0, config->name.find('[')) != request.pb.group();
  const bool wrong_planner = config && id != config->name && id != "ompl" &&
                             id != "ompl_interface" &&
                             CanonicalOmplPlanner(id) != type;
  if (type.empty() || wrong_group || wrong_planner ||
      (config && !ValidOmplConfig(*config))) {
    response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    response.set_error("Invalid OMPL planner or configuration: " + id);
    return response;
  }
  const bool clearance = config && config->clearance_weight > 0;
  if (clearance && !request.scene) {
    response.set_error_code(ErrorCode::INVALID_ROBOT_STATE);
    response.set_error("OMPL clearance optimization requires a planning scene");
    return response;
  }
  double goal_tol = request.pb.goal_joint_tolerance() > 0
                        ? request.pb.goal_joint_tolerance()
                        : 1e-3;
  const double lvs_frac =
      config ? config->longest_valid_segment_fraction : 0.01;
  if (config) {
    const double time = request.pb.planning_time();
    if (time == 0 || time > config->planning_time)
      request.pb.set_planning_time(config->planning_time);
    if (request.pb.max_attempts() <= 0 ||
        request.pb.max_attempts() > config->max_attempts)
      request.pb.set_max_attempts(config->max_attempts);
    goal_tol = std::min(goal_tol, config->goal_joint_tolerance);
    request.pb.set_goal_joint_tolerance(goal_tol);
  }
  if ((!(request.pb.position_constraints_size() == 0) ||
       !(request.pb.orientation_constraints_size() == 0) ||
       !(request.pb.joint_constraints_size() == 0)) &&
      request.pb.start_state().position_size() > 0) {
    automsgs::msgs::sensor_msgs::JointState s = request.pb.start_state();
    if (sampler_manager_.Project(request, &s)) {
      *request.pb.mutable_start_state() = std::move(s);
    }
  }

  if (!model::PrepareJointGoal(request.model.get(), request.pb.start_state(),
                               request.pb.mutable_goal_state())) {
    response.set_error_code(ErrorCode::INVALID_ROBOT_STATE);
    response.set_error("OMPL: invalid start/goal");
    return response;
  }

  {
    std::string cerr;
    const ErrorCode ccode =
        constraints::EvaluateRequestConstraints(request, &cerr);
    if (ccode != ErrorCode::SUCCESS) {
      response.set_error_code(ccode);
      response.set_error(cerr.empty() ? "OMPL constraint pre-check failed" : cerr);
      return response;
    }
  }

  if (!StateValid(request, request.pb.start_state())) {
    response.set_error_code(ErrorCode::START_STATE_IN_COLLISION);
    response.set_error("OMPL: start invalid (collision/constraints)");
    return response;
  }
  if (!StateValid(request, request.pb.goal_state())) {
    response.set_error_code(ErrorCode::GOAL_IN_COLLISION);
    response.set_error("OMPL: goal invalid (collision/constraints)");
    return response;
  }

  std::vector<std::string> names;
  if (request.pb.goal_state().name_size() > 0) {
    names.assign(request.pb.goal_state().name().begin(),
                 request.pb.goal_state().name().end());
  } else {
    names.assign(request.pb.start_state().name().begin(),
                 request.pb.start_state().name().end());
  }
  const std::size_t dof =
      static_cast<std::size_t>(request.pb.start_state().position_size());
  const bool use_css = HasCartesianConstraints(request);
  const bool persistent = config && !config->roadmap_path.empty();
  RoadmapFile roadmap;
  if (persistent) {
    const bool import_supported =
        type == "LazyPRMstar"
            ? std::is_constructible_v<og::LazyPRMstar, const ob::PlannerData&>
            : std::is_constructible_v<og::LazyPRM, const ob::PlannerData&>;
    if (!import_supported) {
      response.set_error_code(ErrorCode::PLANNING_FAILED);
      response.set_error("OMPL backend lacks LazyPRM PlannerData import");
      return response;
    }
    if (use_css || !request.scene || names.size() != dof || !dof) {
      response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
      response.set_error(
          "Persistent LazyPRM requires named joint space and a scene");
      return response;
    }
    roadmap = {config->roadmap_path, type, request.pb.group(), names};
    for (const auto& name : names) {
      if (name.empty() || name.find_first_of("\r\n") != std::string::npos) {
        response.set_error_code(ErrorCode::INVALID_ROBOT_STATE);
        response.set_error("Invalid joint name for persistent roadmap");
        return response;
      }
    }
  }

  auto ambient =
      std::make_shared<ob::RealVectorStateSpace>(static_cast<unsigned>(dof));
  ob::RealVectorBounds bounds(static_cast<unsigned>(dof));
  for (std::size_t i = 0; i < dof; ++i) {
    const std::string n = i < names.size() ? names[i] : "";
    if (model::IsContinuousJoint(request.model.get(), n)) {
      // Center the periodic chart on the start. A million-radian sampling
      // range would also make OMPL's fractional collision resolution useless.
      const double q = request.pb.start_state().position(static_cast<int>(i));
      bounds.setLow(static_cast<unsigned>(i), q - std::acos(-1.0));
      bounds.setHigh(static_cast<unsigned>(i), q + std::acos(-1.0));
      continue;
    }
    bounds.setLow(static_cast<unsigned>(i), GetJointLowerBound(request, n));
    bounds.setHigh(static_cast<unsigned>(i), GetJointUpperBound(request, n));
  }
  ambient->setBounds(bounds);

  ob::StateSpacePtr space = ambient;
  std::shared_ptr<TipPoseConstraint> tip_constraint;
  if (use_css) {
    tip_constraint = std::make_shared<TipPoseConstraint>(
        &request, &names, static_cast<unsigned>(dof));
    auto css =
        std::make_shared<ob::ProjectedStateSpace>(ambient, tip_constraint);
    css->setup();
    space = css;
    AINFO << "OmplPlanner using ProjectedStateSpace manifold_dim="
          << tip_constraint->getCoDimension();
  }

  if (HasCartesianConstraints(request) || !(request.pb.joint_constraints_size() == 0)) {
    space->setStateSamplerAllocator(
        [&](const ob::StateSpace* ss) -> ob::StateSamplerPtr {
          return std::make_shared<CartesianProjectingSampler>(
              ss, &request, &names, dof, use_css);
        });
  }

  ob::SpaceInformationPtr si;
  if (use_css) {
    si = std::make_shared<ob::ConstrainedSpaceInformation>(space);
  } else {
    si = std::make_shared<ob::SpaceInformation>(space);
  }
  og::SimpleSetup setup(si);
  setup.setStateValidityChecker([&](const ob::State* state) {
    return StateValid(request, StateToJoint(state, names, dof, use_css));
  });
  setup.getSpaceInformation()->setStateValidityCheckingResolution(lvs_frac);

  ob::ScopedState<> start(space);
  ob::ScopedState<> goal(space);
  CopyJointsIntoState(start.get(), request.pb.start_state(), dof, use_css);
  CopyJointsIntoState(goal.get(), request.pb.goal_state(), dof, use_css);
  if (use_css && tip_constraint) {
    Eigen::VectorXd xs(static_cast<Eigen::Index>(dof));
    Eigen::VectorXd xg(static_cast<Eigen::Index>(dof));
    for (std::size_t i = 0; i < dof; ++i) {
      xs[static_cast<Eigen::Index>(i)] = request.pb.start_state().position(static_cast<int>(i));
      xg[static_cast<Eigen::Index>(i)] = request.pb.goal_state().position(static_cast<int>(i));
    }
    tip_constraint->project(xs);
    tip_constraint->project(xg);
    CopyJointsIntoState(start.get(), [&] {
      automsgs::msgs::sensor_msgs::JointState js = request.pb.start_state();
      ResizeJointState(&js, static_cast<int>(dof));
      for (std::size_t i = 0; i < dof; ++i) {
        js.set_position(static_cast<int>(i), xs[static_cast<Eigen::Index>(i)]);
      }
      return js;
    }(), dof, use_css);
    CopyJointsIntoState(goal.get(), [&] {
      automsgs::msgs::sensor_msgs::JointState js = request.pb.goal_state();
      ResizeJointState(&js, static_cast<int>(dof));
      for (std::size_t i = 0; i < dof; ++i) {
        js.set_position(static_cast<int>(i), xg[static_cast<Eigen::Index>(i)]);
      }
      return js;
    }(), dof, use_css);
  }
  // Path constraints restrict intermediate states. Satisfying them at the
  // start does not satisfy the requested joint goal.
  setup.setStartAndGoalStates(start, goal, goal_tol);

  auto si_plan = setup.getSpaceInformation();
  ob::OptimizationObjectivePtr objective;
  if (clearance) {
    auto combined = std::make_shared<ob::MultiOptimizationObjective>(si_plan);
    combined->addObjective(
        std::make_shared<ob::PathLengthOptimizationObjective>(si_plan), 1.0);
    combined->addObjective(std::make_shared<ProximityObjective>(
                               si_plan, *request.scene, names, use_css,
                               config->clearance_distance),
                           config->clearance_weight);
    objective = combined;
  } else if (type == "RRTstar") {
    objective = std::make_shared<ob::PathLengthOptimizationObjective>(si_plan);
  }
  if (objective) setup.setOptimizationObjective(objective);
  auto make_planner = [&](const std::string& t) -> ob::PlannerPtr {
    if (t == "PRMstar") return std::make_shared<og::PRMstar>(si_plan);
    if (t == "LazyPRM") return std::make_shared<og::LazyPRM>(si_plan);
    if (t == "LazyPRMstar") return std::make_shared<og::LazyPRMstar>(si_plan);
    if (t == "PRM") {
      return std::make_shared<og::PRM>(si_plan);
    }
    if (t == "RRT") {
      return std::make_shared<og::RRT>(si_plan);
    }
    if (t == "RRTstar") {
      return std::make_shared<og::RRTstar>(si_plan);
    }
    if (t == "KPIECE") {
      return std::make_shared<og::KPIECE1>(si_plan);
    }
    if (t == "BiTRRT") {
      return std::make_shared<og::BiTRRT>(si_plan);
    }
    if (t == "EST") {
      return std::make_shared<og::EST>(si_plan);
    }
    return std::make_shared<og::RRTConnect>(si_plan);
  };

  const double timeout =
      request.pb.planning_time() > 0.0 ? request.pb.planning_time() : 1.0;
  const int attempts = std::max(1, request.pb.max_attempts());
  const auto remaining = [&] {
    if (request.StopRequested()) return 0.0;
    return timeout - std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - started)
                         .count();
  };
  const auto termination = [&](double seconds) {
    auto timer = ob::timedPlannerTerminationCondition(seconds);
    if (!request.stop_requested) return timer;
    return ob::plannerOrTerminationCondition(
        timer, ob::PlannerTerminationCondition(request.stop_requested));
  };
  ob::PlannerStatus status = ob::PlannerStatus::TIMEOUT;
  if (attempts == 1) {
    ob::PlannerPtr planner;
    if (persistent) {
      std::string error;
      planner = RestoreRoadmap(roadmap, si_plan, objective, remaining, &error);
      if (!error.empty()) {
        response.set_error_code(ErrorCode::PLANNING_FAILED);
        response.set_error(error);
        return response;
      }
    }
    setup.setPlanner(planner ? planner : make_planner(type));
    const double left = remaining();
    if (left > 0) status = setup.solve(termination(left));
  } else {
    // Bound concurrency without changing the requested planner or restarting
    // the request clock for each batch.
    ot::ParallelPlan parallel(setup.getProblemDefinition());
    for (int pending = attempts; pending > 0 && remaining() > 0;) {
      const int count = std::min(pending, 4);
      parallel.clearPlanners();
      for (int i = 0; i < count; ++i) parallel.addPlanner(make_planner(type));
      const double left = remaining();
      if (left <= 0) break;
      status =
          parallel.solve(termination(left * count / pending), 1, count, true);
      if (status == ob::PlannerStatus::EXACT_SOLUTION) break;
      pending -= count;
    }
  }
  if (request.StopRequested()) {
    response.clear_trajectory();
    response.set_error_code(ErrorCode::PREEMPTED);
    response.set_error("OMPL planning interrupted");
    return response;
  }
  if (status != ob::PlannerStatus::EXACT_SOLUTION) {
    response.set_error_code(remaining() <= 0 ? ErrorCode::TIMED_OUT
                                             : ErrorCode::PLANNING_FAILED);
    response.set_error("OMPL " + type + " found no exact solution");
    return response;
  }

  const double simplify_budget = remaining();
  og::PathGeometric path = setup.getSolutionPath();
  if (simplify_budget > 0) {
    setup.simplifySolution(termination(simplify_budget));
    const auto& simplified = setup.getSolutionPath();
    if (!clearance || objective->isCostBetterThan(simplified.cost(objective),
                                                  path.cost(objective)))
      path = simplified;
  }
  if (clearance && !std::isfinite(path.cost(objective).value())) {
    response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
    response.set_error("OMPL path has invalid clearance cost");
    return response;
  }
  const unsigned int n_interp = std::max(
      2u, static_cast<unsigned int>(
              std::max(path.getStateCount(), static_cast<std::size_t>(10)) *
              2u));
  path.interpolate(n_interp);

  response.mutable_trajectory()->Clear();
  for (std::size_t i = 0; i < path.getStateCount(); ++i) {
    automsgs::msgs::sensor_msgs::JointState wp =
        StateToJoint(path.getState(i), names, dof, use_css);
    if (HasCartesianConstraints(request) &&
        !constraints::ProjectOntoCartesianConstraints(request, &wp)) {
      response.clear_trajectory();
      response.set_error_code(ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS);
      response.set_error("OMPL Cartesian projection failed");
      return response;
    }
    AddTrajectoryPoint(response.mutable_trajectory(), wp, 0.05 * static_cast<double>(i));
  }

  // Cartesian projection can move the endpoint after OMPL reports success.
  const auto& output = response.trajectory();
  double residual = 0;
  if (output.points_size()) {
    const auto& last = output.points(output.points_size() - 1);
    for (int j = 0; j < last.positions_size(); ++j) {
      residual = std::hypot(residual, last.positions(j) -
                                       request.pb.goal_state().position(j));
    }
  }
  if (!output.points_size() || !(residual <= goal_tol)) {
    response.clear_trajectory();
    response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
    response.set_error("OMPL endpoint outside joint goal tolerance");
    return response;
  }
  if (!constraints::SatisfiesPathConstraints(request,
                                                     response.trajectory())) {
    response.set_success(false);
    response.set_error_code(ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS);
    response.set_error("OMPL path violates constraints");
    *response.mutable_trajectory() = {};
    return response;
  }
  if (request.scene &&
      !request.scene->IsPathValidDense(response.trajectory(), 4)) {
    response.set_success(false);
    response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
    response.set_error("OMPL path fails dense collision check");
    *response.mutable_trajectory() = {};
    return response;
  }

  if (request.StopRequested()) {
    response.clear_trajectory();
    response.set_error_code(ErrorCode::PREEMPTED);
    response.set_error("OMPL planning interrupted");
    return response;
  }
  if (persistent) {
    std::string error;
    if (!SaveRoadmap(roadmap, setup.getPlanner(), &error)) {
      response.clear_trajectory();
      response.set_error_code(ErrorCode::PLANNING_FAILED);
      response.set_error(error);
      return response;
    }
  }
  response.set_success(true);
  response.set_error_code(ErrorCode::SUCCESS);
  return response;
}

common::PlannerInterface::SharedPtr CreateOmplPlanner() {
  return std::make_shared<OmplPlanner>();
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(OmplPlanner, common::PlannerInterface);

}  // namespace planner
}  // namespace automanip
