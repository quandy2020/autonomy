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
 * @file decomposition_base.cpp
 * @brief Define how field boundaries are partitioned into work cells.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include "autonomy/planning/planner/fields2cover/decomposition/decomposition_base.hpp"

namespace autonomy::planning::planner::fields2cover::decomp {


F2CCells DecompositionBase::decompose(
    const F2CCells& cells, const obj::DecompObjective& obj) {
  return merge(split(cells, obj), obj);
}

F2CCells DecompositionBase::split(
    const F2CCells& cells, const obj::DecompObjective& obj) {
  return cells.SplitByLine(GenSplitLines(cells, obj));
}

F2CCells DecompositionBase::merge(
    const F2CCells& cells, const obj::DecompObjective& obj) {
  return cells;
}


}  // namespace autonomy::planning::planner::fields2cover::decomp

