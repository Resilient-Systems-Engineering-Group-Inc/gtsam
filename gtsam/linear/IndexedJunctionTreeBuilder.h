/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 *
 * See LICENSE for the license information
 *
 * -------------------------------------------------------------------------- */

/**
 * @file    IndexedJunctionTreeBuilder.h
 * @brief   Utilities for building junction trees that track original factor indices.
 * @author  Tzvi Strauss
 */

#pragma once

#include <gtsam/inference/Key.h>
#include <gtsam/inference/Ordering.h>
#include <gtsam/symbolic/SymbolicEliminationTree.h>
#include <gtsam/symbolic/SymbolicFactor.h>
#include <gtsam/symbolic/SymbolicFactorGraph.h>
#include <gtsam/symbolic/SymbolicJunctionTree.h>

#include <unordered_set>

namespace gtsam {

namespace internal {

/// Helper class to track original factor indices.
class IndexedSymbolicFactor : public SymbolicFactor {
 public:
  size_t index_;
  IndexedSymbolicFactor(const KeyVector& keys, size_t index)
      : SymbolicFactor(), index_(index) {
    keys_ = keys;
  }
};

/**
 * @brief Build a SymbolicFactorGraph with IndexedSymbolicFactor from any factor graph
 * @tparam GRAPH Factor graph type (GaussianFactorGraph, NonlinearFactorGraph, etc.)
 * @param graph The input factor graph
 * @param fixedKeys Keys to filter out (e.g., from hard constraints)
 * @return SymbolicFactorGraph with IndexedSymbolicFactor entries
 */
template <typename GRAPH>
SymbolicFactorGraph buildIndexedSymbolicGraph(
    const GRAPH& graph,
    const std::unordered_set<Key>& fixedKeys) {
  SymbolicFactorGraph symbolicGraph;
  symbolicGraph.reserve(graph.size());
  for (size_t i = 0; i < graph.size(); ++i) {
    if (!graph.at(i)) continue;
    KeyVector keys;
    keys.reserve(graph[i]->size());
    for (Key key : graph[i]->keys()) {
      if (!fixedKeys.count(key)) {
        keys.push_back(key);
      }
    }
    // Skip factors that are fully constrained away.
    if (keys.empty()) continue;
    symbolicGraph.emplace_shared<IndexedSymbolicFactor>(keys, i);
  }
  return symbolicGraph;
}

/**
 * @brief Build a SymbolicJunctionTree from a factor graph
 * @tparam GRAPH Factor graph type (GaussianFactorGraph, NonlinearFactorGraph, etc.)
 * @param graph The input factor graph
 * @param ordering The elimination ordering
 * @param fixedKeys Keys to filter out (e.g., from hard constraints)
 * @return SymbolicJunctionTree with IndexedSymbolicFactor entries
 */
template <typename GRAPH>
SymbolicJunctionTree buildIndexedJunctionTree(
    const GRAPH& graph, const Ordering& ordering,
    const std::unordered_set<Key>& fixedKeys = {}) {
  SymbolicFactorGraph symbolicGraph = buildIndexedSymbolicGraph(graph, fixedKeys);
  return SymbolicJunctionTree(
      SymbolicEliminationTree(std::move(symbolicGraph), ordering));
}

}  // namespace internal
}  // namespace gtsam
