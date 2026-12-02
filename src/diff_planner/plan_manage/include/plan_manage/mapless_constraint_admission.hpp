#pragma once

namespace diff_planner {

// Aggregate model decisions for optimizer setup. A CONSTRAINTS result means
// only that at least one validated plane proposal is available; UNKNOWN
// queries remain unknown and the complete candidate still needs independent
// sensor, dynamics, activation and backup checks before it can be executed.
// This describes optimizer guidance only. NO_PROPOSAL includes abstentions;
// it says nothing about free space. INVALID must not reach optimization.
enum class MaplessConstraintAdmission { INVALID, NO_PROPOSAL, CLEAR, CONSTRAINTS };

inline MaplessConstraintAdmission aggregateMaplessConstraintAdmission(
    int unknown_queries, int clear_queries, int constrained_queries, int planes) {
  if (unknown_queries < 0 || clear_queries < 0 || constrained_queries < 0 || planes < 0 ||
      clear_queries + constrained_queries + unknown_queries == 0 ||
      (constrained_queries == 0 && planes != 0) ||
      (constrained_queries > 0 && planes < constrained_queries))
    return MaplessConstraintAdmission::INVALID;
  // Known planes may guide MINCO even when other query labels abstain.
  // This is not a safety admission: setLocalTrajFromOpt independently
  // verifies the actionable trajectory prefix and rejects it on any unknown
  // or stale sensor evidence.
  if (constrained_queries > 0)
    return MaplessConstraintAdmission::CONSTRAINTS;
  if (unknown_queries > 0)
    return MaplessConstraintAdmission::NO_PROPOSAL;
  return MaplessConstraintAdmission::CLEAR;
}

}  // namespace diff_planner
