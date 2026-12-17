#pragma once

#include "Wire.h"

namespace fpga
{
inline Wire routeFork(Coord at, int kind, int node)
{
    Wire fork;
    fork.type = Wire::WIRE_FORK;
    fork.from = fork.to = at;
    fork.to_node_type = kind;
    fork.to_node = node;
    fork.owns_dst = false;
    return fork;
}
// Describe the exact node where a branch leaves another route of this physical output.
// Called by forkAfter(), fanout routing, Moving and preemption.

inline Wire forkAfter(const Wire &step)
{
    if (step.type == Wire::WIRE_FORK || step.type == Wire::WIRE_ROUTE_EDGE)
        return routeFork(step.to, step.to_node_type, step.to_node);
    if (step.type == Wire::WIRE_TILE_PIN)
        return routeFork(step.to, CB_NODE_LOCAL, step.local);
    if (step.jump >= 0)
        return routeFork(step.to, CB_NODE_DST, step.dst);
    if (step.joint >= 0)
        return routeFork(step.to, CB_NODE_JOINT, step.joint);
    return routeFork(step.to, CB_NODE_DST, step.local);
}
// Identify the exit of a typed edge, compact hop, compact terminal or pin.
// Called by branch creation, driver relocation and forkMatches().

inline bool forkMatches(const Wire &fork, const Wire &step)
{
    if (step.type == Wire::WIRE_FORK || step.to != fork.to || step.anchor_unrouted)
        return false;
    if (step.type == Wire::WIRE_CROSSBAR && step.jump < 0 && step.joint < 0)
        return false;
    const auto end = forkAfter(step);
    return end.to_node_type == fork.to_node_type && end.to_node == fork.to_node;
}
// Match by physical node so vector growth and route binding reordering cannot invalidate a fork.
// Called by ownership transfer, driver relocation, Moving and routing regressions.
}
