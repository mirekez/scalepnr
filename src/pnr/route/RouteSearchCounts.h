#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace pnr
{

enum class RouteSearchEngine : std::size_t
{
    trace_backward,
    trace_forward,
    forward_join,
    backward_join,
    moving_destination,
    moving_trunk,
    preemption_replacement,
    count
};

inline constexpr auto route_search_engine_count =
    static_cast<std::size_t>(RouteSearchEngine::count);

inline constexpr std::array<std::string_view, route_search_engine_count>
    route_search_engine_names{"trace_backward", "trace_forward", "forward_join",
                              "backward_join",
                              "moving_destination", "moving_trunk", "preemption_replacement"};

using RouteSearchCounts = std::array<std::uint64_t, route_search_engine_count>;

// Count expanded states across all runs. Reporting can sample these counters
// while a blocking search is still active.
inline std::array<std::atomic<std::uint64_t>, route_search_engine_count>
    route_search_expansions{};

// Count one expansion in the routing engine that performed it.
// Called by visitAllFastBackward(), visitAllFastForward(), visitTakeoff(), fastSearchCanReachStart(),
// visitMovingConnectionImpl(), visitTypedLandingEntries(), visitAllReplacementPaths(), visitAllLocalEndpoints(),
// visitAllLocalBackward(), TerminalSearch::buildDepthBounds(), TerminalSearch::visitTerminalIngress(),
// retainBlockedPhysicalIngress() and localIngressMayReachJump().
inline void countRouteSearchExpansion(RouteSearchEngine engine)
{
    route_search_expansions[static_cast<std::size_t>(engine)].fetch_add(
        1, std::memory_order_relaxed);
}

// Sample every engine counter for routing-stage and active-task reports.
// Called by RouteSearchStageReport, TaskCongestionDiagnostic, Mesh.cpp and moving_input_crossbar_replay.cpp.
// Each engine has an independent counter to sample.
inline RouteSearchCounts routeSearchCounts()
{
    RouteSearchCounts snapshot;
    for (std::size_t i = 0; i < snapshot.size(); ++i)
        snapshot[i] = route_search_expansions[i].load(std::memory_order_relaxed);
    return snapshot;
}

} // namespace pnr
