#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <iostream>
#include <utility>

namespace routing_engines
{
namespace
{
constexpr fpga::Coord original_site{61, 71};
constexpr fpga::Coord stranded_site{52, 88};
constexpr fpga::Coord selected_site{52, 86};
constexpr fpga::Coord sink_crossbar{53, 86};
constexpr int selected_slot = 143;
constexpr int sibling_local = 122;
constexpr int arrival = 244;

// Check that Moving still owns the sibling's arrival and pin during the first input reconnection.
// Called by the case889() routing observer before and after I0.
bool siblingGroundingHeld(fpga::Tile &crossbar)
{
    return crossbar.cb.dst_busy.nodes.testBit(arrival) &&
           crossbar.cb.local_busy.nodes.testBit(sibling_local) &&
           crossbar.isPinNodeLeased(sibling_local) &&
           fpga::findNetOwnersByNode(crossbar, fpga::CB_NODE_DST, arrival).empty();
}
} // namespace

void case889()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &move = checkpoint.trigger;
    require(move.from && move.to && move.from_port == "O" && move.to_port == "I2" &&
                move.from->makeName(FULL_NAME_LIMIT).ends_with("$29509") &&
                move.to->makeName(FULL_NAME_LIMIT).ends_with("$29525") &&
                move.from->coord == original_site && move.from->pos == 135,
            "checkpoint must precede the captured 29509 relocation");
    auto &cell = *move.from;
    auto &crossbar = *checkpoint.device.getTile(sink_crossbar.x, sink_crossbar.y);

    bool reproduced_candidate = false;
    bool tried_stranded_inputs = false;
    bool reserved_before_i0 = false;
    bool reserved_after_i0 = false;
    bool i0_completed = false;
    bool handed_to_i5 = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (cell.coord == stranded_site && cell.pos == 7)
        {
            reproduced_candidate |= !entering && operation == "driverMoving" &&
                task.from == &cell && task.to == move.to && task.to_port == move.to_port;
            tried_stranded_inputs |= entering && task.to == &cell && operation == "routeNetTask";
        }
        if (cell.coord != selected_site || cell.pos != selected_slot ||
            task.to != &cell || operation != "routeNetTask")
            return;
        if (entering && task.to_port == "I5")
            handed_to_i5 = !crossbar.cb.dst_busy.nodes.testBit(arrival) &&
                           !crossbar.isPinNodeLeased(sibling_local);
        if (task.to_port != "I0")
            return;
        if (entering)
            reserved_before_i0 = siblingGroundingHeld(crossbar);
        else
        {
            reserved_after_i0 = siblingGroundingHeld(crossbar);
            i0_completed = router.routeTaskIsComplete(task);
        }
    };
    // Observe the rejected candidate and the sibling's leases around I0 at the accepted placement.
    // Called by TaskCongestionDiagnostic through RouteTaskObserver.
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    startMovingStageTimers(router);

    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool completed = router.routeWithDriverMoving(move, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    require(completed, "the captured move did not complete: " + reason);
    require(reproduced_candidate && !tried_stranded_inputs,
            "Moving began routing at the candidate without compatible free Grounding");
    require(cell.coord == selected_site && cell.pos == selected_slot &&
                i0_completed && reserved_before_i0 && reserved_after_i0 && handed_to_i5,
            "I0 did not finish while preserving the reserved I5 Grounding");

    const auto inputs = router.movingInputTasks(cell, move.net);
    require(inputs.size() == 6 && std::ranges::all_of(inputs, [&](const auto &input)
            { return router.routeTaskIsComplete(input); }),
            "Moving did not complete all six inputs in the same call");
    const auto owners = fpga::findNetOwnersByNode(crossbar, fpga::CB_NODE_LOCAL, sibling_local);
    require(crossbar.isPinNodeLeased(sibling_local) && std::ranges::any_of(owners, [&](const auto &owner)
            {
                const auto &binding = owner.net->routes[owner.binding_index];
                return binding.to == &cell && binding.to_port == "I5";
            }), "the completed I5 route does not own its input pin");
    std::cout << "29509 rejected (52,88)/7 and finished all six inputs at (52,86)/143. "
                 "Moving held (53,86)/DST_244 for I5 through I0 reconnection.\n";
}
// Replay the Example 1 relocation and check the live Grounding leases through input reconnection.
// Called by runRoutingEngineRegression() for 8.89_moving_replays_blocked_sibling_grounding.
} // namespace routing_engines
