#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteHelpers.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8188()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$6166") && trigger.from_port == "Q" &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28908") && trigger.to_port == "I3" &&
            trigger.to->coord == Coord{55, 100} && !router.routeTaskIsComplete(trigger),
            "expected pending Basic routing connection 6166/Q to 28908/I3");

    auto &output = checkpoint.module->nets.at(1023);
    const auto branch = [&](size_t index)
    {
        auto &binding = output.routes.at(index);
        return Task{binding.from, binding.to, &output, binding.from_port, binding.to_port, binding.route_name};
    };
    // Resolve the two sink connections of the adapter in the captured placement.
    // Called by case8188() before Moving.
    const auto leaf = branch(0);
    const auto sibling = branch(1);
    require(leaf.from && leaf.from == sibling.from && leaf.from->makeName(FULL_NAME_LIMIT).ends_with("passthrough$573") &&
            leaf.from->coord == trigger.to->coord && leaf.to->makeName(FULL_NAME_LIMIT).ends_with("$28907") &&
            leaf.to_port == "I2" && sibling.to->makeName(FULL_NAME_LIMIT).ends_with("$12478") && sibling.to_port == "D" &&
            router.routeTaskIsComplete(leaf) && router.routeTaskIsComplete(sibling),
            "expected both branches of adapter 573 to be routed before Moving");
    const auto *original = fpga::routeBindingStorage(output.routes.at(1));
    require(original && original->size() == 18 && original->at(4).to == Coord{15, 103},
            "expected the surviving branch to pass through (15,103)");
    const std::vector<fpga::Wire> tail(original->begin() + 5, original->end());

    // Moving 6166 instead would leave the entire output fork untouched.
    trigger.from->outline.fixed = true;
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, trigger, true);
    const bool connected = active.finish(router.routeTaskOrFail(trigger, "Basic routing", false, false, true));
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "failed to reconnect 6166/Q to 28908/I3");
    require(trigger.from->coord == Coord{10, 64} && trigger.from->pos == 132 &&
            trigger.to->coord != Coord{55, 100} && leaf.from->coord == trigger.to->coord,
            "Moving must relocate 28908 and adapter 573 while keeping 6166 fixed");
    require(router.routeTaskIsComplete(leaf) && router.routeTaskIsComplete(sibling),
            "Moving must reconnect both sinks of the relocated output");
    const auto *live = fpga::routeBindingStorage(output.routes.at(1));
    require(live && live->size() >= tail.size() &&
            std::equal(tail.begin(), tail.end(), live->end() - tail.size(), pnr::samePhysicalFragment),
            "rerouting the private leaf discarded the retained path to 12478/D");
}
// Hold the driver fixed and require sink Moving to reconnect a private leaf and retain its sibling.
// Called by runRoutingEngineRegression() for 8.188_moving_reroutes_private_leaf_after_fork_split.
} // namespace routing_engines
