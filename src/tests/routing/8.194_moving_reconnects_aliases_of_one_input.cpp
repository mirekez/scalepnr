#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <format>

namespace routing_engines
{
void case8194()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12808") &&
            trigger.from_port == "Q" && trigger.from->coord == Coord{30, 20} &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31015") &&
            trigger.to_port == "I1" && trigger.to->coord == Coord{33, 85} &&
            trigger.fanout && !router.routeTaskIsComplete(trigger),
            "expected pending fanout 12808/Q to 31015/I1");

    auto &output = checkpoint.module->nets.at(2870);
    auto &owner = output.routes.at(0);
    auto &alias = output.routes.at(1);
    const auto *path = fpga::routeBindingStorage(owner);
    const auto *branch = fpga::routeBindingStorage(alias);
    require(owner.from && alias.from && owner.from != alias.from &&
            owner.to && owner.to == alias.to && owner.to->makeName(FULL_NAME_LIMIT).ends_with("$31012") &&
            owner.to_port == "I1" && alias.to_port == owner.to_port &&
            path && path->size() == 4 && path->at(1).to == Coord{50, 85} &&
            branch && !branch->empty() && branch->front().type == fpga::Wire::WIRE_FORK,
            "expected two passthrough bindings sharing one arrival at 31012/I1");

    std::vector<Task> complete;
    size_t aliases = 0;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || !binding.owner)
                continue;
            Task task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (!router.routeTaskIsComplete(task))
                continue;
            if (&binding == &owner || &binding == &alias)
                ++aliases;
            complete.push_back(std::move(task));
        }
    require(aliases == 2, "both aliases must be complete at entry");
    startMovingStageTimers(router);
    std::string reason;
    const bool moved = router.routeWithSinkMoving(trigger, nullptr, &reason, false);
    require(moved && trigger.to->coord != Coord{33, 85} && trigger.from->coord == Coord{30, 20} &&
            router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            std::format("failed to move 31015 with driver 12808 held in place ({})", reason));
    for (auto &task : complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), std::format("Moving disconnected {}", task.net_name));
    }
}
// Verify a shared arrival with only one destination can move to a different Landing.
// Called by runRoutingEngineRegression() for 8.194_moving_reconnects_aliases_of_one_input.
} // namespace routing_engines
