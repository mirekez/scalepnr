#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <optional>
#include <vector>

namespace routing_engines
{
void case8149()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$scalepnr_passthrough$78") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$12223") &&
            trigger.to_port == "D" && !router.routeTaskIsComplete(trigger), "expected 78/O to 12223/D");

    std::optional<Task> upstream;
    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || binding.from_port != "O")
                continue;
            const auto name = binding.from->makeName(FULL_NAME_LIMIT);
            if (name.ends_with("$28075"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
            if (name.ends_with("$28076") && binding.to->makeName(FULL_NAME_LIMIT).ends_with("$28075") &&
                binding.to_port == "I0")
                upstream = Task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
        }
    require(upstream && router.routeTaskIsComplete(*upstream) && branches.size() == 7,
            "expected the original input and seven branches at 28075");
    const auto original = std::pair{upstream->from->tile.peer, upstream->from->pos};
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "incomplete original branch of 28075");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving could not finish 78/O to 12223/D. " + reason);
    require(original == std::pair{upstream->from->tile.peer, upstream->from->pos} &&
            router.routeTaskIsComplete(*upstream), "a second driver move disturbed 28076/O to 28075/I0");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "lost an output of 28075 during recursive Moving");
}
// Preserve the already connected input and all siblings when a later output reaches another large tree.
// Called by runRoutingEngineRegression() for 8.149_moving_preserves_site_after_reconnecting_a_sibling.
// Each sibling has separate route storage and its destination may move independently.
} // namespace routing_engines
