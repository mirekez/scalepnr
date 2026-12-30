#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteSearchCounts.h"

#include <filesystem>
#include <iostream>

namespace routing_engines
{
void case7127()
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &task = checkpoint.trigger;
    require(router.fanout_stage && !router.moving_stage &&
            task.from == checkpoint.insts.at(40302) && task.from_port == "Q" &&
            task.from->coord == Coord{14, 142} && task.from->pos == 128 &&
            task.to == checkpoint.insts.at(50864) && task.to_port == "I0" &&
            task.to->coord == Coord{14, 164} && task.to->pos == 11 &&
            !router.routeTaskIsComplete(task), "expected the pending second-chunk Fanouts request");

    const auto *branch = checkpoint.device.getTile(15, 150);
    require(branch && branch->cb_type && branch->cb.dst_busy.nodes.testBit(256) &&
            branch->cb_type->dst_local.get(256).nodes.testBit(112) &&
            !branch->cb.local_busy.nodes.testBit(112) && !branch->pin_state.leased_nodes.testBit(112),
            "expected the retained DST and a free direct Landing on LOCAL112");
    std::vector<Task> connected;
    size_t inputs = 0, loads = 0;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || !binding.owner)
                continue;
            Task other{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (!router.routeTaskIsComplete(other))
                continue;
            inputs += other.to == task.to;
            loads += other.from == checkpoint.insts.at(52711);
            connected.push_back(std::move(other));
        }

    require(connected.size() == 28334 && inputs == 3 && loads == 1,
            "expected three routed inputs and one routed passthrough output");
    startMovingStageTimers(router);
    const auto before = pnr::routeSearchCounts();
    require(router.routeTaskOrFail(task, "Fanouts routing", false, false, true) &&
            router.routeTaskIsComplete(task) && !router.routeStageSearchCancelled(),
            "the Fanouts request failed to connect the fourth input");
    const auto after = pnr::routeSearchCounts();
    size_t states = 0;
    for (size_t i = 0; i < after.size(); ++i)
        states += after[i] - before[i];

    for (auto &other : connected)
    {
        router.canonicalizeRouteTaskSource(other);
        require(router.routeTaskIsComplete(other), "lost an existing connection while moving the sink");
    }

    // Count the return input from the output register as well as the input that triggered Moving.
    size_t branches = 0, fragments = 0;
    for (auto &net : checkpoint.module->nets)
        for (auto &binding : net.routes)
        {
            if (binding.to != task.to && binding.from != checkpoint.insts.at(52711))
                continue;
            Task other{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            const auto *path = fpga::routeBindingStorage(binding);
            require(path && router.routeTaskIsComplete(other), "an input or output of the moved sink is incomplete");
            ++branches;
            fragments += path->size();
        }

    const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port, task.to_port, task.net_name);
    require(route && !route->empty(), "missing route to the moved input");
    std::cout << std::format("Fanouts placement=({},{})/{} trigger={} combined={} states={} prior_connections={}\n",
                             task.to->coord.x, task.to->coord.y, task.to->pos, route->size(), fragments, states,
                             connected.size());
    require(task.to->coord == Coord{14, 150} && task.to->pos == 11 && route->size() == 3 &&
            route->front().type == fpga::Wire::WIRE_FORK && route->front().to == Coord{15, 150} &&
            route->front().to_node_type == fpga::CB_NODE_DST && route->front().to_node == 256 &&
            route->at(1).type == fpga::Wire::WIRE_CROSSBAR && route->at(1).local == 256 &&
            route->at(1).jump < 0 && route->back().type == fpga::Wire::WIRE_TILE_PIN &&
            route->back().local == 112, "expected a direct Landing from the sibling branch at (15,150)");
    require(branches == 6 && fragments <= 47, "expected five inputs and the output within 47 stored fragments");
}
// Route the pending fanout and verify that moving its sink keeps all earlier connections.
// Called by runRoutingEngineRegression() for 7.127_moving_reconnects_a_fanout_with_three_routed_inputs.
} // namespace routing_engines
