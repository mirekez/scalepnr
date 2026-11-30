#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

enum class Arrival { retained_free, retained_owned, new_jump };

void checkTypedGroundingArrival(Arrival arrival)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, target{4, 4}, old_sink{8, 4}, sibling_site{4, 1};
    constexpr int first_joint = 44, middle_joint = 45, last_joint = 46;
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "moving_sink", {{"I0", false}}, true);
    auto &sibling = mesh.cell(sibling_site, "healthy_sink", {{"I0", false}});
    driver.outline.fixed = sibling.outline.fixed = true;
    mesh.packable(target);

    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    mesh.net(driver, "O", sibling, "I0", "trigger");
    auto trigger = mesh.task(net, driver, sink);
    const auto healthy = mesh.task(net, driver, sibling);
    trigger.fanout = arrival == Arrival::retained_owned;

    const Route old_path = mesh.line({source, target, old_sink});
    const Route healthy_path = mesh.line({source, target, sibling_site});
    mesh.arc(target, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(target, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, middle_joint);
    mesh.arc(target, CB_NODE_JOINT, middle_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(target, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    if (arrival == Arrival::retained_free)
    {
        const auto binding = mesh.store(trigger, old_path);
        mesh.cut(trigger, binding, target, old_path[2].jump);
        require(mesh.route(trigger)[1].landing_unrouted &&
                    !mesh.tile(target).cb.dst_busy.nodes.testBit(landing_node),
                "the cut did not release the retained arrival");
    }
    else if (arrival == Arrival::retained_owned)
        mesh.store(healthy, healthy_path);

    mesh.router.moving_stage = true;
    std::string reason;
    const bool completed = mesh.router.moveUnfinishedCell(trigger, nullptr, &trigger, &reason);
    require(completed, reason);
    require(sink.coord == target && mesh.router.routeTaskIsComplete(trigger),
            "the typed Grounding did not complete at the reached Crossbar");
    const Route &route = mesh.route(trigger);
    expectPath(route, {old_path[0], old_path[1], mesh.pin(target, input_local, false)});
    require(!route[1].landing_unrouted && mesh.tile(target).cb.dst_busy.nodes.testBit(landing_node),
            "the finished route kept the arrival open");
    const auto entry = std::ranges::find_if(route, [&](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.from == target &&
               wire.from_node_type == CB_NODE_DST && wire.from_node == landing_node &&
               wire.to_node_type == CB_NODE_JOINT && wire.to_node == first_joint;
    });
    require(entry != route.end() && entry->owns_from == (arrival == Arrival::retained_free),
            "the typed Grounding did not claim exactly the free retained arrival");
    if (arrival == Arrival::retained_owned)
        expectPath(mesh.route(healthy), healthy_path);
    mesh.audit();
}
// Ground a moved sink through typed arcs and audit ownership of its exact arrival.
// Called by case725() for a free retained DST, an owned retained DST and a new jump.

void checkPlacedTypedGroundingArrival()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, relay{2, 4}, target{4, 4}, cut_sink{8, 4};
    constexpr int first_joint = 44, middle_joint = 45, last_joint = 46;
    auto &driver = mesh.cell(source, "placed_driver", {{"O", true}});
    auto &sibling = mesh.cell(cut_sink, "cut_sink", {{"I0", false}});
    auto &sink = mesh.cell(target, "placed_sink", {{"I0", false}});
    driver.outline.fixed = sink.outline.fixed = true;
    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", sink, "I0", "signal");
    const auto victim = mesh.task(net, driver, sibling);
    auto task = mesh.task(net, driver, sink);
    task.fanout = true;

    const Route original = mesh.line({source, relay, target, cut_sink});
    mesh.arc(target, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(target, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, middle_joint);
    mesh.arc(target, CB_NODE_JOINT, middle_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(target, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    const auto binding = mesh.store(victim, original);
    mesh.cut(victim, binding, target, original[3].jump);
    require(mesh.route(victim)[2].landing_unrouted &&
                !mesh.tile(target).cb.dst_busy.nodes.testBit(landing_node),
            "the cut did not open the second retained arrival");

    mesh.router.moving_stage = true;
    require(pnr::route_detail::traceMovingConnection(mesh.router, task),
            "the placed sink could not claim the retained DST for typed Grounding");
    const Route &route = mesh.route(task);
    expectPath(route, {original[0], original[1], original[2], mesh.pin(target, input_local, false)});
    require(route[3].type == Wire::WIRE_ROUTE_EDGE && route[3].owns_from &&
                !route[2].landing_unrouted && mesh.tile(target).cb.dst_busy.nodes.testBit(landing_node),
            "the placed route did not transfer the open lease to the first typed arc");
    require(fpga::hasRouteGaps(mesh.route(victim)), "Grounding changed the original cut route");
    mesh.audit();
}
// Ground a placed sink directly from the second retained DST in a cut sibling's prefix.
// Called by case725() to check arrival ownership in the direct multi-anchor probe.

} // namespace

void case725()
{
    checkTypedGroundingArrival(Arrival::retained_free);
    checkTypedGroundingArrival(Arrival::retained_owned);
    checkTypedGroundingArrival(Arrival::new_jump);
    checkPlacedTypedGroundingArrival();
}
// Compare retained and new arrivals for relocated and already-placed sinks.
// Called by runRoutingEngineRegression() for 7.25_moving_claims_typed_grounding_arrival.

} // namespace routing_engines
