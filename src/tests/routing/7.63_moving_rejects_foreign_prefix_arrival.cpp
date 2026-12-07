#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{

static void checkPrefixArrival(bool typed)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{2, 4}, contested{5, 4}, sink{8, 4};
    constexpr Coord other_driver{3, 7}, other_sink{6, 6}, alternate{5, 6};
    auto requester = connection(mesh, driver, sink);
    auto owner = connection(mesh, other_driver, other_sink);
    const auto expected = mesh.line({driver, alternate, sink});
    const auto occupied = mesh.line({other_driver, contested, other_sink});
    Route through_foreign{mesh.jump(contested, sink, landing_node, 83)};
    mesh.ground(through_foreign, sink, 83);
    Route prefix{mesh.pin(driver, output_local, true)};
    auto departure = mesh.jump(driver, contested, output_local, landing_node, 0, true);
    if (typed)
    {
        Wire edge;
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = edge.to = driver;
        edge.from_node_type = CB_NODE_LOCAL;
        edge.from_node = output_local;
        edge.to_node_type = CB_NODE_SRC;
        edge.to_node = departure.jump;
        prefix.push_back(edge);
        departure = edge;
        departure.to = contested;
        departure.from_node_type = CB_NODE_SRC;
        departure.from_node = edge.to_node;
        departure.to_node_type = CB_NODE_DST;
        departure.to_node = landing_node;
        departure.owns_dst = false;
    }
    departure.owns_landing = false;
    prefix.push_back(departure);
    mesh.finalize();
    const auto binding = mesh.store(requester, prefix);
    require(movingConnectedPrefixSize(requester.net->routes[binding]) == prefix.size(),
            "a free boundary was removed from the connected prefix");
    mesh.store(owner, occupied);
    require(movingConnectedPrefixSize(requester.net->routes[binding]) < prefix.size(),
            "the retained boundary borrowed a DST owned by an unrelated driver");

    mesh.router.moving_stage = true;
    require(traceMovingConnection(mesh.router, requester), "could not use the free departure from the requester");
    expectPath(mesh.route(requester), expected);
    expectPath(mesh.route(owner), occupied);
    mesh.audit();
}
// Reject an unowned arrival when another driver holds the exact destination node.
// Called by case763() for compact JUMPs and typed route edges.

void case763()
{
    checkPrefixArrival(false);
    checkPrefixArrival(true);
}
// Check prefix validation and normal Moving reconnection on an existing partial route.
// Called by runRoutingEngineRegression() for 7.63_moving_rejects_foreign_prefix_arrival.

} // namespace routing_engines
