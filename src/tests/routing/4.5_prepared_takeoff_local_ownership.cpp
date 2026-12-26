#include "Mesh.h"
#include "RouteHelpers.h"

namespace routing_engines
{

// Keep a proved Takeoff LOCAL owned by its driver across an occupied-SRC commit.
// Called by case45() for a fixed connection and for sink Moving.
static void checkPreparedOutputOwner(bool move_sink)
{
    Mesh mesh;
    constexpr int second_local = 11;
    const Coord source{2, 4}, first_sink{8, 4}, second_sink{8, 6};
    auto &first = mesh.cell(source, "first_driver", {{"O", true}});
    auto &second = mesh.cell(source, "second_driver", {{"O", true}}, false, "LUT6", 7);
    auto &load = mesh.cell(first_sink, "first_sink", {{"I0", false}});
    auto &peer = mesh.cell(move_sink ? Coord{7, 7} : second_sink, "second_sink", {{"I0", false}});
    first.outline.fixed = second.outline.fixed = load.outline.fixed = true;
    peer.outline.fixed = !move_sink;
    if (move_sink)
        mesh.packable(second_sink);
    auto &resource = mesh.tile(source);
    const int second_output = resource.getNodeNum("LUT6", "O", second.pos);
    resource.tile_type->pin_map.output_nodes[second_output].setBit(output_local);
    resource.tile_type->pin_map.output_nodes[second_output].setBit(second_local);
    resource.cb_type->local_output_nodes.setBit(second_local);
    auto &primary = mesh.net(first, "O", load, "I0", "first");
    auto &alternate = mesh.net(second, "O", peer, "I0", "second");
    auto incoming = mesh.task(primary, first, load);
    auto independent = mesh.task(alternate, second, peer);
    const auto expected_first = mesh.line({source, {4, 4}, first_sink});
    const auto competing = mesh.line({source, {5, 5}, second_sink}, output_local, input_local, 1);
    const auto expected_second = mesh.line({source, {4, 6}, second_sink}, second_local, input_local, 2);
    const auto transit = occupyJump(mesh, expected_first[1]);
    mesh.finalize();

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    require(router.moveUnfinishedTrunk(incoming, nullptr, &reason), reason);
    expectPath(mesh.route(incoming), expected_first);
    expectPath(mesh.route(transit.task), transit.bypass);
    const auto foreign_owner = pnr::route_detail::sourceLocalOwnedByDifferentEndpoint;
    require(!resource.cb.local_busy.nodes.testBit(output_local) &&
                foreign_owner(resource, output_local, second, "O", &alternate),
            "a prepared Takeoff's driver LOCAL must be found through its binding");
    require(!foreign_owner(resource, output_local, first, "O", &primary),
            "the first driver must be able to reuse its own Takeoff LOCAL");
    require(!resource.cb.src_busy.nodes.testBit(competing[1].jump),
            "the competing SRC should remain free despite its occupied LOCAL");
    if (move_sink)
    {
        router.moving_stage = true;
        require(router.moveUnfinishedDestination(independent, nullptr, &reason, false), reason);
    }
    else
        require(router.moveUnfinishedTrunk(independent, nullptr, &reason), reason);
    require(mesh.route(independent).front().local == second_local,
            "a different driver reused the first driver's LOCAL");
    require(first.coord == source && second.coord == source &&
                load.coord == first_sink && peer.coord == second_sink,
            "routing did not preserve the drivers or reach the expected sinks");
    expectPath(mesh.route(independent), expected_second);
    router.checkSharedRoutePrefixOwners(mesh.tech.design);
    mesh.audit();
}

// Exercise both ways to start a route after the first driver commits its Takeoff.
// Called by runRoutingEngineRegression() for 4.5_prepared_takeoff_local_ownership.
void case45()
{
    checkPreparedOutputOwner(false);
    checkPreparedOutputOwner(true);
}

} // namespace routing_engines
