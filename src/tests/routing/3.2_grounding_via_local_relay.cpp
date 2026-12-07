#include "Mesh.h"
#include "FastSearch.h"
#include "LocalSearch.h"
#include "RouteTileVisit.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

// Route a fixed input through a typed LOCAL relay and check the relay's live lease.
// Called by case32() with a free or owned relay and with available or exhausted RouteEndpoints.
void checkLocalRelayGrounding(bool owned_relay, size_t docking_budget)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{4, 3}, sink{5, 4};
    const auto task = connection(mesh, source, sink);
    constexpr int relay = 150;
    const auto arrival = mesh.jump(source, sink, output_local, landing_node, 0, true);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    mesh.arc(sink, CB_NODE_LOCAL, relay, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_LOCAL, input_local, CB_NODE_LOCAL, relay);

    if (owned_relay)
    {
        const Coord other_source{5, 5};
        auto &driver = mesh.cell(other_source, "foreign_driver", {{"O", true}});
        auto &load = mesh.cell(sink, "foreign_sink", {{"I1", false}}, false, "LUT6", 11);
        mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 11}].setBit(relay);
        auto &signal = mesh.net(driver, "O", load, "I1", "foreign");
        auto other = mesh.task(signal, driver, load, "I1");
        Route existing{mesh.pin(other_source, output_local, true),
                       mesh.jump(other_source, sink, output_local, landing_node + 1, 1, true)};
        mesh.ground(existing, sink, landing_node + 1, relay);
        mesh.store(other, std::move(existing));
    }

    mesh.finalize();
    Route result;
    NodeMask pins;
    pins.setBit(input_local);
    bool complete = false;
    const bool routed = pnr::route_detail::traceFixedConnection(
        mesh.tile(source), mesh.tile(sink), output_local, *task.to, task.to_port,
        result, 80, false, {}, &complete, &mesh.router.route_stats, &mesh.router,
        task.net, false, task.from, task.from_port, task.net_name, pins,
        false, nullptr, false, false, nullptr, {}, &docking_budget);
    if (owned_relay)
    {
        require(!routed && !complete && result.empty(), "Grounding reused a foreign LOCAL");
    }
    else
    {
        require(routed && complete, "fixed Grounding could not route through a free LOCAL relay");
        expectPath(result, {arrival, mesh.pin(sink, input_local, false)});
        require(std::ranges::any_of(result, [](const Wire &edge) {
            return edge.type == Wire::WIRE_ROUTE_EDGE &&
                   edge.from_node_type == CB_NODE_LOCAL && edge.from_node == relay &&
                   edge.to_node_type == CB_NODE_LOCAL && edge.to_node == input_local;
        }), "route did not record the typed LOCAL-to-LOCAL arc");
        require(mesh.tile(sink).cb.local_busy.nodes.testBit(relay), "route did not lease its LOCAL relay");
        fpga::releaseRouteLeases(result);
        result.insert(result.begin(), mesh.pin(source, output_local, true));
        mesh.store(task, std::move(result));
    }
    mesh.audit();
}

void checkResolvedLocalGrounding()
{
    using namespace fpga;
    Mesh mesh;
    const Coord anchor{4, 3}, sink{5, 4};
    constexpr int relay = 150;
    mesh.arc(anchor, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    CBType::ResolvedLocal link{};
    link.delta = sink - anchor;
    link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
    link.target_nodes.setBit(input_local);
    mesh.tile(anchor).cb_type->local_by_local[relay].push_back(link);
    mesh.finalize();

    NodeMask pins;
    pins.setBit(input_local);
    const auto proof = pnr::fastSearchToGroundingAnchor(mesh.tile(anchor), landing_node, {},
                                         mesh.tile(sink), pins);
    require(proof.success && proof.fragments.size() == 3,
            "a DST without a free SRC lost its resolved LOCAL Grounding");
    const auto &arc = proof.fragments[1];
    require(arc.type == Wire::WIRE_ROUTE_EDGE && pnr::sameCoord(arc.from, anchor) &&
                pnr::sameCoord(arc.to, sink) && arc.from_node_type == CB_NODE_LOCAL &&
                arc.from_node == relay && arc.to_node_type == CB_NODE_LOCAL &&
                arc.to_node == input_local,
            "Grounding did not use the exact resolved LOCAL link to the sink");
    mesh.audit();
}
// Prove Grounding on another Tile through a resolved LOCAL when the anchor has no free SRC.
// Called by case32() for the cross-Tile typed path.

void checkBackwardGroundingDistance(int distance, bool connects)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, sink{8, 4};
    constexpr int relay = 150;
    const Coord entry{sink.x - distance, sink.y};
    const auto jump = mesh.jump(source, entry, output_local, landing_node, 0, true);
    mesh.arc(entry, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    connection(mesh, source, sink);
    for (int x = entry.x; x < sink.x; ++x)
    {
        auto &from = mesh.tile({x, sink.y});
        const auto &to = mesh.tile({x + 1, sink.y});
        CBType::ResolvedLocal link{};
        link.delta = to.coord - from.coord;
        link.target_cb_type_id = to.cb_type->type_id;
        link.target_nodes.setBit(x + 1 == sink.x ? input_local : relay);
        from.cb_type->local_by_local[relay].push_back(link);
    }
    mesh.finalize();

    // The shared topology contains both chains. Only the connection's radius
    // restricts the backward Grounding walk.
    auto index = mesh.router.backwardResolveIndex(sink, 5);
    NodeMask pins;
    pins.setBit(input_local);
    const auto takeoff = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == source && src == jump.jump;
    };
    const auto result = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), pins, source, index, takeoff);
    require(result.success == connects, "backward Grounding used the wrong LOCAL link distance");
    if (connects)
    {
        expectPath(result.fragments, {jump, mesh.pin(sink, input_local, false)});
        const auto local_links = std::ranges::count_if(result.fragments, [](const Wire &edge)
        {
            return edge.type == Wire::WIRE_ROUTE_EDGE && edge.from != edge.to &&
                   edge.from_node_type == CB_NODE_LOCAL && edge.to_node_type == CB_NODE_LOCAL;
        });
        require(local_links == distance, "backward Grounding lost its resolved LOCAL links");
    }
    else
        require(result.expanded == 0, "a remote DST started the angle-guided trace");
    mesh.audit();
}
// Offer an incoming DST to the backward trace only when its LOCAL chain stays near the sink.
// Called by case32() with chains ending on either side of the bounded index.
// Each fixture Tile needs a separate resolved link to the next Crossbar.

// Verify that an exhausted JOINT learns from a lease outside the current path.
// Called by case32() for a leased LOCAL and a reserved JOINT.
void checkJointDstDeadend(bool reserved_predecessor)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{4, 3}, sink{5, 4};
    constexpr int relay = 150, joint = 61, predecessor_joint = 62;
    mesh.jump(source, sink, output_local, landing_node, 0, true);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    if (reserved_predecessor)
    {
        mesh.arc(sink, CB_NODE_LOCAL, relay, CB_NODE_JOINT, predecessor_joint);
        mesh.arc(sink, CB_NODE_JOINT, predecessor_joint, CB_NODE_JOINT, joint);
    }
    else
    {
        mesh.arc(sink, CB_NODE_LOCAL, relay, CB_NODE_JOINT, joint);
    }
    mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &tile = mesh.tile(sink);
    const auto free_state = tile.cb;
    NodeMask reserved;
    if (reserved_predecessor)
        reserved.setBit(predecessor_joint);
    else
        tile.cb.local_busy.nodes.setBit(relay);
    NodeMask pins;
    pins.setBit(input_local);
    auto probe = [&](size_t allowance)
    {
        return pnr::fastSearchToGroundingAnchor(mesh.tile(source), output_local, {}, tile, pins,
            -1, ROUTE_DIAGNOSTIC_RADIUS, false, reserved, nullptr, true, false, &allowance);
    };
    require(!probe(1).success && !tile.cb.joint_dst_deadend.nodes.testBit(joint),
            "exhausted Grounding marked a JOINT without completing its visit");
    {
        const pnr::RouteTileVisit prior_hop{&tile};
        require(!probe(64).success && !tile.cb.joint_dst_deadend.nodes.testBit(joint),
                "a JOINT was marked while a previous hop could own its predecessor");
    }
    require(!probe(64).success && tile.cb.joint_dst_deadend.nodes.testBit(joint),
            "an exhausted JOINT with an unavailable predecessor was not marked");
    tile.cb.restoreLeases(free_state);
    reserved = {};
    const auto proof = probe(64);
    require(tile.cb.joint_dst_deadend.nodes.testBit(joint) && proof.success &&
                !proof.fragments.empty() && proof.fragments.front().dst == landing_node,
            "the exact physical arrival did not recheck the released JOINT path");
}
// Keep a learned JOINT mark while permitting an exact proof after its blocker is released.
// Called by case32() for leased LOCAL and reserved JOINT predecessors.

void checkReservedGroundingJoint()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{4, 3}, sink{5, 4};
    auto task = connection(mesh, source, sink);
    constexpr int landing_joint = 61, middle_joint = 62, terminal_joint = 63;
    mesh.jump(source, sink, output_local, landing_node, 0, true);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, landing_joint);
    mesh.arc(sink, CB_NODE_JOINT, landing_joint, CB_NODE_JOINT, middle_joint);
    mesh.arc(sink, CB_NODE_JOINT, middle_joint, CB_NODE_JOINT, terminal_joint);
    mesh.arc(sink, CB_NODE_JOINT, terminal_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    require(pnr::inputJointReserved(target, terminal_joint),
            "the packed input must reserve its terminal JOINT");
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::markJointDstDeadend(target, terminal_joint, &index, nullptr);
    require(!target.cb.joint_dst_deadend.nodes.testBit(terminal_joint),
            "the packed input reservation hid the JOINT's predecessor component");

    const auto reserved = packedInputJointReservations(target, task.to, task.to_port);
    NodeMask pins;
    pins.setBit(input_local);
    require(pnr::fastSearchToGroundingAnchor(mesh.tile(source), output_local, {}, target, pins,
                               -1, ROUTE_DIAGNOSTIC_RADIUS, false, reserved,
                               nullptr, true).success,
            "the input owning the reservation could not Ground through the JOINT");
    mesh.audit();
}
// Preserve a packed input's Grounding chain when another search considers its terminal JOINT.
// Called by case32() with a three-JOINT entry that requires full Grounding.

// Check that both endpoint directions accept mixed chains of more than two intermediate nodes.
// Called by case32() with two and three intermediate nodes.
void checkLongEndpointPath(bool extra_joint)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{4, 3}, sink{5, 4};
    connection(mesh, source, sink);
    constexpr int relay = 150, joint = 61, extra = 62;
    const auto jump = mesh.jump(source, sink, output_local, landing_node, 0, true);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    mesh.arc(sink, CB_NODE_LOCAL, relay, CB_NODE_JOINT, joint);
    if (extra_joint)
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_JOINT, extra);
    mesh.arc(sink, CB_NODE_JOINT, extra_joint ? extra : joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &driver = mesh.tile(source);
    auto &target = mesh.tile(sink);
    NodeMask pins;
    pins.setBit(input_local);
    Route route;
    const auto fast = pnr::fastSearchToGroundingAnchor(driver, output_local, {}, target, pins, -1,
        ROUTE_DIAGNOSTIC_RADIUS, false, {}, nullptr, true, false);
    require(fast.success, "Grounding could not use the free mixed LOCAL and JOINT chain");
    require(!target.cb.joint_dst_deadend.nodes.testBit(joint),
            "Grounding learned a deadend for a reachable JOINT");

    driver.cb_type->local_src[output_local].nodes.clearBit(jump.jump);
    mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
    mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_LOCAL, relay);
    if (extra_joint)
    {
        mesh.arc(source, CB_NODE_LOCAL, relay, CB_NODE_JOINT, extra);
        mesh.arc(source, CB_NODE_JOINT, extra, CB_NODE_SRC, jump.jump);
    }
    else
        mesh.arc(source, CB_NODE_LOCAL, relay, CB_NODE_SRC, jump.jump);
    driver.cb_type->rebuildOutgoingSrcs();
    route.clear();
    size_t work = 64;
    NodeMask outputs;
    outputs.setBit(output_local);
    require(pnr::fastSearchToTakeoffAnchor(driver, outputs, target, landing_node, route, work),
            "Takeoff could not use the free mixed LOCAL and JOINT chain");
    mesh.audit();
}

// Verify candidate order, live occupancy and cycle detection in both mask widths.
// Called by case32() for compact and wide Crossbar types.
void checkTypedSearchNodeBanks(bool wide)
{
    using namespace fpga;
    CBType type;
    Tile tile;
    tile.coord = {0, 0};
    tile.cb_type = tile.cb.type = &type;
    constexpr int sink = 4094, relay = 1000, dst = 3500, first = 60, second = 61;
    constexpr int local_pin = 4093, first_src = 2180, second_src = 2181, third_src = 2182;
    if (wide)
    {
        for (int node = 0; node < 270; ++node)
        {
            type.local_input_nodes.setBit(node);
            type.rememberNodeName(CB_NODE_DST, node, "DST_" + std::to_string(node));
        }
    }
    type.dst_local[dst].nodes.setBit(relay);
    constexpr int first_terminal = 63, second_terminal = 64;
    type.dst_joint[dst].nodes.setBit(first_terminal);
    type.dst_joint[dst].nodes.setBit(second_terminal);
    type.joint_local[first_terminal].nodes.setBit(local_pin);
    type.joint_local[second_terminal].nodes.setBit(local_pin);
    auto &sources = type.local_src[local_pin].nodes;
    for (int src : {first_src, second_src, third_src})
        sources.setBit(src);
    type.local_local[sink].nodes.setBit(relay);
    for (int joint : {first, second})
    {
        type.local_joint[relay].nodes.setBit(joint);
        type.joint_local[joint].nodes.setBit(sink);
    }

    int arrivals = 0;
    const auto enter = [&](const pnr::TypedGroundingPath &path)
    {
        if (path.node.type != CB_NODE_DST)
            return pnr::SearchStep::expand;
        require(path.size == 4, "typed node bank failed to cut the active-path cycle");
        ++arrivals;
        return pnr::SearchStep::stop;
    };
    const pnr::TypedGroundingSearch search{tile.coord, 0, nullptr, enter,
        [](const auto &, const auto &) { return true; }, [](const auto &) {}, false};
    require(!pnr::fastSearch(search, {{&tile, CB_NODE_LOCAL, sink}, nullptr}) && arrivals == 2,
            "a node visited on one sibling path remained marked on the next path");
    require(type.size == wide && type.bankNodeNumber(CB_NODE_DST, dst) == (wide ? 270 : 0) &&
                type.bankNodeNumber(CB_NODE_LOCAL, relay) == (wide ? 270 : 0) &&
                type.bankNodeNumber(CB_NODE_SRC, first_src) == (wide ? 271 : 1),
            "typed Grounding assigned the wrong mask width or mixed node banks");

    static_assert(sizeof(CBNode) == 1);
    const auto &jump = type.node_to_deltanum[type.bankNodeNumber(CB_NODE_SRC, first_src)];
    require(jump.delta_x == -8 && jump.delta_y == -8 && jump.num == 4,
            "the compact SRC number did not resolve to its signed offsets and lane");

    NodeMask blocked;
    blocked.setBit(first_terminal);
    const auto path = pnr::localSearch(type, pnr::LocalSearchDirection::input,
                                      local_pin, dst, blocked);
    require(path && path->joint == second_terminal && path->joint2 == -1,
            "localSearch skipped the only free JOINT in its selected bank");

    pnr::FastSearchCursor cursor;
    NodeMask available = sources;
    require(pnr::fastSearch(type, {0, 1}, cursor, available) == first_src,
            "fastSearch did not preserve numeric lane order within one direction");
    available.clearBit(second_src);
    require(pnr::fastSearch(type, {0, 1}, cursor, available) == third_src &&
                pnr::fastSearch(type, {0, 1}, cursor, available) == -1,
            "fastSearch retried a consumed or newly occupied SRC");

    std::vector<int> visited;
    require(pnr::visitSearchNodes(type, CB_NODE_SRC, sources, [&](int src)
        {
            visited.push_back(src);
            return src == second_src;
        }) && visited == std::vector<int>{first_src, second_src},
        "numeric enumeration did not stop at the accepted SRC");
}

} // namespace

void case32()
{
    checkLocalRelayGrounding(false, 64);
    checkLocalRelayGrounding(false, 1);
    checkLocalRelayGrounding(false, 0);
    checkLocalRelayGrounding(true, 64);
    checkLocalRelayGrounding(true, 0);
    checkResolvedLocalGrounding();
    checkBackwardGroundingDistance(5, true);
    checkBackwardGroundingDistance(6, false);
    checkJointDstDeadend(false);
    checkJointDstDeadend(true);
    checkReservedGroundingJoint();
    checkLongEndpointPath(false);
    checkLongEndpointPath(true);
    checkTypedSearchNodeBanks(false);
    checkTypedSearchNodeBanks(true);
}
// Verify local and resolved LOCAL Grounding and protect existing leases.
// Called by runRoutingEngineRegression() for 3.2_grounding_via_local_relay.

} // namespace routing_engines
