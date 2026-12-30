#include "Mesh.h"
#include "FastSearch.h"

namespace routing_engines
{
namespace
{

// Find the two-JUMP typed Landing through Tile-relative and Crossbar-relative mappings.
// Called by case310() for the ordinary and attached Crossbar controls.
// Each decoy needs its own physical JUMPs and input arc to create a distinct reverse root.
void checkShortLandingArrivals(bool crossbar_relative)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 3}, relay{2, 5}, sink{6, 6}, decoy{6, 5}, far{6, 4};
    constexpr int relay_dst = 35, typed_dst = 277;
    auto task = connection(mesh, source, sink);
    const auto departure = mesh.jump(source, relay, output_local, relay_dst, 0, true);
    const auto final_jump = mesh.jump(relay, sink, relay_dst, typed_dst, 0);
    mesh.arc(sink, CB_NODE_DST, typed_dst, CB_NODE_JOINT, 52);
    mesh.arc(sink, CB_NODE_JOINT, 52, CB_NODE_JOINT, 37);
    mesh.arc(sink, CB_NODE_JOINT, 37, CB_NODE_JOINT, 17);
    mesh.arc(sink, CB_NODE_JOINT, 17, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < 12; ++lane)
    {
        mesh.jump(far, decoy, 200 + lane, 100 + lane, lane);
        mesh.jump(decoy, sink, 100 + lane, 70 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, 70 + lane, CB_NODE_LOCAL, input_local);
    }

    if (crossbar_relative)
    {
        auto &relay_tile = mesh.tile(relay);
        auto &target_tile = mesh.tile(sink);
        relay_tile.cb_coord = {1, 5};
        auto &mapping = relay_tile.cb_type->dst_by_src[final_jump.jump].front();
        mapping.target_tile_coord = false;
        mapping.delta = target_tile.cb_coord - relay_tile.cb_coord;
    }

    mesh.finalize();

    auto &target = mesh.tile(sink);
    const auto arrivals = mesh.device.resolveJumpTargets(mesh.tile(relay), final_jump.jump);
    require(arrivals.size() == 1 && arrivals.front().tile == &target &&
                arrivals.front().dst_node == typed_dst,
            "the fixture did not resolve the final physical anchor");
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    size_t allowance = 12;
    const auto proof = pnr::visitLanding({target, pins, reservations},
        pnr::LandingAnchor{.tile = mesh.tile(source), .node = output_local, .source_local = true},
        {.index = &index, .expansions_left = &allowance});
    require(proof.success && proof.fragments.size() == 7 &&
                proof.fragments.front().from == source &&
                proof.fragments.front().jump == departure.jump &&
                proof.fragments[1].dst == typed_dst && proof.backward_pop_count <= 10,
            "reverse Landing spent the short proof on disconnected compact arrivals");
    mesh.audit();
}

// Find a deeper compact path after the short arrival screen ruled out shallower compact paths.
// Called by case310() with a shared allowance for the same reverse search.
// Each decoy lane contributes its own compact terminal and physical incoming JUMPs.
void checkDeeperLandingAfterShortScreen()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 3}, first{3, 3}, second{4, 3}, sink{6, 3};
    constexpr Coord decoy{6, 4}, far{6, 5};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, first, second, sink});
    for (int lane = 0; lane < 12; ++lane)
    {
        mesh.jump(far, decoy, 200 + lane, 100 + lane, lane);
        mesh.jump(decoy, sink, 100 + lane, 70 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, 70 + lane, CB_NODE_LOCAL, input_local);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    auto &target = mesh.tile(sink);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    size_t allowance = 38;
    const auto proof = pnr::visitLanding({target, pins, reservations},
        pnr::LandingAnchor{.tile = mesh.tile(source), .node = output_local, .source_local = true},
        {.index = &index, .expansions_left = &allowance});
    require(proof.success, "reverse Landing spent the deeper allowance on repeated short compact probes");
    Route joined{expected.front()};
    joined.insert(joined.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(joined, expected);
    mesh.audit();
}

// Connect the three-JUMP route despite final-depth arrivals from a different Tile.
// Called by case310() with one allowance for both compatible paths and decoys.
// Each decoy has its own DST to exercise the physical incoming check independently.
void checkFinalHopFromExactAnchor()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 3}, first{3, 3}, second{4, 3}, sink{6, 3};
    constexpr Coord decoy{6, 2}, relay{6, 1}, foreign{7, 1};
    constexpr int decoy_entry = 5, decoy_dst = 100, relay_dst = 400;
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, first, second, sink});
    mesh.jump(decoy, sink, decoy_dst, decoy_entry);
    mesh.arc(sink, CB_NODE_DST, decoy_entry, CB_NODE_LOCAL, input_local);
    const auto to_decoy = mesh.jump(relay, decoy, relay_dst, decoy_dst);
    const auto to_relay = mesh.jump(foreign, relay, 300, relay_dst);
    auto &arrivals = mesh.tile(foreign).cb_type->dst_by_src[to_relay.jump];
    auto arrival = arrivals.front();
    for (int dst = relay_dst + 1; dst < relay_dst + 65; ++dst)
    {
        arrival.node = dst;
        arrivals.push_back(arrival);
        mesh.arc(relay, CB_NODE_DST, dst, CB_NODE_SRC, to_decoy.jump);
    }

    mesh.finalize();
    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    size_t allowance = 32;
    const auto proof = pnr::visitLanding({target, pins, reservations},
        pnr::LandingAnchor{.tile = mesh.tile(source), .node = output_local, .source_local = true},
        {.index = &index, .expansions_left = &allowance});
    require(proof.success, "unrelated final-depth DSTs used the Landing allowance");
    Route joined{expected.front()};
    joined.insert(joined.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(joined, expected);
    mesh.audit();
}

// End the reverse search at incoming SRCs that have no transit predecessor.
// Called by case310() with several physically wired but disconnected Landing entries.
void checkNoDeeperLandingWithoutTransit()
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord anchor{2, 4}, foreign{9, 4}, sink{11, 4};
    constexpr int arrivals = 12;
    auto task = connection(mesh, anchor, sink);
    mesh.jump(anchor, {3, 4}, anchor_node);
    for (int lane = 0; lane < arrivals; ++lane)
    {
        const auto jump = mesh.jump(foreign, sink, output_local, 70 + lane, lane, true);
        mesh.arc(sink, CB_NODE_DST, jump.dst, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    const auto reserved = packedInputJointReservations(target, task.to, task.to_port);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    size_t allowance = 50;
    const auto proof = pnr::visitLanding({target, pins, reserved},
        pnr::LandingAnchor{mesh.tile(anchor), anchor_node},
        {.radius = 16, .index = &index, .expansions_left = &allowance});
    require(!proof.success && proof.backward_pop_count <= arrivals,
            "Landing retried arrivals whose incoming SRCs have no transit DST");
    mesh.audit();
}

} // namespace

// Check exact short arrivals in both coordinate spaces and preserve work for deeper Landing.
// Called by runRoutingEngineRegression() for 3.10_reverse_landing_filters_short_arrivals.
void case310()
{
    checkShortLandingArrivals(false);
    checkShortLandingArrivals(true);
    checkDeeperLandingAfterShortScreen();
    checkFinalHopFromExactAnchor();
    checkNoDeeperLandingWithoutTransit();
}

} // namespace routing_engines
