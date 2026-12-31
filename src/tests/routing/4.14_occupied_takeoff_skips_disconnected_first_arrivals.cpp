#include "Mesh.h"

#include <array>

namespace routing_engines
{

// Reach the exact anchor after screening a disconnected occupied first arrival.
// Called by runRoutingEngineRegression() for 4.14_occupied_takeoff_skips_disconnected_first_arrivals.
// The corridor loops create distinct physical lanes and branching arrivals.
void case414()
{
    using namespace fpga;
    Mesh mesh(14, 10);
    constexpr Coord driver{2, 4}, first{5, 6}, anchor{10, 4};
    const auto entry = mesh.jump(driver, first, output_local, anchor_node, 0, true);
    const auto finish = mesh.jump(first, anchor, anchor_node, anchor_node);
    Route expected{entry, finish};
    mesh.ground(expected, anchor, anchor_node);
    constexpr int lane_start = 80, lanes = 12;
    constexpr std::array dead{Coord{3, 4}, Coord{4, 4}, Coord{5, 5}, Coord{6, 5},
                               Coord{7, 5}, Coord{8, 5}};
    const auto decoy = mesh.jump(driver, dead.front(), output_local, lane_start, 0, true);
    for (size_t hop = 1; hop < dead.size(); ++hop)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto edge = mesh.jump(dead[hop - 1], dead[hop], lane_start, lane_start + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc(dead[hop - 1], CB_NODE_DST, lane_start + arrival, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, anchor, 14);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    require(index.trace.complete_local_topology, "the reverse index has incomplete topology");
    const auto incoming = pnr::resolveBackwardSources(index, {anchor.x, anchor.y, anchor_node}, true);
    require(incoming && std::ranges::any_of(*incoming, [&](const auto &source)
        { return source.tile == &mesh.tile(first) && source.src == finish.jump; }),
        "the fixture did not index the physical JUMP into the anchor");
    require(!mesh.tile(first).cb.src_busy.nodes.testBit(finish.jump),
            "the JUMP after the first arrival is occupied");
    auto &source = mesh.tile(driver);
    source.cb.src_busy.nodes.setBit(entry.jump);
    source.cb.src_busy.nodes.setBit(decoy.jump);
    mesh.tile(first).cb.dst_busy.nodes.setBit(entry.dst);
    bool tried_decoy = false, tried_entry = false;
    // Allow either first lease to be replaced in this routing-only proof.
    // Called by visitTakeoff() for the fixed driver's occupied exits.
    const pnr::FixedTakeoffPreemptionProbe eligible = [&](const Wire &wire, bool)
    {
        tried_decoy |= wire.jump == decoy.jump;
        tried_entry |= wire.jump == entry.jump;
        return wire.jump == entry.jump || wire.jump == decoy.jump;
    };
    size_t remaining = 100;
    Route prefix;
    size_t narrow_work = 100;
    const bool narrow = pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {source, NodeMask{0, 1} << output_local, mesh.tile(anchor), anchor_node, prefix, narrow_work},
        .occupied_takeoff = eligible,
        .incoming = &index,
        .overshoot = {.tiles = 1},
        .max_hops = 8});
    require(!narrow && prefix.empty() && !tried_entry && !tried_decoy,
            "the occupied Takeoff ignored the caller's one-Tile overshoot limit");
    const bool joined = pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {source, NodeMask{0, 1} << output_local, mesh.tile(anchor), anchor_node, prefix, remaining},
        .occupied_takeoff = eligible,
        .incoming = &index,
        .overshoot = {.tiles = 2},
        .max_hops = 8});
    require(joined, "the occupied Takeoff missed the anchor with " + std::to_string(remaining) +
            " states left, disconnected exit checked=" + std::to_string(tried_decoy) +
            ", usable exit checked=" + std::to_string(tried_entry));
    require(remaining > 60, "the Takeoff traced the disconnected corridor before the usable exit");
    require(!tried_decoy && tried_entry, "the disconnected first arrival reached the eligibility callback");
    prefix.insert(prefix.end(), expected.end() - 2, expected.end());
    expectPath(prefix, expected);
    source.cb.src_busy.nodes.clearBit(entry.jump);
    source.cb.src_busy.nodes.clearBit(decoy.jump);
    mesh.tile(first).cb.dst_busy.nodes.clearBit(entry.dst);
    mesh.audit();
}

} // namespace routing_engines
