#include "Mesh.h"

namespace routing_engines
{

namespace
{

void checkBlockedApproachToFreeFinalSrc()
{
    Mesh mesh;
    const Coord source{1, 4}, branch{2, 4}, cut{3, 4}, relay{8, 4}, sink{9, 4};
    auto victim = connection(mesh, source, sink);
    const auto original = mesh.line({source, branch, cut, sink});
    const size_t binding = mesh.store(victim, original);
    mesh.cut(victim, binding, cut, original[3].jump);
    auto &cut_cb = *mesh.tile(cut).cb_type;
    cut_cb.dst_src[landing_node].nodes.clearBit(original[3].jump);
    cut_cb.dst_by_src[original[3].jump].clear();

    auto owner = connection(mesh, {8, 1}, {8, 6});
    const auto owned_route = mesh.line({{8, 1}, relay, {8, 6}}, output_local, input_local, 2);
    const size_t owner_binding = mesh.store(owner, owned_route);
    const auto approach = mesh.jump(cut, relay, landing_node);
    const auto last = mesh.jump(relay, sink, landing_node, landing_node, 1);
    auto &relay_cb = *mesh.tile(relay).cb_type;
    relay_cb.dst_src[landing_node].nodes.clearBit(last.jump);
    constexpr int local_relay = 112;
    mesh.arc(relay, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_LOCAL, local_relay);
    mesh.arc(relay, fpga::CB_NODE_LOCAL, local_relay, fpga::CB_NODE_SRC, last.jump);
    mesh.finalize();
    auto index = mesh.router.backwardDockingIndex(sink, 10);
    const auto incoming = [&](Coord at, fpga::CBNodeNameType kind, int node,
                              const fpga::RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, at, kind, node, visit);
    };
    const auto repair = [&]
    {
        return fpga::repairNetRouteGaps(*victim.net, binding, {}, 256, 200, {}, {}, incoming);
    };

    const auto cut_route = mesh.route(victim);
    const auto expanded = [] { return work(Engine::repair_fast) + work(Engine::repair_full); };
    const auto before = expanded();
    require(!mesh.tile(relay).cb.src_busy.nodes.testBit(last.jump) &&
                mesh.tile(relay).cb.dst_busy.nodes.testBit(landing_node),
            "fixture must leave the final SRC free and its approach foreign-owned");
    require(!repair(), "GAP Repair used a foreign DST to reach the free final SRC");
    require(expanded() - before < 16, "a blocked last-hop approach consumed unnecessary GAP expansions");
    expectTrimmedGap(mesh.route(victim), cut_route);
    expectPath(mesh.route(owner), owned_route);
    mesh.audit();

    require(fpga::unrouteNetRoute(*owner.net, owner_binding), "cannot release the obstructing route");
    require(repair(), "GAP Repair rejected the free LOCAL approach to the final SRC");
    Route expected(original.begin(), original.begin() + 3);
    expected.push_back(approach);
    expected.push_back(last);
    expected.insert(expected.end(), original.end() - 2, original.end());
    expectPath(mesh.route(victim), expected);
    mesh.audit();
}
// Skip a free final SRC behind a foreign DST and accept it once its LOCAL relay is reachable.
// Called by case62LastPhysicalHop() for the Systolic FIR retained GAP replay.

} // namespace

void case62LastPhysicalHop()
{
    checkBlockedApproachToFreeFinalSrc();
    Mesh m;
    const fpga::Coord source{2, 4}, branch{3, 4}, cut{4, 4}, sink{7, 4};
    const fpga::Coord detour{4, 5}, relay{5, 3};
    auto task = connection(m, source, sink);
    const auto original = m.line({source, branch, cut, sink});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, cut, original[3].jump);
    m.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);

    // These physical exits reach a relay DST with no continuation to the sink.
    for (int lane = 0; lane < 12; ++lane)
    {
        m.jump(cut, detour, landing_node, 40 + lane, lane);
        m.jump(detour, relay, 40 + lane, landing_node);
    }

    Route proposed{original[0], original[1], original[2],
                   m.jump(cut, relay, landing_node, 60),
                   m.jump(relay, sink, 60, original[3].dst, 1)};
    proposed.insert(proposed.end(), original.end() - 2, original.end());
    m.finalize();

    const Route cut_route = m.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 64, 1),
            "GAP Repair crossed more than its one permitted physical jump");
    require(fpga::hasRouteGaps(m.route(task)), "hop exhaustion removed the GAP");
    expectTrimmedGap(m.route(task), cut_route);
    m.audit();
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 64, 2),
            "GAP Repair missed the sink on its last permitted physical jump");
    expectPath(m.route(task), proposed);
    m.audit();
}
// Verify the physical hop limit and check whether the last SRC can be reached.
// Called by runRoutingEngineRegression() for 6.2_repair_last_physical_hop.
// Each lane is a separate physical exit with a distinct landing DST and a shared hop limit.

} // namespace routing_engines
