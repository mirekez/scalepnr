#include "Mesh.h"

namespace routing_engines
{

void case322()
{
    using namespace fpga;
    constexpr Coord driver{8, 5}, anchor{7, 5}, relay{5, 3}, high{3, 3}, sink{2, 3};
    constexpr Coord low{4, 3};
    constexpr int first_low_input = 80, low_inputs = 14;
    constexpr int first_low_arrival = 256, low_arrivals = 160, high_sink_dst = 110;
    Mesh mesh;
    const auto task = connection(mesh, driver, sink);
    const Wire first = mesh.jump(driver, anchor, output_local, landing_node, 0, true);
    const Wire early = mesh.jump(anchor, relay, landing_node);
    mesh.jump(relay, high, landing_node);
    Route early_grounding{mesh.jump(high, sink, landing_node, high_sink_dst)};
    mesh.ground(early_grounding, sink, high_sink_dst);

    auto &first_arrivals = mesh.tile(anchor).cb_type->dst_by_src[early.jump];
    auto first_jump = first_arrivals.front();
    first_arrivals.clear();
    Wire low_jump;
    for (int offset = 0; offset < low_inputs; ++offset)
    {
        const int arrival = first_low_input + offset;
        const Wire candidate = mesh.jump(relay, low, arrival, first_low_arrival);
        if (offset == 0)
            low_jump = candidate;
        first_jump.node = arrival;
        first_arrivals.push_back(first_jump);
    }
    auto &low_dst_arrivals = mesh.tile(relay).cb_type->dst_by_src[low_jump.jump];
    auto low_dst_arrival = low_dst_arrivals.front();
    for (int offset = 1; offset < low_arrivals; ++offset)
    {
        const int arrival = first_low_arrival + offset;
        mesh.arc(low, CB_NODE_DST, arrival, CB_NODE_LOCAL, 171);
        low_dst_arrival.node = arrival;
        low_dst_arrivals.push_back(low_dst_arrival);
    }
    mesh.arc(anchor, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 170);

    Wire selected = early;
    selected.dst = first_low_input;
    Route expected{mesh.pin(driver, output_local, true), first, selected, low_jump,
                   mesh.jump(low, sink, first_low_arrival)};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = mesh.router.backwardResolveIndex(sink, 12);
    constexpr size_t supplied_work = pnr::route_detail::full_search_states_per_hop;
    size_t remaining = supplied_work;
    const auto proof = pnr::fastSearchToGroundingAnchor(mesh.tile(anchor), landing_node, {},
        target, NodeMask{0, 1} << input_local, 3, 12, false, {}, &index, false,
        false, &remaining, false, &driver);
    require(proof.success, "repeated third-JUMP arrivals exhausted the Grounding budget");
    require(supplied_work - remaining < 200, "the same last-JUMP arrival was checked repeatedly");

    Route joined{expected[0], expected[1]};
    joined.insert(joined.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(joined, expected);
    mesh.store(task, std::move(joined));
    mesh.audit();
}
// Prove both three-JUMP arrivals within one allowance and keep the existing Grounding entry order.
// Called by runRoutingEngineRegression() for 3.22_reverse_grounding_checks_each_last_arrival_once.

} // namespace routing_engines
