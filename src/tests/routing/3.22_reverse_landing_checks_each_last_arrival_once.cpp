#include "Mesh.h"

namespace routing_engines
{

// Check that a reached DST consumes work even when STEP prevents a reverse JUMP.
// Called by case322() before the parallel arrival test.
static void checkLandingNeedsJump()
{
    using namespace fpga;
    constexpr Coord anchor{4, 4}, sink{5, 4};
    constexpr int relay = 45;
    Mesh mesh;
    const auto jump = mesh.jump(anchor, sink, anchor_node, anchor_node);
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, relay);
    mesh.arc(sink, CB_NODE_JOINT, relay, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto index = mesh.router.backwardResolveIndex(sink, 12);
    const auto pins = NodeMask{0, 1} << input_local;
    const auto shallow = pnr::visitLanding({mesh.tile(sink), pins},
        pnr::LandingAnchor{mesh.tile(anchor), anchor_node},
        {.max_depth = 1, .radius = 12, .index = &index, .trace_backward_attempts = true});
    require(!shallow.success && shallow.fragments.empty(), "one STEP cannot pay for a JUMP and a JOINT");
    require(shallow.backward_pop_count > 0, "reaching a compact DST at the STEP boundary consumed no work");
    require(shallow.backward_attempts.empty(), "started a backward trace with no depth left for the JUMP " +
            std::to_string(shallow.backward_attempts.size()));
    const auto complete = pnr::visitLanding({mesh.tile(sink), pins},
        pnr::LandingAnchor{mesh.tile(anchor), anchor_node},
        {.max_depth = 2, .radius = 12, .index = &index, .trace_backward_attempts = true});
    require(complete.success && complete.fragments.size() == 4 && complete.fragments.front().jump == jump.jump &&
            complete.fragments[1].from_node_type == CB_NODE_DST && complete.fragments[1].from_node == anchor_node &&
            complete.fragments[1].to_node_type == CB_NODE_JOINT && complete.fragments[1].to_node == relay &&
            complete.fragments[2].from_node_type == CB_NODE_JOINT && complete.fragments[2].from_node == relay &&
            complete.fragments[2].to_node_type == CB_NODE_LOCAL && complete.fragments[2].to_node == input_local,
            "the two-step proof missed the JUMP and Landing JOINT");
    mesh.audit();
}

// Check the one-JUMP depth boundary and preserve entry order for the three-JUMP alternatives.
// Called by runRoutingEngineRegression() for 3.22_reverse_landing_checks_each_last_arrival_once.
void case322()
{
    using namespace fpga;
    checkLandingNeedsJump();
    constexpr Coord driver{8, 5}, anchor{7, 5}, relay{5, 3}, high{3, 3}, sink{2, 3};
    constexpr Coord low{4, 3};
    constexpr int first_low_input = 80, low_inputs = 14;
    constexpr int first_low_arrival = 256, low_arrivals = 160, high_sink_dst = 110;
    Mesh mesh;
    const auto task = connection(mesh, driver, sink);
    const Wire first = mesh.jump(driver, anchor, output_local, anchor_node, 0, true);
    const Wire early = mesh.jump(anchor, relay, anchor_node);
    mesh.jump(relay, high, anchor_node);
    Route early_landing{mesh.jump(high, sink, anchor_node, high_sink_dst)};
    mesh.ground(early_landing, sink, high_sink_dst);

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
    mesh.arc(anchor, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 170);

    Wire selected = early;
    selected.dst = first_low_input;
    Route expected{mesh.pin(driver, output_local, true), first, selected, low_jump,
                   mesh.jump(low, sink, first_low_arrival)};
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = mesh.router.backwardResolveIndex(sink, 12);
    constexpr size_t supplied_work = pnr::route_detail::full_search_states_per_hop;
    size_t remaining = supplied_work;
    const auto proof = pnr::visitLanding({target, NodeMask{0, 1} << input_local},
        pnr::LandingAnchor{mesh.tile(anchor), anchor_node},
        {.max_depth = 3, .radius = 12, .index = &index, .expansions_left = &remaining,
            .forward_origin = &driver});
    require(proof.success, "repeated third-JUMP arrivals exhausted the Landing budget");
    require(supplied_work - remaining < 200, "the same last-JUMP arrival was checked repeatedly");

    Route joined{expected[0], expected[1]};
    joined.insert(joined.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(joined, expected);
    mesh.store(task, std::move(joined));
    mesh.audit();
}

} // namespace routing_engines
