#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

static void checkRetainedAndSharedReplacement(bool independent_short_route)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(14, 12);
    constexpr Coord source{1, 6}, early{3, 6}, late{5, 6}, cut_arrival{6, 6};
    constexpr Coord sink_a{10, 5}, sink_b{10, 7}, request_sink{7, 7};
    const Coord alternate = independent_short_route ? sink_b : Coord{7, 4};
    constexpr int early_dst = 71, late_dst = 72, cut_dst = 73, alternate_dst = 74;
    constexpr int input_a = 75, input_b = 76;
    auto request = connection(mesh, late, request_sink);
    auto &driver = mesh.cell(source, "shared_driver", {{"O", true}});
    auto &first_sink = mesh.cell(sink_a, "first_sink", {{"I0", false}});
    auto &second_sink = mesh.cell(sink_b, "second_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", first_sink, "I0", "shared_transit");
    mesh.net(driver, "O", second_sink, "I0", "shared_transit");
    const auto first = mesh.task(net, driver, first_sink);
    const auto second = mesh.task(net, driver, second_sink);

    const Route shared_prefix{mesh.pin(source, output_local, true),
                              mesh.jump(source, early, output_local, early_dst, 0, true),
                              mesh.jump(early, late, early_dst, late_dst),
                              mesh.jump(late, cut_arrival, late_dst, cut_dst)};
    Route first_original = shared_prefix;
    first_original.push_back(mesh.jump(cut_arrival, sink_a, cut_dst, input_a));
    mesh.ground(first_original, sink_a, input_a);
    Route second_suffix{mesh.jump(cut_arrival, sink_b, cut_dst, input_b)};
    second_suffix.front().pos = ROUTE_POS_FORK;
    second_suffix.front().owns_dst = false;
    mesh.ground(second_suffix, sink_b, input_b);
    Route bypass{shared_prefix[0], shared_prefix[1], shared_prefix[2],
                 mesh.jump(late, alternate, late_dst, alternate_dst)};
    Route first_replace = bypass;
    first_replace.push_back(mesh.jump(alternate, sink_a, alternate_dst, input_a));
    mesh.ground(first_replace, sink_a, input_a);
    Route second_replace;
    if (!independent_short_route)
    {
        second_replace = bypass;
        second_replace.push_back(mesh.jump(alternate, sink_b, alternate_dst, input_b));
        mesh.ground(second_replace, sink_b, input_b);
    }
    else
    {
        // The first replacement crosses this input's Tile on a different DST.
        // Give the second sink its own bypass and an unrelated reverse component.
        constexpr Coord own_bypass{8, 8}, approach{9, 8};
        constexpr int own_arrival = 77, isolated_arrival = 78;
        second_replace.assign(shared_prefix.begin(), std::prev(shared_prefix.end()));
        second_replace.push_back(mesh.jump(late, own_bypass, late_dst, own_arrival));
        second_replace.push_back(mesh.jump(own_bypass, sink_b, own_arrival, input_b));
        mesh.ground(second_replace, sink_b, input_b);
        const auto isolated = mesh.jump(approach, sink_b, output_local, isolated_arrival, 0, true);
        mesh.arc(sink_b, CB_NODE_DST, isolated_arrival, CB_NODE_LOCAL, input_local);
        for (int joint = 400; joint < 720; ++joint)
            mesh.arc(approach, CB_NODE_JOINT, joint, CB_NODE_SRC, isolated.jump);
    }
    Route requester{mesh.pin(late, output_local, true),
                    mesh.jump(late, cut_arrival, output_local, cut_dst, 0, true),
                    mesh.jump(cut_arrival, request_sink, cut_dst)};
    mesh.ground(requester, request_sink, anchor_node);
    mesh.finalize();

    mesh.store(first, first_original);
    const auto &live_first = mesh.route(first);
    Route second_original(live_first.begin(), live_first.begin() + shared_prefix.size());
    for (auto &wire : second_original)
    {
        wire.shared = true;
        wire.owns_anchor = false;
    }
    second_original.insert(second_original.end(), second_suffix.begin(), second_suffix.end());

    require(pnr::commitPreparedRoute(second_suffix), "could not lease the second Fanout suffix");
    fillTilePinEndpoint(second_original.back(), second_sink, "I0", TILE_PIN_INPUT);
    second_sink.wires.push_back(second_original);
    const size_t index = attachNetRoute(net, second_sink, 0, &driver, &second_sink,
                                        "O", "I0", second.net_name);
    registerNetRouteTiles(net, second_sink.wires[0], index);
    mesh.audit();

    const std::vector<RouteCutNode> cuts{{late, CB_NODE_SRC, shared_prefix.back().jump},
                                         {cut_arrival, CB_NODE_DST, cut_dst}};
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const RouteReplacementBudget budget(independent_short_route ? 120 : 0);
    const auto before = work(Engine::preemption_replacement);
    require(router.replacePreemptedRoutes(request, cuts, requester),
            independent_short_route ? "searching the first replacement used the second sink's short-route work" :
                "the second sink could not join the first proved route from their retained arrival");
    if (independent_short_route)
        require(work(Engine::preemption_replacement) - before < 100,
                "short replacements searched the unrelated approach to the second sink");
    mesh.store(request, requester);
    expectPath(mesh.route(first), first_replace);
    expectPath(mesh.route(second), second_replace);
    mesh.audit();
}
// Check exact shared and independent replacement paths for two victims of the same cut.
// Called by case514() with and without the independent bypass.

void case514()
{
    checkRetainedAndSharedReplacement(false);
    checkRetainedAndSharedReplacement(true);
}
// Exercise shared replacement and the priority of a short route from the victim's own retained prefix.
// Called by runRoutingEngineRegression() for 5.14_replacement_shares_detour_from_cut.
}
