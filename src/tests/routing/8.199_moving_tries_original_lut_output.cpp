#include "Mesh.h"
#include "MovingRollback.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

namespace routing_engines
{
namespace
{
enum class AdapterPath
{
    empty,
    prefix,
    sibling,
};

// Check when a LUT can bypass a generated output before recursively moving its input driver.
// Called by case8199() with different ownership and reachability.
void checkOriginalOutput(bool original_has_path, AdapterPath adapter_path_state, bool move_sink = false)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, receiver{7, 4}, sibling{3, 7};
    constexpr Coord driver_site{6, 4};
    constexpr int adapter_local = 11;
    auto &source_tile = mesh.tile(source);
    Element logic{.name = "logic", .type = ELEMENT_LUT5};
    Element mux{.name = "output_mux", .type = ELEMENT_MUXF7, .elements_to_left = ELEMENT_MUXF7};
    logic.right_blockers[0] = 1;
    mux.left_blockers[0] = 1;
    source_tile.tile_type->elements = {logic, mux};
    auto &lut = mesh.cell(source, "logic_driver", {{"I0", false}, {"O", true}}, true);
    const Coord old_sink = move_sink ? Coord{8, 4} : receiver;
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, move_sink);
    auto &other = mesh.cell(sibling, "sibling_receiver", {{"I0", false}});
    lut.outline.fixed = !move_sink;
    other.outline.fixed = true;
    sink.outline.fixed = !move_sink;
    if (move_sink)
        mesh.packable(receiver);
    auto &signal = mesh.net(lut, "O", sink, "I0", "signal");
    mesh.net(lut, "O", other, "I0", "signal");
    rtl::Inst *generated = &lut;
    rtl::Inst *sink_endpoint = &sink;
    rtl::Net *fabric_net = &signal;
    std::string from_port = "O", to_port = "I0";
    require(preparePassthroughRouteEndpoints(generated, from_port, sink_endpoint, to_port, fabric_net) &&
                generated != &lut && generated->cell_ref->type == "MUXF7" &&
                sink_endpoint == &sink && fabric_net == &signal,
            "fixture must generate a real tile-local source passthrough");
    auto &adapter = *generated;
    adapter.outline.fixed = !move_sink;

    source_tile.tile_type->pin_map.output_nodes[source_tile.getNodeNum("MUXF7", from_port, adapter.pos)]
        .setBit(adapter_local);
    source_tile.cb_type->local_output_nodes.setBit(adapter_local);
    const auto adapter_path = mesh.line({source, sibling}, adapter_local, input_local, 1);
    Route original_path;
    if (original_has_path)
        original_path = mesh.line({source, {4, 4}, receiver});
    else
        mesh.jump(source, {4, 4}, output_local, anchor_node, 0, true);

    if (move_sink)
    {
        // The spare site can reach the old receiver but only an unrelated Tile can feed it.
        constexpr Coord supply{1, 1};
        auto &feed = mesh.cell(supply, "feed", {{"O", true}}, true);
        feed.outline.fixed = true;
        mesh.net(feed, "O", lut, "I0", "feed");
        auto &site = mesh.tile(driver_site);
        site.tile_type->elements = {logic, mux};
        site.tile_type->pin_map.output_nodes[site.getNodeNum("MUXF7", from_port, adapter.pos)]
            .setBit(adapter_local);
        site.cb_type->local_output_nodes.setBit(adapter_local);
        mesh.line({driver_site, old_sink}, adapter_local, input_local, 1);
        mesh.line({{6, 1}, driver_site});
        mesh.line({supply, source});
    }

    auto task = mesh.task(signal, adapter, sink);
    const auto original_task = mesh.task(signal, lut, sink);
    const auto sibling_task = mesh.task(signal, adapter, other);
    mesh.finalize();
    if (move_sink)
        mesh.tile(driver_site).packing_input_limit = 4;

    const auto storage = sink.wires.size();
    sink.wires.emplace_back();
    signal.appendRouteBinding({&sink, storage, &adapter, &sink, "O", "I0", task.net_name});
    const auto original_binding = signal.routes.back().route_id;
    Route prefix;
    if (adapter_path_state == AdapterPath::prefix)
    {
        prefix.assign(adapter_path.begin(), adapter_path.begin() + 2);
        prefix.back().owns_anchor = true;
        mesh.store(task, prefix);
        mesh.tile(sibling).cb.dst_busy.nodes.setBit(prefix.back().dst);
    }
    else if (adapter_path_state == AdapterPath::sibling)
        mesh.store(sibling_task, adapter_path);

    mesh.audit();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    const auto source_key = pnr::sourceRouteKey(&lut, "O");
    router.source_endpoint_retargets.emplace(source_key, std::pair{&adapter, std::string("O")});
    using pnr::route_detail::RouteTaskObserver;
    bool attempted_original = false;
    bool attempted_input_move = false;
    // Detect the physical Takeoff and any recursive request for the input driver.
    // Called by RouteTaskObserver when Moving routes the requesting sink.
    const auto observe = [&](const Task &current, std::string_view operation, bool entering)
    {
        attempted_input_move |= entering && operation == "routeWithDriverMoving" && current.to == &lut;
        attempted_original |= entering && operation == "routeNetTask" &&
            current.net == &signal && current.to == &sink && current.from == &lut;
    };
    const RouteTaskObserver::Callback callback = observe;
    const auto *previous = std::exchange(RouteTaskObserver::current, &callback);
    // Restore the prior task observer even after a failed assertion.
    // Called when checkOriginalOutput() returns.
    const on_return restore_observer([&] { RouteTaskObserver::current = previous; });
    std::string reason;
    const bool completed = router.moveUnfinishedTrunk(task, nullptr, &reason);
    if (move_sink)
        require(attempted_input_move == !original_has_path,
                "Moving must try the input driver only when the original LUT output also fails");
    require(completed == (original_has_path && adapter_path_state != AdapterPath::sibling),
            "unexpected original output result: " + reason);
    require(attempted_original == (adapter_path_state != AdapterPath::sibling),
            "Moving must try the original output only while the source tree can change");
    const auto binding_index = signal.findRouteBindingById(original_binding);
    require(binding_index < signal.routes.size(), "the original request lost its route binding");
    if (completed)
    {
        require(task.from == &lut && signal.routes[binding_index].from == &lut,
                "the route must start at the LUT pin");
        require(sink.tile->coord == receiver, "the LUT must reach the intended sink placement");
        expectPath(mesh.route(original_task), original_path);
        auto later = sibling_task;
        later.endpoints_prepared = false;
        router.prepareRouteTaskEndpoints(later, false);
        require(later.from == &lut, "the next fanout must keep the selected LUT output");
        require(router.routeTaskIsComplete(mesh.task(signal, adapter, sink)),
                "the logical source must resolve to the completed physical route");
        if (adapter_path_state == AdapterPath::prefix)
            require(!mesh.tile(source).cb.src_busy.nodes.testBit(prefix.back().jump) &&
                        !mesh.tile(sibling).cb.dst_busy.nodes.testBit(prefix.back().dst),
                    "the direct route must release its abandoned Takeoff and landing DST");
    }
    else
    {
        require(task.from == &adapter && signal.routes[binding_index].from == &adapter &&
                router.source_endpoint_retargets.at(source_key).first == &adapter,
                "failed fallback changed the original binding");
        if (adapter_path_state == AdapterPath::sibling)
            expectPath(mesh.route(sibling_task), adapter_path);
        else if (adapter_path_state == AdapterPath::prefix)
        {
            const auto &restored = mesh.route(task);
            require(restored.size() == prefix.size() &&
                        restored.front().type == Wire::WIRE_TILE_PIN &&
                        restored.front().local == adapter_local &&
                        restored.back().from == prefix.back().from &&
                        restored.back().to == prefix.back().to &&
                        restored.back().jump == prefix.back().jump &&
                        restored.back().dst == prefix.back().dst &&
                        restored.back().owns_anchor,
                    "failed fallback must preserve the old Takeoff and landing DST");
        }
    }

    mesh.audit();
}

// Distinguish a slot released during Moving from one free before the outer move.
// Called by case8199() for two LUT outputs linked to the same MUXF7.
void checkPassthroughSlotRollback(bool occupied_at_entry)
{
    using namespace fpga;
    Mesh mesh(10, 10, false);
    constexpr Coord source{1, 4};
    auto &tile = mesh.tile(source);
    Element first{.name = "first", .type = ELEMENT_LUT5};
    Element second{.name = "second", .type = ELEMENT_LUT5, .bitmap_pos = 1};
    Element mux{.name = "mux", .type = ELEMENT_MUXF7, .elements_to_left = ELEMENT_MUXF7};
    first.right_blockers[0] = 1;
    second.right_blockers[0] = 2;
    mux.left_blockers[0] = mux.left_blockers[1] = 1;
    tile.tile_type->elements = {first, second, mux};
    auto &a = mesh.cell(source, "first", {{"O", true}}, true);
    auto &b = mesh.cell(source, "second", {{"O", true}}, true, "LUT6", 7);
    auto &sink_a = mesh.cell({7, 4}, "receiver_a", {{"I0", false}});
    auto &sink_b = mesh.cell({7, 6}, "receiver_b", {{"I0", false}});
    auto &net_a = mesh.net(a, "O", sink_a, "I0", "signal_a");
    auto &net_b = mesh.net(b, "O", sink_b, "I0", "signal_b");
    auto original = mesh.task(net_a, a, sink_a);
    auto trial = mesh.task(net_b, b, sink_b);
    if (occupied_at_entry)
        require(preparePassthroughRouteEndpoints(original.from, original.from_port, original.to,
                                                 original.to_port, original.net) && original.from != &a,
                "expected a generated output on the first LUT");
    auto *owner = original.from;
    const int slot = owner->pos;
    pnr::MovingRollback outer;
    if (occupied_at_entry)
    {
        pnr::MovingRollback::moving(*owner);
        require(tile.unassign(owner), "the outer move must release its original slot");
    }
    {
        pnr::MovingRollback child;
        preparePassthroughRouteEndpoints(trial.from, trial.from_port, trial.to, trial.to_port, trial.net);
    }
    outer.restore();
    require(owner->tile.peer == &tile && owner->pos == slot, "rollback lost the original output");
    if (occupied_at_entry)
        require(trial.from == &b, "a new passthrough claimed the slot needed by the original output");
    else
        require(trial.from != &b && trial.from->tile.peer == &tile,
                "a new passthrough in a previously free slot must remain placed");
    const auto inputs = mesh.router.movingInputTasks(sink_b);
    require(inputs.size() == 1 && inputs.front().from == trial.from && inputs.front().from_port == "O",
            "the next move must see the placed output of the second LUT");
}

} // namespace

// Check that Moving Trunks can select one working fabric output for its source tree.
// Called by runRoutingEngineRegression() for 8.199_moving_tries_original_lut_output.
void case8199()
{
    checkOriginalOutput(true, AdapterPath::empty);
    checkOriginalOutput(true, AdapterPath::empty, true);
    checkOriginalOutput(false, AdapterPath::empty);
    checkOriginalOutput(false, AdapterPath::empty, true);
    checkOriginalOutput(true, AdapterPath::prefix);
    checkOriginalOutput(false, AdapterPath::prefix);
    checkOriginalOutput(true, AdapterPath::sibling);
    checkPassthroughSlotRollback(true);
    checkPassthroughSlotRollback(false);
}
} // namespace routing_engines
