#include "Mesh.h"
#include "TraceRouteForward.h"

#include <algorithm>
#include <optional>

namespace routing_engines
{
namespace
{

enum class BranchSelection
{
    indexed,
    additional,
    occupied_takeoff,
};

// Exercise one production branch-selection phase with a single usable new sink.
// Used by case70() for the indexed, additional, and occupied branch scenarios.
// Check that each selected branch uses an actual fork and follows the expected path.
// Called by case70() with indexed, additional and occupied branches.
void checkBranchSelection(BranchSelection selection)
{
    Mesh m;
    const Coord source{0, 3}, indexed{2, 3}, additional{2, 5};
    const Coord trunk_sink{3, 1}, sibling_sink{3, 5}, selected{4, 3}, old{9, 3};
    auto trunk = connection(m, source, trunk_sink);
    auto &sibling = m.cell(sibling_sink, "existing_fanout", {{"I0", false}});
    auto &sink = m.cell(old, "moving_fanout", {{"I0", false}}, true);
    m.net(*trunk.from, "O", sibling, "I0", "request");
    m.net(*trunk.from, "O", sink, "I0", "request");
    auto old_fanout = m.task(*trunk.net, *trunk.from, sibling);
    old_fanout.fanout = true;
    auto request = m.task(*trunk.net, *trunk.from, sink);
    request.fanout = true;
    m.packable(selected);

    const auto trunk_path = m.line({source, indexed, trunk_sink});
    m.store(trunk, trunk_path);
    Route old_branch{trunk_path[0], trunk_path[1],
                     m.jump(indexed, sibling_sink, anchor_node)};
    m.ground(old_branch, sibling_sink, anchor_node);

    Coord branch = indexed;
    Route proposed{trunk_path[0], trunk_path[1]};
    std::optional<Task> extra_seed;
    Route extra_path;
    if (selection == BranchSelection::additional)
    {
        const Coord extra_sink{3, 7};
        auto &extra = m.cell(extra_sink, "additional_seed_sink", {{"I0", false}});
        m.net(*trunk.from, "O", extra, "I0", "request");
        auto &alias = m.module->nets.emplace_back();
        alias.name = "additional_source_binding";
        extra_seed = m.task(alias, *trunk.from, extra);
        extra_path = m.line({source, additional, extra_sink}, output_local, input_local, 1);
        m.store(*extra_seed, extra_path);
        // Leave the route bound and leased. Only the source index lacks this
        // binding, so Moving must find its distinct DST in the live routes.
        auto &indexed_nets = m.router.source_route_nets.at(pnr::sourceRouteKey(trunk.from, "O"));
        require(std::erase(indexed_nets, &alias) == 1, "additional branch was not in the fixture index");
        proposed = {extra_path[0], extra_path[1]};
        branch = additional;
    }

    proposed.push_back(m.jump(branch, selected, anchor_node));
    m.ground(proposed, selected, anchor_node);
    const bool blocked = selection == BranchSelection::occupied_takeoff;
    std::optional<Transit> owner;
    if (blocked)
        owner = occupyJump(m, proposed[2]);

    m.finalize();
    m.router.fanout_stage = true;
    require(m.router.routeFanoutTask(old_fanout), "could not establish the existing Fanout fork");
    m.router.fanout_stage = false;
    expectPath(m.route(old_fanout), old_branch);

    m.router.moving_stage = true;
    m.router.route_preemption_enabled = blocked;
    std::string reason;
    const bool completed = m.router.moveSinkAndReconnect(request, nullptr, &request, &reason);
    require(completed, reason);
    require(sink.coord == selected, "Moving did not choose the proposed Fanout sink");
    const auto &result = m.route(request);
    expectPath(result, proposed);
    require(result.front().type == fpga::Wire::WIRE_FORK, "Moving did not reuse the selected source-connected prefix");
    expectPath(m.route(trunk), trunk_path);
    expectPath(m.route(old_fanout), old_branch);
    if (extra_seed)
        expectPath(m.route(*extra_seed), extra_path);
    if (owner)
        expectPath(m.route(owner->task), owner->bypass);

    const auto *phase = selection == BranchSelection::additional ? "additional_branches"
                        : blocked ? "takeoff" : "indexed_branches";
    const std::string scan = std::string("SCAN phase=") + phase + " net=\"" + request.net_name + "\"";
    require(std::ranges::any_of(m.router.failure_decisions, [&](const std::string &event)
    {
        return event.contains(scan) && event.contains(" success=true ");
    }), "the expected branch selection phase did not complete");
    require(m.router.route_stats.preempt_success == static_cast<size_t>(blocked) &&
                m.router.pending_route_todo.empty(),
            "Moving changed an unrelated route or deferred the Takeoff repair");
    m.audit();
}


enum class RelayEncoding { typed, compact, compact_after_move };

// Fork from a sibling relay whether the Landing or the incoming JUMP holds its DST.
// Called by case70() for JOINT and LOCAL relays.
void checkRelayFork(fpga::CBNodeNameType relay_type, RelayEncoding encoding = RelayEncoding::typed)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, stable{4, 4}, selected{6, 4}, old{9, 4};
    auto trunk = connection(mesh, source, stable);
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}}, true);
    mesh.net(*trunk.from, "O", sink, "I0", "request");
    auto request = mesh.task(*trunk.net, *trunk.from, sink);
    request.fanout = true;
    mesh.packable(selected);

    // The DST and relay deliberately share a number. Only the relay has a free exit.
    Route retained{mesh.pin(source, output_local, true),
                   mesh.jump(source, stable, output_local, anchor_node, 0, true)};
    const bool compact = encoding != RelayEncoding::typed;
    if (compact)
    {
        mesh.ground(retained, stable, anchor_node, input_local, anchor_node);
        // Moving a driver transfers the arrival lease to the replaced JUMP.
        // Its compact Landing still owns the JOINT that leads to this input.
        retained[1].owns_anchor = encoding == RelayEncoding::compact_after_move;
        retained[2].owns_dst = encoding != RelayEncoding::compact_after_move;
    }
    else
    {
        mesh.arc(stable, CB_NODE_DST, anchor_node, relay_type, anchor_node);
        mesh.arc(stable, relay_type, anchor_node, CB_NODE_LOCAL, input_local);
        pnr::appendRouteEdge(retained, stable, CB_NODE_DST, anchor_node, stable, relay_type, anchor_node);
        pnr::appendRouteEdge(retained, stable, relay_type, anchor_node, stable, CB_NODE_LOCAL, input_local);
        retained.push_back(mesh.pin(stable, input_local, false));
    }

    const auto exit = mesh.jump(stable, selected, 71);
    mesh.arc(stable, relay_type, anchor_node, CB_NODE_SRC, exit.jump);
    Route expected{retained[0], retained[1], exit};
    mesh.ground(expected, selected, anchor_node);
    mesh.finalize();
    mesh.store(trunk, retained);
    mesh.router.moving_stage = true;
    std::string reason;
    const bool completed = mesh.router.moveSinkAndReconnect(request, nullptr, &request, &reason);
    require(completed, reason);
    const auto &branch = mesh.route(request);
    require(sink.coord == selected && branch.size() > 1 && branch.front().type == Wire::WIRE_FORK &&
                branch.front().to_node_type == relay_type && branch.front().to_node == anchor_node,
            "the moved Fanout did not fork from the retained relay");
    require(branch[1].type == Wire::WIRE_ROUTE_EDGE && !branch[1].owns_from &&
                branch[1].from_node_type == relay_type && branch[1].to_node == exit.jump,
            "the new exit did not leave ownership of the relay with its parent");
    expectPath(branch, expected);
    expectPath(mesh.route(trunk), retained);
    const auto &parent = mesh.route(trunk);
    require(parent.size() == retained.size() && parent[2].type == retained[2].type &&
                (compact ? parent[2].joint == anchor_node : parent[2].to_node == anchor_node && parent[2].owns_dst),
            "the parent lost its Landing relay");
    require(parent[1].owns_anchor == retained[1].owns_anchor && parent[2].owns_dst == retained[2].owns_dst,
            "the new branch changed which step owns the parent arrival");
    require(mesh.router.route_stats.preempt_success == 0 && trunk.to->coord == stable,
            "the free relay exit disturbed the existing sink");
    mesh.audit();
}

// Give each branch a fresh trace budget and keep the explicit caller limit available.
// Used by case70() for fixed-endpoint Moving Fanout fallback.
void checkBranchRootBudgets()
{
    Mesh mesh;
    const Coord source{0, 4}, first{1, 4}, second{4, 4}, old{8, 4}, target{5, 5};
    auto trunk = connection(mesh, source, old);
    mesh.store(trunk, mesh.line({source, first, second, old}));
    mesh.jump(first, {1, 5}, anchor_node, 42);
    mesh.jump({1, 5}, {1, 6}, 42, 43);
    mesh.jump({1, 6}, {1, 7}, 43, 44);
    mesh.jump({1, 7}, {1, 8}, 44, 45);
    mesh.jump({1, 8}, {1, 9}, 45, 46);
    mesh.jump({1, 9}, {2, 9}, 46, 47);
    mesh.jump(second, target, anchor_node, 48);
    Route landing;
    mesh.ground(landing, target, 48);
    mesh.finalize();

    pnr::RouteEndpoints docking{[&](fpga::Tile &at, int dst, bool, Route &terminal)
    {
        if (at.coord != target || dst != 48)
            return false;
        terminal = landing;
        return true;
    }};
    const pnr::RouteStartNodes starts{{&mesh.tile(first), anchor_node, fpga::CB_NODE_DST},
                                     {&mesh.tile(second), anchor_node, fpga::CB_NODE_DST}};
    const auto prefix = [](size_t index) { return index + 2; };
    const auto trace = [&](bool share)
    {
        return pnr::visitForwardToPlacement(starts, docking, 6, nullptr, {}, target,
                                            nullptr, nullptr, prefix, Engine::moving_destination,
                                            std::numeric_limits<size_t>::max(), share);
    };
    const auto independent = trace(false);
    require(independent.success && independent.anchor == 1 && independent.expansions_used > 6,
            "the next branch reused the first root's expansion count");
    const auto result = trace(true);
    require(result.success && result.anchor == 1 && result.expansions_used <= 6,
            "the second branch did not receive its share of the trace allowance");
    mesh.audit();
}

} // namespace

// Check reuse, discovery, and preemption of a Destination Moving Fanout branch.
// Used by 7.0_moving_destination_find_branch.
// Check Fanout departures across the different encodings of a retained relay.
// Called by runRoutingEngineRegression() for 7.0_moving_destination_find_branch.
void case70()
{
    checkBranchSelection(BranchSelection::indexed);
    checkBranchSelection(BranchSelection::additional);
    checkBranchSelection(BranchSelection::occupied_takeoff);
    checkBranchRootBudgets();
    checkRelayFork(fpga::CB_NODE_JOINT);
    checkRelayFork(fpga::CB_NODE_LOCAL);
    checkRelayFork(fpga::CB_NODE_JOINT, RelayEncoding::compact);
    checkRelayFork(fpga::CB_NODE_JOINT, RelayEncoding::compact_after_move);
}

} // namespace routing_engines
