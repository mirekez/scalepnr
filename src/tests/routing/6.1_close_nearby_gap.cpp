#include "Mesh.h"

#include <array>
#include <format>

namespace routing_engines
{

namespace
{

void checkNearbyGapStaysLocal()
{
    Mesh mesh;
    const Coord start{6, 5}, finish{2, 5}, retained{1, 5};
    auto task = connection(mesh, {9, 5}, retained);
    const auto original = mesh.line({{9, 5}, {8, 5}, start, finish, retained});
    const size_t binding = mesh.store(task, original);
    const auto decoy = mesh.jump(start, {7, 4}, landing_node, 51);
    mesh.jump({7, 4}, {7, 3}, 51, 52);
    const auto entry = mesh.jump(start, {5, 4}, landing_node, 61);
    const auto exit = mesh.jump({5, 4}, finish, 61);
    require(decoy.jump < entry.jump, "the decoy must be enumerated before the local bridge");
    mesh.cut(task, binding, start, original[3].jump);
    mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    mesh.finalize();

    const auto before = work(Engine::repair_fast);
    require(fpga::repairNetRouteGaps(*task.net, binding), "local bridge could not rejoin the retained DST");
    require(work(Engine::repair_fast) == before,
            "nearby full Repair entered angle-guided routing through an outbound decoy");
    Route expected(original.begin(), original.begin() + 3);
    expected.push_back(entry);
    expected.push_back(exit);
    expected.insert(expected.end(), original.end() - 3, original.end());
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify that an outbound decoy cannot turn local forward GAP Repair into an angle-guided detour.
// Called by case61() alongside the reverse proof for an excursion outside the local window.

void checkReverseDepartureOrder(bool decoy_faces_anchor)
{
    Mesh mesh;
    const Coord start{7, 7}, finish{8, 7};
    auto task = connection(mesh, {7, 9}, {9, 7});
    const auto original = mesh.line({{7, 9}, {7, 8}, start, finish, {9, 7}});
    const size_t binding = mesh.store(task, original);
    const Coord relay{1, 6};
    Route expected{original[0], original[1], original[2],
        mesh.jump(start, {5, 7}, landing_node, 61),
        mesh.jump({5, 7}, {1, 7}, 61, 62),
        mesh.jump({1, 7}, relay, 62, 63),
        mesh.jump(relay, {8, 6}, 63, 64),
        mesh.jump({8, 6}, finish, 64)};
    expected.insert(expected.end(), original.end() - 3, original.end());

    const Coord decoy = decoy_faces_anchor ? Coord{2, 6} : Coord{1, 5};
    const Coord decoy_parent = decoy_faces_anchor ? Coord{3, 6} : Coord{1, 4};
    const Coord decoy_grandparent = decoy_faces_anchor ? Coord{4, 6} : Coord{1, 3};
    mesh.jump(decoy, relay, 70, 41);
    mesh.arc(relay, fpga::CB_NODE_DST, 41, fpga::CB_NODE_SRC, expected[6].jump);
    for (int lane = 0; lane < 8; ++lane)
    {
        mesh.jump(decoy_parent, decoy, 80 + lane, 70);
        for (int arrival = 100; arrival < 108; ++arrival)
            mesh.jump(decoy_grandparent, decoy_parent, arrival, 80 + lane, lane);
    }
    mesh.cut(task, binding, start, original[3].jump);
    mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    mesh.finalize();
    auto index = mesh.router.backwardDockingIndex(finish, 10);
    pnr::Docking::prepareBackwardTrace(index);
    require(mesh.router.repairTaskGaps(task, binding, 64),
            "reverse Repair spent its allowance in the decoy subtree before joining the live prefix");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Join a five-hop bypass even when a decoy arrival faces the forward anchor.
// Called by case61() for the captured Arithmetic Pipeline and Spider departure orders.
// Each decoy lane needs a physical landing, and each arrival needs a directed path into that lane.

void checkLocalSharedDepartureBeforeReverse()
{
    Mesh mesh;
    const Coord start{4, 4}, branch{5, 4}, finish{8, 4}, decoy{6, 3};
    auto task = connection(mesh, {1, 4}, {9, 4});
    const auto original = mesh.line({{1, 4}, {2, 4}, start, finish, {9, 4}});
    const size_t binding = mesh.store(task, original);

    auto &load = mesh.cell({5, 5}, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", load, "I0", "request");
    auto sibling = mesh.task(*task.net, *task.from, load);
    sibling.fanout = true;
    Route sibling_path(original.begin(), original.begin() + 3);
    sibling_path.push_back(mesh.jump(start, branch, landing_node, 61));
    sibling_path.push_back(mesh.jump(branch, {5, 5}, 61));
    mesh.ground(sibling_path, {5, 5}, landing_node);
    Route expected(original.begin(), original.begin() + 3);
    expected.push_back(sibling_path[3]);
    expected.push_back(mesh.jump(branch, {6, 4}, 61, 62));
    expected.push_back(mesh.jump({6, 4}, {7, 4}, 62, 63));
    expected.push_back(mesh.jump({7, 4}, finish, 63));
    expected.insert(expected.end(), original.end() - 3, original.end());
    mesh.jump(decoy, finish, 70);
    for (int lane = 0; lane < 8; ++lane)
        mesh.jump({5, 3}, decoy, 80 + lane, 70, lane);
    mesh.finalize();
    mesh.router.fanout_stage = true;
    require(mesh.router.routeFanoutTask(sibling), "could not establish the shared departure");
    mesh.router.fanout_stage = false;
    expectPath(mesh.route(sibling), sibling_path);

    mesh.cut(task, binding, start, original[3].jump);
    mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, finish, 10);
    pnr::Docking::prepareBackwardTrace(index);
    size_t decoy_queries = 0;
    const fpga::RepairIncomingSources incoming = [&](Coord at, fpga::CBNodeNameType type,
        int id, const fpga::RepairIncomingSourceVisitor &visit)
    {
        decoy_queries += at == decoy && type == fpga::CB_NODE_DST && id == 70;
        const auto first_decoy = [&](Coord from, fpga::CBNodeNameType kind, int src)
        {
            if (from == decoy)
                visit(from, kind, src);
        };
        if (at == finish)
            pnr::visitBackwardPhysicalSources(index, at, type, id, first_decoy);
        pnr::visitBackwardPhysicalSources(index, at, type, id,
            [&](Coord from, fpga::CBNodeNameType kind, int src)
            {
                if (at != finish || from != decoy)
                    visit(from, kind, src);
            });
    };
    // Preserve the physical incoming list with the unproductive predecessor first.
    // Called by the early ingress check and the recursive reverse proof.
    require(fpga::RouteRepair(*task.net, binding, {}, 96, 20, {}, {}, incoming)
                .run(&index.trace),
            "the same-source jump did not lead to a free GAP bridge");
    require(decoy_queries == 0,
            "reverse Repair tried a decoy before following the local shared departure");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(sibling), sibling_path);
    mesh.audit();
}
// Follow the only local same-source departure before walking backward from the retained DST.
// Called by case61() for the shared first hop captured in the 5k Arithmetic Pipeline.
// Each decoy lane supplies a distinct predecessor that the reverse search could expand.

void checkDisconnectedFreeWindowEntry()
{
    Mesh mesh;
    const Coord source{0, 3}, start{1, 3}, finish{8, 3}, sink{9, 3};
    const Coord decoy{3, 3}, usable{3, 4};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, start, finish, sink});
    const auto binding = mesh.store(task, original);
    mesh.jump(start, decoy, landing_node, 100);
    for (int lane = 0; lane < 8; ++lane)
        for (int arrival = 100; arrival < 108; ++arrival)
            mesh.jump(decoy, decoy, arrival, 100 + lane, lane);
    const auto first = mesh.jump(start, usable, landing_node, 61);
    const auto last = mesh.jump(usable, finish, 61);
    mesh.cut(task, binding, start, original[2].jump);
    mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(finish, 10);
    pnr::Docking::prepareBackwardTrace(index);
    require(mesh.router.repairTaskGaps(task, binding, 96),
            "a disconnected free window entry exhausted the GAP before the next entry");
    Route expected(original.begin(), original.begin() + 2);
    expected.insert(expected.end(), {first, last});
    expected.insert(expected.end(), original.end() - 3, original.end());
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Skip a free combinational component that cannot reach the retained GAP end.
// Called by case61() for a distant GAP with an earlier angle-ranked window entry.
// Each decoy arrival connects to separately resolved physical departures in its Crossbar.

void checkLongBridgeBehindReverseDecoy(bool enters_from_outside, bool saturated_shortcut = false)
{
    Mesh mesh;
    constexpr Coord start{7, 7}, finish{8, 7}, sink{9, 7};
    constexpr Coord saturated{4, 6}, first_relay{4, 7}, second_relay{5, 6};
    const Coord cut = enters_from_outside ? Coord{2, 6} : start;
    const Coord source = enters_from_outside ? Coord{1, 6} : Coord{7, 8};
    auto task = connection(mesh, source, sink);
    Route original;
    if (saturated_shortcut)
    {
        original = {mesh.pin(source, output_local, true),
                    mesh.jump(source, saturated, output_local, 51, 0, true),
                    mesh.jump(saturated, first_relay, 51, 52),
                    mesh.jump(first_relay, saturated, 52, 53),
                    mesh.jump(saturated, second_relay, 53, 56),
                    mesh.jump(second_relay, saturated, 56, 57),
                    mesh.jump(saturated, cut, 57),
                    mesh.jump(cut, finish, landing_node),
                    mesh.jump(finish, sink, landing_node)};
        mesh.ground(original, sink, landing_node);
        mesh.jump(cut, saturated, landing_node, 55);
        mesh.jump(saturated, finish, 55);
    }
    else
        original = mesh.line({source, cut, finish, sink});
    const auto binding = mesh.store(task, original);
    const auto cut_hop = original.end() - 4;
    constexpr std::array<Coord, 12> detour{{
        start, {1, 8}, {1, 9}, {2, 9}, {3, 9}, {4, 9}, {5, 9}, {6, 9}, {7, 9}, {8, 9}, {9, 9}, finish}};
    Route expected(original.begin(), cut_hop);
    if (enters_from_outside)
        expected.push_back(mesh.jump(cut, start, landing_node));
    for (size_t step = 1; step < detour.size(); ++step)
    {
        const int arrival = step == 1 ? landing_node : 60 + static_cast<int>(step) - 1;
        const int landing = step + 1 == detour.size() ? landing_node : 60 + static_cast<int>(step);
        expected.push_back(mesh.jump(detour[step - 1], detour[step], arrival, landing));
    }
    constexpr Coord decoy{8, 8}, relay{7, 7}, outer{6, 6}, upstream{5, 5};
    const auto last_departure = expected.back();
    mesh.arc(detour[10], fpga::CB_NODE_DST, 90, fpga::CB_NODE_SRC, last_departure.jump);
    for (int node = 100; node < 112; ++node)
        mesh.jump(decoy, detour[10], node, 90);
    for (int lane = 0; lane < 12; ++lane)
        for (int node = 120; node < 132; ++node)
        {
            mesh.jump(relay, decoy, node, 100 + lane, lane);
            mesh.jump(outer, relay, node + 20, 120 + lane, lane);
            mesh.jump(upstream, outer, node + 40, 140 + lane, lane);
        }
    expected.insert(expected.end(), original.end() - 3, original.end());
    mesh.cut(task, binding, cut, cut_hop->jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(cut_hop->jump);
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(finish, 10);
    pnr::Docking::prepareBackwardTrace(index);
    require(mesh.router.repairTaskGaps(task, binding, 384),
            "the reverse decoy consumed the GAP allowance before the eleven-jump bridge");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Find an eleven-jump bridge past a dense reverse decoy and a saturated Tile shortcut.
// Called by case61() for nearby, distant, and retained-visit GAP cases.
// Each lane has distinct physical landings and each decoy arrival supplies separate Crossbar arcs.

void checkRetainedDstDetour(bool shared_start, bool distant_start = false)
{
    Mesh m;
    const Coord start = distant_start ? Coord{1, 1} : Coord{4, 1};
    auto task = connection(m, {2, 1}, {9, 1});
    const auto original = m.line({{2, 1}, {3, 1}, start, {8, 1}, {9, 1}});
    const size_t binding = m.store(task, original);
    m.jump({4, 1}, {4, 2}, landing_node, 100);
    for (int lane = 0; lane < 9; ++lane)
        for (int input = 100; input <= 108; ++input)
            m.jump({4, 2}, {4, 2}, input, 100 + lane, lane);

    Route expected{original[0], original[1], original[2],
        m.jump({4, 1}, {8, 5}, landing_node, 41),
        m.jump({8, 5}, {9, 6}, 41, 42),
        m.jump({9, 6}, {9, 7}, 42, 43),
        m.jump({9, 7}, {8, 7}, 43, 44),
        m.jump({8, 7}, {8, 5}, 44, 45),
        m.jump({8, 5}, {0, 5}, 45, 46),
        m.jump({0, 5}, {4, 1}, 46, 47),
        m.jump({4, 1}, {8, 1}, 47, landing_node)};
    if (distant_start)
        expected.insert(expected.begin() + 3, m.jump(start, {4, 1}, landing_node));
    expected.insert(expected.end(), original.end() - 3, original.end());
    std::optional<Task> sibling, keeper;
    Route branch;
    if (shared_start)
    {
        const Coord peer{9, 8};
        auto &load = m.cell(peer, "sibling", {{"I0", false}});
        m.net(*task.from, "O", load, "I0", "request");
        sibling = m.task(*task.net, *task.from, load);
        sibling->fanout = true;
        branch.assign(expected.begin(), expected.begin() + 5);
        branch.push_back(m.jump({9, 6}, peer, 42));
        m.ground(branch, peer, landing_node);
        auto &local_load = m.cell({4, 1}, "landing_owner", {{"I0", false}});
        m.net(*task.from, "O", local_load, "I0", "request");
        keeper = m.task(*task.net, *task.from, local_load);
        keeper->fanout = true;
        Route endpoint(original.begin(), original.begin() + 3);
        m.ground(endpoint, {4, 1}, landing_node);
        m.finalize();
        m.router.fanout_stage = true;
        require(m.router.routeFanoutTask(*keeper), "could not route the owner of the fork DST");
        expectPath(m.route(*keeper), endpoint);
        require(m.router.routeFanoutTask(*sibling), "could not establish the two shared jumps");
        m.router.fanout_stage = false;
        expectPath(m.route(*sibling), branch);
    }
    m.cut(task, binding, start, original[3].jump);
    if (sibling)
    {
        const auto sibling_index = task.net->findRouteBinding(
            sibling->from, sibling->to, "O", "I0", sibling->net_name).index;
        const auto terminal_index = task.net->findRouteBinding(
            keeper->from, keeper->to, "O", "I0", keeper->net_name).index;
        auto &borrowed = *fpga::routeBindingStorage(task.net->routes[sibling_index]);
        auto &owned = *fpga::routeBindingStorage(task.net->routes[terminal_index]);
        borrowed[2].owns_landing = false;
        borrowed[3].owns_dst = false;
        owned[owned.size() - 2].owns_dst = true;
        const auto found = fpga::findNetOwnersByNode(m.tile({4, 1}), fpga::CB_NODE_DST, landing_node);
        require(std::ranges::none_of(found, [&](const auto &r) { return r.net == task.net && r.binding_index == sibling_index; }),
                "the through branch must borrow the landing from its sibling");
        m.audit();
    }
    m.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    m.finalize();
    auto index = m.router.backwardDockingIndex({5, 5}, 10);
    size_t retained_dst_queries = 0;
    const fpga::RepairIncomingSources incoming = [&](Coord at, fpga::CBNodeNameType type,
        int id, const fpga::RepairIncomingSourceVisitor &visitor)
    {
        retained_dst_queries += at == Coord{8, 1} && type == fpga::CB_NODE_DST && id == landing_node;
        pnr::visitBackwardPhysicalSources(index, at, type, id, visitor);
    };
    const auto before = work(Engine::repair_full);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 20, {}, {}, incoming),
            "could not reconnect the retained SRC through the detour");
    require(work(Engine::repair_full) - before < 512, "the decoy consumed the GAP allowance");
    // A direct bridge can finish before a reverse probe. Deeper passes may revisit the ingress.
    require(retained_dst_queries <= 4,
            std::format("the DST feeding the retained SRC had {} predecessor queries",
                        retained_dst_queries));
    expectPath(m.route(task), expected);
    m.audit();
    if (sibling)
    {
        expectPath(m.route(*sibling), branch);
        require(fpga::discardNetBranch(*task.net, binding), "could not remove the repaired branch");
        expectPath(m.route(*sibling), branch);
        m.audit();
    }
}
// Reconnect a detour through repeated Tiles from inside or outside the local repair window.
// Called by case61() for the captured Moving Trunks GAP geometry.

void checkSoleReverseJoin()
{
    Mesh mesh;
    const Coord anchor{2, 4}, decoy{5, 3}, finish{5, 4};
    constexpr int other_dst = 40;
    const auto wrong = mesh.jump(decoy, finish, other_dst);
    const auto right = mesh.jump(anchor, finish, landing_node);
    mesh.finalize();
    auto &anchor_tile = mesh.tile(anchor);
    auto &finish_tile = mesh.tile(finish);
    const pnr::IncomingSources incoming = [&](Coord at, fpga::CBNodeNameType type,
        int node, const pnr::VisitIncomingSource &visit)
    {
        require(at == finish && type == fpga::CB_NODE_DST && node == landing_node,
                "the final reverse hop expanded a second Crossbar");
        visit(decoy, fpga::CB_NODE_SRC, wrong.jump);
        visit(anchor, fpga::CB_NODE_SRC, right.jump);
    };
    size_t rejected = 0;
    const auto join = [&](fpga::Tile &tile, int dst, const pnr::SearchJump *suffix)
    {
        if (!suffix)
            return false;
        if (&tile != &anchor_tile || dst != landing_node)
        {
            ++rejected;
            return false;
        }

        require(&suffix->landing == &finish_tile && suffix->dst == landing_node &&
                    suffix->exit.src == right.jump,
                "the reverse join returned the wrong physical hop");
        return true;
    };
    const auto expand = [](fpga::Tile &, int) { return true; };
    const auto stopped = [] { return false; };
    const pnr::ReverseRouteSearch open{
        .incoming = incoming, .expand = expand, .join = join, .stopped = stopped,
        .anchor = anchor, .prepared_trace = nullptr};
    require(pnr::fastSearch(open, finish_tile, landing_node, 1) && rejected == 1,
            "the decoy did not exercise the unrestricted join");
    rejected = 0;
    const pnr::ReverseRouteSearch exact{
        .incoming = incoming, .expand = expand, .join = join, .stopped = stopped,
        .anchor = anchor, .prepared_trace = nullptr,
        .sole_join_tile = &anchor_tile, .sole_join_dst = landing_node};
    require(pnr::fastSearch(exact, finish_tile, landing_node, 1) && rejected == 0,
            "the final reverse hop tried a predecessor outside the exact join");
}
// Check that a final reverse hop only tests the exact known join.
// Called by case61() for the single-anchor GAP path.

void checkLaterIncomingForwardJoin()
{
    Mesh mesh;
    const Coord anchor{2, 4}, prefix{3, 4}, decoy{5, 3}, finish{5, 4};
    constexpr int decoy_dst = 40;
    mesh.jump(anchor, prefix, landing_node);
    const auto wrong = mesh.jump(decoy, finish, decoy_dst);
    const auto right = mesh.jump(prefix, finish, landing_node);
    mesh.finalize();
    auto &prefix_tile = mesh.tile(prefix);
    auto &finish_tile = mesh.tile(finish);
    const pnr::IncomingSources incoming = [&](Coord at, fpga::CBNodeNameType type,
        int node, const pnr::VisitIncomingSource &visit)
    {
        if (at != finish || type != fpga::CB_NODE_DST || node != landing_node)
            return;
        visit(decoy, fpga::CB_NODE_SRC, wrong.jump);
        visit(prefix, fpga::CB_NODE_SRC, right.jump);
    };
    size_t expanded = 0;
    const auto expand = [&](fpga::Tile &, int) { ++expanded; return true; };
    const auto stopped = [&] { return expanded >= 2; };
    const auto join = [&](fpga::Tile &tile, int dst, const pnr::SearchJump *suffix)
    {
        return &tile == &prefix_tile && dst == landing_node && suffix &&
               suffix->exit.src == right.jump && &suffix->landing == &finish_tile;
    };
    NodeMask known_arrival;
    known_arrival.setBit(landing_node);
    const auto forward_arrivals = [&](fpga::Tile &tile) -> const NodeMask *
    {
        return &tile == &prefix_tile ? &known_arrival : nullptr;
    };
    const pnr::ReverseRouteSearch reverse{
        .incoming = incoming, .expand = expand, .join = join, .stopped = stopped,
        .anchor = anchor, .prepared_trace = nullptr, .forward_arrivals = forward_arrivals};
    require(pnr::fastSearch(reverse, finish_tile, landing_node, 2) && expanded == 1,
            "an early physical predecessor exhausted reverse work before a later exact join");
}
// Join a known forward prefix on a later incoming physical source before descending the first.
// Called by case61() for exact GAP joins across multiple incoming sources.

} // namespace

void case61()
{
    Mesh m;
    auto task = connection(m, {1, 3}, {7, 3});
    const auto original = m.line({{1, 3}, {2, 3}, {4, 3}, {6, 3}, {7, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {4, 3}, original[3].jump);
    m.tile({4, 3}).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    Route proposed{original[0], original[1], original[2],
                   m.jump({4, 3}, {5, 5}, landing_node, landing_node, 0, false, 310),
                   m.jump({5, 5}, {6, 3}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.finalize();
    const auto before = work(Engine::repair_full);
    require(fpga::repairNetRouteGaps(*task.net, binding), "local GAP repair failed");
    require(work(Engine::repair_full) > before, "local GAP did not enumerate full successors");
    expectPath(m.route(task), proposed);
    m.audit();
    checkNearbyGapStaysLocal();
    checkReverseDepartureOrder(false);
    checkReverseDepartureOrder(true);
    checkLocalSharedDepartureBeforeReverse();
    checkDisconnectedFreeWindowEntry();
    checkLongBridgeBehindReverseDecoy(false);
    checkLongBridgeBehindReverseDecoy(true);
    checkLongBridgeBehindReverseDecoy(false, true);
    checkRetainedDstDetour(false);
    checkRetainedDstDetour(true);
    checkRetainedDstDetour(false, true);
    checkSoleReverseJoin();
    checkLaterIncomingForwardJoin();
}
// Close nearby GAPs with exact joins and audit the surviving route and sibling leases.
// Called by runRoutingEngineRegression() for 6.1_close_nearby_gap.

} // namespace routing_engines
