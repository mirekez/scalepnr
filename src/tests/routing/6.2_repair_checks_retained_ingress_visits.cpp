#include "Mesh.h"
#include "FullSearch.h"
#include "RouteTileVisit.h"

namespace routing_engines
{

namespace
{

void checkRetainedIngressVisits(int prior_visits, bool direct_exit)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 6}, start{4, 5}, relay{5, 6}, finish{5, 5}, sink{6, 5};
    const Coord earlier{3, 5}, earlier_exit{4, 6};
    constexpr int earlier_dst = 41, earlier_exit_dst = 42, return_dst = 43, relay_dst = 44;
    constexpr int second_visit_dst = 45, second_exit_dst = 46;
    auto task = connection(mesh, source, sink);
    Route prefix{mesh.pin(source, output_local, true)};
    if (prior_visits)
    {
        prefix.push_back(mesh.jump(source, start, output_local, earlier_dst, 1, true));
        prefix.push_back(mesh.jump(start, earlier_exit, earlier_dst, earlier_exit_dst, 2));
    }
    else
        prefix.push_back(mesh.jump(source, earlier, output_local, earlier_dst, 1, true));
    if (prior_visits == 2)
    {
        prefix.push_back(mesh.jump(earlier_exit, start, earlier_exit_dst, second_visit_dst, 3));
        prefix.push_back(mesh.jump(start, earlier, second_visit_dst, second_exit_dst, 2));
        prefix.push_back(mesh.jump(earlier, start, second_exit_dst, landing_node, 3));
    }
    else
        prefix.push_back(prior_visits
            ? mesh.jump(earlier_exit, start, earlier_exit_dst, landing_node, 3)
            : mesh.jump(earlier, start, earlier_dst, landing_node, 3));

    const auto original_exit = mesh.jump(start, finish, landing_node, landing_node, 1);
    const auto retained_tail = mesh.jump(finish, sink, landing_node);
    Route original(prefix);
    original.insert(original.end(), {original_exit, retained_tail});
    mesh.ground(original, sink, landing_node);
    const size_t binding = mesh.store(task, original);

    const auto departure = mesh.jump(start, relay, landing_node, relay_dst, 2);
    const auto return_to_start = mesh.jump(relay, start, relay_dst, return_dst, 1);
    const auto new_exit = mesh.jump(start, finish, return_dst, landing_node, 1);
    mesh.cut(task, binding, start, original_exit.jump);
    if (!direct_exit)
        mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original_exit.jump);
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(finish, 10);
    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, at, kind, node, visit);
    };
    // Use the exact physical incoming index for the retained destination.
    // Called by RouteRepair::run() during the last-hop check and backward search.
    const Route cut = mesh.route(task);
    const auto expanded = work(Engine::repair_fast) + work(Engine::repair_full);
    const bool repaired = repairNetRouteGaps(*task.net, binding, {}, 128, 20, {}, {}, incoming);
    if (direct_exit)
    {
        require(repaired, "Repair discarded the last SRC reachable from the starting DST");
        expectPath(mesh.route(task), original);
    }
    else if (prior_visits == 2)
    {
        require(!repaired, "Repair exceeded the retained route's Tile visit limit");
        require(work(Engine::repair_fast) + work(Engine::repair_full) - expanded < 16,
                "the blocked fourth visit caused unnecessary GAP expansions");
        expectTrimmedGap(mesh.route(task), cut);
    }
    else
    {
        require(repaired, "Repair rejected the remaining visit to the terminal ingress Tile");
        Route expected(prefix);
        expected.insert(expected.end(), {departure, return_to_start, new_exit});
        expected.insert(expected.end(), original.end() - 3, original.end());
        expectPath(mesh.route(task), expected);
    }
    mesh.audit();
}
// Verify that the remaining Tile visit determines whether the terminal ingress is reachable.
// Called by case62RetainedIngressVisits() for the saturated and available approaches.

void checkBridgeRetriesAfterRejectedMeeting()
{
    using namespace fpga;
    Mesh mesh;
    const Coord start{2, 4}, crowded{3, 4}, short_relay{3, 3}, finish{5, 4};
    const Coord first{2, 5}, second{3, 5}, third{4, 5}, fourth{5, 5};
    constexpr int return_dst = 43;
    auto task = connection(mesh, {1, 4}, {6, 4});
    const Route shortcut{
        mesh.jump(start, crowded, landing_node, landing_node, 1),
        mesh.jump(crowded, short_relay, landing_node, landing_node, 1),
        mesh.jump(short_relay, crowded, landing_node, return_dst, 1),
        mesh.jump(crowded, finish, return_dst, landing_node, 1)};
    const Route detour{
        mesh.jump(start, first, landing_node, landing_node, 1),
        mesh.jump(first, second, landing_node, landing_node, 1),
        mesh.jump(second, third, landing_node, landing_node, 1),
        mesh.jump(third, fourth, landing_node, landing_node, 1),
        mesh.jump(fourth, finish, landing_node, landing_node, 1)};
    mesh.finalize();

    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        if (kind != CB_NODE_DST)
            return;
        for (const auto *path : {&shortcut, &detour})
            for (const auto &hop : *path)
                if (hop.to == at && hop.dst == node)
                    visit(hop.from, CB_NODE_SRC, hop.jump);
    };
    // Report the fixture's exact physical predecessors for each numbered arrival.
    // Called by findGapBridge() as it expands backward from the retained sink DST.
    // The two routes contain individually numbered physical hops.
    std::vector<Jump> accepted;
    const auto join = [&](Tile &tile, int dst, const pnr::SearchJump *suffix)
    {
        require(tile.coord == start && dst == landing_node,
                "the bridge changed the retained driver boundary");
        Coord departure = start;
        for (auto *hop = suffix; hop; hop = hop->suffix)
        {
            accepted.push_back({departure, hop->landing.coord, hop->exit.src, hop->dst});
            departure = hop->landing.coord;
        }
        return true;
    };
    // Record the exact physical candidate that survived replay together with its root.
    // Called by findGapBridge() after all visits on a meeting's path are held.
    // Follow the linked suffix because each physical hop contributes a distinct jump.
    const pnr::ReverseRouteSearch search{
        .incoming = incoming, .expand = +[](Tile &, int) { return true; },
        .join = join, .stopped = +[] { return false; }, .anchor = start, .prepared_trace = nullptr};
    const pnr::SearchPosition root{mesh.tile(start), landing_node, 0};
    NodeMask terminal;
    terminal.setBit(landing_node);
    const auto matches = [&](const Route &path)
    {
        return std::ranges::equal(accepted, path, {}, std::identity{}, [](const Wire &hop)
        { return Jump{hop.from, hop.to, hop.jump, hop.dst}; });
    };
    // Compare the entire accepted bridge with the expected physical route.
    // Called by the shortcut control and the detour assertion.

    const pnr::RouteTileVisit::Attempt attempt(task.net);
    const pnr::RouteTileVisit driver{&mesh.tile(start)};
    const pnr::RouteTileVisit first_retained{&mesh.tile(crowded)};
    require(pnr::findGapBridge(search, root, mesh.tile(finish), terminal, 4, 128) &&
                matches(shortcut),
            "the four-jump bridge could not use the third visit to the retained Tile");
    accepted.clear();
    const pnr::RouteTileVisit second_retained{&mesh.tile(crowded)};
    require(!pnr::findGapBridge(search, root, mesh.tile(finish), terminal, 4, 128) && accepted.empty(),
            "the shorter bridge used a fourth visit to the retained Tile");
    require(pnr::findGapBridge(search, root, mesh.tile(finish), terminal, 5, 128),
            "GAP bridge search stopped at the first meeting after replay rejected its Tile visits");
    require(matches(detour),
            "the alternate meeting changed the required physical bridge");
    require(pnr::RouteTileVisit::visits(mesh.tile(crowded)) == 2 &&
                pnr::RouteTileVisit::visits(mesh.tile(finish)) == 0,
            "bridge replay kept temporary Tile visits active");
    mesh.audit();
}
// Require a second bidirectional meeting when the shortest bridge would use a fourth Tile visit.
// Called by case62RetainedIngressVisits() for a focused full-search regression.

} // namespace

void case62RetainedIngressVisits()
{
    checkRetainedIngressVisits(2, false);
    checkRetainedIngressVisits(1, false);
    checkRetainedIngressVisits(2, true);
    checkBridgeRetriesAfterRejectedMeeting();
}
// Check the exact retained last hop and bridge when the Tile visit limit affects either path.
// Called by runRoutingEngineRegression() for 6.2_repair_checks_retained_ingress_visits.

} // namespace routing_engines
