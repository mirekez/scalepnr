#include "Mesh.h"

namespace routing_engines
{

namespace
{

// Leave the cut route unchanged when only an alternate output LOCAL path reaches its island.
// Called by case62() to distinguish GAP Repair from a fresh route of the net.
void checkGapDoesNotRestartAtDriver()
{
    Mesh m;
    auto task = connection(m, {0, 3}, {9, 3});
    const auto original = m.line({{0, 3}, {1, 3}, {3, 3}, {7, 3}, {9, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {3, 3}, original[3].jump);
    m.tile({3, 3}).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    m.jump({0, 3}, {2, 5}, output_local, landing_node, 1, true);
    m.jump({2, 5}, {5, 5}, landing_node);
    m.jump({5, 5}, {7, 3}, landing_node);
    m.finalize();
    const Route cut_route = m.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30, {}),
            "GAP Repair replaced the retained prefix from the output LOCAL");
    require(fpga::hasRouteGaps(m.route(task)), "the original GAP was removed");
    expectTrimmedGap(m.route(task), cut_route);
    m.audit();
}

// Keep a completed sibling's separate connected path outside the retained GAP.
// Called by case62() to verify that a same-source landing still needs a path from the GAP start.
void checkSiblingLandingOutsideGap()
{
    Mesh mesh;
    const Coord source{1, 3}, sink{7, 3}, peer{8, 6}, fork{4, 3};
    auto task = connection(mesh, source, sink);
    auto &load = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", load, "I0", "request");
    auto sibling = mesh.task(*task.net, *task.from, load);
    const auto original = mesh.line({source, fork, {5, 3}, sink});
    constexpr int alternate = 46, joint = 57;
    Route through{mesh.pin(source, output_local, true),
                  mesh.jump(source, {4, 6}, output_local, landing_node, 1, true),
                  mesh.jump({4, 6}, sink, landing_node, alternate),
                  mesh.jump(sink, peer, alternate)};
    mesh.ground(through, peer, landing_node);
    Route terminal;
    mesh.ground(terminal, sink, alternate, input_local, joint);
    const size_t binding = mesh.store(task, original);
    const size_t sibling_binding = mesh.store(sibling, through);
    mesh.cut(task, binding, fork, original[2].jump);
    mesh.tile(fork).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 256, 30),
            "GAP Repair used a sibling path disconnected from the retained start");
    require(fpga::hasRouteGaps(mesh.route(task)), "the private input lost its GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    expectPath(mesh.route(sibling), through);
    mesh.audit();
    require(fpga::discardNetBranch(*sibling.net, sibling_binding), "could not remove the donor branch");
    expectTrimmedGap(mesh.route(task), cut_route);
    mesh.audit();
}

// Repair the exact GAP through a free bypass while preserving its retained fragments.
// Called by case62() for the foreign SRC rejection and the free positive control.
void checkExactGapBypass()
{
    Mesh mesh;
    auto task = connection(mesh, {2, 3}, {8, 3});
    const auto original = mesh.line({{2, 3}, {3, 3}, {4, 3}, {7, 3}, {8, 3}});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, {7, 3}, original[4].jump);
    mesh.tile({7, 3}).cb_type->dst_src[landing_node].nodes.clearBit(original[4].jump);

    constexpr int bypass_joint = 44;
    Route bypass{original[0], original[1], original[2], original[3],
                 mesh.jump({7, 3}, {6, 4}, landing_node),
                 mesh.jump({6, 4}, {8, 3}, landing_node, original[4].dst,
                           1, false, bypass_joint)};
    bypass.insert(bypass.end(), original.end() - 2, original.end());
    const auto owner = occupyJump(mesh, bypass[4]);
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 256, 30),
            "GAP Repair used the foreign owner's departure");
    require(fpga::hasRouteGaps(mesh.route(task)), "the occupied bypass removed the GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    expectPath(mesh.route(owner.task), owner.original);
    mesh.audit();

    require(fpga::discardNetBranch(*owner.task.net, owner.binding),
            "could not release the bypass owner");
    require(mesh.router.repairTaskGaps(task, binding, 256),
            "the free bypass could not join the exact GAP boundaries");
    expectPath(mesh.route(task), bypass);
    require(std::ranges::any_of(mesh.route(task), [&](const auto &wire)
            { return wire.jump == bypass[5].jump && wire.joint == bypass_joint; }),
            "the repaired bypass omitted its Crossbar JOINT");
    mesh.audit();
}

// Preserve the retained prefix when the only free bypass departs before the GAP.
// Called by case62() for a retained input and a retained downstream island.
void checkGapDoesNotRewindPrefix(bool retain_island)
{
    Mesh mesh;
    const Coord source{1, 4}, fork{4, 4}, cut_tile{6, 3}, relay{6, 5}, sink{8, 4};
    const Coord island{7, 4};
    auto task = connection(mesh, source, sink);
    const auto old = retain_island
        ? mesh.line({source, fork, {4, 2}, cut_tile, island, sink})
        : mesh.line({source, fork, {4, 2}, cut_tile, sink});
    const size_t binding = mesh.store(task, old);
    mesh.cut(task, binding, cut_tile, old[4].jump);
    mesh.tile(cut_tile).cb_type->dst_src[landing_node].nodes.clearBit(old[4].jump);
    mesh.jump(fork, relay, landing_node, 42, 3);
    mesh.jump(relay, retain_island ? island : sink, 42,
              retain_island ? landing_node : 41, 4);
    if (!retain_island)
    {
        Route terminal;
        mesh.ground(terminal, sink, 41);
    }
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 256, 30),
            "GAP Repair replaced the retained path before the gap's start");
    require(fpga::hasRouteGaps(mesh.route(task)), "the retained boundary lost its GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    mesh.audit();
}

void checkMovingReopensStalledDriverVisit(bool rejoin_after_sink_jump)
{
    Mesh mesh;
    const Coord source{1, 4}, driver_visit{2, 4}, cut{3, 4};
    const Coord old_landing{4, 4}, island{6, 4}, sink{8, 4}, bypass{4, 5};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, driver_visit, cut, old_landing, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[3].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    constexpr int bypass_dst = 43;
    const auto first = mesh.jump(driver_visit, bypass, landing_node, bypass_dst, 1);
    const auto second = mesh.jump(bypass, rejoin_after_sink_jump ? island : old_landing,
                                  bypass_dst, landing_node, 1);
    mesh.finalize();

    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    require(mesh.router.repairCutRoute(task, binding, true),
            "Moving Fanouts could not reopen the stalled driver visit");
    Route expected{original[0], original[1], first, second};
    expected.insert(expected.end(), original.begin() + (rejoin_after_sink_jump ? 5 : 4), original.end());
    expectPath(mesh.route(task), expected);
    require(!mesh.tile(driver_visit).cb.src_busy.nodes.testBit(original[2].jump),
            "Repair kept the stalled driver exit leased");
    if (rejoin_after_sink_jump)
        require(!mesh.tile(old_landing).cb.src_busy.nodes.testBit(original[4].jump),
                "Repair kept the bypassed sink-side JUMP leased");
    mesh.audit();
}
// Force the only bypass to leave one hop before the cut and rejoin at either end of the first sink-side JUMP.
// Called by case62() to check both retained endpoints and the released JUMPs.

void checkMovingTriesEarlierDirectGapBeforeBridges()
{
    Mesh mesh;
    const Coord source{0, 1}, fork{1, 1}, cut{2, 1}, island{9, 1}, sink{9, 0};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, fork, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[3].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);

    const std::array<Coord, 7> blind_corridor{{{3, 3}, {4, 4}, {5, 4}, {6, 4},
                                              {7, 4}, {8, 4}, {8, 5}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(cut, blind_corridor.front(), landing_node, 80 + lane, lane, false, 40 + lane);
        for (size_t i = 1; i < blind_corridor.size(); ++i)
            mesh.jump(blind_corridor[i - 1], blind_corridor[i], 80 + lane, 80 + lane, lane);
    }

    Route expected{original[0], original[1],
                   mesh.jump(fork, {0, 4}, landing_node, 50),
                   mesh.jump({0, 4}, {0, 7}, 50, 51),
                   mesh.jump({0, 7}, {5, 5}, 51, 52),
                   mesh.jump({5, 5}, island, 52, original[3].dst)};
    expected.insert(expected.end(), original.begin() + 4, original.end());
    mesh.finalize();

    const auto retained = mesh.route(task);
    require(!fpga::RouteRepair(*task.net, binding, {}, 6, 20, {}, {}, {}).run(nullptr, true),
            "the earlier retained DST received a fresh label allowance");
    expectTrimmedGap(mesh.route(task), retained);
    mesh.audit();

    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    require(mesh.router.repairTaskGaps(task, binding, 24),
            "bridged dead ends consumed the allowance before Repair tried the direct path from the earlier DST");
    expectPath(mesh.route(task), expected);
    require(!mesh.tile(cut).cb.dst_busy.nodes.testBit(original[2].dst) &&
                mesh.tile(island).cb.src_busy.nodes.testBit(original[4].jump),
            "the direct GAP bridge kept an abandoned arrival or released the retained exit");
    mesh.audit();
}
// Prefer the short direct bridge from a retained DST over the cut's blind JOINT corridors.
// Called by case62() with a state allowance that detects exhausted bridged search deterministically.

size_t storeLocalGap(Mesh &mesh, const Task &task, Route prefix, const Wire &island_jump)
{
    using namespace fpga;
    Wire retained_departure;
    retained_departure.type = Wire::WIRE_ROUTE_EDGE;
    retained_departure.from = island_jump.from;
    retained_departure.from_node_type = CB_NODE_SRC;
    retained_departure.from_node = island_jump.jump;
    retained_departure.owns_from = true;
    retained_departure.to = island_jump.to;
    retained_departure.to_node_type = CB_NODE_DST;
    retained_departure.to_node = island_jump.dst;

    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = prefix.back().to;
    gap.from_node_type = CB_NODE_LOCAL;
    gap.from_node = prefix.back().type == Wire::WIRE_TILE_PIN
        ? prefix.back().local : prefix.back().to_node;
    gap.to = island_jump.from;
    gap.to_node_type = CB_NODE_SRC;
    gap.to_node = island_jump.jump;

    const size_t gap_index = prefix.size();
    prefix.push_back(retained_departure);
    mesh.ground(prefix, island_jump.to, island_jump.dst);
    mesh.finalize();
    const size_t binding = mesh.store(task, std::move(prefix));
    auto &stored = *routeBindingStorage(task.net->routes[binding]);
    stored.insert(stored.begin() + gap_index, gap);
    refreshNetRouteTiles(*task.net, {});
    return binding;
}
// Lease a normalized LOCAL-to-SRC GAP's separate prefix and sink island.
// Called by checkMovingReopensTransitLocal() and checkMovingKeepsOutputLocal().

void addLocalDeadEnd(Mesh &mesh, Coord from, int local, Coord dead_end)
{
    using namespace fpga;
    mesh.arc(dead_end, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    CBType::ResolvedLocal link;
    link.delta = dead_end - from;
    link.target_cb_type_id = mesh.tile(dead_end).cb_type->type_id;
    link.target_node_type = CB_NODE_DST;
    link.target_nodes.setBit(landing_node);
    mesh.tile(from).cb_type->local_by_local[local].push_back(link);
}
// Load a resolved LOCAL Takeoff to a Tile with no transit exit.
// Called by checkMovingReopensTransitLocal() and checkMovingKeepsOutputLocal().

void checkMovingReopensTransitLocal(bool dead_end_takeoff)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, transit{3, 4}, island{6, 4}, sink{8, 4};
    constexpr int transit_local = 165;
    auto task = connection(mesh, source, sink);
    const Wire output = mesh.pin(source, output_local, true);
    const auto incoming = mesh.jump(source, transit, output_local, landing_node, 1, true);
    mesh.arc(transit, CB_NODE_DST, landing_node, CB_NODE_LOCAL, transit_local);
    Wire local_entry;
    local_entry.type = Wire::WIRE_ROUTE_EDGE;
    local_entry.from = local_entry.to = transit;
    local_entry.from_node_type = CB_NODE_DST;
    local_entry.from_node = landing_node;
    local_entry.to_node_type = CB_NODE_LOCAL;
    local_entry.to_node = transit_local;

    const auto alternative = mesh.jump(transit, island, landing_node);
    const auto island_jump = mesh.jump(island, sink, landing_node);
    if (dead_end_takeoff)
        addLocalDeadEnd(mesh, transit, transit_local, {3, 6});
    const size_t binding = storeLocalGap(mesh, task, {output, incoming, local_entry}, island_jump);

    const Route cut_route = mesh.route(task);
    require(!repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "ordinary Repair bypassed the retained transit LOCAL");
    const auto &unrepaired = mesh.route(task);
    expectTrimmedGap(unrepaired, cut_route);
    const auto cut = std::ranges::find(unrepaired, Wire::WIRE_GAP, &Wire::type);
    require(cut == unrepaired.begin() + 3 && cut->from == transit &&
                cut->from_node_type == CB_NODE_LOCAL && cut->from_node == transit_local &&
                cut->to == island && cut->to_node_type == CB_NODE_SRC &&
                cut->to_node == island_jump.jump &&
                mesh.tile(transit).cb.local_busy.nodes.testBit(transit_local),
            "ordinary Repair changed the retained transit LOCAL or island SRC");
    mesh.audit();

    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    require(mesh.router.repairCutRoute(task, binding, true),
            "Moving Fanouts could not reopen the arrival feeding the stalled transit LOCAL");
    Route expected{output, incoming, alternative};
    expected.insert(expected.end(), cut_route.begin() + 4, cut_route.end());
    const auto &repaired = mesh.route(task);
    expectPath(repaired, expected);
    require(isRouteComplete(repaired) && repaired.front().type == Wire::WIRE_TILE_PIN &&
                repaired.front().from == source && repaired.front().local == output_local &&
                !mesh.tile(transit).cb.local_busy.nodes.testBit(transit_local) &&
                mesh.tile(transit).cb.dst_busy.nodes.testBit(landing_node) &&
                mesh.tile(island).cb.src_busy.nodes.testBit(island_jump.jump) &&
                mesh.tile(sink).isPinNodeLeased(input_local),
            "Moving did not release the transit LOCAL and preserve the original endpoints and island");
    mesh.audit();
}
// Reopen a transit LOCAL with a dead-end Takeoff or with no Takeoffs.
// Called by case62() to compare the ordinary and Moving Repair boundaries.

void checkMovingKeepsOutputLocal()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, dead_end{2, 4}, island{6, 4}, sink{8, 4};
    auto task = connection(mesh, source, sink);
    const Wire output = mesh.pin(source, output_local, true);
    addLocalDeadEnd(mesh, source, output_local, dead_end);
    const auto island_jump = mesh.jump(island, sink, landing_node);
    const size_t binding = storeLocalGap(mesh, task, {output}, island_jump);
    const Route cut_route = mesh.route(task);

    const std::function<bool()> cancelled;
    const std::function<void(Tile &)> audit_failure;
    const RepairGroundingPreemption grounding_preemption;
    const RepairIncomingSources incoming_sources;
    RouteRepair repair(*task.net, binding, cancelled, 512, 30, audit_failure,
                       grounding_preemption, incoming_sources);
    require(!repair.run(nullptr, true), "Moving joined a disconnected driver Takeoff");
    const auto &unrepaired = mesh.route(task);
    expectTrimmedGap(unrepaired, cut_route);
    require(unrepaired.front().type == Wire::WIRE_TILE_PIN &&
                unrepaired.front().endpoint().pin_dir == TILE_PIN_OUTPUT &&
                unrepaired.front().from == source && unrepaired.front().local == output_local &&
                unrepaired[1].type == Wire::WIRE_GAP && unrepaired[1].from == source &&
                unrepaired[1].from_node_type == CB_NODE_LOCAL && unrepaired[1].from_node == output_local,
            "Moving removed the actual driver pin or its GAP boundary");
    mesh.audit();
}
// Keep a GAP at the physical output pin when its only Takeoff is a dead end.
// Called by case62() as a control for stalled transit LOCAL recovery.

void checkMovingRewindsPastDeadEnds(bool branching)
{
    Mesh mesh;
    const Coord source{1, 4}, first_visit{2, 4}, cut{3, 4};
    const Coord island{6, 4}, sink{8, 4}, corridor{4, 4}, last_hop{4, 3}, dead_end{4, 2}, bypass{3, 6};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, first_visit, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    const auto &cut_jump = original[3];
    const auto &retained_jump = original[4];
    mesh.cut(task, binding, cut, cut_jump.jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(cut_jump.jump);

    constexpr int blind_dst = 40, bypass_dst = 42, foreign_dst = 43;
    mesh.jump(cut, corridor, landing_node);
    mesh.jump(corridor, last_hop, landing_node, blind_dst, 1);
    mesh.jump(last_hop, dead_end, blind_dst, landing_node, 1);
    if (branching)
    {
        const Coord other_branch{5, 3};
        mesh.jump(corridor, other_branch, landing_node, blind_dst, 2);
        mesh.jump(other_branch, {5, 2}, blind_dst, landing_node, 2);
    }
    const auto opening = mesh.jump(source, bypass, output_local, bypass_dst, 1, true);
    const auto arrival = mesh.jump(bypass, island, bypass_dst, landing_node, 1);
    const auto shortcut = mesh.jump(first_visit, island, landing_node, foreign_dst, 1);
    mesh.arc(island, fpga::CB_NODE_DST, foreign_dst, fpga::CB_NODE_SRC, retained_jump.jump);
    const auto foreign = occupyJump(mesh, shortcut);
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "ordinary Repair escaped the two-jump dead end by changing its retained prefix");
    const auto &unrepaired = mesh.route(task);
    expectTrimmedGap(unrepaired, cut_route);
    const auto gap = std::ranges::find(unrepaired, Wire::WIRE_GAP, &Wire::type);
    require(gap->from == cut && gap->from_node_type == fpga::CB_NODE_DST &&
                gap->from_node == landing_node && mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node),
            "ordinary Repair changed the original driver boundary");
    expectPath(mesh.route(foreign.task), foreign.original);
    mesh.audit();

    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    require(mesh.router.repairCutRoute(task, binding, true),
            "Moving Fanouts did not reopen multiple retained visits after a two-jump dead end");
    Route expected{original.front(), opening, arrival};
    expected.insert(expected.end(), original.begin() + 4, original.end());
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(foreign.task), foreign.original);
    require(!mesh.tile(source).cb.src_busy.nodes.testBit(original[1].jump) &&
                !mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node) &&
                mesh.tile(island).cb.src_busy.nodes.testBit(retained_jump.jump) &&
                mesh.tile(sink).isPinNodeLeased(input_local),
            "Moving did not release the abandoned prefix or keep the retained suffix");
    mesh.audit();
}
// Rewind multiple retained visits after every exit from a corridor or fork leads to a dead end.
// Called by case62() to contrast ordinary Repair with Moving Fanouts recovery.

void checkMovingReplacesPrefixBeforeFourthVisit()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, first_relay{2, 3}, second_relay{3, 4}, cut{4, 4};
    const Coord third_relay{2, 5}, bypass{5, 5}, island{6, 4}, sink{8, 4};
    auto task = connection(mesh, source, sink);
    const Route prefix{mesh.pin(source, output_local, true),
                       mesh.jump(source, first_relay, output_local, 40, 0, true),
                       mesh.jump(first_relay, source, 40, 41),
                       mesh.jump(source, second_relay, 41, 42),
                       mesh.jump(second_relay, source, 42, 43),
                       mesh.jump(source, third_relay, 43, 44)};
    const auto fourth_arrival = mesh.jump(third_relay, source, 44, 45);
    const auto old_transit = mesh.jump(source, cut, 45, 46, 1);
    const auto cut_exit = mesh.jump(cut, island, 46);
    const auto retained_departure = mesh.jump(island, sink, landing_node);
    Route original(prefix);
    original.insert(original.end(), {fourth_arrival, old_transit, cut_exit, retained_departure});
    mesh.ground(original, sink, landing_node);
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, cut_exit.jump);

    const auto opening = mesh.jump(third_relay, bypass, 44, 47, 2);
    const auto arrival = mesh.jump(bypass, island, 47);
    mesh.finalize();
    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    require(mesh.router.repairCutRoute(task, binding, true),
            "Moving Fanouts kept a retained prefix with four visits to the driver Tile");

    Route expected(prefix);
    expected.insert(expected.end(), {opening, arrival});
    expected.insert(expected.end(), original.end() - 3, original.end());
    expectPath(mesh.route(task), expected);
    require(mesh.tile(source).cb.dst_busy.nodes.testBit(43) &&
                !mesh.tile(source).cb.dst_busy.nodes.testBit(fourth_arrival.dst),
            "Repair did not retain the third driver arrival and release the fourth");
    mesh.audit();
}
// Reopen a cut before a fourth retained driver visit and keep the valid prefix and island JUMP.
// Called by case62() to replay a saturated driver Tile from Map Reduce.

void checkMovingReopensPrefixBlockedByRetainedTail()
{
    Mesh mesh;
    const Coord source{1, 4}, first_overlap{3, 4}, second_overlap{4, 4};
    const Coord fork{4, 5}, relay{5, 5}, cut{6, 5}, island{7, 4}, sink{8, 4}, bypass{6, 6};
    auto task = connection(mesh, source, sink);
    const Route prefix{mesh.pin(source, output_local, true),
                       mesh.jump(source, first_overlap, output_local, 40, 0, true),
                       mesh.jump(first_overlap, second_overlap, 40, 41),
                       mesh.jump(second_overlap, first_overlap, 41, 51),
                       mesh.jump(first_overlap, second_overlap, 51, 52, 2),
                       mesh.jump(second_overlap, fork, 52, 42)};
    const auto repeated_second = mesh.jump(fork, second_overlap, 42, 43);
    const auto repeated_first = mesh.jump(relay, first_overlap, 44, 45);
    const auto cut_jump = mesh.jump(cut, island, 46, landing_node);
    Route original(prefix);
    original.insert(original.end(), {repeated_second, mesh.jump(second_overlap, relay, 43, 44),
                                    repeated_first, mesh.jump(first_overlap, cut, 45, 46), cut_jump});
    const Route suffix{mesh.jump(island, first_overlap, landing_node, 47),
                       mesh.jump(first_overlap, second_overlap, 47, 48, 1),
                       mesh.jump(second_overlap, sink, 48, 49)};
    original.insert(original.end(), suffix.begin(), suffix.end());
    mesh.ground(original, sink, 49);
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, cut_jump.jump);
    mesh.jump(cut, island, 46, landing_node, 1);
    const auto opening = mesh.jump(fork, bypass, 42, 50, 1);
    const auto arrival = mesh.jump(bypass, island, 50);
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "ordinary Repair ignored the combined prefix and tail Tile visits");
    const auto &unrepaired = mesh.route(task);
    expectTrimmedGap(unrepaired, cut_route);
    require(std::ranges::find(unrepaired, Wire::WIRE_GAP, &Wire::type)->from == cut,
            "ordinary Repair widened the driver boundary");
    mesh.audit();

    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    require(mesh.router.repairCutRoute(task, binding, true),
            "Moving Fanouts could not reopen the prefix at both overlaps with the retained tail");
    Route expected(prefix);
    expected.insert(expected.end(), {opening, arrival});
    expected.insert(expected.end(), original.end() - 5, original.end());
    expectPath(mesh.route(task), expected);
    require(!mesh.tile(first_overlap).cb.dst_busy.nodes.testBit(repeated_first.dst) &&
                !mesh.tile(second_overlap).cb.dst_busy.nodes.testBit(repeated_second.dst) &&
                mesh.tile(first_overlap).cb.dst_busy.nodes.testBit(suffix[0].dst) &&
                mesh.tile(second_overlap).cb.dst_busy.nodes.testBit(suffix[1].dst) &&
                mesh.tile(sink).isPinNodeLeased(input_local),
            "Moving did not release the excess prefix visits or preserve the retained tail leases");
    mesh.audit();
}
// Reopen prefix visits that combine with the retained tail to exceed three visits per Tile.
// Called by case62() for two overlapping Tiles encountered in reverse order in the prefix.

void checkMovingGroundingSearchRange(bool outside_window)
{
    Mesh mesh(12, 10);
    const Coord source{8, 5}, cut{8, 4}, island{9, 4}, sink{11, 4};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, cut, island, {10, 4}, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    const std::array<Coord, 4> detour{{cut, {outside_window ? 0 : 1, 4}, {3, 4}, island}};
    Route replacement;
    for (size_t i = 1; i < detour.size(); ++i)
        replacement.push_back(mesh.jump(detour[i - 1], detour[i], landing_node, landing_node, 1));
    mesh.finalize();

    const std::function<bool()> cancel;
    const std::function<void(fpga::Tile &)> audit_failure;
    const fpga::RepairGroundingPreemption grounding;
    const fpga::RepairIncomingSources incoming;
    fpga::RouteRepair repair(*task.net, binding, cancel, fpga::DEFAULT_ROUTE_REPAIR_STATES,
                             200, audit_failure, grounding, incoming);
    const bool repaired = repair.run(nullptr, true);
    if (outside_window)
    {
        require(!repaired && fpga::hasRouteGaps(mesh.route(task)),
                "Moving Fanouts explored a second pass outside the eight-Tile window");
        for (const auto &hop : replacement)
            require(!mesh.tile(hop.from).cb.src_busy.nodes.testBit(hop.jump),
                    "failed Repair leased a JUMP outside the full-search range");
    }
    else
    {
        require(repaired, "Moving Fanouts missed a detour eight Tiles from the retained SRC");
        Route expected{original[0], original[1]};
        expected.insert(expected.end(), replacement.begin(), replacement.end());
        expected.insert(expected.end(), original.begin() + 3, original.end());
        expectPath(mesh.route(task), expected);
    }
    mesh.audit();
}
// Check the eighth Tile is usable and the ninth remains outside the window.
// Called by case62() for the two Moving Fanouts detours.
// Each neighboring Tile pair defines a separate JUMP with its own lease.

void checkRepairChoosesAnotherSinkDst()
{
    Mesh mesh;
    const Coord source{1, 4}, cut{3, 4}, relay{5, 5}, island{7, 4}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    constexpr int takeoff_joint = 44;
    auto original = mesh.line({source, cut, island, sink});
    mesh.tile(source).cb_type->local_src[output_local].nodes.clearBit(original[1].jump);
    original[1] = mesh.jump(source, cut, output_local, landing_node, 0, true, takeoff_joint);
    mesh.finalize();
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    const Route before = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "Repair joined an island with no available upstream route");
    expectTrimmedGap(mesh.route(task), before);
    require(mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node) &&
                !mesh.tile(island).cb.dst_busy.nodes.testBit(landing_node) &&
                mesh.tile(island).cb.src_busy.nodes.testBit(original[3].jump),
            "Repair did not keep the driver DST and sink SRC leases");
    require(mesh.tile(source).cb.joint_busy.nodes.testBit(takeoff_joint) &&
                mesh.tile(source).cb.src_busy.nodes.testBit(original[1].jump),
            "Repair released the Takeoff that feeds the retained driver DST");
    mesh.audit();

    constexpr int relay_dst = 45, alternate_dst = 46;
    Route expected{original[0], original[1],
                   mesh.jump(cut, relay, landing_node, relay_dst, 1),
                   mesh.jump(relay, island, relay_dst, alternate_dst, 1)};
    mesh.arc(island, fpga::CB_NODE_DST, alternate_dst, fpga::CB_NODE_SRC, original[3].jump);
    expected.insert(expected.end(), original.begin() + 3, original.end());
    mesh.finalize();

    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "Repair could not reach the retained SRC through an alternate DST");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check Repair through an alternate sink DST while preserving the outgoing JUMP and original Takeoff.
// Called by case62() to check both boundaries and the ownership of their surviving fragments.

} // namespace

void case62()
{
    checkRepairChoosesAnotherSinkDst();
    checkGapDoesNotRestartAtDriver();
    checkSiblingLandingOutsideGap();
    checkExactGapBypass();
    checkGapDoesNotRewindPrefix(false);
    checkGapDoesNotRewindPrefix(true);
    checkMovingReopensStalledDriverVisit(false);
    checkMovingReopensStalledDriverVisit(true);
    checkMovingTriesEarlierDirectGapBeforeBridges();
    checkMovingKeepsOutputLocal();
    checkMovingReopensTransitLocal(true);
    checkMovingReopensTransitLocal(false);
    checkMovingRewindsPastDeadEnds(false);
    checkMovingRewindsPastDeadEnds(true);
    checkMovingReplacesPrefixBeforeFourthVisit();
    checkMovingReopensPrefixBlockedByRetainedTail();
    checkMovingGroundingSearchRange(false);
    checkMovingGroundingSearchRange(true);
}
// Exercise retained GAP boundaries, route ownership and Moving Fanouts recovery.
// Called by runRoutingEngineRegression() for 6.2_finish_retained_gap.

} // namespace routing_engines
