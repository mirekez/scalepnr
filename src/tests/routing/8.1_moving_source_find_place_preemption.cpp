#include "Mesh.h"
#include "on_return.h"

#include <array>
#include <cstdlib>
#include <iostream>
#include <sstream>

namespace routing_engines
{
namespace
{

constexpr int lower_position = 11;
constexpr int upper_position = 15;
constexpr int mux_position = 9;

// Supply a mux element with two ordered, dedicated LUT input lanes.
// Used by case81() for the original and candidate source Tiles.
void addMuxClusterSlots(Mesh &mesh, Coord at)
{
    using namespace fpga;
    auto &tile = mesh.tile(at);
    auto &elements = tile.tile_type->elements;
    Element lower{.name = "lower", .type = ELEMENT_LUT5, .bitmap_pos = 2};
    Element upper{.name = "upper", .type = ELEMENT_LUT5, .bitmap_pos = 3};
    Element mux{.name = "mux", .type = ELEMENT_MUXF7, .bitmap_pos = 2,
                .elements_to_left = ELEMENT_MUXF7};
    lower.right_blockers[2] = 1 << 2;
    upper.right_blockers[2] = 1 << 3;
    mux.left_blockers[2] = 1 << 2;
    mux.left_blockers[3] = 1 << 2;
    elements = {lower, upper, mux};
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("MUXF7", "O", mux_position)]
        .setBit(output_local);
}

// Route a mux at a new placement or replace its unfinished branch in place.
// Used by case81() to check driver placement after Landing.
void checkDriverPlacement(bool retain_placement)
{
    Mesh m;
    const Coord old{0, 4}, transit{6, 4}, sink{9, 4};
    const Coord selected = retain_placement ? old : Coord{2, 4};
    addMuxClusterSlots(m, old);
    if (!retain_placement)
        addMuxClusterSlots(m, selected);
    addMuxClusterSlots(m, transit);
    auto &lower = m.cell(old, "lower", {{"O", true}}, true, "LUT6", lower_position);
    auto &upper = m.cell(old, "upper", {{"O", true}}, true, "LUT6", upper_position);
    auto &driver = m.cell(old, "driver",
                          {{"O", true}, {"I0", false}, {"I1", false}}, false,
                          "MUXF7", mux_position);
    driver.tile.clear();
    driver.pos = -1;
    m.net(upper, "O", driver, "I0", "upper_data");
    m.net(lower, "O", driver, "I1", "lower_data");
    require(m.tile(old).tryAddAt(&driver, mux_position) == mux_position,
            "initial mux placement rejected its dedicated LUT lanes");
    auto &load = m.cell(sink, "sink", {{"I0", false}});
    auto &net = m.net(driver, "O", load, "I0", "source_move");
    auto task = m.task(net, driver, load);
    const auto proposed = m.line({selected, {4, 5}, transit, sink});
    const auto &departure = proposed[1];
    auto &tile = m.tile(selected);
    tile.cb_type->local_src[output_local].nodes = {};
    constexpr int first = 72, relay = 73, last = 74;
    m.arc(selected, fpga::CB_NODE_LOCAL, output_local, fpga::CB_NODE_JOINT, first);
    m.arc(selected, fpga::CB_NODE_JOINT, first, fpga::CB_NODE_LOCAL, relay);
    m.arc(selected, fpga::CB_NODE_LOCAL, relay, fpga::CB_NODE_JOINT, last);
    m.arc(selected, fpga::CB_NODE_JOINT, last, fpga::CB_NODE_SRC, departure.jump);
    constexpr int decoy = 150, layers = 13;
    if (!retain_placement)
    {
        for (int branch : {0, 1})
            m.arc(selected, fpga::CB_NODE_LOCAL, output_local, fpga::CB_NODE_JOINT, decoy + branch);
        for (int layer = 0; layer + 1 < layers; ++layer)
            for (int first_branch : {0, 1})
                for (int next_branch : {0, 1})
                    m.arc(selected, fpga::CB_NODE_JOINT, decoy + 2 * layer + first_branch,
                          fpga::CB_NODE_JOINT, decoy + 2 * (layer + 1) + next_branch);
    }

    constexpr Coord retained_tip{0, 2};
    constexpr Coord sibling_sink{0, 6};
    Route prefix, sibling_route;
    Task sibling;
    if (retain_placement)
    {
        prefix = {m.pin(old, output_local, true),
                  m.jump(old, retained_tip, output_local, anchor_node, 2, true)};
        auto &sibling_load = m.cell(sibling_sink, "sibling", {{"I0", false}});
        m.net(driver, "O", sibling_load, "I0", "source_move");
        sibling = m.task(net, driver, sibling_load);
        sibling_route = {m.pin(old, output_local, true),
                         m.jump(old, sibling_sink, output_local, anchor_node, 3, true)};
        m.ground(sibling_route, sibling_sink, anchor_node);
    }

    m.finalize();
    if (retain_placement)
    {
        m.store(task, std::move(prefix));
        m.store(sibling, sibling_route);
        require(!m.router.routeTaskIsComplete(task), "fixture lost its unfinished trunk");
    }

    require((retain_placement || !pnr::localSearchOutputs(*tile.cb_type, output_local)) &&
                pnr::isRoutableOutputLocal(tile, output_local),
            "endpoint mapping dropped a Takeoff that needs typed Crossbar search");
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool completed = m.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, reason);
    require(driver.coord == selected && load.coord == sink && work(Engine::moving_trunk) > before,
            "Moving Trunks accepted a transit Tile without output Takeoff");
    require(lower.coord == selected && lower.pos == lower_position &&
                upper.coord == selected && upper.pos == upper_position &&
                driver.pos == mux_position,
            "Moving Trunks failed to pack the mux's two dedicated input lanes");
    expectPath(m.route(task), proposed);
    const auto &route = m.route(task);
    require(route.size() >= 6 && route[1].to_node == first && route[2].to_node == relay &&
                route[3].to_node == last && route[4].to_node == departure.jump &&
                route[5].from_node == departure.jump,
            "Moving Trunks omitted the typed driver LOCAL chain");
    if (retain_placement)
    {
        require(!m.tile(retained_tip).cb.dst_busy.nodes.testBit(anchor_node),
                "replacing the trunk left the discarded DST leased");

        require(m.router.routeTaskIsComplete(sibling),
                "replacing an unfinished branch at the same lane discarded its completed sibling");
        expectPath(m.route(sibling), sibling_route);
    }

    else
    {
        const auto before_impossible = work(Engine::forward_join);
        pnr::BackwardTakeoffChoice impossible;
        require(!m.router.routeOutTry(driver, tile, mux_position, "O", tile, departure.jump + 1,
                                     impossible) &&
                    work(Engine::forward_join) - before_impossible == 2 * layers + 1,
                "Takeoff to an unreachable SRC re-expanded reconverging JOINT paths");
    }

    m.audit();
}

// Reach the sink from a second register position in the original driver Tile.
// Used by case81() to check Takeoff selection when the original position cannot exit.
void checkAlternateDriverLane()
{
    Mesh mesh;
    const Coord driver{3, 3}, sink{6, 3};
    auto &site = mesh.tile(driver);
    auto &elements = site.tile_type->elements;
    elements.push_back({.name = "first", .type = fpga::ELEMENT_FD});
    elements.push_back({.name = "second", .type = fpga::ELEMENT_FD, .bitmap_pos = 1});
    auto &source = mesh.cell(driver, "driver", {{"Q", true}}, true, "FDRE", 0);
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    load.outline.fixed = true;
    auto &net = mesh.net(source, "Q", load, "I0", "register_data");
    auto task = mesh.task(net, source, load, "I0", "Q");
    constexpr int disconnected_output = 93;
    auto &outputs = site.tile_type->pin_map.output_nodes;
    outputs[site.getNodeNum("FDRE", "Q", 0)].setBit(disconnected_output);
    outputs[site.getNodeNum("FDRE", "Q", 4)].setBit(output_local);
    site.cb_type->local_output_nodes.setBit(disconnected_output);
    const auto proposed = mesh.line({driver, sink});
    mesh.finalize();

    std::string reason;
    const bool completed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, reason);
    require(source.coord == driver && source.pos == 4,
            "Moving skipped the register position with a free Takeoff in its original Tile");
    expectPath(mesh.route(task), proposed);
    mesh.audit();
}

void checkDriverLaneWithSharedLanding()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{3, 3}, sink{6, 3}, control{3, 2}, data{2, 3};
    auto &site = mesh.tile(driver);
    auto &elements = site.tile_type->elements;
    for (uint8_t bit : {0, 1, 2, 3})
        elements.push_back({.name = "register", .type = ELEMENT_FD, .bitmap_pos = bit});

    auto &source = mesh.cell(driver, "driver", {{"Q", true}, {"D", false}, {"CE", false}},
                            true, "FDRE", 0);
    auto &peer = mesh.cell(driver, "peer", {{"CE", false}}, true, "FDRE", 12);
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    load.outline.fixed = true;
    auto &control_driver = mesh.cell(control, "control", {{"O", true}});
    auto &data_driver = mesh.cell(data, "data", {{"O", true}});
    auto &net = mesh.net(source, "Q", load, "I0", "register_output");
    auto task = mesh.task(net, source, load, "I0", "Q");
    auto &ce_net = mesh.net(control_driver, "O", source, "CE", "control_input");
    mesh.net(control_driver, "O", peer, "CE", "control_input");
    const auto old_ce = mesh.task(ce_net, control_driver, source, "CE");
    auto peer_ce = mesh.task(ce_net, control_driver, peer, "CE");
    auto &d_net = mesh.net(data_driver, "O", source, "D", "data_input");
    const auto d_task = mesh.task(d_net, data_driver, source, "D");

    constexpr int ce_local = 60, d_local = 61, blocked_d_local = 62, new_ce_local = 66;
    constexpr int joint = 16, ce_dst = anchor_node + 2, d_dst = anchor_node + 3;
    constexpr int new_ce_dst = anchor_node + 4;
    auto &pins = site.tile_type->pin_map;
    pins.output_nodes[site.getNodeNum("FDRE", "Q", 0)].setBit(93);
    for (int position : {4, 8})
        pins.output_nodes[site.getNodeNum("FDRE", "Q", position)].setBit(output_local);

    for (int position : {0, 4, 12})
        pins.nodes[{"FDRE", "CE", position}].setBit(ce_local);

    pins.nodes[{"FDRE", "CE", 8}].setBit(new_ce_local);
    for (int position : {0, 4, 8, 12})
    {
        const NodeMask expected = NodeMask{0, 1} << (position == 8 ? new_ce_local : ce_local);
        require(site.getPinNodes("FDRE", "CE", position) == expected,
                "the fixture did not map CE to the exact LOCAL for its register slot");
    }

    for (int position : {0, 8})
        pins.input_nodes[site.getNodeNum("FDRE", "D", position)].setBit(d_local);

    pins.input_nodes[site.getNodeNum("FDRE", "D", 4)].setBit(blocked_d_local);
    Route ce_route{mesh.pin(control, output_local, true),
                   mesh.jump(control, driver, output_local, ce_dst, 1, true)};
    mesh.ground(ce_route, driver, ce_dst, ce_local, joint);
    mesh.arc(driver, CB_NODE_JOINT, joint, CB_NODE_LOCAL, blocked_d_local);
    Route new_ce_route{mesh.pin(control, output_local, true),
                       mesh.jump(control, driver, output_local, new_ce_dst, 3, true)};
    mesh.ground(new_ce_route, driver, new_ce_dst, new_ce_local);
    Route data_route{mesh.pin(data, output_local, true),
                     mesh.jump(data, driver, output_local, d_dst, 2, true)};
    mesh.ground(data_route, driver, d_dst, d_local);
    const auto proposed = mesh.line({driver, sink});
    mesh.finalize();
    site.packing_input_limit = 3;
    const size_t original = mesh.store(old_ce, ce_route);
    pnr::RouteDesign::FanoutBranchIndex branches;
    branches.endpoints_by_tile[&site].push_back(
        {&source, ce_net.routes[original].route_index, ce_route.size() - 1});
    require(pnr::attachSharedDestinationLocalFanout(peer_ce, branches, {&site}),
            "fixture could not attach the stationary register to shared Landing");
    mesh.audit();

    std::string reason;
    const bool completed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, reason);
    require(source.coord == driver && source.pos == 8,
            "Moving selected a register lane whose data LOCAL needs a protected shared JOINT");
    require(mesh.router.routeTaskIsComplete(peer_ce),
            "Moving discarded the stationary register's shared Landing");
    expectPath(mesh.route(peer_ce), ce_route);
    expectPath(mesh.route(old_ce), new_ce_route);
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(d_task), data_route);
    mesh.audit();
}
// Reject a new driver lane whose input needs a JOINT shared by a stationary sink.
// Called by case81() to check live packing of another input on the original Tile.

// Keep the current driver and free its exact Takeoff from a transit route.
// Used by case81() to exercise transit preemption during the placement check.
void checkTransitTakeoff()
{
    Mesh mesh;
    const Coord driver{3, 3}, sink{8, 3};
    auto task = connection(mesh, driver, sink);
    const auto proposed = mesh.line({driver, {4, 3}, {6, 3}, sink});
    const auto owner = occupyJump(mesh, proposed[1]);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(task.from->coord == driver, "the blocked current driver placement was skipped");
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(owner.task), owner.bypass);
    require(mesh.router.route_stats.preempt_success == 1,
            "the requesting Takeoff did not preempt exactly one transit route");
    mesh.audit();
}

// Restore the owner of a rejected Takeoff before trying another placement.
// Used by case81() when the first driver's input cannot reach that position.
void checkRetryAfterTakeoffCut(bool move_sink)
{
    Mesh mesh;
    const Coord old{2, 4}, selected{2, 5}, sink{8, 4}, upstream{1, 7};
    auto &driver = mesh.cell(old, "driver", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(move_sink ? Coord{8, 3} : sink, "sink", {{"I0", false}}, true);
    load.outline.fixed = !move_sink;
    auto &control = mesh.cell(upstream, "upstream", {{"O", true}});
    mesh.packable(selected);
    mesh.packable(sink);
    auto &net = mesh.net(driver, "O", load, "I0", "trunk");
    auto task = mesh.task(net, driver, load);
    auto &input = mesh.net(control, "O", driver, "I0", "driver_input");
    auto input_task = mesh.task(input, control, driver);
    const auto rejected = mesh.line({old, {5, 4}, sink});
    const auto victim = occupyJump(mesh, rejected[1]);
    const auto proposed = mesh.line({selected, {5, 5}, sink}, output_local, input_local, 1);
    const auto incoming = mesh.line({upstream, {2, 6}, move_sink ? old : selected});
    if (move_sink)
        mesh.store(input_task, incoming);
    mesh.finalize();

    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(driver.coord == (move_sink ? old : selected) && load.coord == sink &&
                mesh.router.route_stats.preempt_success == 1,
            "Moving did not commit the reachable endpoint with exactly one replacement proof");
    expectPath(mesh.route(task), move_sink ? rejected : proposed);
    expectPath(mesh.route(input_task), incoming);
    expectPath(mesh.route(victim.task), move_sink ? victim.bypass : victim.original);
    require(mesh.router.pending_route_todo.empty(), "a rejected move left a pending victim");
    mesh.audit();
}

void checkConstTakeoff(bool alternate)
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{3, 3}, relay{5, 3}, sink{8, 3};
    auto task = connection(mesh, driver, sink);
    task.to->outline.fixed = true;
    constexpr int root = 100, contested = 101, bypass = 102, load_pos = 11;
    Route proposed{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, relay, output_local, anchor_node, 0, true, contested),
                   mesh.jump(relay, sink, anchor_node)};
    mesh.ground(proposed, sink, anchor_node);
    mesh.arc(driver, CB_NODE_LOCAL, root, CB_NODE_JOINT, contested);
    mesh.arc(driver, CB_NODE_JOINT, contested, CB_NODE_JOINT, bypass);
    mesh.arc(driver, CB_NODE_JOINT, bypass, CB_NODE_LOCAL, secondary_local);

    auto &tile = mesh.tile(driver);
    tile.cb_type->constant_one_nodes.setBit(root);
    auto &constant = mesh.cell(driver, "constant", {{"O", true}});
    auto &load = mesh.cell(driver, "constant_load", {{"I0", false}}, false, "LUT6", load_pos);
    auto &net = mesh.net(constant, "O", load, "I0", "one");
    auto victim = mesh.task(net, constant, load);
    net.distributed_source = net.distributed_one = net.route_protected = true;
    tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", load_pos)] =
        NodeMask{0, 1} << secondary_local;
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = load.conns.front().port_ref->designator = -2;
    mesh.tech.design.VCC = &rtl::Conn::fromBase(literal);
    mesh.finalize();
    require(mesh.router.routeDistributedLocalTask(victim) &&
                mesh.route(victim).front().to_node == contested,
            "could not place the Const lease on the proposed Takeoff JOINT");
    if (alternate)
    {
        mesh.arc(driver, CB_NODE_LOCAL, root, CB_NODE_JOINT, bypass);
        mesh.finalize();
    }
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete == alternate, "unexpected Const Takeoff result: " + reason);
    require(mesh.router.routeTaskIsComplete(victim) &&
                mesh.route(victim).front().to_node == (alternate ? bypass : contested),
            "Const load did not keep a valid local path");
    if (alternate)
        expectPath(mesh.route(task), proposed);
    require(mesh.router.route_stats.preempt_success == (alternate ? 1 : 0),
            "unexpected count of Const Takeoff cuts");
    mesh.audit();
}

// Keep the driver when its occupied Takeoff JOINT can be freed by a local Const bypass.
// Used by case81() for the Const Takeoff acceptance and rejection cases.

void checkDistributedConstMoveScope()
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{2, 4}, selected{2, 5}, sink{8, 4}, distant{8, 2};
    constexpr int root = 100, bridge = 101, peer_pos = 11;
    auto &driver = mesh.cell(old, "moving_const_load", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(sink, "output_load", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(selected);
    auto &literal = mesh.cell(old, "distributed_literal", {{"O", true}});
    auto &neighbor = mesh.cell(old, "same_crossbar_const", {{"I0", false}}, false, "LUT6", peer_pos);
    auto &remote = mesh.cell(distant, "other_crossbar_const", {{"I0", false}});
    auto &constant = mesh.net(literal, "O", driver, "I0", "distributed_const");
    mesh.net(literal, "O", neighbor, "I0", "neighbor_const");
    mesh.net(literal, "O", remote, "I0", "remote_const");
    constant.distributed_source = constant.distributed_one = constant.route_protected = true;
    const auto add_const_path = [&](Coord at, int pin)
    {
        mesh.tile(at).cb_type->constant_one_nodes.setBit(root);
        mesh.arc(at, CB_NODE_LOCAL, root, CB_NODE_JOINT, bridge);
        mesh.arc(at, CB_NODE_JOINT, bridge, CB_NODE_LOCAL, pin);
    };
    // Install each independent Const root and its mapped input arc.
    // Called by checkDistributedConstMoveScope() for the initial and moved loads.
    add_const_path(old, input_local);
    add_const_path(old, secondary_local);
    add_const_path(selected, input_local);
    add_const_path(distant, input_local);
    auto &old_tile = mesh.tile(old);
    old_tile.tile_type->pin_map.input_nodes[old_tile.getNodeNum("LUT6", "I0", peer_pos)]
        .setBit(secondary_local);

    auto input = mesh.task(constant, literal, driver);
    auto sibling = mesh.task(constant, literal, neighbor);
    auto independent = mesh.task(constant, literal, remote);
    auto &output_net = mesh.net(driver, "O", load, "I0", "move_output");
    auto output = mesh.task(output_net, driver, load);
    const auto proposed = mesh.line({selected, {5, 5}, sink});
    mesh.finalize();
    require(mesh.router.routeDistributedLocalTask(input) &&
            mesh.router.routeDistributedLocalTask(sibling) &&
            mesh.router.routeDistributedLocalTask(independent), "could not install the Const fixture");

    std::ostringstream trace;
    std::string reason;
    {
        setenv("SCALEPNR_PROFILE_TASK_NET", output.net_name.c_str(), 1);
        auto *previous = std::cout.rdbuf(trace.rdbuf());
        const on_return restore([&]
        {
            std::cout.rdbuf(previous);
            unsetenv("SCALEPNR_PROFILE_TASK_NET");
        });
        require(mesh.router.moveUnfinishedTrunk(output, nullptr, &reason), reason);
    }
    require(driver.coord == selected && mesh.route(input).front().from == selected,
            "the moved driver did not rebuild its Const input at the new Crossbar");
    require(trace.str().find("bindings=2 tiles=1") != std::string::npos,
            "Moving copied a remote Const binding or omitted its same-Crossbar peer");
    require(mesh.router.routeTaskIsComplete(sibling) && mesh.router.routeTaskIsComplete(independent),
            "the movable driver disturbed another Const load");
    expectPath(mesh.route(output), proposed);
    mesh.audit();
}
// Move a driver with a Const input and measure which physical roots are snapshotted.
// Called by case81() for neighboring and remote Const loads on one logical net.

void checkPlacedDriverReroutesTrunk()
{
    Mesh mesh;
    const Coord old{0, 4}, selected{9, 4}, sink{6, 4};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "moving_driver_fixed_second_trace");
    auto task = mesh.task(net, driver, load);
    mesh.packable(selected);
    const auto detour = mesh.line({selected, {6, 6}, {0, 5}, {4, 4}, sink});
    const auto shorter = mesh.line({selected, {8, 4}, sink});
    mesh.finalize();

    std::string reason;
    require(mesh.router.moveUnfinishedTrunk(task, nullptr, &reason), reason);
    require(driver.coord == selected, "the fixed trunk search changed the selected driver");
    expectPath(mesh.route(task), shorter);
    require(!mesh.tile(selected).cb.src_busy.nodes.testBit(detour[1].jump) &&
                !mesh.tile({6, 6}).cb.dst_busy.nodes.testBit(detour[1].dst),
            "the driver placement trace kept its detour leased");
    mesh.audit();
}
// Keep the driver found by the placement search and rebuild the trunk within its fixed Takeoff radius.
// Called by case81().

void checkShallowFixedDriverHeadings()
{
    using namespace fpga;
    constexpr Coord old{0, 8}, driver{8, 8}, sink{8, 0}, feed{3, 4};
    constexpr std::array approaches{
        Coord{3, 3}, Coord{4, 3}, Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{9, 3},
    };
    constexpr std::array isolated_corridor{
        Coord{7, 8}, Coord{7, 7}, Coord{7, 6}, Coord{7, 5}, Coord{7, 4},
        Coord{6, 4}, Coord{6, 5}, Coord{6, 6}, Coord{5, 6}, Coord{5, 7},
    };
    Mesh mesh;
    auto task = connection(mesh, old, sink);
    mesh.packable(driver);
    const auto expected = mesh.line({driver, {3, 8}, {5, 5}, {8, 3}, sink});
    const int sink_dst = expected[expected.size() - 3].dst;
    mesh.jump({2, 4}, feed, 181, 73, 10, true);
    for (const Coord approach : approaches)
    {
        mesh.jump(feed, approach, 73, 74, 9);
        mesh.jump(approach, sink, 74, sink_dst, 9);
    }

    constexpr int first_lane_dst = 80, lanes = 4;
    mesh.jump(driver, isolated_corridor.front(), output_local, first_lane_dst, 4, true);
    for (size_t i = 0; i < isolated_corridor.size(); ++i)
        for (int entry = 0; entry < lanes; ++entry)
            for (int exit = 0; exit < lanes; ++exit)
                mesh.jump(isolated_corridor[i], isolated_corridor[(i + 1) % isolated_corridor.size()],
                          first_lane_dst + entry, first_lane_dst + exit, exit);
    mesh.finalize();

    const auto before = work(Engine::forward_join);
    std::string reason;
    require(mesh.router.moveUnfinishedTrunk(task, nullptr, &reason), reason);
    const size_t spent = work(Engine::forward_join) - before;
    require(spent <= pnr::route_detail::full_search_states_per_hop + expected.size(),
            "fixed Takeoff spent " + std::to_string(spent) +
                " states before trying the placement search's heading");
    require(task.from->coord == driver, "Moving used the wrong driver Tile");
    expectPath(mesh.route(task), expected);
    require(mesh.router.pending_route_todo.empty(), "Moving queued an unfinished trunk");
    mesh.audit();
}
// Reach the placed driver with its original heading before exploring disconnected Takeoffs further.
// Called by case81() after the control for shortening a placement detour.
// Independent approach DSTs and four physical lanes create the earlier search work.

void checkFixedDriverSearchRetriesOriginalHeading(bool occupied_landing)
{
    Mesh mesh;
    const Coord old{0, 4}, selected{8, 3}, relay{0, 3}, fork{1, 3}, sink{2, 2};
    constexpr std::array<Coord, 12> cycle{{
        {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 3}, {7, 3},
        {7, 4}, {6, 4}, {5, 4}, {4, 4}, {3, 4}, {2, 4}}};
    auto task = connection(mesh, old, sink);
    mesh.packable(selected);
    const auto expected = mesh.line({selected, relay, fork, sink});
    const auto owner = occupied_landing ? std::optional{occupyJump(mesh, expected[3])} : std::nullopt;
    constexpr int cycle_lanes = 4;
    constexpr int wrong_arrival = anchor_node + cycle_lanes;
    mesh.jump(cycle.front(), fork, anchor_node, wrong_arrival);
    mesh.jump(fork, sink, wrong_arrival);
    for (size_t i = 0; i < cycle.size(); ++i)
        for (int incoming = 0; incoming < cycle_lanes; ++incoming)
            for (int outgoing = 0; outgoing < cycle_lanes; ++outgoing)
                mesh.jump(cycle[i], cycle[(i + 1) % cycle.size()], anchor_node + incoming,
                          anchor_node + outgoing, outgoing);
    mesh.finalize();

    mesh.router.route_preemption_enabled = occupied_landing;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool completed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, reason);
    require(task.from->coord == selected, "retrying the original heading changed the fixed driver");
    const auto expansions = work(Engine::moving_trunk) - before;
    require(expansions > 0 && expansions < 10000,
            "Moving spent its search allowance on the disconnected cycle");
    expectPath(mesh.route(task), expected);
    if (owner)
    {
        require(mesh.router.route_stats.preempt_success == 1,
                "the occupied Landing was not cut exactly once");
        expectPath(mesh.route(owner->task), owner->bypass);
    }
    mesh.audit();
}
// Keep the selected driver while finding the free or occupied Landing on the original heading.
// Called by case81() to verify the exact route and synchronous transit replacement.
// Each directed hop connects the individual lanes at two distinct Tiles.

} // namespace

void case81()
{
    checkDriverPlacement(false);
    checkDriverPlacement(true);
    checkPlacedDriverReroutesTrunk();
    checkShallowFixedDriverHeadings();
    checkFixedDriverSearchRetriesOriginalHeading(false);
    checkFixedDriverSearchRetriesOriginalHeading(true);
    checkAlternateDriverLane();
    checkDriverLaneWithSharedLanding();
    checkTransitTakeoff();
    checkRetryAfterTakeoffCut(false);
    checkRetryAfterTakeoffCut(true);
    checkConstTakeoff(true);
    checkConstTakeoff(false);
    checkDistributedConstMoveScope();
}
// Check Takeoff from alternate lanes, movable clusters and preemptible endpoints.
// Used by runRoutingEngineRegression() for 8.1_moving_source_find_place_preemption.

} // namespace routing_engines
