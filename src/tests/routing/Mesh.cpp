#include "RouteFork.h"
#include "RouteSource.h"
#include "ElapsedClock.h"
#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteHelpers.h"
#include "on_return.h"

#include <algorithm>
#include <format>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace pnr::route_detail
{
int iterationLimitFromCells(int cells);
}

namespace routing_engines
{
namespace
{
thread_local bool moving_regression = false;

// Find the declared port on an endpoint.
// Used by Mesh::net() when wiring the logical connection.
rtl::Conn &port(rtl::Inst &inst, std::string_view name)
{
    const auto found = std::ranges::find_if(inst.conns, [&](const rtl::Conn &conn)
    {
        return conn.port_ref.peer->name == name;
    });
    require(found != inst.conns.end(), "missing fixture port");
    return *found;
}

// Describe a node using the test's abstract number and namespace.
// Used by Mesh::pin(), Mesh::arc() and Mesh::jump().
void nameNode(fpga::Tile &tile, fpga::CBNodeNameType type, int node)
{
    tile.cb_type->rememberNodeName(type, node,
                                  std::format("node_{}_{}", int(type), node));
}

// Read the exact sequence of resolved physical jumps.
// Used by expectPath(); each route fragment records its own coordinates and IDs.
std::vector<Jump> jumps(const Route &route)
{
    std::vector<Jump> result;
    for (const auto &wire : route)
    {
        if (wire.type == Wire::WIRE_CROSSBAR && wire.jump >= 0)
            result.push_back({wire.from, wire.to, wire.jump, wire.dst});
        if (wire.type == Wire::WIRE_ROUTE_EDGE &&
            wire.from_node_type == fpga::CB_NODE_SRC &&
            wire.to_node_type == fpga::CB_NODE_DST)
            result.push_back({wire.from, wire.to, wire.from_node, wire.to_node});
    }

    return result;
}

} // namespace

void runMovingRegression(void (*run)())
{
    const bool previous = std::exchange(moving_regression, true);
    const on_return restore([&] { moving_regression = previous; });
    run();
}
// Select production routing limits when constructing an 8.x fixture.
// Called by runRoutingEngineRegression().

void startMovingStageTimers(pnr::RouteDesign &router)
{
    const auto remaining = std::max<size_t>(1, router.movingFanoutWatchdogRemainingTasks());
    router.resetRouteProgressWatchdog(router.route_progress_stage, router.route_progress_stage_name,
                                     remaining, 60, pnr::RouteProgressWatchdog::default_low_progress_windows);
    router.route_stage_deadline = scalepnr::ElapsedClock::now() + std::chrono::minutes(10);
    router.route_stage_deadline_enabled = true;
}
// Start a fresh stage deadline and watchdog using routeDesign()'s defaults.
// Called by Mesh::finalize() and the captured Moving replays.

bool tracePlacedMovingFixture(pnr::RouteDesign &router, Task &task, bool allow_complete_victim,
                              pnr::route_detail::MovingForwardProbe probe)
{
    return runIsolatedMovingTrace(router, task.net_name, [&]
    {
        return pnr::route_detail::traceMovingConnection(router, task, allow_complete_victim, probe);
    });
}
// Bound the placed Moving trace when the fixture invokes it without task dispatch.
// Called by the 8.x placed-connection regressions.

void require(bool condition, std::string_view reason)
{
    if (!condition)
        throw std::runtime_error(std::string(reason));
}

Mesh::Mesh() : Mesh(10, 10)
{
}
// Build the standard-size routing fixture.
// Used by regressions that exercise short routes and nearby Tiles.

Mesh::Mesh(int width, int height) : Mesh(width, height, true)
{
}
// Build a synthetic routing mesh with a protected background lane on each Tile.
// Called by the standard-size constructor and the numbered routing fixtures.

Mesh::Mesh(int width, int height, bool populate_background)
{
    require(width >= 1 && height >= 1, "the test mesh must have at least one Tile");
    require(!populate_background || width % 2 == 0,
            "background lanes require a horizontal neighbor for every Tile");
    device.reverse_topology_ready = false;
    device.tile_grid.clear();
    device.cb_types.clear();
    device.tile_types.clear();
    device.route_wire_graph.clear();
    device.local_route_wire_mappings.clear();
    device.size_width = width;
    device.size_height = height;
    device.grid_spec.size = {width, height};
    const size_t tile_count = static_cast<size_t>(width) * height;
    device.tile_grid.resize(tile_count);
    device.cb_types.reserve(tile_count);
    device.tile_types.reserve(tile_count);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
        {
            auto &at = tile({x, y});
            at.coord = at.cb_coord = {x, y};
            at.name = at.coord;
            at.full_name = std::format("tile_{}_{}", x, y);
            auto &cb = device.cb_types.emplace_back();
            cb.type_id = cb.base_type_id = y * width + x;
            cb.name = std::format("crossbar_{}", cb.type_id);
            at.cb_type = at.cb.type = &cb;
            auto &resource = device.tile_types.emplace_back();
            resource.type = at.type = fpga::Tile::TILE_LUTS;
            resource.name = std::format("resource_{}", cb.type_id);
            at.tile_type = &resource;
            resource.pin_map.nodes[{"LUT6", "I0", 3}].setBit(input_local);
            resource.pin_map.nodes[{"LUT6", "I1", 3}].setBit(secondary_local);
            resource.pin_map.output_nodes[at.getNodeNum("LUT6", "O", 3)].setBit(output_local);
            cb.local_output_nodes.setBit(output_local);
            cb.local_input_nodes.setBit(input_local);
            cb.local_input_nodes.setBit(secondary_local);
        }

    tech.init();
    tech.design.GND = tech.design.VCC = nullptr;
    module = &tech.design.modules.emplace_back();
    module->name = "routing_test";
    module->nets.reserve(tile_count + 28);
    primitive = &tech.design.modules.emplace_back();
    primitive->name = "logic";
    primitive->is_blackbox = true;
    primitive->parent_ref.set(module);
    tech.design.top_cell.name = tech.design.top_cell.type = "top";
    tech.design.top_cell.module_ref.set(module);
    tech.design.top.cell_ref.set(&tech.design.top_cell);
    router.complete_routes_only = true;
    router.route_preemption_enabled = false;
    if (moving_regression)
    {
        // The synthetic background routes are occupancy fixtures.
        router.iteration_limit = pnr::route_detail::iterationLimitFromCells(0);
        router.route_recursion_budget = router.route_suffix_depth_limit;
    }
    else
        router.route_recursion_budget = router.iteration_limit = router.route_suffix_depth_limit = 80;

    if (!populate_background)
        return;

    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
        {
            const Coord from{x, y}, to{x ^ 1, y};
            auto &driver = cell(from, std::format("background_driver_{}_{}", x, y),
                                {{"O", true}}, false, "LUT6", 7);
            auto &sink = cell(to, std::format("background_sink_{}_{}", x, y),
                              {{"I0", false}}, false, "LUT6", 7);
            auto &background = net(driver, "O", sink, "I0",
                                   std::format("background_{}_{}", x, y));
            background.route_protected = true;
            Route path;
            path.reserve(4);
            path.push_back(pin(from, background_output, true));
            path.push_back(jump(from, to, background_output, background_dst, 15, true));
            ground(path, to, background_dst, background_input, background_joint);
            store(task(background, driver, sink), std::move(path));
        }

}
// Initialize the fixture Crossbars and install background lanes when requested.
// Called by the synthetic mesh constructor and by captured routing fixtures.

fpga::Tile &Mesh::tile(Coord at)
{
    auto *result = device.getTile(at.x, at.y);
    require(result != nullptr, "coordinate outside the fixture mesh");
    return *result;
}
// Resolve the fixture Tile identified by the given coordinates.
// Used by the mesh builders and numbered regressions.

// Provide a single compatible packing position for a movable logic cell.
// Used by Mesh::cell() and the Moving candidate fixtures.
void Mesh::packable(Coord at)
{
    auto &elements = tile(at).tile_type->elements;
    if (elements.empty())
    {
        elements.push_back({.name = "logic", .type = fpga::ELEMENT_LUT5});
        elements.push_back({.name = "extension", .type = fpga::ELEMENT_LUT1});
    }

}

// Create a placed logical endpoint with numeric pin mappings.
// Used by Mesh::Mesh() for owned congestion and by the active test cases.
// Each port needs its own RTL reference and connection.
rtl::Inst &Mesh::cell(Coord at, std::string_view label,
                      std::initializer_list<std::pair<const char *, bool>> ports,
                      bool pack, std::string_view type, int pos)
{
    auto &definition = cells.emplace_back();
    definition.name = label;
    definition.type = type;
    definition.module_ref.set(primitive);
    definition.ports.reserve(ports.size());
    auto &inst = tech.design.top.insts.emplace_back();
    inst.cell_ref.set(&definition);
    inst.parent_ref.set(&tech.design.top);
    inst.depth = 1;
    inst.coord = at;
    inst.conns.reserve(ports.size());
    for (const auto &[label, output] : ports)
    {
        auto &pin = definition.ports.emplace_back();
        pin.name = label;
        pin.type = output ? rtl::Port::PORT_OUT : rtl::Port::PORT_IN;
        pin.designator = -1;
        auto &conn = inst.conns.emplace_back();
        conn.port_ref.set(&pin);
        conn.inst_ref.set(&inst);
        inst.cnt_inputs += !output;
        inst.cnt_outputs += output;
    }

    if (pack)
    {
        packable(at);
        require(tile(at).tryAddAt(&inst, pos) == pos, "failed to pack fixture endpoint");
    }

    else
    {
        inst.tile.set(static_cast<Referable<fpga::Tile> *>(&tile(at)));
        inst.pos = pos;
    }

    return inst;
}

// Connect one driver port to a sink, reusing its logical net for sibling sinks.
// Used by owned congestion and route setup in the numbered tests.
rtl::Net &Mesh::net(rtl::Inst &from, std::string_view out, rtl::Inst &to,
                    std::string_view in, std::string_view label)
{
    auto &driver = port(from, out);
    auto &sink = port(to, in);
    auto &designator = driver.port_ref->designator;
    if (designator < 0)
    {
        auto &created = module->nets.emplace_back();
        created.name = label;
        designator = module->nets.size();
        created.designators.push_back(designator);
    }

    sink.port_ref->designator = designator;
    sink.set(&rtl::Conn::fromBase(driver));
    return module->nets[designator - 1];
}

// Build a physical routing task using the same endpoint identities as RTL dispatch.
// Used by Mesh::store() callers, Moving, Fanouts and Repair fixtures.
Task Mesh::task(rtl::Net &signal, rtl::Inst &from, rtl::Inst &to,
                std::string_view in, std::string_view out)
{
    return Task{.from = &from, .to = &to, .net = &signal,
                .from_port = std::string(out), .to_port = std::string(in),
                .net_name = port(to, in).makeNetName(), .endpoints_prepared = true};
}

// Load one numeric Crossbar connection.
// Used by Mesh::jump(), Mesh::ground() and the bridge-routing test cases.
void Mesh::arc(Coord at, fpga::CBNodeNameType from_type, int from,
               fpga::CBNodeNameType to_type, int to)
{
    using namespace fpga;
    auto &crossbar = tile(at);
    auto &cb = *crossbar.cb_type;
    nameNode(crossbar, from_type, from);
    nameNode(crossbar, to_type, to);
    switch (from_type)
    {
    case CB_NODE_LOCAL:
        if (to_type == CB_NODE_SRC) cb.local_src[from].nodes.setBit(to);
        else if (to_type == CB_NODE_LOCAL) cb.local_local[from].nodes.setBit(to);
        else if (to_type == CB_NODE_JOINT) cb.local_joint[from].nodes.setBit(to);
        else require(false, "unsupported LOCAL arc");
        break;
    case CB_NODE_DST:
        if (to_type == CB_NODE_SRC) cb.dst_src[from].nodes.setBit(to);
        else if (to_type == CB_NODE_LOCAL) cb.dst_local[from].nodes.setBit(to);
        else if (to_type == CB_NODE_JOINT) cb.dst_joint[from].nodes.setBit(to);
        else require(false, "unsupported DST arc");
        break;
    case CB_NODE_JOINT:
        if (to_type == CB_NODE_SRC) cb.joint_src[from].nodes.setBit(to);
        else if (to_type == CB_NODE_LOCAL) cb.joint_local[from].nodes.setBit(to);
        else if (to_type == CB_NODE_JOINT) cb.joint_joint[from].nodes.setBit(to);
        else require(false, "unsupported JOINT arc");
        break;
    case CB_NODE_SRC:
        require(to_type == CB_NODE_JOINT, "unsupported intra-Crossbar SRC arc");
        cb.src_joint[from].nodes.setBit(to);
        break;
    default:
        require(false, "unsupported Crossbar arc");
    }

}

// Load a physical jump and return its compact route fragment.
// Used by background ownership and by all test paths that cross Tile boundaries.
Wire Mesh::jump(Coord from, Coord to, int input, int dst, int lane,
                bool takeoff, int joint)
{
    using namespace fpga;
    const Coord delta = to - from;
    const int src = jumpIndexForDelta(delta.x, delta.y, lane);
    const auto input_type = takeoff ? CB_NODE_LOCAL : CB_NODE_DST;
    if (lane != 15)
    {
        const int neighbor = from.x ^ 1;
        arc(from, input_type, input, CB_NODE_SRC,
            jumpIndexForDelta(neighbor - from.x, 0, 15));
    }
    if (joint < 0)
        arc(from, input_type, input, CB_NODE_SRC, src);
    else
    {
        arc(from, input_type, input, CB_NODE_JOINT, joint);
        arc(from, CB_NODE_JOINT, joint, CB_NODE_SRC, src);
    }

    auto &anchor = tile(to);
    nameNode(anchor, CB_NODE_DST, dst);
    auto &mappings = tile(from).cb_type->dst_by_src[src];
    if (mappings.empty())
    {
        CBType::ResolvedJump mapping{};
        mapping.delta = delta;
        mapping.target_tile_coord = true;
        mapping.target_cb_type_id = anchor.cb_type->type_id;
        mapping.node = dst;
        mappings.push_back(std::move(mapping));
    }

    require(mappings.size() == 1 && mappings.front().delta == delta &&
                (mappings.front().node == dst), "conflicting fixture jump");
    Wire wire;
    wire.from = from;
    wire.to = to;
    wire.local = input;
    wire.jump = wire.route_jump = src;
    wire.dst = dst;
    wire.joint = joint;
    wire.pos = takeoff ? 0 : 1;
    wire.owns_anchor = true;
    return wire;
}

// Load the exact DST-to-input LOCAL and append terminal fragments.
// Used by Mesh::line(), background congestion, and named path fixtures.
void Mesh::ground(Route &route, Coord at, int dst, int local, int joint)
{
    using namespace fpga;
    if (joint < 0)
        arc(at, CB_NODE_DST, dst, CB_NODE_LOCAL, local);
    else
    {
        arc(at, CB_NODE_DST, dst, CB_NODE_JOINT, joint);
        arc(at, CB_NODE_JOINT, joint, CB_NODE_LOCAL, local);
    }

    Wire terminal;
    terminal.from = terminal.to = at;
    terminal.local = dst;
    terminal.joint = joint;
    terminal.pos = 1;
    route.push_back(terminal);
    route.push_back(pin(at, local, false));
}

// Create a typed physical pin for a test endpoint.
// Used by Mesh::line(), Mesh::ground(), and Repair or RouteEndpoints setup.
Wire Mesh::pin(Coord at, int node, bool output)
{
    nameNode(tile(at), fpga::CB_NODE_LOCAL, node);
    Wire wire;
    wire.type = Wire::WIRE_TILE_PIN;
    wire.from = wire.to = at;
    wire.local = node;
    wire.setEndpoint({.resource = at,
                      .pin_dir = output ? fpga::TILE_PIN_OUTPUT : fpga::TILE_PIN_INPUT});
    return wire;
}

// Install the numeric topology of a simple end-to-end route.
// Used by the numbered fixtures for their proposed paths and retained owners.
// Each pair of Tiles describes a different physical connection.
Route Mesh::line(std::initializer_list<Coord> tiles, int out, int in, int lane)
{
    require(tiles.size() > 1, "route requires at least one physical jump");
    auto from = tiles.begin();
    Route route{pin(*from, out, true)};
    for (auto to = std::next(from); to != tiles.end(); ++from, ++to)
        route.push_back(jump(*from, *to, from == tiles.begin() ? out : anchor_node,
                             anchor_node, lane, from == tiles.begin()));
    ground(route, *from, anchor_node, in);
    return route;
}

// Lease a complete reference route and register the real net owner.
// Used by background congestion, retained prefixes and preemption victims.
size_t Mesh::store(const Task &task, Route path)
{
    for (auto *wire : {&path.front(), &path.back()})
    {
        if (wire->type != Wire::WIRE_TILE_PIN)
            continue;
        const bool output = wire == &path.front();
        auto *inst = output ? task.from : task.to;
        pnr::route_detail::fillTilePinEndpoint(*wire, *inst,
            output ? task.from_port : task.to_port,
            output ? fpga::TILE_PIN_OUTPUT : fpga::TILE_PIN_INPUT);
    }

    size_t failed = 0;
    const bool committed = pnr::commitPreparedRoute(path, &failed);
    require(committed, std::format("cannot lease reference route {} at fragment {}", task.net_name, failed));
    const size_t offset = task.to->wires.size();
    task.to->wires.push_back(std::move(path));
    const size_t binding = fpga::attachNetRoute(*task.net, *task.to, offset,
                             task.from, task.to, task.from_port, task.to_port, task.net_name);
    fpga::registerNetRouteTiles(*task.net, task.to->wires[offset], binding);
    router.indexSourceRoute(task.net, task.from, task.from_port);
    return binding;
}

// Retrieve the live physical route for this binding.
// Used by post-route assertions after routing may have replaced the original storage.
const Route &Mesh::route(const Task &task)
{
    const auto binding = task.net->findRouteBinding(task.from, task.to, task.from_port,
                                                    task.to_port, task.net_name);
    require(binding.index < task.net->routes.size(), "routing binding missing");
    const auto *result = fpga::routeBindingStorage(task.net->routes[binding.index]);
    require(result != nullptr, "routing binding has no storage");
    return *result;
}



// Rebuild derived search masks after loading all test connections.
// Used by every numbered test before its production search call.
// Each Crossbar owns the masks for its loaded connections.
void Mesh::finalize(bool populate_reverse_topology)
{
    for (auto &cb : device.cb_types)
        cb.rebuildOutgoingSrcs();
    device.rebuildIncomingDstMasks();
    if (populate_reverse_topology)
        device.populateReverseRoutingTopology();
    if (moving_regression)
        startMovingStageTimers(router);
}
// Rebuild the fixture's search topology and start the stage timers for Moving.
// Called by the numbered routing regressions before their search starts.

// Validate every occupied node against its live route owner.
// Used by the numbered tests after success or a deliberate failure.
// A Tile can have a different set of net owners and registrations.
void Mesh::audit()
{
    std::vector<rtl::Net *> nets;
    for (auto &net : module->nets)
        nets.push_back(&net);
    for (auto &at : device.tile_grid)
    {
        const int lane = fpga::jumpIndexForDelta((at.coord.x ^ 1) - at.coord.x, 0, 15);
        require(at.cb.src_busy.nodes.testBit(lane) &&
                    at.cb.dst_busy.nodes.testBit(background_dst) &&
                    at.cb.joint_busy.nodes.testBit(background_joint) &&
                    at.isPinNodeLeased(background_input),
                "the protected background route lost a lease");
        std::ostringstream detail;
        const auto result = fpga::auditTileCongestion(at, detail, nets);
        require(!result.orphan_leases && !result.missing_leases &&
                    !result.missing_registrations && !result.stale_registrations &&
                    !result.conflicting_driver_nodes, detail.str());
    }

}

Route traceToDriver(const Route &branch)
{
    std::unordered_set<const Route *> seen;
    const auto trace = [&](auto &&self, const Route &path, size_t end) -> Route
    {
        require(seen.insert(&path).second, "cycle in the fanout tree");
        if (path.empty() || path.front().type != Wire::WIRE_FORK)
            return {path.begin(), path.begin() + end};
        const auto &fork = path.front();
        auto *at = fpga::Device::current().getTile(fork.to.x, fork.to.y);
        require(at != nullptr, "invalid fork Tile");
        const rtl::NetRouteBinding *child = nullptr;
        for (auto &ref : at->routedNets)
            if (ref.peer)
                for (auto &binding : ref.peer->routes)
                    if (fpga::routeBindingStorage(binding) == &path)
                        child = &binding;
        require(child != nullptr, "missing registration at fork");
        for (auto &ref : at->routedNets)
        {
            if (!ref.peer)
                continue;
            for (auto &binding : ref.peer->routes)
            {
                const auto *owner = fpga::routeBindingStorage(binding);
                if (!owner || owner == &path || !rtl::sameRouteSource(
                        child->from, child->from_port, binding.from, binding.from_port))
                    continue;
                for (size_t i = 0; i < owner->size(); ++i)
                {
                    if ((*owner)[i].type == Wire::WIRE_TILE_PIN || !fpga::forkMatches(fork, (*owner)[i]))
                        continue;
                    auto full = self(self, *owner, i + 1);
                    full.insert(full.end(), path.begin() + 1, path.begin() + end);
                    return full;
                }
            }
        }
        std::ostringstream detail;
        detail << std::format("missing parent at fork ({},{}) type={} node={} source={} sink={}",
                              fork.to.x, fork.to.y, fork.to_node_type, fork.to_node,
                              static_cast<const void *>(child->from), static_cast<const void *>(child->to));
        for (auto &ref : at->routedNets)
            if (ref.peer)
                for (auto &binding : ref.peer->routes)
                {
                    const auto *owner = fpga::routeBindingStorage(binding);
                    if (!owner)
                        continue;
                    detail << std::format("\\n  route size={} child={} same source={}", owner->size(),
                                          owner == &path, rtl::sameRouteSource(
                                              child->from, child->from_port, binding.from, binding.from_port));
                    for (const auto &step : *owner)
                        if (step.to == fork.to)
                        {
                            const auto end = fpga::forkAfter(step);
                            detail << std::format(" [step={} kind={} node={} unrouted={} match={}]", int(step.type),
                                                  end.to_node_type, end.to_node, step.anchor_unrouted,
                                                  fpga::forkMatches(fork, step));
                        }
                }
        throw std::runtime_error(detail.str());
    };
    // Follow registered ownership to the driver and reject cycles and foreign sources.
    // Called by traceToDriver() recursively once for each parent branch.
    // Each parent contributes an ordered sequence of physical steps.
    return trace(trace, branch, branch.size());
}
// Expand one path only for independent comparison with the expected physical route.
// Called by expectPath(), checkFanouts(), checkMovedFanoutTree() and case898().
// The parent at each fork must be resolved through its own Tile registrations.

// Compare physical hops and the mapped terminal LOCAL with the proposed route.
// Used by all numbered regressions to verify their path.
void expectPath(const Route &route, const Route &expected)
{
    require(!route.empty() && route.back().type == Wire::WIRE_TILE_PIN &&
                route.back().from == expected.back().from &&
                route.back().local == expected.back().local,
            "route did not end at the proposed input LOCAL");
    const auto actual = route.front().type == Wire::WIRE_FORK ? jumps(traceToDriver(route)) : jumps(route);
    const auto proposed = jumps(expected);
    if (actual == proposed)
        return;
    std::ostringstream detail;
    for (const auto *path : {&actual, &proposed})
    {
        detail << (path == &actual ? "actual" : " proposed");
        for (const auto &hop : *path)
            detail << std::format(" ({},{})/{:03x}->({},{})/{}", hop.from.x, hop.from.y,
                                  hop.src, hop.to.x, hop.to.y, hop.dst);
    }

    require(false, detail.str());
}
// Compare the entire connected path, including any steps stored on an earlier branch.
// Called by the numbered routing regressions.
// A failure report lists ordered JUMPs on both paths.



// Read the cumulative expansion count for this engine.
// Used by the numbered regressions that distinguish routing engines.
std::uint64_t work(Engine engine)
{
    return pnr::routeSearchCounts()[static_cast<size_t>(engine)];
}

// Connect ordinary placed logic endpoints on the test netlist.
// Used by fixed wire, RouteEndpoints, and Repair regressions.
Task connection(Mesh &mesh, Coord source, Coord sink)
{
    auto &from = mesh.cell(source, "driver", {{"O", true}});
    auto &to = mesh.cell(sink, "sink", {{"I0", false}});
    auto &signal = mesh.net(from, "O", to, "I0", "request");
    return mesh.task(signal, from, to);
}

// Give the contested node a real transit owner with a recoverable bypass.
// Used by the occupied Takeoff, Landing, and Repair regressions.
Transit occupyJump(Mesh &mesh, const Wire &jump, bool anchor_only)
{
    const Coord source{0, 0}, departure{1, 0}, continuation{5, 0}, sink{8, 0};
    auto &driver = mesh.cell(source, "transit_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "transit_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "transit_owner");
    auto task = mesh.task(net, driver, load);
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, departure, output_local, 70, 7, true),
                   mesh.jump(departure, jump.from, 70, 71, 7),
                   mesh.jump(jump.from, jump.to, 71, jump.dst,
                             anchor_only ? 9 : (jump.jump & 15)),
                   mesh.jump(jump.to, continuation, jump.dst, 72, 7),
                   mesh.jump(continuation, sink, 72, 73, 7)};
    mesh.ground(original, sink, 73);
    Route bypass(original.begin(), original.begin() + 3);
    bypass.push_back(mesh.jump(jump.from, continuation, 71, 72, 8));
    bypass.insert(bypass.end(), original.end() - 3, original.end());
    const size_t binding = mesh.store(task, original);
    return {std::move(task), std::move(original), std::move(bypass), binding};
}
// Lease a transit owner and wire its alternative from the live DST before the contested jump.
// Called by numbered Basic, Moving and endpoint preemption fixtures that use a transit owner.

// Run the normal fixed-endpoint trace using a LOCAL or a retained DST.
// Used by the forward exhaustion and RouteEndpoints boundary regressions.
bool fixedTrace(Mesh &mesh, const Task &task, Coord start, int node, Route &route,
                bool from_dst, bool preempt)
{
    bool complete = false;
    return pnr::route_detail::traceFixedConnection(
        mesh.tile(start), *task.to->tile, node, *task.to, task.to_port,
        route, 80, from_dst, {}, &complete, &mesh.router.route_stats,
        &mesh.router, task.net, from_dst, task.from, task.from_port,
        task.net_name, NodeMask{0, 1} << input_local, false, nullptr, preempt,
        preempt) && complete;
}

} // namespace routing_engines

