#include "RoutePreemption.h"
#include "RouteDesign.h"
#include "TimingPath.h"
#include "Device.h"
#include "Wire.h"
#include "Cell.h"
#include "Conn.h"
#include "Module.h"

#include <png.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

namespace {

struct TestFailure
{
    std::string message;
};

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw TestFailure{message};
    }
}

NodeMask bit(int index)
{
    return NodeMask{0, 1} << index;
}

int encodeJump(int dx, int dy, int lane)
{
    auto encode = [](int value) {
        return value & 0xf;
    };
    return (encode(dx) << 8) | (encode(dy) << 4) | (lane & 0xf);
}

void rememberJumpTarget(fpga::CBType& cb, int src, int dst, fpga::Coord delta)
{
    fpga::CBNodeState dsts{};
    dsts.nodes = bit(dst);
    fpga::CBType::ResolvedJump entry{};
    entry.delta = delta;
    entry.target_cb_type_id = cb.type_id;
    entry.dsts = dsts;
    cb.dst_by_src[src].push_back(entry);
}

void rememberConn(fpga::CBType& cb, fpga::CBNodeNameType from_type, int from,
                  fpga::CBNodeNameType to_type, int to)
{
    const std::string* from_name = cb.nodeName(from_type, from);
    const std::string* to_name = cb.nodeName(to_type, to);
    cb.rememberConnName(from_type, from, to_type, to,
        from_name ? *from_name : std::to_string(from),
        to_name ? *to_name : std::to_string(to));
}

fpga::CBType makeArenaCrossbar()
{
    fpga::CBType cb{};
    cb.name = "ARENA_CB";
    cb.type_id = 0;

    constexpr int source_local = 16; // LUT6/O fallback output local.
    constexpr int sink_local = 17;   // LUT6/I0 fallback input local.
    cb.rememberNodeName(fpga::CB_NODE_LOCAL, source_local, "ARENA_OUT");
    cb.rememberNodeName(fpga::CB_NODE_LOCAL, sink_local, "ARENA_IN");

    std::vector<fpga::Coord> deltas{
        {0, -1}, {1, -1}, {1, 0}, {1, 1},
        {0, 1}, {-1, 1}, {-1, 0}, {-1, -1},
    };

    NodeMask all_srcs{};
    for (fpga::Coord delta : deltas) {
        for (int lane = 0; lane < 4; ++lane) {
            int src = encodeJump(delta.x, delta.y, lane);
            int dst = src;
            std::string suffix = std::format("{}_{}_{}", delta.x, delta.y, lane);
            cb.rememberNodeName(fpga::CB_NODE_SRC, src, "ARENA_SRC_" + suffix);
            cb.rememberNodeName(fpga::CB_NODE_DST, dst, "ARENA_DST_" + suffix);
            cb.local_src[source_local].nodes |= bit(src);            cb.dst_local[dst].nodes |= bit(sink_local);
            rememberJumpTarget(cb, src, dst, delta);
            rememberConn(cb, fpga::CB_NODE_LOCAL, source_local, fpga::CB_NODE_SRC, src);
            rememberConn(cb, fpga::CB_NODE_SRC, src, fpga::CB_NODE_DST, dst);
            rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_LOCAL, sink_local);
            all_srcs |= bit(src);
        }
    }

    for (fpga::Coord delta : deltas) {
        for (int lane = 0; lane < 4; ++lane) {
            int dst = encodeJump(delta.x, delta.y, lane);
            cb.dst_src[dst].nodes |= all_srcs;
            for (fpga::Coord src_delta : deltas) {
                for (int src_lane = 0; src_lane < 4; ++src_lane) {
                    rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC,
                        encodeJump(src_delta.x, src_delta.y, src_lane));
                }
            }
        }
    }

    cb.local_output_nodes = bit(source_local);
    cb.local_input_nodes = bit(sink_local);
    cb.rebuildOutgoingSrcs();
    cb.ensureDerivedMasks();
    return cb;
}

struct ArenaDesign
{
    Referable<rtl::Module> parent;
    Referable<rtl::Module> primitive_module;
    Referable<rtl::Cell> cell;
    std::vector<std::unique_ptr<Referable<rtl::Inst>>> insts;
    std::vector<std::unique_ptr<Referable<rtl::Net>>> nets;

    ArenaDesign()
    {
        parent.name = "arena_top";
        parent.is_blackbox = false;
        primitive_module.name = "arena_primitive";
        primitive_module.is_blackbox = true;
        primitive_module.parent_ref.set(&parent);
        cell.name = "arena_cell";
        cell.type = "LUT6";
        cell.module_ref.set(&primitive_module);

        rtl::Port out;
        out.name = "O";
        out.type = rtl::Port::PORT_OUT;
        out.designator = -1;
        cell.ports.emplace_back(std::move(out));

        rtl::Port in;
        in.name = "I0";
        in.type = rtl::Port::PORT_IN;
        in.designator = -1;
        cell.ports.emplace_back(std::move(in));
    }

    Referable<rtl::Inst>* makeInst(const std::string& name, fpga::Tile& tile)
    {
        auto inst = std::make_unique<Referable<rtl::Inst>>();
        inst->cell_ref.set(&cell);
        inst->pos = 0;
        inst->cnt_inputs = 1;
        inst->cnt_outputs = 1;
        inst->conns.reserve(cell.ports.size());
        for (auto& port : cell.ports) {
            auto& conn = inst->conns.emplace_back();
            conn.port_ref.set(&port);
            conn.inst_ref.set(inst.get());
        }
        tile.assign(inst.get());
        inst->coord = tile.coord;
        Referable<rtl::Inst>* raw = inst.get();
        insts.push_back(std::move(inst));
        (void)name;
        return raw;
    }

    rtl::Net* makeNet(const std::string& name)
    {
        auto net = std::make_unique<Referable<rtl::Net>>();
        net->name = name;
        rtl::Net* raw = net.get();
        nets.push_back(std::move(net));
        return raw;
    }
};

std::vector<fpga::Tile*> resetArenaGrid(int width, int height)
{
    fpga::Device& device = fpga::Device::current();
    device.tile_grid.clear();
    device.cb_types.clear();
    device.tile_types.clear();
    device.local_route_wire_mappings.clear();
    device.route_wire_graph.clear();
    device.grid_spec.size = {width, height};
    device.size_width = width;
    device.size_height = height;

    device.cb_types.push_back(makeArenaCrossbar());
    fpga::CBType* cb = &device.cb_types.front();
    device.tile_grid.resize(static_cast<size_t>(width * height));

    std::vector<fpga::Tile*> tiles;
    tiles.reserve(device.tile_grid.size());
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            fpga::Tile& tile = device.tile_grid[static_cast<size_t>(y * width + x)];
            tile = {};
            tile.coord = {x, y};
            tile.cb_coord = tile.coord;
            tile.name = {x, y};
            tile.type = (x == 0 || y == 0 || x == width - 1 || y == height - 1)
                ? fpga::Tile::TILE_IO
                : fpga::Tile::TILE_LUTS;
            tile.cb_type = cb;
            tile.cb.type = cb;
            tiles.push_back(&tile);
        }
    }
    return tiles;
}

void addReferenceStateLoad(const std::vector<fpga::Tile*>& tiles, unsigned seed)
{
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> percent(0, 99);
    std::vector<int> lanes{0, 1, 2, 3};
    std::vector<fpga::Coord> deltas{{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
    for (fpga::Tile* tile : tiles) {
        if (!tile || tile->type == fpga::Tile::TILE_IO) {
            continue;
        }
        if (percent(rng) < 16) {
            fpga::Coord delta = deltas[static_cast<size_t>(percent(rng)) % deltas.size()];
            int src = encodeJump(delta.x, delta.y, lanes[static_cast<size_t>(percent(rng)) % lanes.size()]);
            tile->cb.src_busy.nodes |= bit(src);
        }
        if (percent(rng) < 10) {
            fpga::Coord delta = deltas[static_cast<size_t>(percent(rng)) % deltas.size()];
            int dst = encodeJump(delta.x, delta.y, lanes[static_cast<size_t>(percent(rng)) % lanes.size()]);
            tile->cb.dst_busy.nodes |= bit(dst);
        }
        if (percent(rng) < 4) {
            tile->cb.local_busy.nodes |= bit(17);
        }
    }
}

std::vector<pnr::RouteDesign::RouteTask> makeArenaTasks(ArenaDesign& design, int width, int height)
{
    fpga::Device& device = fpga::Device::current();
    std::vector<fpga::Coord> perimeter;
    for (int x = 0; x < width; ++x) {
        perimeter.push_back({x, 0});
    }
    for (int y = 1; y < height; ++y) {
        perimeter.push_back({width - 1, y});
    }
    for (int x = width - 2; x >= 0; --x) {
        perimeter.push_back({x, height - 1});
    }
    for (int y = height - 2; y > 0; --y) {
        perimeter.push_back({0, y});
    }
    require(perimeter.size() >= 50, "arena perimeter cannot provide unique route endpoints");

    std::vector<pnr::RouteDesign::RouteTask> tasks;
    tasks.reserve(50);
    for (int i = 0; i < 50; ++i) {
        fpga::Coord src_coord = perimeter[static_cast<size_t>(i)];
        fpga::Coord dst_coord = perimeter[(static_cast<size_t>(i) + perimeter.size() / 2) % perimeter.size()];
        fpga::Tile* src_tile = device.getTile(src_coord.x, src_coord.y);
        fpga::Tile* dst_tile = device.getTile(dst_coord.x, dst_coord.y);
        require(src_tile && dst_tile, "arena endpoint tile missing");
        Referable<rtl::Inst>* src = design.makeInst("arena_src_" + std::to_string(i), *src_tile);
        Referable<rtl::Inst>* dst = design.makeInst("arena_dst_" + std::to_string(i), *dst_tile);
        rtl::Net* net = design.makeNet("arena_net_" + std::to_string(i));
        tasks.push_back(pnr::RouteDesign::RouteTask{
            .from = src,
            .to = dst,
            .net = net,
            .from_port = "O",
            .to_port = "I0",
            .net_name = net->name,
        });
    }
    return tasks;
}

std::string taskSummary(const std::vector<pnr::RouteDesign::RouteTask>& tasks)
{
    std::ostringstream out;
    size_t limit = std::min<size_t>(tasks.size(), 8);
    for (size_t i = 0; i < limit; ++i) {
        const auto& task = tasks[i];
        if (i != 0) {
            out << "; ";
        }
        out << task.net_name << " "
            << "(" << task.from->tile->coord.x << "," << task.from->tile->coord.y << ")"
            << "->"
            << "(" << task.to->tile->coord.x << "," << task.to->tile->coord.y << ")"
            << " attempt=" << task.attempt;
    }
    if (tasks.size() > limit) {
        out << "; ...";
    }
    return out.str();
}

std::string routeTailSummary(const pnr::RouteDesign::RouteTask& task)
{
    std::ostringstream out;
    const std::vector<fpga::Wire>* route = nullptr;
    if (task.net)
    {
        const auto found = task.net->findRouteBinding(
            task.from, task.to, task.from_port, task.to_port, task.net_name);
        if (found.index < task.net->routes.size())
            route = fpga::routeBindingStorage(task.net->routes[found.index]);
    }

    if (!route) {
        return "route=none";
    }
    out << "route_size=" << route->size();
    size_t first = route->size() > 12 ? route->size() - 12 : 0;
    for (size_t i = first; i < route->size(); ++i) {
        const fpga::Wire& wire = (*route)[i];
        if (wire.type != fpga::Wire::WIRE_CROSSBAR) {
            continue;
        }
        out << " [" << i << ":"
            << wire.from.x << "," << wire.from.y
            << "->" << wire.to.x << "," << wire.to.y
            << " dst=" << wire.dst
            << " src=" << wire.jump
            << " local=" << wire.local
            << "]";
    }
    return out.str();
}

// Verify immediate reverse Grounding for a source at the window boundary.
// Used by immediate_docking and the aggregate arena regression.
void nearby_source_routes_by_reverse_grounding()
{
    resetArenaGrid(9, 5);
    auto& device = fpga::Device::current();
    auto& source_tile = *device.getTile(1, 2);
    auto& target_tile = *device.getTile(6, 2);
    // Keep the five-hop distance while giving Docking a single corridor.
    // The dense arena's unrelated branches exercise the search cap instead.
    auto& cb = *source_tile.cb_type;
    const int east = encodeJump(1, 0, 0);
    cb.local_src[16].nodes = bit(east);
    cb.dst_src.clear();
    cb.dst_src[east].nodes = bit(east);
    cb.dst_local.clear();
    cb.dst_local[east].nodes = bit(17);
    cb.dst_by_src.clear();
    rememberJumpTarget(cb, east, east, {1, 0});
    cb.rebuildOutgoingSrcs();
    device.rebuildIncomingDstMasks();
    ArenaDesign design;
    auto* source = design.makeInst("short_source", source_tile);
    auto* target = design.makeInst("short_sink", target_tile);
    auto* net = design.makeNet("short_reverse_route");
    // LOCAL16 and DST16 are distinct. Takeoff must not lease this DST.
    source_tile.cb.dst_busy.nodes = bit(16);
    const auto old_dsts = source_tile.cb.dst_busy.nodes;
    std::vector<pnr::RouteDesign::RouteTask> tasks{
        {.from = source, .to = target, .net = net,
         .from_port = "O", .to_port = "I0", .net_name = net->name}};
    pnr::RouteDesign router;
    router.fpga = &device;
    router.fpga_width = 9;
    router.fpga_height = 5;
    auto result = router.routeTaskBatch(pnr::RouteDesign::RouteTaskMode::Generic,
                                        tasks, tasks.size(), 5);
    require(result.completed == 1 && router.route_stats.search_pops == 1 &&
                router.route_stats.edge_trials == 0,
            "nearby source used forward routing instead of immediate Grounding");
    require(!target->wires.empty() && fpga::isRouteComplete(target->wires.front()),
            "backwards-only short route did not commit a complete connection");
    require(source_tile.cb.dst_busy.nodes == old_dsts && source_tile.cb.src_busy.nodes != NodeMask{},
            "Grounding committed its source LOCAL as a transit DST");
}

void routing_retries_parent_after_blocked_docking_endpoint()
{
    require(pnr::shouldTryDocking(3, 2, 5) && pnr::shouldTryDocking(4, 5, 5),
        "routing did not try Docking as soon as it entered the window");
    require(pnr::shouldTryDocking(0, 4, 5) && pnr::shouldTryDocking(0, 5, 5) &&
            !pnr::shouldTryDocking(0, 6, 5) && !pnr::shouldTryDocking(1, 6, 5),
        "routing skipped nearby source-local Docking or tried outside the window");

    auto run_mode = [&](pnr::RouteDesign::RouteTaskMode mode, bool moving) {
        constexpr int width = 10;
        constexpr int height = 9;
        resetArenaGrid(width, height);
        fpga::Device& device = fpga::Device::current();

        fpga::Tile* source_tile = device.getTile(2, 4);
        fpga::Tile* blocked_tile = device.getTile(3, 3);
        fpga::Tile* target_tile = device.getTile(7, 4);
        require(source_tile && blocked_tile && target_tile,
            "blocked-docking arena tiles are missing");

        // The first angle-priority hop reaches a saturated docking candidate.
        // Another source bit at its parent remains free and must be tried in
        // the same bounded search instead of committing the blocked child.
        for (fpga::Coord delta : std::vector<fpga::Coord>{
                 {0, -1}, {1, -1}, {1, 0}, {1, 1},
                 {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}}) {
            for (int lane = 0; lane < 4; ++lane) {
                blocked_tile->cb.src_busy.nodes |= bit(encodeJump(delta.x, delta.y, lane));
            }
        }
        const int busy_target_dst = encodeJump(1, 0, 0);
        target_tile->cb.dst_busy.nodes |= bit(busy_target_dst);

        ArenaDesign design;
        Referable<rtl::Inst>* source = design.makeInst("blocked_docking_source", *source_tile);
        Referable<rtl::Inst>* target = design.makeInst("blocked_docking_target", *target_tile);
        rtl::Net* net = design.makeNet("blocked_docking_alternate_entry");
        std::vector<pnr::RouteDesign::RouteTask> tasks{
            pnr::RouteDesign::RouteTask{
                .from = source,
                .to = target,
                .net = net,
                .from_port = "O",
                .to_port = "I0",
                .net_name = net->name,
            }
        };

        pnr::RouteDesign router;
        router.fpga = &device;
        router.fpga_width = width;
        router.fpga_height = height;
        router.iteration_limit = 5;
        router.moving_stage = moving;
        std::vector<std::string> retry_log;
        for (int pass = 0; pass < 8 && !tasks.empty(); ++pass) {
            pnr::RouteDesign::RouteBatchResult result =
                router.routeTaskBatch(mode, tasks, tasks.size(), 5);
            tasks.erase(std::remove_if(tasks.begin(), tasks.end(),
                [](const pnr::RouteDesign::RouteTask& task) {
                    return task.remove_after_pass;
                }), tasks.end());
            retry_log.push_back(std::format(
                "{} pass {}: {} -> {}, completed={}, advanced={}, changed={}, {}",
                moving ? "Moving" : "Generic", pass + 1, result.before,
                result.after, result.completed, result.advanced, result.changed,
                tasks.empty() ? "route=complete" : routeTailSummary(tasks.front())));
        }

        // A blocked docking endpoint is only a failed candidate. Basic and
        // Moving must return to its parent and finish through another exit.
        if (!tasks.empty()) {
            for (const std::string& line : retry_log) {
                std::fprintf(stderr, "%s\n", line.c_str());
            }
        }
        require(tasks.empty(), std::format(
            "{} routing committed the first blocked docking endpoint instead of retrying its parent",
            moving ? "Moving" : "Generic"));
        // A rejected child is not the final failure when another branch wins.
        require(router.route_stats.exhausted_coord.x < 0,
            "successful alternate branch retained a discarded failure location");
        require(!target->wires.empty() && !target->wires.front().empty(),
            "alternate target entry produced no routed wire");
        bool used_blocked_tile = std::any_of(target->wires.front().begin(), target->wires.front().end(),
            [&](const fpga::Wire& wire) {
                return wire.type == fpga::Wire::WIRE_CROSSBAR
                    && ((wire.from.x == blocked_tile->coord.x && wire.from.y == blocked_tile->coord.y)
                        || (wire.to.x == blocked_tile->coord.x && wire.to.y == blocked_tile->coord.y));
            });
        require(!used_blocked_tile,
            "routing retained the blocked endpoint prefix after selecting an alternate target entry");
        const fpga::Wire* target_entry = nullptr;
        for (const fpga::Wire& wire : target->wires.front()) {
            if (wire.type == fpga::Wire::WIRE_CROSSBAR
                && wire.to.x == target_tile->coord.x && wire.to.y == target_tile->coord.y) {
                target_entry = &wire;
            }
        }
        require(target_entry && target_entry->dst != busy_target_dst,
            "routing did not select one of the free alternate destination entries");
        require(target->wires.front().back().type == fpga::Wire::WIRE_TILE_PIN,
            "alternate target entry did not ground at the destination pin");
    };

    run_mode(pnr::RouteDesign::RouteTaskMode::Generic, false);
    run_mode(pnr::RouteDesign::RouteTaskMode::Moving, true);
}

// Reproduce a high-fanout output consuming a new Takeoff for every suffix,
// despite a connected trunk with free downstream forks. All nodes use the
// abstract arena mesh. Success must spread forks, not merely move the star
// from the source to one downstream Tile.
std::string fanout_spreads_over_connected_tiles()
{
    resetArenaGrid(15, 10);
    auto& device = fpga::Device::current();
    ArenaDesign design;
    auto* source = design.makeInst("spread_source", *device.getTile(2, 2));
    auto* seed = design.makeInst("spread_seed", *device.getTile(5, 2));
    auto* net = design.makeNet("spread_signal");
    const int east = encodeJump(1, 0, 0);
    fpga::Wire pin;
    pin.type = fpga::Wire::WIRE_TILE_PIN;
    pin.from = pin.to = source->tile->coord;
    pin.pos = source->pos;
    pin.local = 16;
    pin.setEndpoint({.resource = source->tile->coord,
                     .pin_dir = fpga::TILE_PIN_OUTPUT,
                     .cell_type = "LUT6",
                     .port = "O"});
    auto& trunk = seed->wires.emplace_back();
    trunk.push_back(pin);
    for (int x = 2; x < 5; ++x) {
        fpga::Wire hop;
        hop.from = device.getTile(x, 2)->coord;
        hop.to = device.getTile(x + 1, 2)->coord;
        hop.local = x == 2 ? 16 : east;
        hop.jump = hop.dst = east;
        hop.pos = x == 2 ? 0 : 1;
        trunk.push_back(hop);
    }
    fpga::Wire terminal;
    terminal.from = terminal.to = seed->tile->coord;
    terminal.local = east;
    terminal.pos = 1;
    trunk.push_back(terminal);
    pin.from = pin.to = seed->tile->coord;
    pin.local = 17;
    pin.setEndpoint({.resource = seed->tile->coord,
                     .pin_dir = fpga::TILE_PIN_INPUT,
                     .port = "I0"});
    trunk.push_back(pin);
    require(pnr::commitPreparedRoute(trunk), "spread fixture failed to lease trunk");
    const auto binding = fpga::attachNetRoute(*net, *seed, 0, source, seed,
                                             "O", "I0", "spread_trunk");
    fpga::registerNetRouteTiles(*net, trunk, binding);
    pnr::RouteDesign router;
    router.fpga = &device;
    router.fpga_width = 15;
    router.fpga_height = 10;
    router.iteration_limit = 30;
    router.fanout_stage = router.complete_routes_only = true;
    router.route_preemption_enabled = false;
    router.indexSourceRoute(net, source, "O");
    std::vector<fpga::Tile*> fork_tiles;
    std::ostringstream route_signature;
    for (int i = 0; i < 13; ++i) {
        auto* sink = design.makeInst(std::format("spread_sink_{}", i),
                                    *device.getTile(7 + i % 4, 3 + i / 4));
        pnr::RouteDesign::RouteTask task{
            .from = source, .to = sink, .net = net,
            .from_port = "O", .to_port = "I0",
            .net_name = std::format("spread_suffix_{}", i),
            .fanout = true, .endpoints_prepared = true};
        // Pass boundaries and preemption invalidate this acceleration index;
        // rebuilding it must not forget where completed suffixes branched.
        if (i % 2 == 0) router.fanout_branch_indexes.clear();
        router.route_recursion_budget = 30;
        require(router.routeFanoutTask(task), "spread suffix failed to route");
        const auto& route = sink->wires.front();
        for (const auto& edge : route) {
            route_signature << edge.type << ':' << edge.from.x << ',' << edge.from.y
                << '>' << edge.to.x << ',' << edge.to.y << ':' << edge.local
                << ':' << edge.jump << ':' << edge.dst << ':' << edge.joint
                << ':' << edge.joint2 << ':' << edge.pos << ':' << edge.shared
                << ':' << edge.owns_dst << ':' << edge.owns_landing << ';';
        }
        route_signature << '\n';
        require(fpga::isRouteComplete(route), "spread suffix is incomplete");
        require(route.size() > 1 && route[1].shared && route[1].jump == east &&
                route[1].from.x == 2 && route[1].from.y == 2,
                "spread suffix did not retain the original shared Takeoff");
        auto fork = std::find_if(route.begin(), route.end(), [](const auto& w) {
            return w.type == fpga::Wire::WIRE_CROSSBAR && !w.shared;
        });
        require(fork != route.end(), "spread suffix has no private connection");
        auto* tile = device.getTile(fork->from.x, fork->from.y);
        fork_tiles.push_back(tile);
        std::printf("suffix %d: fork (%d,%d), position %d\n",
                    i, fork->from.x, fork->from.y, fork->pos);
    }
    require(source->tile->cb.src_busy.nodes == bit(east),
            "high-fanout tree consumed additional source Takeoffs despite usable downstream forks");
    require(fork_tiles[0] == device.getTile(5, 2),
            "the first suffix missed the closest trunk Tile");
    require(fork_tiles[1] == device.getTile(7, 3) &&
                fork_tiles[2] == device.getTile(8, 3),
            "later suffixes missed closer landings on the completed branches");
    require(fpga::isRouteComplete(trunk), "spreading damaged the trunk");
    route_signature << router.route_stats.search_pops << ':'
        << router.route_stats.edge_trials << ':' << router.route_stats.edge_accepted;
    return route_signature.str();
}
// Keep the shared Takeoff while later Fanouts reuse closer landings from completed siblings.
// Called by fanout_exit_classification_preserves_routing().

void fanout_exit_classification_preserves_routing()
{
    const char* previous = std::getenv("SCALEPNR_DEBUG_FANOUT_NET");
    const std::string saved = previous ? previous : "";
    const bool had_previous = previous != nullptr;
    unsetenv("SCALEPNR_DEBUG_FANOUT_NET");
    const auto classified = fanout_spreads_over_connected_tiles();
    // Detailed diagnostics request an exact count of every available exit.
    // The ordinary classifier must select the same forks AND complete paths.
    setenv("SCALEPNR_DEBUG_FANOUT_NET", "spread_suffix", 1);
    const auto exact = fanout_spreads_over_connected_tiles();
    if (had_previous) setenv("SCALEPNR_DEBUG_FANOUT_NET", saved.c_str(), 1);
    else unsetenv("SCALEPNR_DEBUG_FANOUT_NET");
    require(classified == exact,
            "early exit classification changed fanout paths or search counters");
}

void fanout_tries_low_capacity_fork_after_preferred_forks_fail(int free_exits)
{
    constexpr int width = 7, height = 7;
    auto tiles = resetArenaGrid(width, height);
    auto& device = fpga::Device::current();
    auto* source_tile = device.getTile(2, 2);
    auto* fork_tile = device.getTile(3, 2);
    auto* seed_tile = device.getTile(4, 2);
    auto* sink_tile = device.getTile(3, 3);
    const int east = encodeJump(1, 0, 0);

    // Every other exit is occupied. The trunk's last landing has three free
    // exits, all ending in saturated tiles; its earlier landing has one or two
    // free exits, which reach the requested sink directly.
    const NodeMask all_srcs = source_tile->cb_type->local_src[16].nodes;
    for (auto* tile : tiles) tile->cb.src_busy.nodes = all_srcs;
    for (int lane = 0; lane < free_exits; ++lane)
        fork_tile->cb.src_busy.nodes &= ~bit(encodeJump(0, 1, lane));
    for (int lane = 0; lane < 3; ++lane)
        seed_tile->cb.src_busy.nodes &= ~bit(encodeJump(0, -1, lane));
    source_tile->cb.local_busy.nodes |= bit(16);
    source_tile->pin_state.leased_nodes |= bit(16);
    fork_tile->cb.dst_busy.nodes |= bit(east);
    seed_tile->cb.dst_busy.nodes |= bit(east);
    seed_tile->cb.local_busy.nodes |= bit(17);
    seed_tile->pin_state.leased_nodes |= bit(17);

    ArenaDesign design;
    auto* source = design.makeInst("fork_source", *source_tile);
    auto* seed = design.makeInst("fork_seed", *seed_tile);
    auto* sink = design.makeInst("fork_sink", *sink_tile);
    auto* net = design.makeNet("fork_capacity_is_not_reachability");
    auto& trunk = seed->wires.emplace_back();
    fpga::Wire pin;
    pin.type = fpga::Wire::WIRE_TILE_PIN;
    pin.from = pin.to = source_tile->coord;
    pin.local = 16;
    trunk.push_back(pin);
    fpga::Wire hop;
    hop.from = source_tile->coord;
    hop.to = fork_tile->coord;
    hop.local = 16;
    hop.jump = hop.dst = east;
    hop.pos = 0;
    trunk.push_back(hop);
    hop.from = fork_tile->coord;
    hop.to = seed_tile->coord;
    hop.local = east;
    hop.pos = 1;
    trunk.push_back(hop);
    fpga::Wire grounding;
    grounding.from = grounding.to = seed_tile->coord;
    grounding.local = east;
    grounding.pos = 1;
    trunk.push_back(grounding);
    pin.from = pin.to = seed_tile->coord;
    pin.local = 17;
    trunk.push_back(pin);
    require(fpga::isRouteComplete(trunk), "fanout fixture has no complete trunk");
    auto binding = fpga::attachNetRoute(*net, *seed, 0, source, seed,
                                       "O", "I0", net->name);
    fpga::registerNetRouteTiles(*net, trunk, binding);

    pnr::RouteDesign router;
    router.fpga = &device;
    router.fpga_width = width;
    router.fpga_height = height;
    router.iteration_limit = 5;
    router.route_preemption_enabled = false;
    router.indexSourceRoute(net, source, "O");
    pnr::RouteDesign::RouteTask task{
        .from = source, .to = sink, .net = net,
        .from_port = "O", .to_port = "I0", .net_name = net->name,
        .fanout = true};
    router.route_recursion_budget = 5;
    require(router.routeFanoutTask(task),
        "Fanout discarded the reachable low-capacity fork because a three-exit fork existed");
    require(sink->wires.size() == 1 && fpga::isRouteComplete(sink->wires.front()),
        "low-capacity fanout did not complete at the sink");
    const auto& route = sink->wires.front();
    require(std::any_of(route.begin(), route.end(), [&](const fpga::Wire& fragment) {
        return !fragment.shared && fragment.jump >= 0
            && fragment.from.x == 3 && fragment.from.y == 2
            && fragment.to.x == 3 && fragment.to.y == 3;
    }), "Fanout did not use the only free direct fork");
    require(fpga::isRouteComplete(trunk) && fork_tile->cb.dst_busy.nodes.testBit(east),
        "Fanout damaged the shared trunk");
}

// A completed one-hop trunk must not hide either endpoint Tile from Fanouts:
// the driver can take another exit, and the landing can ground without any
// outgoing exit. The occupied controls must leave the original tree intact.
void fanout_search_includes_endpoint_tiles(bool source_start)
{
    if (std::getenv("SCALEPNR_DEBUG_FANOUT_NET")) debug_level = 1;
    for (int scenario = 0; scenario < 3; ++scenario) {
        const bool blocked = scenario == 1;
        auto tiles = resetArenaGrid(7, 7);
        auto& device = fpga::Device::current();
        auto& cb = device.cb_types.front();
        auto* source_tile = device.getTile(2, 2);
        auto* seed_tile = device.getTile(3, 2);
        auto* sink_tile = source_start ? device.getTile(2, 3) : seed_tile;
        const int east = encodeJump(1, 0, 0);
        const int south = encodeJump(0, 1, 1);
        constexpr int terminal_joint = 8;
        if (!source_start) {
            cb.rememberNodeName(fpga::CB_NODE_LOCAL, 18, "node_593");
            cb.rememberNodeName(fpga::CB_NODE_JOINT, terminal_joint, "node_827");
            cb.local_input_nodes |= bit(18);
            cb.dst_joint[east].nodes |= bit(terminal_joint);
            cb.joint_local[terminal_joint].nodes |= bit(18);
            rememberConn(cb, fpga::CB_NODE_DST, east, fpga::CB_NODE_JOINT, terminal_joint);
            rememberConn(cb, fpga::CB_NODE_JOINT, terminal_joint, fpga::CB_NODE_LOCAL, 18);
            cb.rebuildOutgoingSrcs();
            cb.ensureDerivedMasks();
        }
        ArenaDesign design;
        auto& input = design.cell.ports.emplace_back();
        input.name = "I1";
        input.type = rtl::Port::PORT_IN;
        input.designator = -1;
        auto* source = design.makeInst("source_719", *source_tile);
        auto* seed = design.makeInst("sink_431", *seed_tile);
        auto* sink = design.makeInst("sink_683", *sink_tile);
        auto* net = design.makeNet("signal_947");
        fpga::Wire pin;
        pin.type = fpga::Wire::WIRE_TILE_PIN;
        pin.from = pin.to = source_tile->coord;
        pin.pos = source->pos;
        pin.local = 16;
        pin.setEndpoint({.resource = source_tile->coord,
                         .pin_dir = fpga::TILE_PIN_OUTPUT,
                         .cell_type = "LUT6",
                         .port = "O"});
        fpga::Wire hop;
        hop.from = source_tile->coord; hop.to = seed_tile->coord;
        hop.local = 16; hop.jump = hop.dst = east; hop.pos = 0;
        fpga::Wire terminal;
        terminal.from = terminal.to = seed_tile->coord;
        terminal.local = east; terminal.pos = 1;
        auto& trunk = seed->wires.emplace_back(std::vector<fpga::Wire>{pin, hop, terminal});
        pin.from = pin.to = seed_tile->coord;
        pin.local = 17;
        pin.setEndpoint({.resource = seed_tile->coord,
                         .pin_dir = fpga::TILE_PIN_INPUT,
                         .port = "I0"});
        trunk.push_back(pin);
        require(pnr::commitPreparedRoute(trunk), "endpoint fixture could not lease its trunk");
        const auto binding = fpga::attachNetRoute(*net, *seed, 0, source, seed,
                                                 "O", "I0", "seed_947");
        fpga::registerNetRouteTiles(*net, trunk, binding);
        source_tile->cb.local_busy.nodes |= bit(16);
        const NodeMask all_srcs = cb.local_src[16].nodes;
        for (auto* tile : tiles) tile->cb.src_busy.nodes = all_srcs;
        if (source_start && !blocked) source_tile->cb.src_busy.nodes &= ~bit(south);
        if (!source_start && blocked) seed_tile->cb.joint_busy.nodes |= bit(terminal_joint);
        std::vector<fpga::CBState> before;
        std::vector<NodeMask> pins_before;
        for (auto* tile : tiles) {
            before.push_back(tile->cb);
            pins_before.push_back(tile->pin_state.leased_nodes);
        }
        pnr::RouteDesign router;
        router.fpga = &device; router.fpga_width = router.fpga_height = 7;
        router.iteration_limit = router.route_recursion_budget = 5;
        router.fanout_stage = router.complete_routes_only = true;
        router.route_preemption_enabled = false;
        router.indexSourceRoute(net, source, "O");
        pnr::RouteDesign::RouteTask task{
            .from = source, .to = sink, .net = net,
            .from_port = "O", .to_port = source_start ? "I0" : "I1",
            .net_name = "suffix_947", .fanout = true, .endpoints_prepared = true};
        const bool routed = router.routeFanoutTask(task);
        require(routed == !blocked, std::format(
            "Fanout omitted endpoint Tile: source_start={} blocked={} routed={}",
            source_start, blocked, routed));
        require(fpga::isRouteComplete(trunk) && trunk.size() == 4 &&
                !trunk.front().shared && source_tile->cb.src_busy.nodes.testBit(east) &&
                seed_tile->cb.dst_busy.nodes.testBit(east) && seed_tile->isPinNodeLeased(17),
                "endpoint fanout damaged the completed trunk");
        if (routed) {
            require(sink->wires.size() == 1 && fpga::isRouteComplete(sink->wires.front()),
                    "endpoint fanout did not commit a complete suffix");
            const auto& route = sink->wires.front();
            require(route.front().shared && route.front().local == 16 &&
                    route.back().local == (source_start ? 17 : 18),
                    "endpoint fanout lost its shared driver or destination pin");
            require(std::count_if(route.begin(), route.end(), [](const fpga::Wire& w) {
                return w.type == fpga::Wire::WIRE_CROSSBAR && w.jump >= 0;
            }) == 1, "endpoint fanout inserted an unnecessary detour");
            if (scenario == 2) {
                require(fpga::unrouteNetRoute(*net, 0), "could not remove original trunk");
                require(fpga::isRouteComplete(route) &&
                        source_tile->cb.src_busy.nodes.testBit(source_start ? south : east) &&
                        sink_tile->isPinNodeLeased(source_start ? 17 : 18),
                        "trunk removal damaged the surviving endpoint branch");
                require(fpga::unrouteNetRoute(*net, 1), "could not remove surviving branch");
                require(!source_tile->cb.src_busy.nodes.testBit(east) &&
                        !source_tile->cb.local_busy.nodes.testBit(16) &&
                        !source_tile->isPinNodeLeased(16) &&
                        !seed_tile->cb.dst_busy.nodes.testBit(east) &&
                        !sink_tile->isPinNodeLeased(source_start ? 17 : 18) &&
                        (!source_start || !source_tile->cb.src_busy.nodes.testBit(south)),
                        "last branch removal leaked endpoint routing resources");
            } else {
                require(fpga::discardNetBranch(*net, 1), "could not remove endpoint suffix");
                require(fpga::isRouteComplete(trunk) && seed_tile->cb.dst_busy.nodes.testBit(east) &&
                        seed_tile->isPinNodeLeased(17), "suffix removal released trunk resources");
                for (size_t i = 0; i < tiles.size(); ++i)
                    require(tiles[i]->cb.src_busy.nodes == before[i].src_busy.nodes &&
                            tiles[i]->cb.dst_busy.nodes == before[i].dst_busy.nodes &&
                            tiles[i]->cb.joint_busy.nodes == before[i].joint_busy.nodes &&
                            tiles[i]->cb.local_busy.nodes == before[i].local_busy.nodes &&
                            tiles[i]->pin_state.leased_nodes == pins_before[i],
                            "suffix removal did not restore the original Tile state");
            }
        } else {
            require(sink->wires.empty(), "failed endpoint attempt retained an incomplete suffix");
            for (size_t i = 0; i < tiles.size(); ++i)
                require(tiles[i]->cb.src_busy.nodes == before[i].src_busy.nodes &&
                        tiles[i]->cb.dst_busy.nodes == before[i].dst_busy.nodes &&
                        tiles[i]->cb.joint_busy.nodes == before[i].joint_busy.nodes &&
                        tiles[i]->cb.local_busy.nodes == before[i].local_busy.nodes &&
                        tiles[i]->pin_state.leased_nodes == pins_before[i],
                        "failed endpoint attempt changed live leases");
        }
    }
}

void failed_uncommitted_hop_reports_downstream_congestion()
{
    constexpr int width = 22, height = 7;
    resetArenaGrid(width, height);
    auto& device = fpga::Device::current();
    auto* source_tile = device.getTile(2, 3);
    auto* tail_tile = device.getTile(3, 3);
    auto* blocked_tile = device.getTile(4, 3);
    auto* sink_tile = device.getTile(20, 3);
    const int east = encodeJump(1, 0, 0);
    const NodeMask all_srcs = tail_tile->cb_type->local_src[16].nodes;

    // The committed trunk ends at A; its only free exit reaches B, where
    // every outgoing source is filtered as occupied before lease attempts.
    // Also close alternate driver exits: Moving can legitimately retry an
    // unused takeoff after the retained prefix fails, bypassing B entirely.
    source_tile->cb.local_busy.nodes = bit(16);
    source_tile->pin_state.leased_nodes = bit(16);
    source_tile->cb.src_busy.nodes = all_srcs;
    tail_tile->cb.dst_busy.nodes = bit(east);
    tail_tile->cb.src_busy.nodes = all_srcs & ~bit(east);
    blocked_tile->cb.src_busy.nodes = all_srcs;
    ArenaDesign design;
    auto* source = design.makeInst("diagnostic_driver", *source_tile);
    auto* sink = design.makeInst("diagnostic_sink", *sink_tile);
    auto* net = design.makeNet("blocked_uncommitted_suffix");
    auto& route = sink->wires.emplace_back();
    fpga::Wire pin;
    pin.type = fpga::Wire::WIRE_TILE_PIN;
    pin.from = pin.to = source_tile->coord;
    pin.local = 16;
    route.push_back(pin);
    fpga::Wire hop;
    hop.from = source_tile->coord;
    hop.to = tail_tile->coord;
    hop.local = 16;
    hop.jump = hop.dst = east;
    hop.pos = 0;
    route.push_back(hop);
    auto binding = fpga::attachNetRoute(*net, *sink, 0, source, sink,
                                       "O", "I0", net->name);
    fpga::registerNetRouteTiles(*net, route, binding);

    pnr::RouteDesign router;
    router.fpga = &device;
    router.fpga_width = width;
    router.fpga_height = height;
    router.iteration_limit = 5;
    router.route_recursion_budget = 5;
    router.route_preemption_enabled = false;

    router.moving_stage = true;
    pnr::RouteDesign::RouteTask task{
        .from = source, .to = sink, .net = net,
        .from_port = "O", .to_port = "I0", .net_name = net->name,
        .endpoints_prepared = true};

    require(!router.routeNetTask(task), "saturated downstream tile unexpectedly routed");
    // Check the real search, not a fabricated statistic: the free hop was tried.
    require(router.route_stats.edge_accepted > 0,
        "regression did not reach the downstream tile");
    require(!router.route_stats.has_last_no_src && !router.route_stats.has_last_busy,
        "fixture did not reproduce occupancy filtering before individual lease attempts");
    // Parent exhaustion must not replace B with saved endpoint A in the PNG.
    require(task.failure_coord == blocked_tile->coord
            && task.failure_node_type == fpga::CB_NODE_DST && task.failure_node == east,
        "failure visualization points to the committed tail instead of downstream congestion");
    // Recording an uncommitted node must neither append it nor lease its bits.
    require(route.size() == 2 && route.back().to == tail_tile->coord
            && !tail_tile->cb.src_busy.nodes.testBit(east)
            && !blocked_tile->cb.dst_busy.nodes.testBit(east)
            && blocked_tile->cb.src_busy.nodes == all_srcs,
        "failure diagnostics modified route fragments or occupancy");

    blocked_tile->cb.src_busy.nodes = {};
    router.route_recursion_budget = 5;
    router.routeNetTask(task);
    // A later successful suffix must discard the preceding attempt's blocker.
    require(route.size() > 2 && router.route_stats.exhausted_coord.x < 0
            && task.failure_coord == route.back().to,
        "successful continuation retained an obsolete congestion coordinate");
}

// Verify that Takeoff cuts and repairs only the owner of its exact SRC.
// Used by the aggregate arena regression.
void takeoff_preemption_filters_exact_source_before_owner_policy()
{
    constexpr int width = 10, height = 7;
    resetArenaGrid(width, height);
    auto& device = fpga::Device::current();
    auto* start = device.getTile(2, 3);
    auto* turn = device.getTile(3, 3);
    auto* target = device.getTile(4, 4);
    const int east = encodeJump(1, 0, 0);
    const int protected_east = encodeJump(1, 0, 1);
    const int north = encodeJump(0, -1, 0);
    const int to_target = encodeJump(1, 1, 0);
    const int victim_bypass = encodeJump(2, 0, 0);
    fpga::CBType source_cb = *start->cb_type;
    source_cb.local_src[16].nodes = bit(east) | bit(protected_east);
    source_cb.local_src[18].nodes = bit(protected_east);
    source_cb.dst_src[east].nodes = bit(east) | bit(victim_bypass);
    rememberJumpTarget(source_cb, victim_bypass, east, {2, 0});
    source_cb.rebuildOutgoingSrcs();
    start->cb_type = start->cb.type = &source_cb;
    // Only the contested landing can take the free exit to the new sink.
    fpga::CBType turn_cb = *turn->cb_type;
    turn_cb.dst_src.clear();
    turn_cb.dst_src[east].nodes = bit(east) | bit(to_target);
    turn_cb.rebuildOutgoingSrcs();
    turn->cb_type = turn->cb.type = &turn_cb;
    fpga::CBType target_cb = *target->cb_type;
    target_cb.dst_local.clear();
    target_cb.dst_local[to_target].nodes = bit(17);
    target_cb.rebuildOutgoingSrcs();
    target->cb_type = target->cb.type = &target_cb;
    device.rebuildIncomingDstMasks();
    ArenaDesign design;
    auto tile_at = [&](fpga::Coord coord) { return device.getTile(coord.x, coord.y); };
    auto hop = [](fpga::Coord from, fpga::Coord to, int local, int src, int pos) {
        fpga::Wire wire;
        wire.from = from;
        wire.to = to;
        wire.local = local;
        wire.jump = wire.dst = src;
        wire.pos = pos;
        return wire;
    };
    auto add_route = [&](const char* name, std::vector<fpga::Wire> hops) {
        auto* driver = design.makeInst(name, *tile_at(hops.front().from));
        auto* sink = design.makeInst(name, *tile_at(hops.back().to));
        auto* net = design.makeNet(name);
        auto& route = sink->wires.emplace_back();
        fpga::Wire pin;
        pin.type = fpga::Wire::WIRE_TILE_PIN;
        pin.setPinDirection(1);
        pin.from = pin.to = hops.front().from;
        pin.local = hops.front().local;
        route.push_back(pin);
        tile_at(pin.from)->pin_state.leased_nodes.setBit(pin.local);
        for (auto& wire : hops) {
            auto* tile = tile_at(wire.from);
            (wire.pos == 0 ? tile->cb.local_busy.nodes : tile->cb.dst_busy.nodes).setBit(wire.local);
            tile->cb.src_busy.nodes.setBit(wire.jump);
            tile_at(wire.to)->cb.dst_busy.nodes.setBit(wire.dst);
            route.push_back(wire);
        }
        fpga::Wire grounding;
        grounding.from = grounding.to = hops.back().to;
        grounding.local = hops.back().dst;
        grounding.pos = 1;
        route.push_back(grounding);
        pin.setPinDirection(0);
        pin.from = pin.to = hops.back().to;
        pin.local = 17;
        route.push_back(pin);
        tile_at(pin.from)->cb.local_busy.nodes.setBit(17);
        tile_at(pin.from)->pin_state.leased_nodes.setBit(17);
        size_t binding = fpga::attachNetRoute(*net, *sink, 0, driver, sink, "O", "I0", name);
        fpga::registerNetRouteTiles(*net, route, binding);
        return net;
    };
    // Register unrelated/protected owners before the actual contested SRC owner.
    auto* protected_net = add_route("local_departure", {
        hop({2, 3}, {3, 3}, 18, protected_east, 0)});
    auto* decoy = add_route("same_number_elsewhere", {
        hop({2, 4}, {2, 3}, 16, north, 0),
        hop({2, 3}, {2, 2}, north, north, 1),
        hop({2, 2}, {3, 2}, north, east, 1)});
    auto* victim = add_route("exact_transit_owner", {
        hop({1, 3}, {2, 3}, 16, east, 0),
        hop({2, 3}, {3, 3}, east, east, 1),
        hop({3, 3}, {4, 3}, east, east, 1)});
    auto* driver = design.makeInst("new_driver", *start);
    auto* sink = design.makeInst("new_sink", *target);
    auto* net = design.makeNet("new_takeoff");
    pnr::RouteDesign router;
    router.fpga = &device;
    router.fpga_width = width;
    router.fpga_height = height;
    router.iteration_limit = 5;
    router.route_recursion_budget = 5;
    pnr::RouteDesign::RouteTask task{
        .from = driver, .to = sink, .net = net, .from_port = "O", .to_port = "I0",
        .net_name = net->name, .endpoints_prepared = true};
    // The victim's retained DST can use the bypass after the requesting
    // driver has grounded and taken the contested SRC.
    router.complete_routes_only = true;
    require(router.routeNetTask(task), "takeoff did not complete its replacement");
    const auto& retained = victim->routes[0].owner->wires[0];
    require(router.route_stats.preempt_success == 1 &&
            fpga::isRouteComplete(retained) && retained.size() >= 5 &&
            retained[1].from == fpga::Coord{1, 3} &&
            retained[1].to == fpga::Coord{2, 3} &&
            retained[1].jump == east &&
            retained[2].jump == victim_bypass &&
            retained[2].to == fpga::Coord{4, 3} &&
            retained.back().type == fpga::Wire::WIRE_TILE_PIN &&
            retained.back().endpoint().pin_dir == 0 && retained.back().local == 17 &&
            router.pending_route_todo.empty(),
        "takeoff did not repair the exact transit owner through its bypass");
    require(protected_net->routes[0].owner->wires[0].size() == 4 &&
            decoy->routes[0].owner->wires[0].size() == 6,
        "numeric owner filtering preempted a local departure or another tile's SRC");
    // The released SRC now belongs to the new route; other owners stay leased.
    require(!sink->wires.empty() && sink->wires[0].size() >= 2 &&
            sink->wires[0][1].jump == east && start->cb.src_busy.nodes.testBit(east) &&
            start->cb.src_busy.nodes.testBit(protected_east) && start->cb.src_busy.nodes.testBit(north),
        "takeoff failed to use the freed SRC or damaged unrelated leases");
}

void generic_arena_routes_reference_load()
{
    constexpr int width = 20;
    constexpr int height = 20;
    std::vector<fpga::Tile*> tiles = resetArenaGrid(width, height);
    addReferenceStateLoad(tiles, 0x5eed);

    ArenaDesign design;
    std::vector<pnr::RouteDesign::RouteTask> tasks = makeArenaTasks(design, width, height);

    pnr::RouteDesign router;
    router.fpga = &fpga::Device::current();
    router.fpga_width = width;
    router.fpga_height = height;
    router.iteration_limit = 5;

    std::vector<std::string> pass_log;
    for (int pass = 1; pass <= 120 && !tasks.empty(); ++pass) {
        router.route_stats.clear();
        pnr::RouteDesign::RouteBatchResult result =
            router.routeTaskBatch(pnr::RouteDesign::RouteTaskMode::Generic, tasks, tasks.size(), 5);
        tasks.erase(std::remove_if(tasks.begin(), tasks.end(),
            [](const pnr::RouteDesign::RouteTask& task) {
                return task.remove_after_pass;
            }), tasks.end());
        pass_log.push_back(std::format(
            "pass {}: {} -> {}, completed={}, active={}, advanced={}, changed={}, searches={}, pops={}, trials={}, accepted={}, no_src={}, no_name={}, no_target={}, busy={}, deadend={}",
            pass, result.before, result.after, result.completed, result.active, result.advanced, result.changed,
            router.route_stats.route_searches, router.route_stats.search_pops,
            router.route_stats.edge_trials, router.route_stats.edge_accepted,
            router.route_stats.no_src_nodes, router.route_stats.edge_rejected_no_name,
            router.route_stats.edge_rejected_no_target, router.route_stats.edge_rejected_busy,
            router.route_stats.edge_rejected_deadend));
        if (result.completed == 0 && result.advanced == 0 && result.changed == 0) {
            break;
        }
    }

    if (!tasks.empty()) {
        std::fprintf(stderr, "arena routing left %zu routes unfinished\n", tasks.size());
        for (const std::string& line : pass_log) {
            std::fprintf(stderr, "%s\n", line.c_str());
        }
        std::fprintf(stderr, "unfinished: %s\n", taskSummary(tasks).c_str());
        for (const auto& task : tasks) {
            std::fprintf(stderr, "unfinished route: %s %s\n",
                task.net_name.c_str(), routeTailSummary(task).c_str());
        }
    }
    require(tasks.empty(), "generic arena routing did not finish all 50 reference routes");
}

// Bounded endpoint completion may reuse a marked exit, but physical leases still win.
void target_deadend_blocks_final_hop()
{
    for (int hops : {1, 2}) {
        for (int blocker = 0; blocker < 6; ++blocker) {
            auto tiles = resetArenaGrid(7, 5);
            auto& device = fpga::Device::current();
            auto& cb = device.cb_types.front();
            const int east = encodeJump(1, 0, 0);
            constexpr int joint = 7;
            cb.dst_local[east].nodes = {};
            cb.dst_joint[east].nodes = bit(joint);
            cb.joint_local[joint].nodes = bit(17);
            cb.rememberNodeName(fpga::CB_NODE_JOINT, joint, "TERMINAL_LINK");
            rememberConn(cb, fpga::CB_NODE_DST, east, fpga::CB_NODE_JOINT, joint);
            rememberConn(cb, fpga::CB_NODE_JOINT, joint, fpga::CB_NODE_LOCAL, 17);
            cb.derived_masks_valid = false;
            cb.rebuildOutgoingSrcs();
            cb.ensureDerivedMasks();
            const NodeMask all_srcs = cb.local_src[16].nodes;
            for (auto* tile : tiles) tile->cb.src_busy.nodes = all_srcs;
            auto* source_tile = device.getTile(2, 2);
            auto* last_tile = device.getTile(1 + hops, 2);
            auto* sink_tile = device.getTile(2 + hops, 2);
            for (int x = 2; x < 2 + hops; ++x)
                device.getTile(x, 2)->cb.src_busy.nodes &= ~bit(east);
            if (blocker != 5) last_tile->cb.src_deadend.nodes |= bit(east);

            // The mark alone is advisory in bounded endpoint completion.
            // Occupied SRC, DST, JOINT and pin resources remain unavailable.
            if (blocker == 1) last_tile->cb.src_busy.nodes |= bit(east);
            if (blocker == 2) sink_tile->cb.dst_busy.nodes |= bit(east);
            if (blocker == 3) sink_tile->cb.joint_busy.nodes |= bit(joint);
            if (blocker == 4) {
                sink_tile->cb.local_busy.nodes |= bit(17);
                sink_tile->pin_state.leased_nodes |= bit(17);
            }
            std::vector<fpga::CBState> before;
            std::vector<NodeMask> pins_before;
            for (auto* tile : tiles) {
                before.push_back(tile->cb);
                pins_before.push_back(tile->pin_state.leased_nodes);
            }
            ArenaDesign design;
            auto* source = design.makeInst("deadend_source", *source_tile);
            auto* sink = design.makeInst("different_terminal", *sink_tile);
            auto* net = design.makeNet("sticky_deadend_final_hop");
            pnr::RouteDesign router;
            router.fpga = &device;
            router.fpga_width = 7;
            router.fpga_height = 5;
            router.iteration_limit = 5;
            router.route_recursion_budget = 5;

            router.route_preemption_enabled = false;
            router.complete_routes_only = true;
            pnr::RouteDesign::RouteTask task{
                .from = source, .to = sink, .net = net,
                .from_port = "O", .to_port = "I0", .net_name = net->name,
                .endpoints_prepared = true};
            const bool routed = router.routeNetTask(task);
            require(routed == (blocker == 0 || blocker == 5), std::format(
                "final-hop deadend commit: hops={} blocker={} routed={}",
                hops, blocker, routed));
            require(last_tile->cb.src_deadend.nodes.testBit(east) == (blocker != 5),
                "final-hop trace changed the preset deadend mark");
            if (routed) {
                require(sink->wires.size() == 1 && fpga::isRouteComplete(sink->wires.front()) &&
                        last_tile->cb.src_busy.nodes.testBit(east) &&
                        sink_tile->cb.dst_busy.nodes.testBit(east) &&
                        sink_tile->cb.joint_busy.nodes.testBit(joint) &&
                        sink_tile->isPinNodeLeased(17) && router.route_stats.commit_rollbacks == 0,
                        "accepted final hop was not committed with its terminal leases");
            } else {
                require(sink->wires.empty(), "blocked final hop left an unfinished route");
                for (size_t i = 0; i < tiles.size(); ++i) {
                    require(tiles[i]->cb.src_busy.nodes == before[i].src_busy.nodes &&
                            tiles[i]->cb.dst_busy.nodes == before[i].dst_busy.nodes &&
                            tiles[i]->cb.joint_busy.nodes == before[i].joint_busy.nodes &&
                            tiles[i]->cb.local_busy.nodes == before[i].local_busy.nodes &&
                            tiles[i]->pin_state.leased_nodes == pins_before[i],
                            "blocked terminal hop changed existing leases");
                }
            }
        }
    }
}

// Verify Docking uses a free bypass and leaves occupied intermediate CBs alone.
// Used by immediate_docking after the five-hop source control.
void docking_preserves_occupied_transit()
{
  // Cover private and shared occupancy, including historical blocker records.
  for (int shared_mode : {0, 1, 2}) {
    for (bool second_obstruction : {false, true}) {
    for (bool free_alternative : {false, true}) {
    for (bool blocked_terminal : {false, true}) {
        auto tiles = resetArenaGrid(20, 17);
        auto& device = fpga::Device::current();
        auto& cb = device.cb_types.front();
        cb = {};
        cb.name = "box_719";
        cb.type_id = cb.base_type_id = 0;
        cb.rememberNodeName(fpga::CB_NODE_LOCAL, 16, "node_823");
        cb.rememberNodeName(fpga::CB_NODE_LOCAL, 17, "node_419");
        const std::vector<fpga::Coord> path{
            {7,7}, {8,7}, {9,7}, {10,7}, {11,7}, {11,8}, {10,8},
            {9,8}, {8,8}, {7,8}, {7,9}, {8,9}, {10,9}};
        auto edge = [&](fpga::Coord from, fpga::Coord to, int local,
                        int src, int dst, bool takeoff) {
            cb.rememberNodeName(fpga::CB_NODE_SRC, src, std::format("node_{}", src + 31));
            cb.rememberNodeName(fpga::CB_NODE_DST, dst, std::format("node_{}", dst + 43));
            if (takeoff) cb.local_src[local].nodes |= bit(src);
            else cb.dst_src[local].nodes |= bit(src);
            rememberConn(cb, takeoff ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST,
                         local, fpga::CB_NODE_SRC, src);
            rememberJumpTarget(cb, src, dst, to - from);
            device.getTile(to.x, to.y)->incoming_dst_nodes |= bit(dst);
            fpga::Wire wire;
            wire.from = from; wire.to = to; wire.local = local;
            wire.jump = src; wire.dst = dst;
            wire.pos = takeoff ? 0 : 1;
            return wire;
        };
        std::vector<fpga::Wire> corridor;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            const auto delta = path[i + 1] - path[i];
            corridor.push_back(edge(path[i], path[i + 1], i ? 2999 + i : 16,
                encodeJump(delta.x, delta.y, i), 3000 + i, i == 0));
        }
        constexpr int terminal_joint = 9;
        cb.rememberNodeName(fpga::CB_NODE_JOINT, terminal_joint, "node_967");
        cb.dst_joint[3011].nodes = bit(terminal_joint);
        cb.joint_local[terminal_joint].nodes = bit(17);
        rememberConn(cb, fpga::CB_NODE_DST, 3011, fpga::CB_NODE_JOINT, terminal_joint);
        rememberConn(cb, fpga::CB_NODE_JOINT, terminal_joint, fpga::CB_NODE_LOCAL, 17);

        ArenaDesign design;
        auto* source = design.makeInst("source_173", *device.getTile(7,7));
        auto* sink = design.makeInst("sink_587", *device.getTile(10,9));
        auto* victim_source = design.makeInst("source_991", *device.getTile(10,6));
        auto* victim_sink = design.makeInst("sink_613", *device.getTile(12,8));
        auto* net = design.makeNet("signal_271");
        auto* victim = design.makeNet("signal_853");
        auto first = edge({10,6}, path[6], 16, encodeJump(0,2,14), 1500, true);
        auto shared = edge(path[6], {12,8}, 1500, encodeJump(2,0,15), 1501, false);
        constexpr int bridge_joint = 23;
        cb.rememberNodeName(fpga::CB_NODE_JOINT, bridge_joint, "node_739");
        for (auto* wire : {&corridor[6], &shared}) {
            cb.dst_src[wire->local].nodes &= ~bit(wire->jump);
            cb.dst_joint[wire->local].nodes |= bit(bridge_joint);
            cb.joint_src[bridge_joint].nodes |= bit(wire->jump);
            rememberConn(cb, fpga::CB_NODE_DST, wire->local, fpga::CB_NODE_JOINT, bridge_joint);
            rememberConn(cb, fpga::CB_NODE_JOINT, bridge_joint, fpga::CB_NODE_SRC, wire->jump);
            wire->joint = bridge_joint;
        }
        cb.dst_local[1501].nodes |= bit(17);
        rememberConn(cb, fpga::CB_NODE_DST, 1501, fpga::CB_NODE_LOCAL, 17);
        fpga::Wire terminal;
        terminal.from = terminal.to = {12,8}; terminal.local = 1501;
        terminal.pos = 1;
        fpga::Wire pin;
        pin.type = fpga::Wire::WIRE_TILE_PIN; pin.from = pin.to = {12,8}; pin.local = 17;
        victim_sink->wires.push_back({first, shared, terminal, pin});
        auto* sibling = design.makeInst("sink_479", *device.getTile(12,8));
        if (shared_mode) {
            sibling->wires.push_back(victim_sink->wires.front());
            for (auto& wire : sibling->wires.front()) wire.shared = true;
        }
        // This sibling leaves the same takeoff landing by another SRC, before
        // the contested joint. It must survive every search variant.
        auto* earlier = design.makeInst("sink_683", *device.getTile(11,8));
        auto separate = edge(path[6], {11,8}, 1500, encodeJump(1,0,13), 1502, false);
        separate.owns_dst = false; separate.pos = 2;
        cb.dst_local[1502].nodes |= bit(17);
        rememberConn(cb, fpga::CB_NODE_DST, 1502, fpga::CB_NODE_LOCAL, 17);
        auto early_first = first; early_first.shared = true;
        auto early_terminal = terminal; early_terminal.from = early_terminal.to = {11,8};
        early_terminal.local = 1502;
        auto early_pin = pin; early_pin.from = early_pin.to = {11,8};
        earlier->wires.push_back({early_first,separate,early_terminal,early_pin});
        // A second occupied JOINT exercises independently blocked midpoints.
        auto* second_source = design.makeInst("source_617", *device.getTile(6,6));
        auto* second_sink = design.makeInst("sink_719", *device.getTile(6,9));
        auto* second_net = design.makeNet("signal_947");
        if (second_obstruction) {
            auto first2 = edge({6,6}, path[9], 16, encodeJump(1,2,10), 1600, true);
            auto middle2 = edge(path[9], {6,9}, 1600, encodeJump(-1,1,11), 1601, false);
            constexpr int joint2 = 24;
            cb.rememberNodeName(fpga::CB_NODE_JOINT, joint2, "node_983");
            for (auto* wire : {&corridor[9], &middle2}) {
                cb.dst_src[wire->local].nodes &= ~bit(wire->jump);
                cb.dst_joint[wire->local].nodes |= bit(joint2);
                cb.joint_src[joint2].nodes |= bit(wire->jump);
                rememberConn(cb, fpga::CB_NODE_DST, wire->local, fpga::CB_NODE_JOINT, joint2);
                rememberConn(cb, fpga::CB_NODE_JOINT, joint2, fpga::CB_NODE_SRC, wire->jump);
                wire->joint = joint2;
            }
            cb.dst_local[1601].nodes |= bit(17);
            rememberConn(cb, fpga::CB_NODE_DST, 1601, fpga::CB_NODE_LOCAL, 17);
            auto end2 = terminal; end2.from = end2.to = {6,9}; end2.local = 1601;
            auto pin2 = pin; pin2.from = pin2.to = {6,9};
            second_sink->wires.push_back({first2, middle2, end2, pin2});
            source->tile->cb.src_busy.nodes |= bit(first2.jump);
        }
        if (free_alternative) {
            // A direct rail bypasses the contested JOINTs. The free phase
            // must select it without cutting either transit owner.
            cb.dst_src[corridor[6].local].nodes |= bit(corridor[6].jump);
            if (second_obstruction)
                cb.dst_src[corridor[9].local].nodes |= bit(corridor[9].jump);
        }
        cb.rebuildOutgoingSrcs();
        cb.ensureDerivedMasks();
        // Boundary boxes have a distinct type, as their outgoing connections
        // can leave the device. Interior boxes share the complete mesh type.
        auto boundary = cb;
        boundary.type_id = 1;
        device.cb_types.push_back(std::move(boundary));
        for (auto* tile : tiles) {
            const auto coord = tile->coord;
            const bool edge_tile = coord.x == 0 || coord.y == 0 || coord.x == 19 || coord.y == 16;
            tile->cb_type = tile->cb.type = &device.cb_types[edge_tile ? 1 : 0];
        }
        // Only the intended source exit is free. The victim source's output
        // mapping is shared by this synthetic CB type, not by its placement.
        source->tile->cb.src_busy.nodes |= bit(first.jump);
        require(pnr::commitPreparedRoute(victim_sink->wires.front()),
                "could not lease the reference transit route");
        fpga::attachNetRoute(*victim, *victim_sink, 0, victim_source, victim_sink,
                            "O", "I0", victim->name);
        fpga::registerNetRouteTiles(*victim, victim_sink->wires.front(), 0);
        if (second_obstruction) {
            require(pnr::commitPreparedRoute(second_sink->wires.front()), "second transit lease failed");
            fpga::attachNetRoute(*second_net, *second_sink, 0, second_source, second_sink,
                                "O", "I0", second_net->name);
            fpga::registerNetRouteTiles(*second_net, second_sink->wires.front(), 0);
        }
        if (shared_mode) {
            fpga::attachNetRoute(*victim,*sibling,0,victim_source,sibling,"O","I0","route_479");
            fpga::registerNetRouteTiles(*victim,sibling->wires.front(),1);
        }
        // The shared takeoff is already leased; lease only this private suffix.
        std::vector<fpga::Wire> early_suffix{separate,early_terminal,early_pin};
        require(pnr::commitPreparedRoute(early_suffix),"could not lease earlier sibling");
        const size_t early_binding = victim->routes.size();
        fpga::attachNetRoute(*victim,*earlier,0,victim_source,earlier,"O","I0","route_683");
        fpga::registerNetRouteTiles(*victim,earlier->wires.front(),early_binding);
        if (blocked_terminal) sink->tile->cb.joint_busy.nodes |= bit(terminal_joint);

        pnr::RouteDesign router;
        router.fpga = &device; router.fpga_width = 20; router.fpga_height = 17;
        router.iteration_limit = router.route_recursion_budget = 5;
        router.complete_routes_only = true;
        router.fanout_stage = true;
        if (shared_mode == 2) {
            pnr::rememberPreemptionBlocker(router.preempted_route_blockers, "route_479", net->name);
            pnr::rememberPreemptionBlocker(router.preempted_route_blockers, net->name, "route_479");
        }
        pnr::RouteDesign::RouteTask task{
            .from = source, .to = sink, .net = net, .from_port = "O", .to_port = "I0",
            .net_name = net->name, .endpoints_prepared = true};
        const bool routed = router.routeNetTask(task);
        const bool should_route = free_alternative && !blocked_terminal;
        require(routed == should_route, std::format(
                "Docking used the wrong completion: free={} blocked_terminal={} routed={}",
                free_alternative, blocked_terminal, routed));
        if (should_route)
            require(fpga::isRouteComplete(sink->wires.front()),
                    "Docking did not publish its free bypass");
        else
            require(sink->wires.empty(), "failed Docking retained an unfinished suffix");
        require(victim_sink->wires.front()[1].jump == shared.jump &&
                    fpga::isRouteComplete(victim_sink->wires.front()) &&
                    router.route_stats.preempt_success == 0 &&
                    router.pending_route_todo.empty(),
                "Docking changed an occupied transit route");
        if (second_obstruction)
            require(fpga::isRouteComplete(second_sink->wires.front()),
                    "Docking damaged the second transit owner");
        if (shared_mode)
            require(fpga::isRouteComplete(sibling->wires.front()) &&
                        sibling->wires.front()[1].jump == shared.jump,
                    "Docking changed a shared transit route");
        require(fpga::isRouteComplete(earlier->wires.front()) &&
                device.getTile(10,8)->cb.src_busy.nodes.testBit(separate.jump) &&
                earlier->tile->isPinNodeLeased(17),"preemption damaged an earlier sibling branch");
    }
    }
    }
  }
}

} // namespace

// Check Basic and Fanouts deferral and terminal failure in Moving and Const.
// Used by the arena_test fail-fast and soft_failure_handoff selectors.
void routing_tasks_fail_fast(bool soft_only = false)
{
    using Router = pnr::RouteDesign;
    std::string directory = (std::filesystem::temp_directory_path() /
                             "scalepnr-fail-fast-XXXXXX").string();
    require(mkdtemp(directory.data()) != nullptr, "cannot create diagnostic directory");
    setenv("SCALEPNR_FAILURE_ARTIFACT_DIR", directory.c_str(), 1);
    for (int stage = 0; stage != 7; ++stage) {
        if (soft_only && stage != 0 && stage != 2) continue;
        constexpr int width = 24, height = 9;
        auto tiles = resetArenaGrid(width, height);
        auto& device = fpga::Device::current();
        ArenaDesign design;
        auto* source = design.makeInst("source", *device.getTile(2, 4));
        auto* sink = design.makeInst("blocked", *device.getTile(20, 4));
        auto* next_source = design.makeInst("next_source", *device.getTile(2, 6));
        auto* next_sink = design.makeInst("next_sink", *device.getTile(20, 6));
        auto* failed_net = design.makeNet("first_must_fail");
        auto* next_net = design.makeNet("second_control");
        Router router;
        router.fpga = &device;
        router.fpga_width = width;
        router.fpga_height = height;
        router.iteration_limit = 5;
        router.route_suffix_depth_limit = 1;
        router.preserve_routes = true; // failRouting throws after writing artifacts.
        router.route_preemption_enabled = false;
        router.moving_stage = stage == 1 || stage == 3 || stage >= 5;
        router.moving_trunks_stage = stage == 1;
        router.fanout_stage = stage == 2;
        Router::RouteTaskMode mode = stage == 5 ? Router::RouteTaskMode::Generic
            : stage == 6 ? Router::RouteTaskMode::Fanout
            : stage == 4 ? Router::RouteTaskMode::Constant
            : stage == 2 ? Router::RouteTaskMode::Fanout
            : router.moving_stage ? Router::RouteTaskMode::Moving
            : Router::RouteTaskMode::Generic;
        if (stage == 2 || stage == 6) {
            auto* trunk_sink = design.makeInst("trunk", *device.getTile(3, 4));
            auto* trunk_net = design.makeNet("complete_trunk");
            Router::RouteTask seed{source, trunk_sink, trunk_net, "O", "I0", trunk_net->name};
            router.routeTaskOrFail(seed, "test seed");
            next_source = source; // Both suffixes use the real completed seed.
        }
        const size_t stage_id = static_cast<size_t>(stage + 100);
        router.resetRouteProgressWatchdog(stage_id, "fixture routing stage", 2, 30, 10);
        for (size_t i = 0; i < 300; ++i)
            router.rememberFailureDecision(std::format("fixture history {}", i));
        router.rememberFailureDecision("CUT route_id=fixture_victim fragments=2->1");
        failed_net->distributed_source = stage == 4;
        // No constant root exists in this abstract mesh. Ordinary routes have
        // a blocked input, but plenty of free transit exits for wandering.
        sink->tile->pin_state.lease(17);
        sink->tile->cb.local_busy.nodes |= bit(17);
        std::vector<fpga::CBState> before;
        for (auto* tile : tiles) before.push_back(tile->cb);
        std::vector<Router::RouteTask> tasks{
            {source, sink, failed_net, "O", "I0", failed_net->name},
            {next_source, next_sink, next_net, "O", "I0", next_net->name}
        };
        tasks.front().fanout = tasks.back().fanout = stage == 2 || stage == 6;
        const bool basic = stage == 0;
        const bool hard_failure = !basic && stage != 2;
        auto failed_task = [&]() -> Router::RouteTask& {
            return *std::find_if(tasks.begin(), tasks.end(),
                [&](const auto& task) { return task.net == failed_net; });
        };
        const size_t edges_before_failure = router.route_stats.edge_accepted;
        bool failed = false;
        try {
            const auto result = router.routeTaskBatch(mode, tasks, tasks.size(), 1);
            require(!hard_failure && !result.failed && result.completed == 1 &&
                        result.attempted == 2 && !router.route_stage_failed,
                    "soft failure prevented the independent connection from finishing");
            const auto &deferred = basic ? router.moving_deferred_todo : router.moving_destination_todo;
            const auto &other_queue = basic ? router.moving_destination_todo : router.moving_deferred_todo;
            require(deferred.size() == 1 && deferred.front().net == failed_net &&
                        deferred.front().to == sink && deferred.front().fanout == !basic &&
                        !deferred.front().remove_after_pass && other_queue.empty() &&
                        router.pending_route_todo.empty(),
                    "soft failure did not place the failed connection in its Moving queue exactly once");
        } catch (const std::runtime_error& error) {
            failed = std::string(error.what()).find("current connection did not finish") != std::string::npos;
            if (!failed) throw; // Do not swallow an assertion from the soft-return checks.
        }
        require(failed == hard_failure, "stage used the wrong soft/hard failure policy");
        require(failed_task().remove_after_pass == !hard_failure,
                "failed task has the wrong Basic or Moving queue ownership");
        require(sink->wires.empty(), "failed task committed an incomplete suffix");
        require(!router.complete_routes_only, "task scope leaked after failure");
        if (!hard_failure) {
            require(router.routeTaskIsComplete(tasks.back()) && tasks.back().remove_after_pass,
                    "the stage did not finish the second connection");
            require(sink->tile->isPinNodeLeased(17) &&
                        sink->tile->cb.local_busy.nodes.testBit(17),
                    "deferral released the occupied sink pin");
        } else {
            require(router.route_stats.edge_accepted == edges_before_failure &&
                        next_sink->wires.empty() && next_net->routes.empty(),
                    "stage attempted later work after its terminal failure");
            for (size_t i = 0; i < tiles.size(); ++i) {
                require(tiles[i]->cb.src_busy.nodes == before[i].src_busy.nodes &&
                        tiles[i]->cb.dst_busy.nodes == before[i].dst_busy.nodes &&
                        tiles[i]->cb.joint_busy.nodes == before[i].joint_busy.nodes &&
                        tiles[i]->cb.local_busy.nodes == before[i].local_busy.nodes,
                        "unsuccessful task left speculative CB leases");
            }
        }
        std::ifstream report(std::filesystem::path(directory) / "routing_failure.txt");
        std::string text((std::istreambuf_iterator<char>(report)), {});
        require(text.find("net=first_must_fail") != std::string::npos,
                "failure report does not identify the first task");
        // Both hard and soft failures render the placed endpoints and the failure location.
        const auto artifact_dir = std::filesystem::path(directory);
        require(text.find(hard_failure ? "failure_mode=hard" : "failure_mode=soft") != std::string::npos &&
                    text.find("driver_image_coord=2,4\n") != std::string::npos &&
                    text.find("sink_image_coord=20,4\n") != std::string::npos &&
                    text.find("driver_image_written=true") != std::string::npos &&
                    text.find("sink_image_written=true") != std::string::npos &&
                    text.find("image_written=true") != std::string::npos &&
                    std::filesystem::file_size(artifact_dir / "routing_failure1.png") > 0 &&
                    std::filesystem::file_size(artifact_dir / "routing_failure2.png") > 0 &&
                    std::filesystem::file_size(artifact_dir / "routing_failure3.png") > 0,
                "failure mode or one of the three views is missing from diagnostics");
        const auto history_at = text.find("FAILURE_DECISIONS retained=");
        require(history_at != std::string::npos &&
                    text.find("retained=256", history_at) != std::string::npos &&
                    text.find("CUT route_id=fixture_victim fragments=2->1", history_at) != std::string::npos &&
                    text.find("fixture history 0", history_at) == std::string::npos,
                "failure report lost the bounded cut history");
        std::istringstream history(text.substr(history_at));
        std::string line;
        std::getline(history, line);
        size_t retained = 0;
        uint64_t previous_sequence = 0;
        std::string final_event;
        while (std::getline(history, line) && line.starts_with("event=")) {
            const uint64_t sequence = std::stoull(line.substr(6, line.find(' ') - 6));
            require(sequence > previous_sequence, "failure decisions lost chronological order");
            previous_sequence = sequence;
            final_event = line;
            ++retained;
        }
        require(retained == Router::failure_decision_limit &&
                    final_event.find("FAILED stage=") != std::string::npos,
                "failure decisions were not capped or did not end with the failed task");
        if (!hard_failure)
            continue;
        auto expect_failed_stage = [&](std::vector<Router::RouteTask>& queued,
                                       std::string_view queue_name) {
            const auto stats = router.route_stats;
            std::vector<rtl::Net*> net_order;
            for (const auto& task : queued) net_order.push_back(task.net);
            const auto result = router.routeTaskBatch(mode, queued, queued.size(), 1);
            require(result.failed && result.attempted == 0 && result.completed == 0 &&
                        result.advanced == 0 && result.changed == 0,
                    std::format("failed stage retried {} in mode {}: attempted={}",
                                queue_name, stage, result.attempted));
            require(queued.size() == net_order.size() &&
                        std::equal(queued.begin(), queued.end(), net_order.begin(),
                                   [](const auto& task, const auto* net) { return task.net == net; }) &&
                        router.route_stats.route_searches == stats.route_searches &&
                        router.route_stats.search_pops == stats.search_pops &&
                        router.route_stats.edge_accepted == stats.edge_accepted &&
                        router.route_stats.preempt_success == stats.preempt_success &&
                        router.route_stats.failed == stats.failed &&
                        sink->wires.empty() && next_sink->wires.empty() &&
                        next_net->routes.empty(),
                    "failed stage changed queued tasks, routing state, or search counters");
            for (size_t i = 0; i < tiles.size(); ++i) {
                require(tiles[i]->cb.src_busy.nodes == before[i].src_busy.nodes &&
                            tiles[i]->cb.dst_busy.nodes == before[i].dst_busy.nodes &&
                            tiles[i]->cb.joint_busy.nodes == before[i].joint_busy.nodes &&
                            tiles[i]->cb.local_busy.nodes == before[i].local_busy.nodes,
                        "failed stage changed a CB lease on retry");
            }
        };
        expect_failed_stage(tasks, "current queue");
        router.resetRouteProgressWatchdog(stage_id, "fixture routing stage", 2, 30, 10);
        require(router.route_stage_failed, "same-stage watchdog reset reopened failed work");
        expect_failed_stage(tasks, "same-stage reset");
        if (stage != 4) {
            router.pending_route_todo = {tasks.back(), tasks.front(), tasks.front()};
            expect_failed_stage(router.pending_route_todo, "reordered pending queue");
            const auto stats = router.route_stats;
            require(!router.routeTaskOrFail(tasks.back(), "failed-stage direct task", 1, false) &&
                        !router.routeNetTask(tasks.back()) && next_sink->wires.empty() &&
                        router.route_stats.route_searches == stats.route_searches &&
                        router.route_stats.edge_accepted == stats.edge_accepted,
                    "direct routing bypassed the failed stage");
        }
        router.resetRouteProgressWatchdog(stage_id + 1, "fixture next stage", 1, 30, 10);
        require(!router.route_stage_failed, "explicit stage transition kept the failure latch");
        std::vector<Router::RouteTask> next_stage{tasks.back()};
        const auto next_stage_probe = router.routeTaskBatch(mode, next_stage, 0, 1);
        require(!next_stage_probe.failed && next_stage_probe.attempted == 0 &&
                    next_sink->wires.empty(),
                "explicit stage transition could not admit a fresh queue");
        // Control: the second route really is routable, and spans more than
        // the one-hop slice configured above. It must finish in one task call.
        Router control;
        control.fpga = &device;
        control.fpga_width = width;
        control.fpga_height = height;
        control.iteration_limit = 5;
        control.route_suffix_depth_limit = 1;
        control.preserve_routes = true;
        control.route_preemption_enabled = false;
        control.routeTaskOrFail(tasks.back(), "positive control", 1);
        require(!next_sink->wires.empty() &&
                next_sink->wires.back().back().type == fpga::Wire::WIRE_TILE_PIN,
                "whole-task search stopped at a scheduler slice boundary");
    }
    unsetenv("SCALEPNR_FAILURE_ARTIFACT_DIR");
    std::printf("fail-fast diagnostic artifacts: %s\n", directory.c_str());
}
// Verify stage failure behavior and the three view artifacts for a placed connection.
// Called by the arena_test fail_fast and soft_failure_handoff selectors.

void routing_gap_failure_boundaries()
{
    constexpr fpga::Coord start{4, 4}, far{18, 4};
    constexpr int boundary = 258; // Arena east lane 2, a real numeric DST.
    require(far.x - start.x > 5, "gap boundary is inside the center audit window");
    for (int owner_case = 0; owner_case < 3; ++owner_case) {
        auto tiles = resetArenaGrid(24, 10);
        auto& device = fpga::Device::current();
        ArenaDesign design;
        auto* source = design.makeInst("gap_source", *device.getTile(2, 4));
        auto* sink = design.makeInst("gap_sink", *device.getTile(20, 4));
        auto* net = design.makeNet("gap_signal");
        std::vector<rtl::Net*> nets{net};
        auto pin = [](fpga::Coord coord, bool output) {
            fpga::Wire wire;
            wire.type = fpga::Wire::WIRE_TILE_PIN;
            wire.from = wire.to = coord;
            wire.local = output ? 16 : 17;
            wire.setPinDirection(output ? fpga::TILE_PIN_OUTPUT : fpga::TILE_PIN_INPUT);
            return wire;
        };
        auto hop = [&](int from, int to, bool source_hop, bool landing) {
            fpga::Wire wire;
            wire.from = {from, 4};
            wire.to = {to, 4};
            wire.local = source_hop ? 16 : boundary;
            wire.jump = wire.dst = boundary;
            wire.pos = source_hop ? 0 : 1;
            wire.owns_landing = landing;
            return wire;
        };
        auto lease = [&](const std::vector<fpga::Wire>& route) {
            for (const auto& wire : route) {
                if (wire.shared || wire.type == fpga::Wire::WIRE_GAP) continue;
                auto* from = device.getTile(wire.from.x, wire.from.y);
                if (wire.type == fpga::Wire::WIRE_TILE_PIN) {
                    from->pin_state.leased_nodes.setBit(wire.local);
                    continue;
                }
                if (wire.pos == 0) from->cb.local_busy.nodes.setBit(wire.local);
                else if (wire.owns_dst) from->cb.dst_busy.nodes.setBit(wire.local);
                from->cb.src_busy.nodes.setBit(wire.jump);
                if (wire.owns_landing)
                    device.getTile(wire.to.x, wire.to.y)->cb.dst_busy.nodes.setBit(wire.dst);
            }
        };
        auto& retained = sink->wires.emplace_back();
        retained = {pin({2, 4}, true), hop(2, 3, true, false),
                    hop(3, 4, false, true)};
        fpga::Wire gap;
        gap.type = fpga::Wire::WIRE_GAP;
        gap.from = start;
        gap.to = far;
        gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
        gap.from_node = gap.to_node = boundary;
        retained.push_back(gap);
        lease(retained);
        const size_t current_binding = fpga::attachNetRoute(
            *net, *sink, 0, source, sink, "O", "I0", "gap_current");
        fpga::registerNetRouteTiles(*net, retained, current_binding);

        rtl::Net* far_net = nullptr;
        rtl::Inst* far_sink = nullptr;
        if (owner_case != 2) {
            const bool sibling = owner_case == 1;
            auto* far_source = sibling ? source :
                design.makeInst("foreign_source", *device.getTile(16, 4));
            far_sink = design.makeInst(sibling ? "sibling_sink" : "foreign_sink",
                                       *device.getTile(21, 5));
            far_net = sibling ? net : design.makeNet("foreign_signal");
            if (!sibling) nets.push_back(far_net);
            auto& owner_route = far_sink->wires.emplace_back();
            if (sibling) {
                owner_route.assign(retained.begin(), retained.begin() + 3);
                for (auto& wire : owner_route) {
                    wire.shared = true;
                    wire.owns_landing = false;
                }
                for (int x = 4; x < 18; ++x) {
                    auto wire = hop(x, x + 1, false, x == 17);
                    if (x == 4) wire.owns_dst = false;
                    owner_route.push_back(wire);
                }
            } else {
                owner_route = {pin({16, 4}, true), hop(16, 17, true, false),
                               hop(17, 18, false, true)};
            }
            lease(owner_route);
            const size_t binding = fpga::attachNetRoute(*far_net, *far_sink, 0,
                far_source, far_sink, "O", "I0",
                sibling ? "far_sibling" : "far_foreign");
            fpga::registerNetRouteTiles(*far_net, owner_route, binding);
        }
        auto audit = [&] {
            for (auto* tile : tiles) {
                std::ostringstream out;
                const auto state = fpga::auditTileCongestion(*tile, out, nets);
                require(!state.orphan_leases && !state.missing_leases &&
                            !state.missing_registrations && !state.stale_registrations &&
                            !state.conflicting_driver_nodes,
                        "invalid gap boundary ownership: " + out.str());
            }
        };
        audit();
        pnr::RouteDesign router;
        router.fpga = &device;
        router.fpga_width = 24;
        router.fpga_height = 10;
        router.indexSourceRoute(net, source, "O");
        if (far_net && far_net != net)
            router.indexSourceRoute(far_net, far_net->routes[0].from, "O");
        struct Snapshot {
            fpga::CBState cb;
            NodeMask pins;
            std::vector<fpga::Tile::RoutedBinding> bindings;
        };
        std::vector<Snapshot> before;
        for (auto* tile : tiles)
            before.push_back({tile->cb, tile->pin_state.leased_nodes,
                              tile->routed_bindings});
        const auto retained_before = retained;
        const auto owner_before = far_sink ? far_sink->wires[0] : std::vector<fpga::Wire>{};
        pnr::RouteDesign::RouteTask task{
            source, sink, net, "O", "I0", "gap_current"};
        task.failure_coord = start;
        char directory[] = "/tmp/scalepnr-gap-boundary-XXXXXX";
        require(mkdtemp(directory) != nullptr, "cannot create gap diagnostic directory");
        setenv("SCALEPNR_FAILURE_ARTIFACT_DIR", directory, 1);
        router.failRouting(&task, "gap boundary diagnostic",
                           fpga::CB_NODE_DST, boundary, false);
        unsetenv("SCALEPNR_FAILURE_ARTIFACT_DIR");
        std::ifstream input(std::filesystem::path(directory) / "routing_failure.txt");
        const std::string report((std::istreambuf_iterator<char>(input)), {});
        auto boundary_line = [&](const char* role) {
            const auto begin = report.find(std::string("GAP_BOUNDARY role=") + role);
            require(begin != std::string::npos,
                    std::string("failure report omitted gap ") + role + " boundary");
            return report.substr(begin, report.find('\n', begin) - begin);
        };
        require(report.find("failure_mode=soft") != std::string::npos,
                "gap diagnostic did not use a soft failure");
        require(report.contains("\nfailure_coord=4,4\n") &&
                    report.contains("\nimage_coord=11,4\n") &&
                    report.contains("\ntiles=100\n"),
                "GAP rendering did not center its 10 by 10 view between the two boundaries");
        const auto png_path = std::filesystem::path(directory) / "routing_failure3.png";
        png_image image{};
        image.version = PNG_IMAGE_VERSION;
        const bool readable = png_image_begin_read_from_file(&image, png_path.string().c_str());
        const bool full_size = image.width == 5120 && image.height == 5120;
        png_image_free(&image);
        require(readable && full_size, "GAP rendering did not write a 5120 by 5120 PNG");
        const auto first = boundary_line("start");
        const auto second = boundary_line("end");
        require(first.find("coord=(4,4)") != std::string::npos &&
                    first.find("node_type=DST") != std::string::npos &&
                    first.find("node=258") != std::string::npos &&
                    first.find("ownership=same_source") != std::string::npos &&
                    first.find("owner=gap_current") != std::string::npos,
                "gap start did not prove its same-source owner");
        const char* relation = owner_case == 0 ? "foreign" :
                               owner_case == 1 ? "same_source" : "free";
        const char* owner = owner_case == 0 ? "far_foreign" :
                            owner_case == 1 ? "far_sibling" : "none";
        require(second.find("coord=(18,4)") != std::string::npos &&
                    second.find("node_type=DST") != std::string::npos &&
                    second.find("node=258") != std::string::npos &&
                    second.find(std::string("ownership=") + relation) != std::string::npos &&
                    second.find(std::string("owner=") + owner) != std::string::npos,
                "gap far boundary did not distinguish owner from free space");
        for (size_t i = 0; i < tiles.size(); ++i) {
            const auto& current = *tiles[i];
            const auto& saved = before[i];
            require(current.cb.src_busy.nodes == saved.cb.src_busy.nodes &&
                        current.cb.dst_busy.nodes == saved.cb.dst_busy.nodes &&
                        current.cb.joint_busy.nodes == saved.cb.joint_busy.nodes &&
                        current.cb.local_busy.nodes == saved.cb.local_busy.nodes &&
                        current.pin_state.leased_nodes == saved.pins &&
                        current.routed_bindings.size() == saved.bindings.size() &&
                        std::equal(current.routed_bindings.begin(),
                                   current.routed_bindings.end(), saved.bindings.begin(),
                                   [](const auto& a, const auto& b) {
                                       return a.net == b.net && a.route_id == b.route_id;
                                   }),
                    "soft gap diagnostic changed leases or route registrations");
        }
        auto same_route = [](const std::vector<fpga::Wire>& a,
                             const std::vector<fpga::Wire>& b) {
            return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(),
                [](const auto& left, const auto& right) {
                    return left.type == right.type && left.from == right.from &&
                        left.to == right.to && left.local == right.local &&
                        left.jump == right.jump && left.dst == right.dst &&
                        left.from_node_type == right.from_node_type &&
                        left.from_node == right.from_node &&
                        left.to_node_type == right.to_node_type &&
                        left.to_node == right.to_node && left.shared == right.shared &&
                        left.owns_dst == right.owns_dst &&
                        left.owns_landing == right.owns_landing;
                });
        };
        require(same_route(retained, retained_before) &&
                    (!far_sink || same_route(far_sink->wires[0], owner_before)) &&
                    net->routes.size() == (owner_case == 1 ? 2u : 1u) &&
                    (!far_net || far_net == net || far_net->routes.size() == 1),
                "soft gap diagnostic changed retained route bindings");
        audit();
        std::filesystem::remove_all(directory);
    }
}
// Check GAP boundary ownership, its centered failure image and the unchanged live route.
// Called by arena_test for the routing_gap_failure_boundaries regression.

int main(int argc, char** argv)
{
    try {
        if (argc == 2 && std::string(argv[1]) == "fanout_spread") {
            fanout_exit_classification_preserves_routing();
            return EXIT_SUCCESS;
        }
        if (argc == 2 && std::string(argv[1]) == "fanout_source") {
            fanout_search_includes_endpoint_tiles(true);
            return EXIT_SUCCESS;
        }
        if (argc == 2 && std::string(argv[1]) == "fanout_destination") {
            fanout_search_includes_endpoint_tiles(false);
            return EXIT_SUCCESS;
        }
        if (argc == 2 && std::string(argv[1]) == "immediate_docking") {
            if (std::getenv("SCALEPNR_DEBUG_ROUTE_NET")) debug_level = 1;
            nearby_source_routes_by_reverse_grounding();
            docking_preserves_occupied_transit();
            return EXIT_SUCCESS;
        }
        if (argc == 2 && std::string(argv[1]) == "target_deadend") {
            target_deadend_blocks_final_hop();
            return EXIT_SUCCESS;
        }
        if (argc == 2 && (std::string(argv[1]) == "fail_fast" ||
                          std::string(argv[1]) == "soft_failure_handoff")) {
            routing_tasks_fail_fast(std::string(argv[1]) == "soft_failure_handoff");
            return EXIT_SUCCESS;
        }
        if (argc == 2 && std::string(argv[1]) == "gap_failure_boundaries") {
            routing_gap_failure_boundaries();
            return EXIT_SUCCESS;
        }
        takeoff_preemption_filters_exact_source_before_owner_policy();
        failed_uncommitted_hop_reports_downstream_congestion();
        fanout_tries_low_capacity_fork_after_preferred_forks_fail(1);
        fanout_tries_low_capacity_fork_after_preferred_forks_fail(2);
        routing_retries_parent_after_blocked_docking_endpoint();
        generic_arena_routes_reference_load();
    }
    catch (const TestFailure& failure) {
        std::fprintf(stderr, "arena_test failure: %s\n", failure.message.c_str());
        return EXIT_FAILURE;
    }
    catch (const std::exception& error) {
        std::fprintf(stderr, "arena_test exception: %s\n", error.what());
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
