#include "Mesh.h"
#include "../NumericWindowReplay.h"
#include "RouteHelpers.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <algorithm>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <list>
#include <zlib.h>

namespace routing_engines
{
namespace
{
using namespace fpga;
using fpga::numeric_window_replay::coord;
using fpga::numeric_window_replay::mask;
using pnr::RouteDesign;
using pnr::route_detail::FULL_NAME_LIMIT;

struct Checkpoint
{
    technology::Tech &tech = technology::Tech::current();
    Device &device = Device::current();
    RouteDesign::RouteTask trigger;
    std::vector<Referable<rtl::Inst> *> insts;
    std::vector<Referable<rtl::Conn> *> conns;
    std::vector<Referable<rtl::Port>> ports;
    std::vector<CBType::StateTable> mask_tables;
    std::list<Referable<rtl::Cell>> cells;
    std::list<Referable<rtl::Conn>> external_conns;
    std::list<Referable<rtl::Module>> primitive_modules;
    Referable<rtl::Module> *module = nullptr;
    std::vector<Json::Value> deferred_connections;
    unsigned next_queue = 0;
    Json::Value expected_routes;
    Json::Value expected_positions;

    template <typename V>
    static auto nullable(const V &values, const Json::Value &id)
    {
        return id.asInt() < 0 ? nullptr : values.at(id.asInt());
    }

    Referable<rtl::Inst> *inst(const Json::Value &id) const { return nullable(insts, id); }
    Referable<rtl::Conn> *conn(const Json::Value &id) const { return nullable(conns, id); }
    Referable<rtl::Port> *port(const Json::Value &id) { return id.asInt() < 0 ? nullptr : &ports.at(id.asInt()); }

    Referable<rtl::Net> *net(const Json::Value &id)
    { return id.asInt() < 0 ? nullptr : &module->nets.at(id.asInt()); }

    Referable<Tile> *tile(const Json::Value &id)
    { return id.asInt() < 0 ? nullptr : &device.tile_grid.at(id.asInt()); }

    std::string resourceName(int index) const { return "resource_" + std::to_string(index); }

    // Allocate the device grid, nets and endpoint index.
    // Called by load().
    void grid(const Json::Value &row)
    {
        tech.init();
        device.size_width = row[0].asInt();
        device.size_height = row[1].asInt();
        device.grid_spec.size = {device.size_width, device.size_height};
        device.maximum_jump_span = coord(row[2]);
        device.jumps_stay_on_routing_tiles = row[3].asBool();
        device.tile_grid.resize(device.size_width * device.size_height);
        device.cb_types.resize(row[4].asUInt());
        device.tile_types.resize(row[5].asUInt());
        insts.resize(row[6].asUInt());
        conns.resize(row[7].asUInt());
        ports.resize(row[8].asUInt());
        module = &tech.design.modules.emplace_back();
        module->name = row[10].asString();
        module->nets.reserve(2 * row[9].asUInt());
        module->nets.resize(row[9].asUInt());
        tech.design.GND = row[11].asInt() < 0 ? nullptr : &external_conns.emplace_back();
        tech.design.VCC = row[12].asInt() < 0 ? nullptr : &external_conns.emplace_back();
        if (tech.design.GND)
            conns.at(row[11].asUInt()) = tech.design.GND;
        if (tech.design.VCC)
            conns.at(row[12].asUInt()) = tech.design.VCC;
    }

    // Restore a stored fragment with its numeric endpoint and ownership flags.
    // Called by instance().
    static Wire wire(const Json::Value &row)
    {
        Wire w;
        w.type = Wire::Type(row[0].asInt());
        w.from = coord(row[1]);
        w.to = coord(row[2]);
        w.local = row[3].asInt();
        w.pos = row[4].asInt();
        w.jump = row[5].asInt();
        w.route_jump = row[6].asInt();
        w.dst = row[7].asInt();
        w.joint = row[8].asInt();
        w.joint2 = row[9].asInt();
        w.from_node_type = row[10].asInt();
        w.from_node = row[11].asInt();
        w.to_node_type = row[12].asInt();
        w.to_node = row[13].asInt();
        w.shared = row[14].asBool();
        w.owns_dst = row[15].asBool();
        w.owns_from = row[16].asBool();
        w.owns_landing = row[17].asBool();
        w.landing_unrouted = row[18].asBool();
        if (w.type == Wire::WIRE_TILE_PIN)
            w.setEndpoint({coord(row[19]), row[20].asInt(), row[21].asInt(), row[22].asString(), row[23].asString()});
        return w;
    }

    // Restore one placed or pending instance and its owned routes.
    // Called by load().
    // Each indexed connection and route fragment has its own record.
    void instance(const Json::Value &row)
    {
        auto *parent = inst(row[1]);
        auto &item = parent ? parent->insts.emplace_back() : tech.design.top;
        auto &cell = parent ? cells.emplace_back() : tech.design.top_cell;
        insts.at(row[0].asUInt()) = &item;
        cell.name = row[2].asString();
        cell.type = row[3].asString();
        for (const auto &key : row[4].getMemberNames())
            cell.parameters[key] = row[4][key].asString();
        for (const auto &key : row[5].getMemberNames())
            cell.attributes[key] = row[5][key].asString();
        if (parent)
        {
            auto &model = primitive_modules.emplace_back();
            model.name = cell.type;
            model.parent_ref.set(module);
            cell.module_ref.set(&model);
            item.parent_ref.set(parent);
        }
        else
            cell.module_ref.set(module);
        item.cell_ref.set(&cell);
        item.depth = row[6].asInt();
        item.height = row[7].asInt();
        item.cnt_inputs = row[8].asInt();
        item.cnt_outputs = row[9].asInt();
        item.coord = coord(row[10]);
        item.pos = row[11].asInt();
        item.tile.set(tile(row[12]));
        item.outline.fixed = row[13].asBool();
        item.pnr_pending = row[14].asBool();
        item.pnr_completed = row[15].asBool();
        item.pnr_reopened = row[16].asBool();
        item.locked = row[17].asBool();
        item.outline.x = row[18].asFloat();
        item.outline.y = row[19].asFloat();
        item.conns.resize(row[20].size());
        for (Json::ArrayIndex j = 0; j < row[20].size(); ++j)
            conns.at(row[20][j].asUInt()) = &item.conns[j];
        for (const auto &route : row[21])
        {
            auto &out = item.wires.emplace_back();
            out.reserve(route.size());
            for (const auto &fragment : route)
                out.push_back(wire(fragment));
        }
    }

    // Restore a logical port before wiring its instance connections.
    // Called by load().
    void readPort(const Json::Value &row)
    {
        auto &port = ports.at(row[0].asUInt());
        port.name = row[1].asString();
        port.type = decltype(port.type)(row[2].asInt());
        port.index = row[3].asInt();
        port.bitnum = row[4].asInt();
        port.designator = row[5].asInt();
        port.is_global = row[6].asBool();
        port.sub_designator = row[7].asInt();
        port.mark = row[8].asUInt64();
    }

    // Link instance inputs and outputs in their recorded peer order.
    // Called by load() after all instances and ports exist.
    // Each output lists separate sink connections whose order affects placement.
    void connect()
    {
        for (const auto &row : deferred_connections)
        {
            auto *entry = conn(row[0]);
            if (!entry)
            {
                entry = &external_conns.emplace_back();
                conns.at(row[0].asUInt()) = entry;
            }
            entry->port_ref.set(port(row[1]));
            entry->inst_ref.set(inst(row[2]));
            entry->route_endpoint = inst(row[4]);
        }
        for (const auto &row : deferred_connections)
            for (const auto &id : row[5])
                if (auto *sink = conn(id))
                    sink->set(conn(row[0]));
        for (const auto &row : deferred_connections)
        {
            auto *entry = conn(row[0]);
            auto *driver = conn(row[3]);
            if (driver && entry->peer != driver)
                entry->set(driver);
        }
        deferred_connections.clear();
    }

    // Restore the net designators and its ordered physical route bindings.
    // Called by load().
    // Each binding has a stable route ID and its own owner.
    void readNet(const Json::Value &row)
    {
        auto &target = *net(row[0]);
        target.name = row[1].asString();
        for (const auto &i : row[2])
            target.designators.push_back(i.asInt());
        for (const auto &i : row[3])
            target.void_designators.push_back(i.asInt());
        target.void_net = row[4].asBool();
        target.route_protected = row[5].asBool();
        target.pnr_preserved = row[6].asBool();
        target.distributed_source = row[7].asBool();
        target.distributed_one = row[8].asBool();
        target.src_port.set(port(row[9]));
        target.dst_port.set(port(row[10]));
        for (const auto &b : row[11])
            target.appendRouteBinding({inst(b[0]), b[1].asUInt64(), inst(b[2]), inst(b[3]),
                 b[4].asString(), b[5].asString(), b[6].asString(), b[7].asUInt64()});
    }

    // Read one shareable sparse Crossbar matrix in its original traversal order.
    // Called by load().
    // Each numeric key restores a separate adjacency row.
    void maskTable(const Json::Value &row)
    {
        require(mask_tables.size() == row[0].asUInt(),"unordered capture mask IDs");
        auto &table = mask_tables.emplace_back();
        if (row[2].empty())
            return;
        auto &lookup = table.values.write();
        lookup.rehash(row[1].asUInt());
        for (auto at = row[2].end();at != row[2].begin();)
        {
            const auto &entry = *--at;
            lookup[entry[0].asUInt()].nodes = mask(entry[1]);
        }
    }

    // Restore a numeric Crossbar type and derive its fast routing masks.
    // Called by load().
    // The named bank slots and resolved JUMPs occupy different node IDs.
    void crossbar(const Json::Value &row)
    {
        auto &cb = device.cb_types.at(row[0].asUInt());
        cb.type_id = row[0].asUInt();
        cb.base_type_id = row[1].asUInt();
        cb.size = row[2].asUInt();
        cb.name = "crossbar_"+std::to_string(cb.base_type_id);
        constexpr std::array tables{&CBType::local_src, &CBType::local_joint, &CBType::local_local,
             &CBType::dst_src, &CBType::dst_joint, &CBType::dst_local, &CBType::joint_src,
             &CBType::joint_joint, &CBType::joint_local, &CBType::src_joint};
        for (size_t t = 0;t < tables.size();++t)
            cb.*tables[t] = mask_tables.at(row[3][Json::ArrayIndex(t)].asUInt());
        for (const auto &node : row[4])
            cb.rememberNodeName(CBNodeNameType(node[0].asInt()), node[1].asInt(),
                   std::format("node_{}_{}", node[0].asInt(), node[1].asInt()));
        for (const auto &j : row[5])
            cb.dst_by_src[j[0].asInt()].emplace_back(coord(j[1]), j[2].asUInt(), j[3].asUInt(),
                   InternedString{}, j[4].asBool());
        for (const auto &l : row[6])
            cb.local_by_local[l[0].asInt()].emplace_back(coord(l[1]), l[2].asUInt(),
                   CBNodeNameType(l[3].asInt()), mask(l[4]));
        for (const auto &s : row[7])
            cb.src_priority_deltas[s[0].asInt()].push_back(coord(s, 1));
        cb.local_input_nodes = mask(row[8]);
        cb.local_output_nodes = mask(row[9]);
        cb.constant_one_nodes = mask(row[12]);
        cb.constant_zero_nodes = mask(row[13]);
        cb.rebuildOutgoingSrcs();
        cb.valid_src_nodes = mask(row[10]);
        cb.valid_dst_nodes = mask(row[11]);
    }

    // Read the saved entries of a fixed-size position or blocker array.
    // Called by resource() and readTile().
    // Each array position is a separate placement resource.
    template <typename Array>
    static void readArray(Array &array, const Json::Value &row)
    {
        require(array.size() == row.size(),"invalid checkpoint array size");
        for (Json::ArrayIndex j = 0;j < row.size();++j)
            array.at(j) = row[j].asUInt();
    }

    // Restore logical site and BEL port descriptors.
    // Called by resource().
    // Each pin has its own port and direction.
    static void readPins(std::vector<Pin> &pins, const Json::Value &rows)
    {
        for (const auto &pin : rows)
            pins.push_back({.port = pin[0].asString(), .site_pos = pin[1].asInt(), .direction = Pin::Direction(pin[2].asInt())});
    }

    // Restore the resource pin maps and legal element positions.
    // Called by load().
    // Each port and element owns a separate placement mapping.
    void resource(const Json::Value &row)
    {
        auto &type = device.tile_types.at(row[0].asUInt());
        type.name = resourceName(row[0].asInt());
        type.type = row[1].asInt();
        for (const auto &e : row[2])
        {
            auto &element = type.elements.emplace_back();
            element.name = "element_"+std::to_string(type.elements.size()-1);
            element.type = ElementType(e[0].asInt());
            element.bitmap_pos = e[1].asUInt();
            readArray(element.left_blockers, e[2]); readArray(element.right_blockers, e[3]);
            element.elements_to_left = e[4].asInt();
            element.clock_group = e[5].asInt();
            element.clock_port = e[6].asString();
        }
        for (const auto &s : row[3])
        {
            auto &site = type.sites.emplace_back();
            site.name = "site_"+std::to_string(type.sites.size()-1);
            site.pos = s[0].asInt();
            readPins(site.pins, s[1]);
            for (const auto &b : s[2])
            {
                auto &bel = site.bels.emplace_back();
                bel.type = b[0].asString();
                bel.pos = b[1].asInt();
                readPins(bel.pins, b[2]);
            }
        }
        for (const auto &d : row[4])
            type.pin_map.nodes[{d[0].asString(), d[1].asString(), d[2].asInt()}] = mask(d[3]);
        for (const auto &d : row[5]) type.pin_map.input_nodes[d[0].asInt()] = mask(d[1]);
        for (const auto &d : row[6]) type.pin_map.output_nodes[d[0].asInt()] = mask(d[1]);
        for (const auto &a : row[7])
            for (const auto &s : a[2])
                type.pin_map.resource_pin_aliases[{uint8_t(a[0].asUInt()), a[1].asInt()}].push_back(s.asString());
        for (const auto &a : row[8])
            type.pin_map.resource_pin_names[{uint8_t(a[0].asUInt()), a[1].asInt()}] = a[2].asString();
        for (const auto &e : row[9])
            type.pin_map.endpoint_route_refs[{uint8_t(e[0].asUInt()), e[1].asInt(), e[2].asInt()}]
                .push_back({e[3].asString(), coord(e[4])});
    }

    // Restore one Tile, its packed state, and live numeric Crossbar occupancy.
    // Called by load().
    // The reservations identify individual drivers and bindings.
    void readTile(const Json::Value &row)
    {
        auto at = coord(row[0]);
        auto &t = *device.getTile(at.x, at.y);
        t.coord = at;
        t.cb_coord = coord(row[1]);
        t.name = coord(row[2]);
        t.full_name = std::format("tile_{}_{}", at.x, at.y);
        t.type = decltype(t.type)(row[3].asInt());
        if (row[4].asInt() >= 0) t.tile_type = &device.tile_types.at(row[4].asUInt());
        if (row[5].asInt() >= 0) t.cb_type = t.cb.type = &device.cb_types.at(row[5].asUInt());
        t.sparse = row[6].asBool();
        t.packing_input_limit = row[7].asUInt();
        t.elements_initialized = row[8].asBool();
        readArray(t.elements_pos, row[9]); readArray(t.elements_free, row[10]);
        if (t.tile_type)
            for (const auto &e : t.tile_type->elements)
                for (unsigned j = 0;j < ELEMENT_BITMAP_BITS;++j)
                {
                    t.elements_left[e.type][j] |= e.left_blockers[j];
                    t.elements_right[e.type][j] |= e.right_blockers[j];
                }
        t.input_joint_reservations_initialized = row[11].asBool();
        for (const auto &a : row[12]) t.input_local_reservations.emplace(a[0].asInt(), conn(a[1]));
        for (const auto &a : row[13]) t.input_joint_reservations.emplace_back(conn(a[0]), mask(a[1]));
        for (const auto &a : row[14]) t.packing_input_drivers.push_back(conn(a));
        for (const auto &a : row[15]) t.mandatory_input_joints.emplace(a[0].asInt(), mask(a[1]));
        for (const auto &a : row[16]) if (auto *n = net(a)) t.addRoutedNet(n);
        for (const auto &a : row[17]) t.routed_bindings.push_back({net(a[0]), a[1].asUInt64(), a[2].asUInt(), a[3].asUInt()});
        t.routed_bindings_authoritative = row[18].asBool();
        for (const auto &a : row[19]) t.attached_resource_tiles.push_back(tile(a));
        t.incoming_dst_nodes = mask(row[20]);
        t.pin_state.leased_nodes = mask(row[21]);
        t.cb.local_busy.nodes = mask(row[22]); t.cb.joint_busy.nodes = mask(row[23]);
        t.cb.src_busy.nodes = mask(row[24]); t.cb.dst_busy.nodes = mask(row[25]);
        t.cb.src_deadend.nodes = mask(row[26]); t.cb.dst_deadend.nodes = mask(row[27]);
        t.cb.joint_dst_deadend.nodes = mask(row[28]); t.last_route_net = net(row[29]); t.route_visits = row[30].asUInt();
    }

    // Decode a pending route task and its retained search stack.
    // Called by load() for the trigger and pending tasks.
    // Each stack level retains a different incoming fragment.
    RouteDesign::RouteTask task(const Json::Value &row)
    {
        RouteDesign::RouteTask result;
        result.from = inst(row[0]);
        result.to = inst(row[1]);
        result.net = net(row[2]);
        result.from_port = row[3].asString();
        result.to_port = row[4].asString();
        result.net_name = row[5].asString();
        result.attempt = row[6].asUInt64();
        result.fanout_branch_attempt = row[7].asUInt64();
        result.fanout_branch_offset = row[8].asUInt64();
        result.fanout = row[9].asBool();
        result.distributed_one = row[10].asBool();
        result.no_progress_passes = row[11].asUInt64();
        result.endpoints_prepared = row[12].asBool();
        result.remove_after_pass = row[13].asBool();
        result.failure_coord = coord(row[14]);
        result.failure_node_type = CBNodeNameType(row[15].asInt());
        result.failure_node = row[16].asInt();
        result.search.target = coord(row[17]);
        result.search.target_pos = row[18].asInt();
        for (const auto &l : row[19])
            result.search.levels.push_back({{coord(l[0]), coord(l[1]), l[2].asInt(), l[3].asInt(),
                   l[4].asInt(), l[5].asInt(), l[6].asInt()}, mask(l[7])});
        return result;
    }

    // Rebuild a router source key from the restored physical instance.
    // Called by load() for source indexes and retargets.
    std::string sourceKey(const Json::Value &row) const
    {
        const auto *owner = inst(row[0]);
        return owner ? std::format("{}:{}", reinterpret_cast<uintptr_t>(owner), row[1].asString())
                     : std::string{};
    }

    // Restore the device and design from streamed records in dependency order.
    // Called by case888() before starting the routing benchmark.
    void load(const std::filesystem::path &path)
    {
        gzFile input = gzopen(path.string().c_str(), "rb");
        require(input, "cannot open the compressed Moving checkpoint");
        const on_return close([&] { gzclose(input); });
        auto &router = tech.route;
        const std::array queues{&router.route_todo, &router.pending_route_todo, &router.fanout_route_todo,
                              &router.moving_destination_todo, &router.moving_deferred_todo};
        std::vector<Json::Value> local_order;
        Json::CharReaderBuilder builder;
        std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
        bool connected = false, finished = false;
        size_t decoded = 0;
        std::array<char, 16384> buffer;
        std::string line;
        while (gzgets(input, buffer.data(), static_cast<int>(buffer.size())))
        {
            line.append(buffer.data());
            if (line.back() != '\n' && !gzeof(input))
                continue;
            Json::Value entry;
            std::string error;
            if (!reader->parse(line.data(), line.data() + line.size(), &entry, &error))
                throw std::runtime_error(error);
            line.clear();
            const auto key = entry[0].asString();
            const auto &row = entry[1];
            if (key == "version") require(row.asInt() == 2, "unknown Moving checkpoint version");
            else if (key == "grid") grid(row);
            else if (key == "port") readPort(row);
            else if (key == "conn") deferred_connections.push_back(row);
            else if (key == "inst") instance(row);
            else if (key == "net")
            {
                if (!connected) { connect(); connected = true; }
                readNet(row);
            }
            else if (key == "maskmap") maskTable(row);
            else if (key == "crossbar") crossbar(row);
            else if (key == "resource") resource(row);
            else if (key == "tile") readTile(row);
            else if (key == "localorder") local_order.push_back(row);
            else if (key == "trigger") trigger = task(row);
            else if (key == "queue")
                for (auto *q = queues.at(next_queue++); const auto &record : row)
                    q->push_back(task(record));
            else if (key == "source_nets")
            {
                auto &nets = router.source_route_nets[sourceKey(row[0])];
                for (const auto &id : row[1]) if (auto *n = net(id)) nets.push_back(n);
            }
            else if (key == "retarget")
                router.source_endpoint_retargets.emplace(sourceKey(row[0]), std::pair{inst(row[1]), row[2].asString()});
            else if (key == "source_mark") router.source_route_marks.insert(sourceKey(row));
            else if (key == "tried")
            {
                auto &positions = router.move_tried_placements[reinterpret_cast<uintptr_t>(inst(row[0]))];
                for (const auto &value : row[1]) positions.push_back(value.asUInt64());
            }
            else if (key == "source_offset")
                router.moving_source_probe_offsets.emplace(reinterpret_cast<uintptr_t>(inst(row[0])), row[1].asUInt64());
            else if (key == "failed_scans")
                router.move_failed_scans.emplace(reinterpret_cast<uintptr_t>(inst(row[0])), row[1].asInt());
            else if (key == "finished_inst") router.move_finished_insts.insert(reinterpret_cast<uintptr_t>(inst(row)));
            else if (key == "held") router.moving_input_cells.insert(inst(row));
            else if (key == "router")
            {
                router.fpga_width = row[0].asInt();
                router.fpga_height = row[1].asInt();
                router.iteration_limit = row[2].asInt();
                router.move_attempt_limit = row[3].asInt();
                router.route_iteration_budget = row[4].asInt();
                router.route_recursion_budget = row[5].asInt();
                router.route_suffix_depth_limit = row[6].asInt();
                router.fanout_stage = row[7].asBool();
                router.fanout_preemption_enabled = row[8].asBool();
                router.route_preemption_enabled = row[9].asBool();
                router.moving_trunks_stage = row[10].asBool();
                router.moving_stage = row[11].asBool();
                router.moving_focus_inst = inst(row[12]);
                router.route_progress_stage = row[13].asUInt64();
                router.route_progress_stage_name = row[14].asString();
                router.complete_routes_only = row[15].asBool();
            }
            else if (key == "expected_routes") expected_routes = row;
            else if (key == "expected_positions") expected_positions = row;
            else if (key == "end") { finished = true; break; }
            else throw std::runtime_error("unknown checkpoint entry " + key);
            ++decoded;
        }
        require(finished, "checkpoint ended early");
        require(decoded > 0, "Moving checkpoint has no state records");
        device.populateReverseRoutingTopology();
        for (const auto &row : local_order)
        {
            auto &sources = device.incoming_local_sources[{row[0].asInt(), row[1].asInt(), CBNodeNameType(row[2].asInt()), row[3].asInt()}];
            sources.clear();
            for (const auto &s : row[4])
                sources.push_back({tile(s[0]), s[1].asInt()});
        }
    }
};

using RouteKey = std::array<std::string, 5>;

struct RouteCompletion
{
    RouteKey key;
    size_t fragments;
};

struct RoutingCall
{
    RouteKey key;
    size_t first_child_completion;
    bool initially_complete;
};

struct CellSite
{
    Coord coordinate;
    int position;
    bool placed;

    bool operator==(const CellSite &) const = default;
};

struct EndOfCapturedMoving {};

// Read the current route of a task at scope entry or exit.
// Called by the observation callback in case888().
const std::vector<Wire> *boundRoute(const RouteDesign::RouteTask &task)
{
    return pnr::findBoundRoute(task.net, task.from, task.to,
                                        task.from_port, task.to_port, task.net_name);
}

// Capture the exact physical endpoints of a routing call as they enter Moving.
// Called by the observation callback in case888().
RouteKey routeKey(const RouteDesign::RouteTask &task, std::string_view operation)
{
    const auto name = [](rtl::Inst *instance)
    { return instance ? instance->makeName(FULL_NAME_LIMIT) : std::string{}; };
    return {std::string(operation), name(task.from), task.from_port,
            name(task.to), task.to_port};
}

// Check the restored run against all recorded placements and route completions.
// Called by case888() after the last completion in the original Moving prefix.
size_t verifyMovingPrefix(const Checkpoint &checkpoint,
                          const std::vector<RouteCompletion> &completions,
                          const std::vector<CellSite> &original_sites)
{
    require(checkpoint.expected_routes.size() == 44 && completions.size() == 44,
            std::format("expected 44 completed route attempts, got {}", completions.size()));
    size_t fragments = 0;
    for (Json::ArrayIndex i = 0; i < completions.size(); ++i)
    {
        const auto &expected = checkpoint.expected_routes[i];
        const auto &actual = completions[i];
        for (Json::ArrayIndex field = 0; field < actual.key.size(); ++field)
            require(actual.key[field] == expected[field].asString(),
                    std::format("route attempt {} differs from the capture at {}", i + 1,
                                actual.key[1]));
        require(actual.fragments == expected[5].asUInt(),
                std::format("{} → {} finished with {} fragments, expected {}", actual.key[1],
                            actual.key[3], actual.fragments, expected[5].asUInt()));
        fragments += actual.fragments;
    }

    size_t checked = 0;
    require(checkpoint.expected_positions.size() == 17, "expected 17 moved cells");
    for (size_t i = 0; i < checkpoint.insts.size(); ++i)
    {
        auto *cell = checkpoint.insts[i];
        const CellSite current{cell->coord, cell->pos, cell->tile.peer != nullptr};
        if (current == original_sites[i])
            continue;
        const auto name = cell->makeName(FULL_NAME_LIMIT);
        require(checkpoint.expected_positions.isMember(name),
                std::format("unexpected moved cell {}", name));
        const auto &site = checkpoint.expected_positions[name];
        require(cell->tile.peer && cell->coord == coord(site) && cell->pos == site[2].asInt(),
                std::format("{} did not move to its captured site", name));
        ++checked;
    }
    require(checked == 17, "some captured moved cells were missing");
    return fragments;
}

} // namespace

void case888()
{
    Checkpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    std::vector<CellSite> original_sites;
    original_sites.reserve(checkpoint.insts.size());
    for (const auto *cell : checkpoint.insts)
        original_sites.push_back({cell->coord, cell->pos, cell->tile.peer != nullptr});
    std::vector<RoutingCall> calls;
    std::vector<RouteCompletion> completions;
    calls.reserve(16);
    completions.reserve(44);
    bool cutoff = false;
    auto stopped_wall = std::chrono::steady_clock::time_point{};
    std::clock_t stopped_cpu = 0;
    const auto observe = [&](const RouteDesign::RouteTask &task,
                              std::string_view operation, bool entering)
    {
        if (cutoff)
            return;
        if (entering)
        {
            auto key = routeKey(task, operation);
            if (operation == "driverMoving" && key[1].ends_with("$29510") &&
                key[2] == "O" && key[3].ends_with("$29509") && key[4] == "I5")
            {
                cutoff = true;
                require(!checkpoint.tech.route.routeStageSearchCancelled(),
                        "Moving was cancelled before reaching the captured boundary");
                stopped_wall = std::chrono::steady_clock::now();
                stopped_cpu = std::clock();
                throw EndOfCapturedMoving{};
            }
            const auto *route = boundRoute(task);
            calls.push_back({std::move(key), completions.size(), route && isRouteComplete(*route)});
            return;
        }
        auto frame = std::move(calls.back());
        calls.pop_back();
        if (frame.initially_complete)
            return;
        const auto *route = boundRoute(task);
        if (!route || !isRouteComplete(*route))
            return;
        const auto same_binding = [&](const RouteCompletion &child)
        {
            return std::equal(frame.key.begin() + 1, frame.key.end(), child.key.begin() + 1) &&
                   child.fragments == route->size();
        };
        // A wrapper and its child can both return the same completed route.
        if (!std::ranges::any_of(std::span(completions).subspan(frame.first_child_completion),
                                 same_binding))
            completions.push_back({std::move(frame.key), route->size()});
    };
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    // The fixture enters Moving directly, so initialize its stage timers with
    // the same defaults as routeDesign(). The production move starts the
    // connection timer and each nested search starts its own timer.
    auto &router = checkpoint.tech.route;
    router.resetRouteProgressWatchdog(router.route_progress_stage, router.route_progress_stage_name,
        std::max<size_t>(1, router.movingFanoutWatchdogRemainingTasks()), 60,
        pnr::RouteProgressWatchdog::default_low_progress_windows);
    const auto start_wall = std::chrono::steady_clock::now();
    router.route_stage_deadline = start_wall + std::chrono::minutes(10);
    router.route_stage_deadline_enabled = true;
    const auto start_cpu = std::clock();
    size_t fragments = 0;
    try
    {
        std::string reason;
        router.moveUnfinishedCell(checkpoint.trigger, nullptr, &checkpoint.trigger, &reason);
        require(false, std::format("Moving returned before the captured boundary: {}", reason));
    }
    catch (const EndOfCapturedMoving &)
    {
        fragments = verifyMovingPrefix(checkpoint, completions, original_sites);
    }

    std::cout << std::format(
        "44 completed routes, {} fragments, 17 relocated cells, cpu_ms={:.3f} wall_ms={:.3f}\n",
        fragments, 1000.0 * (stopped_cpu - start_cpu) / CLOCKS_PER_SEC,
        std::chrono::duration<double, std::milli>(stopped_wall - start_wall).count());
}
// Replay the original Example 1 move and stop before the first unfinished driver search.
// Called by runRoutingEngineRegression() for 8.88_moving_replays_44_routes.

} // namespace routing_engines
