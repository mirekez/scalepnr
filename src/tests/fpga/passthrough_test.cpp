#include "Device.h"
#include "Tile.h"
#include "Wire.h"
#include "RegBunch.h"
#include "Timings.h"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace {

void require(bool condition, const std::string& message)
{
    if (!condition) {
        std::cerr << "passthrough_test failed: " << message << "\n";
        std::exit(1);
    }
}

constexpr uint16_t bit16(int bit)
{
    return static_cast<uint16_t>(1u << bit);
}

fpga::Element makeElement(const std::string& name, fpga::ElementType type, int bit)
{
    fpga::Element element;
    element.name = name;
    element.type = type;
    element.bitmap_pos = static_cast<uint16_t>(bit);
    element.elements_to_left = static_cast<int>(type);
    return element;
}

void connectElements(fpga::TileType& tile_type, fpga::ElementType left_type, int left_bit,
                     fpga::ElementType right_type, int right_bit)
{
    for (fpga::Element& element : tile_type.elements) {
        if (element.type == left_type && element.bitmap_pos == left_bit) {
            element.right_blockers[right_bit] |= bit16(left_bit);
        }
        if (element.type == right_type && element.bitmap_pos == right_bit) {
            element.left_blockers[left_bit] |= bit16(right_bit);
        }
    }
}

fpga::TileType makePassthroughTileType()
{
    fpga::TileType tile_type{"PASSTHROUGH_TEST", 1, 0};
    tile_type.sites.push_back(fpga::SiteModel{.name = "SITE0", .type = "LOGIC", .pos = 0});
    tile_type.elements.push_back(makeElement("LUT5", fpga::ELEMENT_LUT5, 0));
    tile_type.elements.push_back(makeElement("LUT5_1", fpga::ELEMENT_LUT5, 1));
    tile_type.elements.push_back(makeElement("LUT1", fpga::ELEMENT_LUT1, 0));
    tile_type.elements.push_back(makeElement("LUT1_1", fpga::ELEMENT_LUT1, 1));
    tile_type.elements.push_back(makeElement("MUXF7", fpga::ELEMENT_MUXF7, 0));
    tile_type.elements.push_back(makeElement("MUXF8", fpga::ELEMENT_MUXF8, 0));
    tile_type.elements.push_back(makeElement("FD", fpga::ELEMENT_FD, 0));
    connectElements(tile_type, fpga::ELEMENT_LUT5, 0, fpga::ELEMENT_LUT1, 0);
    connectElements(tile_type, fpga::ELEMENT_LUT1, 0, fpga::ELEMENT_MUXF7, 0);
    connectElements(tile_type, fpga::ELEMENT_LUT1, 1, fpga::ELEMENT_MUXF7, 0);
    connectElements(tile_type, fpga::ELEMENT_LUT5, 0, fpga::ELEMENT_MUXF7, 0);
    connectElements(tile_type, fpga::ELEMENT_LUT5, 1, fpga::ELEMENT_MUXF7, 0);
    connectElements(tile_type, fpga::ELEMENT_MUXF7, 0, fpga::ELEMENT_MUXF8, 0);
    connectElements(tile_type, fpga::ELEMENT_MUXF8, 0, fpga::ELEMENT_FD, 0);
    return tile_type;
}

int posFor(fpga::ElementType type)
{
    switch (type) {
    case fpga::ELEMENT_FD: return 0;
    case fpga::ELEMENT_LUT5:
    case fpga::ELEMENT_LUT1: return 3;
    case fpga::ELEMENT_MUXF7:
    case fpga::ELEMENT_MUXF8: return 1;
    default: return 0;
    }
}

struct Fixture
{
    Referable<rtl::Module> parent_module;
    Referable<rtl::Module> primitive_module;
    Referable<rtl::Cell> top_cell;
    Referable<rtl::Inst> top;
    std::vector<std::unique_ptr<Referable<rtl::Cell>>> cells;
    std::vector<std::unique_ptr<Referable<rtl::Inst>>> insts;
    int next_designator = 1;

    Fixture()
    {
        parent_module.name = "top_module";
        parent_module.is_blackbox = false;
        primitive_module.name = "primitive";
        primitive_module.is_blackbox = true;
        primitive_module.parent_ref.set(&parent_module);
        top_cell.name = "top";
        top_cell.type = "top";
        top_cell.module_ref.set(&parent_module);
        top.cell_ref.set(&top_cell);
    }

    Referable<rtl::Cell>* makeCell(const std::string& name, const std::string& type,
                                   const std::vector<std::pair<std::string, int>>& ports)
    {
        auto cell = std::make_unique<Referable<rtl::Cell>>();
        cell->name = name;
        cell->type = type;
        cell->module_ref.set(&primitive_module);
        for (const auto& [port_name, port_type] : ports) {
            rtl::Port port;
            port.name = port_name;
            port.type = static_cast<decltype(port.type)>(port_type);
            cell->ports.emplace_back(std::move(port));
        }
        Referable<rtl::Cell>* raw = cell.get();
        cells.push_back(std::move(cell));
        return raw;
    }

    Referable<rtl::Inst>* makeInst(const std::string& name, const std::string& type,
                                   const std::vector<std::pair<std::string, int>>& ports)
    {
        auto inst = std::make_unique<Referable<rtl::Inst>>();
        inst->cell_ref.set(makeCell(name + "_cell", type, ports));
        inst->parent_ref.set(&top);
        inst->pos = -1;
        for (auto& port : inst->cell_ref->ports) {
            auto& conn = inst->conns.emplace_back();
            conn.port_ref.set(&port);
            conn.inst_ref.set(inst.get());
        }
        Referable<rtl::Inst>* raw = inst.get();
        insts.push_back(std::move(inst));
        return raw;
    }

    rtl::Conn* conn(Referable<rtl::Inst>* inst, const std::string& port_name)
    {
        for (auto& conn_ref : inst->conns) {
            if (conn_ref.port_ref.peer && conn_ref.port_ref->name == port_name) {
                return &conn_ref;
            }
        }
        return nullptr;
    }

    rtl::Net* connect(Referable<rtl::Inst>* driver, const std::string& driver_port,
                      Referable<rtl::Inst>* sink, const std::string& sink_port)
    {
        rtl::Conn* out = conn(driver, driver_port);
        rtl::Conn* in = conn(sink, sink_port);
        require(out && in, "connection references missing ports");
        int designator = next_designator++;
        out->port_ref->designator = designator;
        in->port_ref->designator = designator;
        in->set(&rtl::Conn::fromBase(*out));
        auto& net = parent_module.nets.emplace_back();
        net.name = "n" + std::to_string(designator);
        net.designators.push_back(designator);
        return &net;
    }
};

std::vector<std::pair<std::string, int>> portsFor(fpga::ElementType type)
{
    if (type == fpga::ELEMENT_FD) {
        return {{"D", rtl::Port::PORT_IN}, {"Q", rtl::Port::PORT_OUT}};
    }
    return {{"I0", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}};
}

std::string typeName(fpga::ElementType type)
{
    switch (type) {
    case fpga::ELEMENT_LUT5: return "LUT5";
    case fpga::ELEMENT_LUT1: return "LUT1";
    case fpga::ELEMENT_MUXF7: return "MUXF7";
    case fpga::ELEMENT_MUXF8: return "MUXF8";
    case fpga::ELEMENT_FD: return "FDRE";
    default: return "CELL";
    }
}

void resetOneTileDevice(fpga::TileType& tile_type)
{
    fpga::Device& device = fpga::Device::current();
    device.tile_grid.clear();
    device.tile_grid.resize(1);
    device.size_width = 1;
    device.size_height = 1;
    fpga::Tile& tile = device.tile_grid.front();
    tile.coord = {0, 0};
    tile.name = {0, 0};
    tile.tile_type = &tile_type;
    tile.elements_initialized = false;
}

void source_passthrough_cases()
{
    for (fpga::ElementType type : {fpga::ELEMENT_LUT5, fpga::ELEMENT_LUT1, fpga::ELEMENT_MUXF7,
             fpga::ELEMENT_MUXF8, fpga::ELEMENT_FD}) {
        fpga::TileType tile_type = makePassthroughTileType();
        resetOneTileDevice(tile_type);
        fpga::Tile& tile = fpga::Device::current().tile_grid.front();
        Fixture fixture;
        fixture.parent_module.nets.reserve(32);

        auto* source = fixture.makeInst("source", typeName(type), portsFor(type));
        auto* sink = fixture.makeInst("sink", "FDRE", portsFor(fpga::ELEMENT_FD));
        source->pos = posFor(type);
        source->coord = tile.coord;
        tile.assign(source);
        rtl::Net* net = fixture.connect(source, type == fpga::ELEMENT_FD ? "Q" : "O", sink, "D");

        rtl::Inst* from = source;
        std::string from_port = type == fpga::ELEMENT_FD ? "Q" : "O";
        rtl::Inst* to = sink;
        std::string to_port = "D";
        bool changed = fpga::preparePassthroughRouteEndpoints(from, from_port, to, to_port, net);
        require(!sink->cell_ref->attributes.contains("scalepnr_passthrough"),
            "passthrough lookup tagged an ordinary sink as generated");
        bool expected = type != fpga::ELEMENT_MUXF8 && type != fpga::ELEMENT_FD;
        require(changed == expected, "unexpected source passthrough decision for " + typeName(type));
        if (expected) {
            require(from != source, "source passthrough did not replace route source for " + typeName(type));
            require(from->tile.peer == &tile, "source passthrough was not placed in source tile");
            require(net && !net->void_net, "source passthrough lost the routable net");
            bool has_void = std::any_of(fixture.parent_module.nets.begin(), fixture.parent_module.nets.end(),
                [](const rtl::Net& candidate) { return candidate.void_net; });
            require(has_void, "source passthrough did not create a void internal net");
        }
    }
}

void source_passthrough_rehomes_beside_unused_mux_input()
{
    auto type = makePassthroughTileType();
    std::erase_if(type.elements, [](const fpga::Element& element) {
        return element.type == fpga::ELEMENT_LUT1;
    });
    resetOneTileDevice(type);
    auto& device = fpga::Device::current();
    device.tile_grid.resize(2);
    device.size_width = 2;
    device.grid_spec.size = {2, 1};
    auto& original = device.tile_grid[0];
    auto& destination = device.tile_grid[1];
    destination.coord = destination.name = {1, 0};
    destination.tile_type = &type;
    Fixture fixture;
    fixture.parent_module.nets.reserve(16);
    auto* driver = fixture.makeInst("driver", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    auto* sink = fixture.makeInst("sink", "FDRE", portsFor(fpga::ELEMENT_FD));
    auto* independent = fixture.makeInst("independent", "LUT2", portsFor(fpga::ELEMENT_LUT5));
    require(original.tryAddAt(driver, 3) == 3, "could not place the real source");
    require(destination.tryAddAt(independent, 7) == 7, "could not occupy the independent LUT");

    rtl::Inst* from = driver;
    rtl::Inst* to = sink;
    rtl::Net* net = fixture.connect(driver, "O", sink, "D");
    rtl::Net* const external_net = net;
    std::string from_port = "O", to_port = "D";
    require(fpga::preparePassthroughRouteEndpoints(from, from_port, to, to_port, net) &&
                from != driver && from->tile.peer == &original &&
                from->cell_ref->type == "MUXF7" && (*from)["I1"] && !(*from)["I0"] &&
                net == external_net,
            "fixture did not insert a source endpoint on the lower mux input");

    const auto net_count = fixture.parent_module.nets.size();
    const auto check_unavailable_mux = [&](fpga::Tile& trial, int position) {
        // Load an intermediate placement directly, before validating its local link.
        driver->pos = position;
        driver->coord = trial.coord;
        trial.assign(driver);
        rtl::Inst* retry = driver;
        require(!fpga::preparePassthroughRouteEndpoints(retry, from_port, to, to_port, net),
                "endpoint preparation inserted a second MUXF7 ahead of the existing source mux");
        require(retry == driver && net == external_net && fixture.parent_module.nets.size() == net_count &&
                    (*from)["I1"]->follow() == (*driver)["O"] && (*driver)["O"]->route_endpoint == from,
                "the unavailable mux changed the original source endpoint or its signal");
        require(trial.unassign(driver), "could not release the trial LUT lane");
    };
    // Verify that an unavailable source mux cannot be replaced by another mux in the same column.
    // Called below with a remote mux and a detached mux on the opposite data lane.
    require(original.unassign(driver), "could not detach the source LUT");
    check_unavailable_mux(destination, 3);
    require(original.unassign(from), "could not detach the source mux");
    check_unavailable_mux(original, 7);
    require(destination.tryAddAt(driver, 3) == 3, "the real LUT placement should be legal");
    std::string reason;
    const bool rehomed = fpga::rehomeGeneratedPassthrough(*from, &reason);
    require(rehomed, "source mux could not rehome beside its unused input: " + reason);
    require(from->tile.peer == &destination && from->pos == 1 &&
                independent->tile.peer == &destination && independent->pos == 7 &&
                (*from)["I1"]->follow() == (*driver)["O"] &&
                (*sink)["D"]->follow() == (*from)["O"],
            "rehoming changed the independent LUT or source signal identity");
    require(destination.unassign(independent) && destination.tryAddAt(independent, 7) == 7,
            "an independent LUT should also pack after the mux is placed");
}
// Reject a duplicate mux on the wrong lane and rehome the original beside an independent LUT.
// Called by main() for fpga.passthrough_rehome_unused_mux_lane.

void source_passthrough_invalidates_sink_joint_reservations()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    fpga::CBType cb_type{"CACHE_ROUTE"};
    tile.cb_type = &cb_type;
    tile.cb.type = &cb_type;
    Fixture fixture;
    fixture.parent_module.nets.reserve(16);

    auto* source = fixture.makeInst(
        "cache_source", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    auto* sink = fixture.makeInst(
        "cache_sink", "FDRE", portsFor(fpga::ELEMENT_FD));
    source->pos = posFor(fpga::ELEMENT_LUT5);
    source->coord = tile.coord;
    tile.assign(source);
    sink->pos = posFor(fpga::ELEMENT_FD);
    sink->coord = tile.coord;
    tile.assign(sink);
    rtl::Net* net = fixture.connect(source, "O", sink, "D");
    rtl::Conn* original_driver = fixture.conn(source, "O");

    // Prime the driver-keyed cache before endpoint preparation rewires D to a
    // generated source passthrough, reproducing the stale self-reservation.
    tile.input_joint_reservations = {{original_driver, NodeMask{0, 1} << 26}};
    tile.input_joint_reservations_initialized = true;
    rtl::Inst* from = source;
    rtl::Inst* to = sink;
    std::string from_port = "O";
    std::string to_port = "D";
    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, net);

    // Every rewired sink must invalidate both the cached owner pointers and
    // their mandatory masks before terminal routing excludes reserved joints.
    require(changed && from != source,
        "source passthrough did not rewire the cached sink");
    require(!tile.input_joint_reservations_initialized
            && tile.input_joint_reservations.empty(),
        "source passthrough retained stale input-joint reservations");
    rtl::Conn* current_driver = fixture.conn(sink, "D")->follow();
    require(current_driver && current_driver->inst_ref.peer == from
            && current_driver->port_ref.peer
            && current_driver->port_ref->makeName() == from_port,
        "source passthrough did not become the sink's physical driver");
    tile.cb.type = nullptr;
    tile.cb_type = nullptr;
}

void source_passthrough_reuses_indexed_physical_endpoint()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(64);

    auto* source = fixture.makeInst(
        "indexed_source", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    source->pos = posFor(fpga::ELEMENT_LUT5);
    source->coord = tile.coord;
    tile.assign(source);
    std::vector<Referable<rtl::Inst>*> sinks;
    for (int index = 0; index < 512; ++index) {
        auto* sink = fixture.makeInst(
            "indexed_sink_" + std::to_string(index), "FDRE",
            portsFor(fpga::ELEMENT_FD));
        sinks.push_back(sink);
    }

    rtl::Net* route_net = fixture.connect(source, "O", sinks.front(), "D");
    rtl::Conn* source_out = fixture.conn(source, "O");
    int route_designator = source_out->port_ref->designator;
    for (size_t index = 1; index < sinks.size(); ++index) {
        rtl::Conn* sink_in = fixture.conn(sinks[index], "D");
        sink_in->port_ref->designator = route_designator;
        sink_in->set(&rtl::Conn::fromBase(*source_out));
    }
    sinks.front()->wires.emplace_back();
    fpga::Wire existing_fragment;
    existing_fragment.type = fpga::Wire::WIRE_CROSSBAR;
    existing_fragment.from = tile.coord;
    existing_fragment.to = tile.coord;
    sinks.front()->wires.back().push_back(existing_fragment);
    route_net->routes.push_back(rtl::NetRouteBinding{
        sinks.front(), 0, source, sinks.front(), "O", "D", "indexed_route"});

    rtl::Inst* first_from = source;
    rtl::Inst* first_to = sinks.front();
    std::string first_from_port = "O";
    std::string first_to_port = "D";
    rtl::Net* first_net = route_net;
    require(fpga::preparePassthroughRouteEndpoints(
                first_from, first_from_port, first_to, first_to_port, first_net),
        "first source endpoint preparation did not create a passthrough");
    require(source_out && source_out->route_endpoint == first_from,
        "source output did not retain its generated physical endpoint");
    rtl::Conn* endpoint_out = fixture.conn(
        static_cast<Referable<rtl::Inst>*>(first_from), first_from_port);
    require(endpoint_out && rtl::Conn::getSinks(*endpoint_out).size() == sinks.size(),
        "bulk source rewiring did not transfer every logical sink");
    require(rtl::Conn::getSinks(*source_out).size() == 1,
        "bulk source rewiring left ordinary sinks on the logical source");
    // Topology preparation must leave route ownership to the scheduler's indexed transaction.
    require(!sinks.front()->wires.front().empty(),
        "source endpoint preparation redundantly unrouted the complete logical net");

    rtl::Inst* second_from = source;
    rtl::Inst* second_to = sinks.back();
    std::string second_from_port = "O";
    std::string second_to_port = "D";
    rtl::Net* second_net = route_net;
    require(fpga::preparePassthroughRouteEndpoints(
                second_from, second_from_port, second_to, second_to_port, second_net),
        "repeated source endpoint preparation did not reuse the passthrough");
    // The second lookup must use the indexed endpoint rather than scan the high-fanout sink list.
    require(second_from == source_out->route_endpoint && second_from == first_from,
        "repeated source endpoint preparation selected a different physical endpoint");
}

void forced_fabric_output_keeps_the_original_route_endpoint()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(8);

    auto* source = fixture.makeInst("fabric_source", "LUT2", portsFor(fpga::ELEMENT_LUT5));
    auto* sink = fixture.makeInst("fabric_sink", "FDRE", portsFor(fpga::ELEMENT_FD));
    source->cell_ref->attributes["scalepnr_force_fabric_output"] = "1";
    source->pos = posFor(fpga::ELEMENT_LUT5);
    source->coord = tile.coord;
    tile.assign(source);
    rtl::Net* net = fixture.connect(source, "O", sink, "D");

    rtl::Inst* from = source;
    std::string from_port = "O";
    rtl::Inst* to = sink;
    std::string to_port = "D";
    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, net);

    // A source with a direct fabric mapping must retain its physical identity.
    require(!changed && from == source && from_port == "O",
        "forced fabric output was replaced by a source passthrough");
    // Endpoint preparation must not manufacture an internal net for this route.
    require(fixture.parent_module.nets.size() == 1 && !net->void_net,
        "forced fabric output created a passthrough void net");
}

void empty_passthrough_attribute_is_not_generated_endpoint()
{
    Fixture fixture;
    auto* ordinary = fixture.makeInst("ordinary", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    ordinary->cell_ref->attributes["scalepnr_passthrough"] = "";
    std::string reason;

    // Check: a stale empty attribute cannot make an ordinary cell participate
    // in generated-endpoint Moving rehome behavior.
    require(!fpga::rehomeGeneratedPassthrough(*ordinary, &reason)
            && reason == "instance is not a generated endpoint",
        "empty passthrough attribute classified an ordinary cell as generated");
}

void equal_neighbor_bits_do_not_alias_element_types()
{
    fpga::TileType tile_type{"TYPED_LINK_TEST", 1, 0};
    tile_type.sites.push_back(fpga::SiteModel{.name = "SITE0", .type = "LOGIC", .pos = 0});
    tile_type.elements.push_back(makeElement("LEFT_1", fpga::ELEMENT_LUT5, 1));
    tile_type.elements.push_back(makeElement("UNLINKED_0", fpga::ELEMENT_LUT1, 0));
    tile_type.elements.push_back(makeElement("LINKED_0", fpga::ELEMENT_MUXF7, 0));
    connectElements(tile_type, fpga::ELEMENT_LUT5, 1, fpga::ELEMENT_MUXF7, 0);
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(8);

    auto* source = fixture.makeInst("source", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    auto* sink = fixture.makeInst("sink", "FDRE", portsFor(fpga::ELEMENT_FD));
    source->pos = 7;
    source->coord = tile.coord;
    tile.assign(source);
    rtl::Net* net = fixture.connect(source, "O", sink, "D");
    rtl::Inst* from = source;
    rtl::Inst* to = sink;
    std::string from_port = "O";
    std::string to_port = "D";

    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, net);

    // Check: bit zero in an unrelated column cannot masquerade as the real
    // LUT5-to-MUXF7 link merely because both destination bits are numbered zero.
    bool uses_i0 = from && std::any_of(from->conns.begin(), from->conns.end(), [](const rtl::Conn& conn) {
        return conn.port_ref.peer && conn.port_ref.peer->name == "I0";
    });
    require(changed && from != source && from->cell_ref.peer
            && from->cell_ref->type == "MUXF7" && uses_i0,
        "equal neighbor bits aliased an unconnected element type");
}

void target_passthrough_cases()
{
    for (fpga::ElementType type : {fpga::ELEMENT_LUT5, fpga::ELEMENT_LUT1, fpga::ELEMENT_MUXF7,
             fpga::ELEMENT_MUXF8, fpga::ELEMENT_FD}) {
        fpga::TileType tile_type = makePassthroughTileType();
        resetOneTileDevice(tile_type);
        fpga::Tile& tile = fpga::Device::current().tile_grid.front();
        Fixture fixture;
        fixture.parent_module.nets.reserve(32);

        auto* driver = fixture.makeInst("driver", "LUT5", portsFor(fpga::ELEMENT_LUT5));
        auto* target = fixture.makeInst("target", typeName(type), portsFor(type));
        target->pos = posFor(type);
        target->coord = tile.coord;
        tile.assign(target);
        rtl::Net* net = fixture.connect(driver, "O", target, type == fpga::ELEMENT_FD ? "D" : "I0");

        rtl::Inst* from = driver;
        std::string from_port = "O";
        rtl::Inst* to = target;
        std::string to_port = type == fpga::ELEMENT_FD ? "D" : "I0";
        bool changed = fpga::preparePassthroughRouteEndpoints(from, from_port, to, to_port, net);
        bool expected = type != fpga::ELEMENT_LUT5 && type != fpga::ELEMENT_FD;
        require(changed == expected, "unexpected target passthrough decision for " + typeName(type));
        if (expected) {
            require(to != target, "target passthrough did not replace route target for " + typeName(type));
            require(to->tile.peer == &tile, "target passthrough was not placed in target tile");
            require(net && !net->void_net, "target passthrough lost the routable net");
            bool has_void = std::any_of(fixture.parent_module.nets.begin(), fixture.parent_module.nets.end(),
                [](const rtl::Net& candidate) { return candidate.void_net; });
            require(has_void, "target passthrough did not create a void internal net");
        }
    }
}

void protected_external_net_uses_target_passthrough()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(32);

    auto* driver = fixture.makeInst(
        "static_driver", "STATIC_ONE", {{"O", rtl::Port::PORT_OUT}});
    auto* target = fixture.makeInst(
        "packed_mux", "MUXF7", portsFor(fpga::ELEMENT_MUXF7));
    target->pos = posFor(fpga::ELEMENT_MUXF7);
    target->coord = tile.coord;
    tile.assign(target);

    rtl::Conn* output = fixture.conn(driver, "O");
    rtl::Conn* input = fixture.conn(target, "I0");
    require(output && input, "protected passthrough fixture has missing ports");
    output->port_ref->designator = -1;
    input->port_ref->designator = -1;
    input->set(&rtl::Conn::fromBase(*output));

    // This infrastructure route deliberately has no ordinary module-net entry.
    // Endpoint preparation must use the explicit protected route object.
    rtl::Net protected_net;
    protected_net.name = "STATIC_NET";
    protected_net.designators.push_back(7001);
    protected_net.route_protected = true;
    rtl::Net* net = &protected_net;
    rtl::Inst* from = driver;
    rtl::Inst* to = target;
    std::string from_port = "O";
    std::string to_port = "I0";

    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, net, false);

    require(changed && to != target,
        "protected external net did not receive a target passthrough");
    require(net == &protected_net,
        "target passthrough replaced the protected route owner");
    require(to->tile.peer == &tile,
        "protected target passthrough was not packed beside its sink");
    require(input->follow() != output,
        "packed internal connection was not separated from the fabric route");
}

void passthrough_rejects_unrelated_lut_overlay()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(32);

    auto* unrelated = fixture.makeInst("unrelated_lut", "LUT3", portsFor(fpga::ELEMENT_LUT5));
    auto* unrelated_driver = fixture.makeInst("unrelated_driver", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    // MUXF7 I0 uses the upper adjacent LUT lane; occupy that exact lane with
    // an unrelated input so a generated passthrough cannot overlay it.
    unrelated->pos = 4;
    unrelated->coord = tile.coord;
    tile.assign(unrelated);
    fixture.connect(unrelated_driver, "O", unrelated, "I0");

    auto* driver = fixture.makeInst("driver", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    auto* target = fixture.makeInst("target_mux", "MUXF7", portsFor(fpga::ELEMENT_MUXF7));
    target->pos = posFor(fpga::ELEMENT_MUXF7);
    target->coord = tile.coord;
    tile.assign(target);
    rtl::Net* net = fixture.connect(driver, "O", target, "I0");

    rtl::Inst* from = driver;
    std::string from_port = "O";
    rtl::Inst* to = target;
    std::string to_port = "I0";
    bool changed = fpga::preparePassthroughRouteEndpoints(from, from_port, to, to_port, net);

    require(!changed, "unconnected LUT1 passthrough overlaid an unrelated LUT input");
    require(to == target, "target was replaced after rejected passthrough overlay");
}

void distributed_target_defers_and_rehomes_blocked_passthrough()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(32);

    auto* blocker = fixture.makeInst("blocker", "LUT3", portsFor(fpga::ELEMENT_LUT5));
    auto* blocker_driver = fixture.makeInst("blocker_driver", "LUT5", portsFor(fpga::ELEMENT_LUT5));
    blocker->pos = 3;
    blocker->coord = tile.coord;
    tile.assign(blocker);
    fixture.connect(blocker_driver, "O", blocker, "I0");

    auto* driver = fixture.makeInst("distributed_driver", "LUT2", portsFor(fpga::ELEMENT_LUT5));
    auto* data = fixture.makeInst("packed_data", "LUT6", portsFor(fpga::ELEMENT_LUT5));
    auto* target = fixture.makeInst("packed_mux", "MUXF7",
        {{"I0", rtl::Port::PORT_IN}, {"I1", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    data->pos = 7;
    data->coord = tile.coord;
    tile.assign(data);
    target->pos = posFor(fpga::ELEMENT_MUXF7);
    target->coord = tile.coord;
    tile.assign(target);
    fixture.connect(data, "O", target, "I0");
    rtl::Net* net = fixture.connect(driver, "O", target, "I1");
    net->distributed_source = true;
    net->route_protected = true;

    rtl::Inst* from = driver;
    rtl::Inst* to = target;
    std::string from_port = "O";
    std::string to_port = "I1";
    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, net, false);

    // A distributed route keeps its required physical predecessor identity
    // even when the endpoint's current packed lane cannot host it.
    require(changed && to != target && to->tile.peer == nullptr,
        "blocked distributed target did not retain an unplaced passthrough");
    require(to->cell_ref.peer
            && to->cell_ref->attributes["scalepnr_passthrough"] == "target",
        "deferred distributed endpoint lost its target-passthrough identity");
    require(net->distributed_source && net->route_protected,
        "deferred endpoint changed distributed route ownership");

    // Moving must be able to repack the real sink while the generated target
    // remains unplaced; that pending input is temporarily fabric-facing.
    require(tile.unassign(blocker), "failed to release deferred predecessor lane");
    int target_pos = target->pos;
    require(tile.unassign(target), "failed to detach distributed target anchor");
    require(tile.unassign(data), "failed to detach the real MUX predecessor");
    require(tile.tryAddAt(data, 7) >= 0,
        "real MUX predecessor could not repack into its dedicated input lane");
    require(tile.tryAddAt(target, target_pos) >= 0,
        "real target chain did not reserve the deferred endpoint lane");

    // Once Moving provides a compatible lane, the same generated endpoint is
    // rehomed beside its real sink rather than being regenerated or bypassed.
    std::string reason;
    require(fpga::rehomeGeneratedPassthrough(*to, &reason),
        "deferred distributed target did not rehome: " + reason);
    require(to->tile.peer == &tile,
        "rehomed distributed target was not assigned beside its sink");
}

void distributed_target_defers_when_all_predecessors_are_busy()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(32);

    auto* driver = fixture.makeInst(
        "distributed_driver", "LUT2", portsFor(fpga::ELEMENT_LUT5));
    auto* target = fixture.makeInst("packed_mux", "MUXF7",
        {{"I0", rtl::Port::PORT_IN}, {"I1", rtl::Port::PORT_IN},
         {"O", rtl::Port::PORT_OUT}});
    target->pos = posFor(fpga::ELEMENT_MUXF7);
    target->coord = tile.coord;
    tile.assign(target);
    rtl::Net* net = fixture.connect(driver, "O", target, "I1");
    net->distributed_source = true;
    net->route_protected = true;

    // Initialize copied element masks, then emulate a packed tile in which
    // every structurally compatible predecessor endpoint is currently leased.
    (void)tile.candidatePositions(target);
    tile.pin_state.leased_nodes = ~NodeMask{};

    rtl::Inst* from = driver;
    rtl::Inst* to = target;
    std::string from_port = "O";
    std::string to_port = "I1";
    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, net, false);

    // The protected route must target a predecessor instead of the non-fabric
    // MUX input; Moving can relocate/rehome that endpoint when routing is busy.
    require(changed && to != target,
        "all-busy distributed input lost its predecessor endpoint");
    require(to->cell_ref.peer
            && to->cell_ref->attributes["scalepnr_passthrough"] == "target",
        "all-busy distributed input did not retain passthrough identity");
}

void distributed_mux_input_uses_the_free_predecessor_lane()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();
    Fixture fixture;
    fixture.parent_module.nets.reserve(32);

    auto* constant = fixture.makeInst("constant", "LUT2", portsFor(fpga::ELEMENT_LUT5));
    auto* data = fixture.makeInst("data", "LUT6", portsFor(fpga::ELEMENT_LUT5));
    auto* target = fixture.makeInst("target_mux", "MUXF7",
        {{"I0", rtl::Port::PORT_IN}, {"I1", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    auto* wide_mux = fixture.makeInst("wide_mux", "MUXF8",
        {{"I0", rtl::Port::PORT_IN}, {"I1", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    auto* output_sink = fixture.makeInst("output_sink", "FDRE", portsFor(fpga::ELEMENT_FD));
    fixture.connect(data, "O", target, "I0");
    rtl::Net* constant_net = fixture.connect(constant, "O", target, "I1");
    fixture.connect(target, "O", wide_mux, "I1");
    fixture.connect(wide_mux, "O", output_sink, "D");
    constant_net->distributed_source = true;
    constant_net->route_protected = true;

    // I0 consumes predecessor lane 1; I1 must retain the distinct free lane 0.
    data->pos = 7;
    data->coord = tile.coord;
    tile.assign(data);
    target->pos = 1;
    target->coord = tile.coord;
    tile.assign(target);
    wide_mux->pos = 1;
    wide_mux->coord = tile.coord;
    tile.assign(wide_mux);

    rtl::Inst* from = constant;
    rtl::Inst* to = target;
    std::string from_port = "O";
    std::string to_port = "I1";
    bool changed = fpga::preparePassthroughRouteEndpoints(
        from, from_port, to, to_port, constant_net, false);

    // Endpoint preparation must consume the free I1 predecessor immediately;
    // deferral would make Moving search for a lane that is already available.
    require(changed && to != target, "distributed MUX input did not create a predecessor endpoint");
    require(to->tile.peer == &tile, "distributed MUX input ignored its free predecessor lane");
    require(to->pos == 3, "distributed MUX I1 endpoint used the wrong predecessor lane");
}

void mux_inputs_use_distinct_lanes()
{
    fpga::TileType tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    fpga::Tile& tile = fpga::Device::current().tile_grid.front();

    NodeMask f7_i0 = tile.getPinNodes("MUXF7", "I0", posFor(fpga::ELEMENT_MUXF7));
    NodeMask f7_i1 = tile.getPinNodes("MUXF7", "I1", posFor(fpga::ELEMENT_MUXF7));
    require(f7_i0 != NodeMask{} && f7_i1 != NodeMask{}, "MUXF7 input locals were not modeled");
    require((f7_i0 & f7_i1) == NodeMask{}, "MUXF7 I0 and I1 alias the same input local");

    NodeMask f8_i0 = tile.getPinNodes("MUXF8", "I0", posFor(fpga::ELEMENT_MUXF8));
    NodeMask f8_i1 = tile.getPinNodes("MUXF8", "I1", posFor(fpga::ELEMENT_MUXF8));
    require(f8_i0 != NodeMask{} && f8_i1 != NodeMask{}, "MUXF8 input locals were not modeled");
    require((f8_i0 & f8_i1) == NodeMask{}, "MUXF8 I0 and I1 alias the same input local");
}

// A distributed route has a generated positive net ID, but its logical source
// remains a global constant shared by later incremental placement chunks.
void distributed_passthrough_preserves_global_control(bool one, bool blocked)
{
    auto tile_type = makePassthroughTileType();
    resetOneTileDevice(tile_type);
    auto& device = fpga::Device::current();
    device.tile_grid.resize(2);
    device.size_width = 2;
    device.grid_spec.size = {2, 1};
    auto& tile = device.tile_grid[0];
    Fixture fixture;
    fixture.parent_module.nets.reserve(32);
    Referable<rtl::Port> global_port;
    global_port.name = "logical_level";
    global_port.type = rtl::Port::PORT_OUT;
    global_port.is_global = true;
    global_port.designator = one ? -2 : -1;
    Referable<rtl::Conn> global;
    global.port_ref.set(&global_port);

    auto* physical = fixture.makeInst("physical_level", "SOURCE", {{"O", rtl::Port::PORT_OUT}});
    auto* target = fixture.makeInst("selector", "MUXF7",
        {{"I1", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    auto* net = fixture.connect(physical, "O", target, "I1");
    net->route_protected = net->distributed_source = true;
    net->distributed_one = one;
    const int physical_id = net->designators.front();
    fixture.conn(target, "I1")->port_ref->designator = global_port.designator;
    fixture.conn(target, "I1")->set(&global);
    target->pos = 1;
    target->coord = tile.coord;
    tile.assign(target);
    if (blocked) {
        auto* busy = fixture.makeInst("unrelated_lane_owner", "LUT6", portsFor(fpga::ELEMENT_LUT5));
        busy->pos = 3;
        busy->coord = tile.coord;
        tile.assign(busy);
    }

    rtl::Inst* from = physical;
    rtl::Inst* to = target;
    std::string from_port = "O", to_port = "I1";
    require(fpga::preparePassthroughRouteEndpoints(from, from_port, to, to_port, net, false),
        "distributed global input did not acquire its physical predecessor");
    require(to != target && bool(to->tile.peer) == !blocked,
        "fixture did not exercise the requested placed/deferred predecessor");
    // The ordinary route ID belongs to the new input, never to the global driver.
    require(global_port.designator == (one ? -2 : -1),
        "target passthrough overwrote a global constant's polarity designator");
    auto* pass_input = fixture.conn(static_cast<Referable<rtl::Inst>*>(to), to_port);
    require(pass_input && pass_input->follow() == &global &&
                pass_input->port_ref->designator == physical_id &&
                fixture.conn(physical, "O")->port_ref->designator == physical_id,
        "constant passthrough lost its logical driver or physical route identity");

    // Simulate the next chunk: an unrelated tied register still needs its
    // shared enable input. Corrupting the global ID made packing skip it.
    fpga::TileType controls{"control_bank", 1, 0};
    for (int bit : {0, 1}) controls.elements.push_back(
        makeElement("register_" + std::to_string(bit), fpga::ELEMENT_FD, bit));
    for (int pos : {0, 4}) controls.pin_map.nodes[{"FD_GENERIC", "CE", pos}].setBit(41);
    controls.pin_map.input_nodes[4095].setBit(41);
    auto cb = std::make_unique<fpga::CBType>("control_matrix");
    (one ? cb->constant_one_nodes : cb->constant_zero_nodes).setBit(197);
    cb->local_joint[197].nodes.setBit(64);
    cb->joint_local[64].nodes.setBit(41);
    cb->dst_joint[21].nodes.setBit(64);
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 197, "supply");
    cb->rememberNodeName(fpga::CB_NODE_JOINT, 64, "control_gate");
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 41, "enable");
    cb->rebuildOutgoingSrcs();
    auto& next = device.tile_grid[1];
    next.coord = next.name = next.cb_coord = {1, 0};
    next.tile_type = &controls;
    next.cb_type = next.cb.type = cb.get();
    auto* tied = fixture.makeInst("later_tied_register", "FD_GENERIC", {{"CE", rtl::Port::PORT_IN}});
    fixture.conn(tied, "CE")->port_ref->designator = one ? -2 : -1;
    fixture.conn(tied, "CE")->set(&global);
    auto* driven = fixture.makeInst("later_driven_register", "FD_GENERIC", {{"CE", rtl::Port::PORT_IN}});
    auto* signal = fixture.makeInst("independent_signal", "SOURCE", {{"O", rtl::Port::PORT_OUT}});
    fixture.connect(signal, "O", driven, "CE");
    {
        fpga::ElementPackingPreview preview(next);
        require(preview.reserveAt(tied, 0, false) == 0, "constant input no longer packs");
        require(preview.reserveAt(driven, 4, false) < 0,
            "later chunk packed a different signal onto the constant-owned enable");
    }
    require(!tied->tile.peer && !driven->tile.peer, "control preview leaked placement");
    require(next.tryAddAt(tied, 0, false) == 0 && next.tryAddAt(driven, 4, false) < 0,
        "committed packing ignored the preserved global constant input");
}

void groundedMuxPredecessorPacking()
{
    auto type = makePassthroughTileType();
    type.pin_map.rememberResourcePinName(fpga::TILE_PIN_INPUT, 255, "B1");
    type.pin_map.input_nodes[255].setBit(121);
    type.pin_map.rememberEndpointRouteRef(fpga::TILE_PIN_INPUT, 255, 121, "predecessor_matrix");
    resetOneTileDevice(type);
    auto &device = fpga::Device::current();
    device.grid_spec.size = {1, 1};
    auto &tile = device.tile_grid.front();
    tile.cb_coord = tile.coord;
    auto cb = std::make_unique<fpga::CBType>("predecessor_matrix");
    cb->constant_zero_nodes.setBit(79);
    cb->local_local[79].nodes.setBit(77);
    cb->local_local[77].nodes.setBit(121);
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 79, "root79");
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 77, "relay77");
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 121, "input121");
    cb->rebuildOutgoingSrcs();
    tile.cb_type = tile.cb.type = cb.get();

    Fixture fixture;
    fixture.parent_module.nets.reserve(8);
    Referable<rtl::Port> supply_port;
    supply_port.name = "zero";
    supply_port.type = rtl::Port::PORT_OUT;
    supply_port.is_global = true;
    supply_port.designator = -1;
    Referable<rtl::Conn> supply;
    supply.port_ref.set(&supply_port);
    supply.inst_ref.set(&fixture.top);
    auto *mux = fixture.makeInst("tied_mux", "MUXF7",
        {{"I0", rtl::Port::PORT_IN}, {"I1", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    auto *data = fixture.makeInst("paired_data", "LUT6", portsFor(fpga::ELEMENT_LUT5));
    fixture.connect(data, "O", mux, "I1");
    fixture.conn(mux, "I0")->port_ref->designator = -1;
    fixture.conn(mux, "I0")->set(&supply);
    data->pos = 3;
    data->coord = tile.coord;
    tile.assign(data);
    tile.cb.local_busy.nodes.setBit(77);
    require(tile.getPinNodes("LUT5", "I0", 7).testBit(121),
        "test LUT predecessor has no mapped input");
    require(tile.getPinNodesForRouteType("MUXF7", "I0", 1, fpga::TILE_PIN_INPUT,
                                        cb->name) == NodeMask{},
        "dedicated MUX input unexpectedly has a fabric LOCAL");
    require(tile.tryAddAt(mux, 1, false) < 0,
        "packing accepted a free mux slot whose required Const predecessor has no available path");
    tile.cb.local_busy.nodes.clearBit(77);
    require(tile.tryAddAt(mux, 1, false) == 1,
        "packing rejected the same mux slot after its Const predecessor path opened");

    rtl::Inst* source = fixture.makeInst("physical_zero", "SOURCE", {{"O", rtl::Port::PORT_OUT}});
    rtl::Inst* sink = mux;
    std::string from_port = "O", to_port = "I0";
    rtl::Net* net = &fixture.parent_module.nets.emplace_back();
    net->distributed_source = net->route_protected = true;
    net->designators.push_back(fixture.next_designator++);
    require(fpga::preparePassthroughRouteEndpoints(source, from_port, sink, to_port, net, false),
        "open Const path did not prepare its physical predecessor");
    require(sink != mux && sink->tile.peer == &tile && sink->pos == 7,
        "endpoint preparation did not use the checked predecessor slot");
}
// Check the required LUT predecessor before packing a tied dedicated mux input.
// Called by the grounded_predecessor test mode to replay a live-lease packing conflict.

void sparseMuxPredecessorPacking(bool pack_other_lut_first)
{
    auto type = makePassthroughTileType();
    for (const auto element : {fpga::ELEMENT_LUT5, fpga::ELEMENT_LUT1})
    {
        type.elements.push_back(makeElement("spare2", element, 2));
        type.elements.push_back(makeElement("spare3", element, 3));
    }
    type.elements.push_back(makeElement("mux2", fpga::ELEMENT_MUXF7, 2));
    type.pin_map.rememberResourcePinName(fpga::TILE_PIN_INPUT, 255, "B1");
    type.pin_map.input_nodes[255].setBit(121);
    type.pin_map.rememberEndpointRouteRef(fpga::TILE_PIN_INPUT, 255, 121, "sparse_predecessor");
    resetOneTileDevice(type);
    auto &device = fpga::Device::current();
    device.grid_spec.size = {1, 1};
    auto &tile = device.tile_grid.front();
    tile.cb_coord = tile.coord;
    tile.sparse = true;
    auto cb = std::make_unique<fpga::CBType>("sparse_predecessor");
    cb->constant_zero_nodes.setBit(79);
    cb->local_local[79].nodes.setBit(121);
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 79, "root79");
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, 121, "input121");
    cb->rebuildOutgoingSrcs();
    tile.cb_type = tile.cb.type = cb.get();

    Fixture fixture;
    fixture.parent_module.nets.reserve(8);
    Referable<rtl::Port> supply_port;
    supply_port.name = "zero";
    supply_port.type = rtl::Port::PORT_OUT;
    supply_port.is_global = true;
    supply_port.designator = -1;
    Referable<rtl::Conn> supply;
    supply.port_ref.set(&supply_port);
    supply.inst_ref.set(&fixture.top);
    auto *mux = fixture.makeInst("tied_mux", "MUXF7",
        {{"I0", rtl::Port::PORT_IN}, {"I1", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    auto *data = fixture.makeInst("paired_data", "LUT6", portsFor(fpga::ELEMENT_LUT5));
    auto *other = fixture.makeInst("other_lut", "LUT6", portsFor(fpga::ELEMENT_LUT5));
    fixture.connect(data, "O", mux, "I1");
    fixture.conn(mux, "I0")->port_ref->designator = -1;
    fixture.conn(mux, "I0")->set(&supply);
    require(tile.tryAddAt(data, 3, false) == 3, "the existing data LUT did not fit");

    if (pack_other_lut_first)
    {
        require(tile.tryAddAt(other, 11, false) == 11, "the unrelated LUT did not fit initially");
        require(tile.tryAddAt(mux, 1, false) < 0,
                "sparse packing accepted a tied mux with no quota for its predecessor");
        require(tile.unassign(other), "could not remove the unrelated LUT");
    }

    require(tile.tryAddAt(mux, 1, false) == 1, "the mux did not fit with quota for its predecessor");
    {
        fpga::ElementPackingPreview preview(tile);
        require(preview.reserveAt(other, 11, false) < 0,
                "a sparse packing preview took the tied mux's last LUT allowance");
    }

    require(tile.tryAddAt(other, 11, false) < 0,
            "an unrelated LUT consumed the tied mux's last LUT allowance");
    rtl::Inst *source = fixture.makeInst("physical_zero", "SOURCE", {{"O", rtl::Port::PORT_OUT}});
    rtl::Inst *sink = mux;
    std::string from_port = "O", to_port = "I0";
    rtl::Net *net = &fixture.parent_module.nets.emplace_back();
    net->distributed_source = net->route_protected = true;
    net->designators.push_back(fixture.next_designator++);
    require(fpga::preparePassthroughRouteEndpoints(source, from_port, sink, to_port, net, false),
            "the tied mux did not prepare its predecessor");
    require(sink != mux && sink->tile.peer == &tile && sink->pos == 7,
            "the generated LUT did not use the reserved sparse allowance");
}
// Verify that a tied mux and its generated predecessor share the sparse quota in either packing order.
// Called by the grounded_predecessor test mode.


void dedicatedTargetOutputAlias()
{
    auto type = makePassthroughTileType();
    constexpr int register_position = 68;
    constexpr int mux_position = 1;
    constexpr int predecessor_position = 7;
    constexpr int shared_output = 164;
    constexpr int constant_root = 79;
    constexpr int constant_input = 121;
    type.elements.push_back(makeElement("independent_register", fpga::ELEMENT_FD, 5));
    resetOneTileDevice(type);
    auto &device = fpga::Device::current();
    device.grid_spec.size = {1, 1};
    auto &tile = device.tile_grid.front();
    tile.cb_coord = tile.coord;
    type.pin_map.output_nodes[tile.getNodeNum("FDRE", "Q", register_position)].setBit(shared_output);
    type.pin_map.output_nodes[tile.getNodeNum("LUT1", "O", predecessor_position)].setBit(shared_output);
    type.pin_map.input_nodes[tile.getNodeNum("LUT1", "I0", predecessor_position)].setBit(constant_input);
    auto cb = std::make_unique<fpga::CBType>("dedicated_output");
    cb->constant_zero_nodes.setBit(constant_root);
    cb->local_local[constant_root].nodes.setBit(constant_input);
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, constant_root, "constant_root");
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, constant_input, "constant_input");
    cb->rememberNodeName(fpga::CB_NODE_LOCAL, shared_output, "fabric_output");
    cb->rebuildOutgoingSrcs();
    tile.cb_type = tile.cb.type = cb.get();

    Fixture fixture;
    fixture.parent_module.nets.reserve(12);
    auto *owner = fixture.makeInst("register", "FDRE", portsFor(fpga::ELEMENT_FD));
    auto *register_load = fixture.makeInst("register_load", "LUT5", {{"I0", rtl::Port::PORT_IN}});
    fixture.connect(owner, "Q", register_load, "I0");
    owner->pos = register_position;
    owner->coord = tile.coord;
    tile.assign(owner);

    auto *ordinary_lut = fixture.makeInst("fabric_driver", "LUT1", portsFor(fpga::ELEMENT_LUT1));
    auto *fabric_load = fixture.makeInst("fabric_load", "LUT5", {{"I0", rtl::Port::PORT_IN}});
    fixture.connect(ordinary_lut, "O", fabric_load, "I0");
    require(tile.getOutputPinNodes("FDRE", "Q", register_position).testBit(shared_output) &&
                tile.getOutputPinNodes("LUT1", "O", predecessor_position).testBit(shared_output),
            "fixture outputs do not map to the same Crossbar LOCAL");
    require(tile.tryAddAt(ordinary_lut, predecessor_position, false) < 0,
            "two fabric outputs were allowed to share the register's LOCAL");

    auto *mux = fixture.makeInst("mux", "MUXF7",
        {{"I0", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
    mux->pos = mux_position;
    mux->coord = tile.coord;
    tile.assign(mux);

    Referable<rtl::Port> supply_port;
    supply_port.name = "zero";
    supply_port.type = rtl::Port::PORT_OUT;
    supply_port.is_global = true;
    supply_port.designator = -1;
    Referable<rtl::Conn> supply;
    supply.port_ref.set(&supply_port);
    supply.inst_ref.set(&fixture.top);
    auto *mux_input = fixture.conn(mux, "I0");
    mux_input->port_ref->designator = -1;
    mux_input->set(&supply);

    rtl::Inst *source = fixture.makeInst("physical_zero", "SOURCE", {{"O", rtl::Port::PORT_OUT}});
    rtl::Inst *sink = mux;
    std::string from_port = "O", to_port = "I0";
    rtl::Net *net = &fixture.parent_module.nets.emplace_back();
    net->distributed_source = net->route_protected = true;
    net->designators.push_back(fixture.next_designator++);
    require(fpga::preparePassthroughRouteEndpoints(source, from_port, sink, to_port, net, false),
            "the constant endpoint lost its required mux predecessor");
    require(sink != mux && sink->tile.peer == &tile && sink->pos == predecessor_position,
            "the mux's dedicated helper was rejected for an unused fabric output mapping");
    require(mux_input->follow() && mux_input->follow()->inst_ref.peer == sink &&
                fixture.parent_module.nets.back().designatorIsVoid(mux_input->port_ref->designator),
            "the helper's output was not kept on the dedicated mux input");
    require(owner->tile.peer == &tile && owner->pos == register_position,
            "packing the dedicated helper disturbed the register");
}
// Check that a dedicated mux predecessor can coexist with a register's mapped fabric output.
// Called by the dedicated_output_alias test mode.

}

int main(int argc, char** argv)
{
    if (argc == 2 && std::string(argv[1]) == "dedicated_output_alias")
    {
        dedicatedTargetOutputAlias();
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "grounded_predecessor")
    {
        groundedMuxPredecessorPacking();
        sparseMuxPredecessorPacking(true);
        sparseMuxPredecessorPacking(false);
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "rehome_unused_mux_lane") {
        source_passthrough_rehomes_beside_unused_mux_input();
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "global_control") {
        for (bool one : {false, true}) for (bool blocked : {false, true})
            distributed_passthrough_preserves_global_control(one, blocked);
        return 0;
    }
    distributed_target_defers_when_all_predecessors_are_busy();
    source_passthrough_cases();
    source_passthrough_invalidates_sink_joint_reservations();
    source_passthrough_reuses_indexed_physical_endpoint();
    forced_fabric_output_keeps_the_original_route_endpoint();
    target_passthrough_cases();
    protected_external_net_uses_target_passthrough();
    passthrough_rejects_unrelated_lut_overlay();
    distributed_target_defers_and_rehomes_blocked_passthrough();
    distributed_mux_input_uses_the_free_predecessor_lane();
    mux_inputs_use_distinct_lanes();
    empty_passthrough_attribute_is_not_generated_endpoint();
    equal_neighbor_bits_do_not_alias_element_types();
    return 0;
}
// Run all passthrough checks or dispatch one named packing regression.
// Invoked by the fpga.passthrough CTests.
// Each constant polarity and placement state needs a separate packing and wiring check.
