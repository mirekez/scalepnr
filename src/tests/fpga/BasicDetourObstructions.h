#pragma once

#include "RouteRepair.h"
#include "Tech.h"
#include "Wire.h"

#include <stdexcept>
#include <vector>

namespace basic_detour_fixture
{

// Install a routed owner for the opaque SRC and the next Tile's opaque DST.
// Called by installObstructions() for the three captured Basic detour fixtures.
template <typename Fixture>
void installObstruction(Fixture &fixture, fpga::Tile &departure, fpga::Tile &landing,
                        const char *input_port)
{
    using namespace fpga;
    constexpr int output = 4094, src = 4095, dst = 4091, joint = 4092, input = 4093;
    const Coord from = departure.coord, to = landing.coord;
    const std::string name = "obstruction_" + std::to_string(from.x) + "_" + std::to_string(from.y);
    auto *driver = fixture.cell(name + "_driver", from, true, 1);
    auto *sink = fixture.cell(name + "_sink", to, false, 2);
    auto &net = fixture.parent->nets.emplace_back();
    net.name = name;
    const int designator = fixture.parent->nets.size();
    net.designators.push_back(designator);
    driver->conns[1].port_ref->designator = designator;
    sink->conns[0].port_ref->designator = designator;
    sink->conns[0].set(&driver->conns[1]);

    fixture.name(departure, CB_NODE_LOCAL, output);
    fixture.name(departure, CB_NODE_SRC, src);
    fixture.name(landing, CB_NODE_DST, dst);
    fixture.name(landing, CB_NODE_JOINT, joint);
    fixture.name(landing, CB_NODE_LOCAL, input);
    departure.tile_type->pin_map.nodes[{"FDRE", "Q", 1}].setBit(output);
    landing.tile_type->pin_map.nodes[{"LUT6", input_port, 2}].setBit(input);
    departure.cb_type->local_output_nodes.setBit(output);
    departure.cb_type->local_src[output].nodes.setBit(src);
    CBType::ResolvedJump jump{};
    jump.delta = to - from;
    jump.target_cb_type_id = landing.cb_type->type_id;
    jump.target_tile_coord = true;
    jump.dsts.nodes.setBit(dst);
    departure.cb_type->dst_by_src[src].push_back(jump);
    departure.cb_type->derived_masks_valid = false;
    landing.cb_type->local_input_nodes.setBit(input);
    landing.cb_type->dst_joint[dst].nodes.setBit(joint);
    landing.cb_type->joint_local[joint].nodes.setBit(input);
    landing.cb_type->derived_masks_valid = false;

    Wire source;
    source.type = Wire::WIRE_TILE_PIN;
    source.from = source.to = from;
    source.local = output;
    source.pos = 1;
    source.setEndpoint({.resource = from, .pin_dir = TILE_PIN_OUTPUT,
                        .cell_type = "FDRE", .port = "Q"});
    Wire terminal = source;
    terminal.from = terminal.to = to;
    terminal.local = input;
    terminal.pos = 2;
    terminal.setEndpoint({.resource = to, .pin_dir = TILE_PIN_INPUT,
                          .cell_type = "LUT6", .port = input_port});
    rtl::NetRouteBinding endpoints;
    endpoints.from = driver;
    endpoints.to = sink;
    endpoints.from_port = "Q";
    endpoints.to_port = input_port;
    endpoints.route_name = net.name;
    if (!routeUnboundNetFromSource(net, endpoints, source, terminal) ||
        !departure.cb.src_busy.nodes.testBit(src) || !landing.cb.dst_busy.nodes.testBit(dst))
        throw std::runtime_error("failed to route live obstruction " + name);
}

// Give every captured Tile one occupied SRC and one occupied DST on independent routes.
// Called by basic_detour, basic_free_detour, and basic_grounding_detour.
// Each loaded Tile supplies a distinct obstruction Takeoff and Grounding.
template <typename Fixture>
void installObstructions(Fixture &fixture, const char *input_port)
{
    std::vector<fpga::Tile *> tiles;
    for (auto &tile : fixture.device.tile_grid)
        if (tile.cb_type)
            tiles.push_back(&tile);
    if (tiles.size() < 2)
        throw std::runtime_error("detour obstructions need two distinct Tiles");
    for (size_t i = 0; i < tiles.size(); ++i)
        installObstruction(fixture, *tiles[i], *tiles[(i + 1) % tiles.size()], input_port);
}

} // namespace basic_detour_fixture
