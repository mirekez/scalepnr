#include "Mesh.h"

namespace routing_engines
{

void case44()
{
    using namespace fpga;
    Mesh mesh;
    auto &site = mesh.tile({4, 4});
    auto &model = *site.tile_type;
    model.elements.push_back({.name = "DFF", .type = ELEMENT_FD, .bitmap_pos = 3});
    model.elements.push_back({.name = "D5FF", .type = ELEMENT_FD, .bitmap_pos = 7});
    model.elements.push_back({.name = "D5LUT", .type = ELEMENT_LUT1, .bitmap_pos = 3});
    model.pin_map.output_nodes[197].setBit(54);
    model.pin_map.output_nodes[213].setBit(55);

    auto &primary = mesh.cell({1, 1}, "primary", {{"Q", true}}, false, "FDRE");
    auto &secondary = mesh.cell({1, 2}, "secondary", {{"Q", true}}, false, "FDRE");
    auto &lut = mesh.cell({1, 3}, "lut", {{"O", true}}, false, "LUT1");
    auto &load = mesh.cell({7, 4}, "load", {{"I0", false}, {"I1", false}, {"I2", false}});
    mesh.net(primary, "Q", load, "I0", "primary_output");
    mesh.net(secondary, "Q", load, "I1", "secondary_output");
    mesh.net(lut, "O", load, "I2", "lut_output");
    primary.tile.clear();
    secondary.tile.clear();
    lut.tile.clear();
    require(site.tryAddAt(&primary, 12, false) == 12, "could not pack the primary DFF");
    require(site.tryAddAt(&secondary, 76, false) == 76,
            "D5FF and DFF must have independent Takeoffs");
    require(site.getOutputPinNodes("FDRE", "Q", 12).testBit(54) &&
                site.getOutputPinNodes("FDRE", "Q", 76).testBit(55),
            "primary and secondary Q must reach DQ and DMUX respectively");
    require(site.tryAddAt(&lut, 15, false) < 0,
            "D5LUT and D5FF would drive unrelated signals into the same DMUX");
    require(site.unassign(&secondary) && site.tryAddAt(&lut, 15, false) == 15,
            "D5LUT must be usable when D5FF releases DMUX");
    require(site.tryAddAt(&secondary, 76, false) < 0,
            "placing the secondary register second accepted the same DMUX conflict");
}
// Exercise both the distinct register Takeoffs and the D5LUT/D5FF output conflict.
// Called by runRoutingEngineRegression for 4.4_secondary_register_takeoff.

} // namespace routing_engines
