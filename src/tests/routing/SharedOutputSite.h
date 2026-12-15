#pragma once

#include "Mesh.h"

namespace routing_engines
{
class SharedOutputSite
{
    fpga::Tile &site;
    fpga::TileType *original;
    fpga::TileType restricted;

public:
    explicit SharedOutputSite(fpga::Tile &resource)
        : site(resource), original(resource.tile_type), restricted(*original)
    {
        auto &outputs = restricted.pin_map.output_nodes.at(144);
        require(outputs.testBit(155) && outputs.testBit(163), "expected both LOCALs on the packed output");
        outputs.clearBit(155);
        site.tile_type = &restricted;
    }
    // Keep both loads on LOCAL_163 so the direct link from LOCAL_155 cannot bypass the shared JOINTs.
    // Called by case891() and case892() for the candidate site at (52,86).

    ~SharedOutputSite()
    {
        site.tile_type = original;
    }
    // Restore the site before its private copy of the pin mappings expires.
    // Called on scope exit from case891() and case892().

    SharedOutputSite(const SharedOutputSite &) = delete;
    SharedOutputSite &operator=(const SharedOutputSite &) = delete;
};
}
