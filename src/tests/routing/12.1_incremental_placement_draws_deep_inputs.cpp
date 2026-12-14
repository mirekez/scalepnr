#include "Mesh.h"

namespace routing_engines
{

// Draw placements and wires across a deep input graph during the first PnR admission.
// Called by runRoutingEngineRegression() for 12.1_incremental_placement_draws_deep_inputs.
// The chain requires individual RTL connections to reach stack-exhausting depth.
void case121()
{
    Mesh mesh;
    auto &first = mesh.cell({1, 1}, "far_end", {{"I0", false}, {"O", true}});
    first.outline.x = first.outline.y = 7;
    rtl::Inst *driver = &first;
    for (int index = 1; index < 85000; ++index)
    {
        auto &load = mesh.cell({1, 1}, "link", {{"I0", false}, {"O", true}});
        load.outline.x = load.outline.y = 1;
        load.conns.front().set(&driver->conns.back());
        driver->pnr_pending = true;
        driver->tile.clear();
        driver->pos = -1;
        driver = &load;
    }
    first.conns.front().set(&driver->conns.back());
    auto &child = mesh.cell({8, 8}, "child_bunch", {{"O", true}});
    child.outline.x = child.outline.y = 8;
    pnr::RegBunch bunch{.reg = driver};
    bunch.sub_bunches.emplace_back().reg = &child;

    auto &place = mesh.tech.place;
    place.aspect_x = place.aspect_y = place.image_zoom = 1;
    place.image.init(10, 10);
    place.travers_mark = rtl::Inst::genMark();
    place.drawConnectedPlacement(*driver, &bunch);

    require(first.mark == place.travers_mark &&
                place.image.image_data[4 * (7 * 10 + 7) + 1] == 255,
            "the placement image did not visit the far end of the input graph");
    require(child.mark == place.travers_mark &&
                place.image.image_data[4 * (8 * 10 + 8) + 1] == 255,
            "the placement image did not visit the child bunch");

    auto &router = mesh.router;
    router.aspect_x = router.aspect_y = router.image_zoom = 1;
    router.image.init(10, 10);
    first.wires.push_back({mesh.pin({7, 7}, output_local, true)});
    router.travers_mark = rtl::Inst::genMark();
    router.drawConnectedRouting(*driver, &bunch, false);
    require(first.mark == router.travers_mark &&
                router.image.image_data[4 * (7 * 10 + 7) + 3] == 255,
            "the routing image did not draw the distant stored wire");
    router.travers_mark = rtl::Inst::genMark();
    router.drawConnectedRouting(*driver, &bunch, true);
    require(child.mark == router.travers_mark &&
                router.image.image_data[4 * (8 * 10 + 8) + 1] == 255,
            "the routing image did not draw the child placement above the wires");
}

} // namespace routing_engines
