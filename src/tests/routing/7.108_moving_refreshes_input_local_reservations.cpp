#include "FastSearch.h"
#include "Mesh.h"

namespace routing_engines
{

void case7108()
{
    Mesh mesh;
    constexpr Coord driver_site{1, 3}, old_site{3, 3}, new_site{5, 3};
    auto &driver = mesh.cell(driver_site, "driver", {{"O", true}});
    auto &sink = mesh.cell(old_site, "pending_input", {{"I0", false}}, true);
    mesh.net(driver, "O", sink, "I0", "pending_signal");
    mesh.packable(new_site);
    mesh.finalize();

    auto &old_tile = mesh.tile(old_site);
    auto &new_tile = mesh.tile(new_site);
    old_tile.invalidatePlacementCaches();
    require(!old_tile.isPinNodeLeased(input_local) && !old_tile.cb.local_busy.nodes.testBit(input_local),
            "the fixture already has a live route lease on the input LOCAL");
    const bool protected_before_move = pnr::blockedTransitLocals(old_tile).testBit(input_local);

    const int position = sink.pos;
    require(old_tile.unassign(&sink) && new_tile.tryAddAt(&sink, position, false) == position,
            "the pending input could not move to its new placement");
    sink.coord = new_site;
    require(!pnr::blockedTransitLocals(old_tile).testBit(input_local),
            "the old Crossbar still excludes the LOCAL after the input moved");
    require(pnr::blockedTransitLocals(new_tile).testBit(input_local),
            "the new Crossbar exposes the moved input LOCAL as transit");
    require(protected_before_move, "an uninitialized Crossbar exposes a packed input LOCAL as transit");
    mesh.audit();
}
// Protect a placed input's LOCAL on its first transit query and update its reservation after relocation.
// Called by runRoutingEngineRegression() for 7.108_moving_refreshes_input_local_reservations.

} // namespace routing_engines
