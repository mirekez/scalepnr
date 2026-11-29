#include "Mesh.h"

#include <array>
#include <cstdlib>

namespace routing_engines
{

// Verify GAP Repair follows a long detour while examining only the active visits to each Tile.
// Called by runRoutingEngineRegression() for 5.5_gap_indexes_active_tile_claims.
// Each pair of adjacent fixture coordinates needs its own directed jump.
void case55()
{
    Mesh mesh;
    auto task = connection(mesh, {0, 4}, {9, 4});
    const auto original = mesh.line({{0, 4}, {1, 4}, {2, 4}, {8, 4}, {9, 4}});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, {2, 4}, original[3].jump);
    mesh.tile({2, 4}).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);

    constexpr std::array detour{Coord{2, 4}, Coord{2, 3}, Coord{2, 2}, Coord{3, 2},
                                Coord{4, 2}, Coord{5, 2}, Coord{6, 2}, Coord{7, 2},
                                Coord{8, 2}, Coord{8, 3}, Coord{8, 4}};
    Route expected(original.begin(), original.begin() + 3);
    for (size_t index = 1; index < detour.size(); ++index)
        expected.push_back(mesh.jump(detour[index - 1], detour[index], landing_node));
    expected.insert(expected.end(), original.end() - 3, original.end());
    mesh.finalize();

    const char *profile = std::getenv("SCALEPNR_PROFILE_REPAIR");
    struct RestoreRepairProfile
    {
        bool present;
        std::string value;

        // Restore the original Repair profiling setting.
        // Called when case55() exits.
        ~RestoreRepairProfile()
        {
            if (present)
                setenv("SCALEPNR_PROFILE_REPAIR", value.c_str(), 1);
            else
                unsetenv("SCALEPNR_PROFILE_REPAIR");
        }

    };

    const RestoreRepairProfile restore{profile != nullptr, profile ? profile : ""};
    setenv("SCALEPNR_PROFILE_REPAIR", "1", 1);
    fpga::resetRepairStatistics();
    require(fpga::repairNetRouteGaps(*task.net, binding), "long GAP detour failed");
    expectPath(mesh.route(task), expected);
    mesh.audit();

    using Counter = fpga::RepairCounter;
    const auto &stats = fpga::repairStatistics();
    require(stats[Counter::gap_expanded] >= detour.size(), "repair skipped the directed detour");
    require(stats[Counter::gap_tile_path_steps] > 0 &&
            stats[Counter::gap_tile_path_steps] <= stats[Counter::gap_expanded],
            "GAP repair inspected path steps in other Tiles");
}

} // namespace routing_engines
