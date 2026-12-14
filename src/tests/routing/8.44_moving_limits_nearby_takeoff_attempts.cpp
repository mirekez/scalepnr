#include "Mesh.h"

#include <array>
#include <charconv>
#include <format>
#include <sstream>

namespace routing_engines
{

void case844()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 18);
    constexpr Coord source{10, 3}, sink{10, 13}, decoy{11, 4};
    constexpr int decoy_arrival = 70, lane_dst = 80, lanes = 14;
    auto task = connection(mesh, source, sink);
    task.to->outline.fixed = true;
    const auto expected = mesh.line({source, {4, 4}, {4, 5}, {4, 6}, {4, 7},
                                     {4, 8}, {3, 9}, {4, 13}, sink});
    mesh.jump(decoy, {4, 8}, decoy_arrival);
    constexpr std::array corridor{Coord{10, 4}, Coord{10, 5}, Coord{9, 5}, Coord{8, 5},
        Coord{8, 4}, Coord{9, 4}, Coord{9, 3}, Coord{9, 2}, Coord{9, 1}, Coord{9, 0},
        Coord{10, 0}, Coord{11, 0}, Coord{12, 0}, Coord{13, 0}, Coord{14, 0}, Coord{15, 0},
        Coord{15, 1}, Coord{15, 2}, Coord{15, 3}, Coord{15, 4}};
    // Two disjoint corridors keep the second probe above 250 states even
    // when the backward suffix consumes part of this STEP's JUMP allowance.
    for (const int offset : {0, 6})
    {
        auto track = corridor;
        for (auto &at : track)
            at.y += offset;
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.jump(source, track.front(), output_local, lane_dst + lane, lane, true);
            for (size_t index = 1; index < track.size(); ++index)
                for (int previous = 0; previous < lanes; ++previous)
                    mesh.jump(track[index - 1], track[index], lane_dst + previous, lane_dst + lane, lane);
            mesh.jump(track.back(), decoy, lane_dst + lane, decoy_arrival);
        }
    }
    constexpr Coord alternate{10, 15};
    mesh.packable(alternate);
    mesh.line({alternate, sink}, output_local, input_local, 1);
    mesh.finalize();

    std::string reason;
    std::ostringstream decisions;
    {
        pnr::RouteCongestionTrace trace(task.net_name, "Moving Trunks", {task.net}, &decisions);
        require(mesh.router.routeWithDriverMoving(task, nullptr, &reason), reason);
    }
    require(task.from->coord == source && task.to->coord == sink,
            "a near-driver Forward join consumed the wider placed probe");

    const auto probe_prefix = std::format("FIXED_TAKEOFF_PROBE driver=({},{}) anchor=({},{}) dst={} expanded=",
        source.x, source.y, decoy.x, decoy.y, decoy_arrival);
    constexpr size_t short_probe_limit = 250;
    constexpr std::string_view allowance_field = " allowance=";
    size_t decoy_probes = 0;
    std::istringstream probes(decisions.str());
    for (std::string line; std::getline(probes, line);)
    {
        if (!line.starts_with(probe_prefix))
            continue;
        size_t expanded = 0;
        const auto parsed = std::from_chars(line.data() + probe_prefix.size(),
            line.data() + line.size(), expanded);
        require(parsed.ec == std::errc{}, "the nearby Takeoff did not report its expansion count");
        const auto allowance_position = line.find(allowance_field);
        require(allowance_position != std::string::npos && line.contains(" connected=0 "),
                "the decoy should reject and report its work allowance");
        size_t allowance = 0;
        const auto parsed_allowance = std::from_chars(
            line.data() + allowance_position + allowance_field.size(),
            line.data() + line.size(), allowance);
        require(parsed_allowance.ec == std::errc{} && expanded <= allowance,
                "the nearby Takeoff exceeded its Forward work allowance");
        if (decoy_probes++ == 0)
            require(allowance == short_probe_limit && expanded > 0,
                    "the short wider Takeoff should search within its 250-state allowance");
        else
            require(expanded > short_probe_limit,
                    "the full-depth wider Takeoff should use unspent narrow work");
    }
    require(decoy_probes == 2, "the decoy should exercise both wider Takeoff passes");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Preserve work for the legal wider Takeoff after a costly direction switch at another arrival.
// Called by runRoutingEngineRegression() for 8.44_moving_limits_nearby_takeoff_attempts.
// The corridor has distinct JUMPs per lane, and each probe reports its numerical work.

} // namespace routing_engines
