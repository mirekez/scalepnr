#include "Mesh.h"
#include "MovingLimits.h"
#include "../NumericFabricWindow.h"
#include "on_return.h"

#include <array>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <zlib.h>

namespace routing_engines
{
namespace
{
namespace numeric = fpga::numeric_window_replay;

Json::Value readCapture()
{
    const auto path = std::filesystem::path(__FILE__).replace_extension("json.gz");
    auto *input = gzopen(path.string().c_str(), "rb");
    require(input, "cannot open the fixed-driver capture");
    const on_return close([&] { gzclose(input); });
    std::array<char, 65536> buffer;
    std::stringstream document;
    int size;
    while ((size = gzread(input, buffer.data(), buffer.size())) > 0)
        document.write(buffer.data(), size);
    require(size == 0 && gzeof(input), "cannot read the complete fixed-driver capture");
    Json::Value capture;
    document >> capture;
    return capture;
}
// Read the compressed numeric topology and start state of the failed search.
// Called by case897() before the search timers start.
// The capture is larger than a single decompression buffer.
} // namespace

void case897()
{
    using namespace fpga;
    const auto capture = readCapture();
    const auto &search = capture["search"];
    const auto origin = numeric::coord(capture["origin"]);
    const auto target = numeric::coord(search["target"]);
    const auto source = Coord{53, 109} - origin;
    require(capture["tiles"].size() == 42 * 47 && origin + target == Coord{62, 123},
            "the replay must cover the captured corridor to sink Crossbar (62,123)");

    auto &tech = technology::Tech::current();
    tech.init();
    auto &device = Device::current();
    numeric::loadFabricWindow(device, capture, numeric::coord(capture["size"]), {0, 0});
    device.populateReverseRoutingTopology();
    numeric::restoreLocalPredecessorOrder(device, capture["incoming_locals"]);
    const auto &jump_layout = capture["jump_layout"];
    device.jumps_stay_on_routing_tiles = numeric::number(jump_layout, 0) != 0;
    device.maximum_jump_span = numeric::coord(jump_layout, 1);

    auto &sink = *device.getTile(target.x, target.y);
    const auto pins = numeric::mask(search["sink"]);
    constexpr int sink_local = 102;
    require(pins.testBit(sink_local) && sink.input_local_reservations.contains(sink_local) &&
                !sink.cb.local_busy.nodes.testBit(sink_local) && !sink.isPinNodeLeased(sink_local),
            "the I2 LOCAL must start reserved for packing and free for Grounding");
    require(search["takeoffs"].size() == 1, "the capture must contain a single fixed Takeoff");
    const auto &driver_row = search["takeoffs"][0];
    require(numeric::coord(driver_row) == source && numeric::mask(driver_row[2]).testBit(157),
            "the capture must use the fixed driver Crossbar (53,109)");
    const std::array takeoffs{pnr::FixedDriverTakeoff{device.getTile(source.x, source.y),
                                                    numeric::mask(driver_row[2])}};

    pnr::BackwardResolveIndex index;
    index.device = &device;
    index.center = numeric::coord(search["index"]);
    index.radius = numeric::number(search["index"], 2);
    index.filter_indexed_sources = search["filter_sources"].asBool();
    index.allow_external_sources = search["allow_external"].asBool();
    auto &router = tech.route;
    startMovingStageTimers(router);

    const pnr::BackwardTakeoffProbe driver = [](Tile &, int, pnr::BackwardTakeoffChoice &)
    { return false; };
    require(!search["blocked"].asBool() && !search["preemption"].asBool() &&
                !search["accept"].asBool() && search["driver_states"].empty(),
            "the capture must start as a free search at the fixed driver");
    const auto fixed_site = [&](Tile &tile) { return &tile == takeoffs.front().tile; };
    require(!search.isMember("held_sink"), "the captured pass must use its ordinary corridor");
    const pnr::RouteOvershoot overshoot{.tiles = search["overshoot"].asInt(),
        .bound_local_grounding = search["bound_grounding"].asBool()};
    const size_t connection_work = search["work"].asUInt64();
    const size_t root_limit = search["expand"].asUInt64();
    require(connection_work > root_limit, "the capture must have work left beyond this fixed search");
    size_t work = connection_work;
    size_t takeoff_work = search["takeoff_work"].asUInt64();
    const auto before = pnr::routeSearchCounts()[static_cast<size_t>(Engine::moving_trunk)];

    const auto route = runIsolatedMovingTrace(router, "captured fixed driver", [&]
    {
        return pnr::traceBackwardToTakeoff(sink, pins, numeric::coord(search["hint"]), index,
            driver, [&] { return router.routeStageSearchCancelled(); }, nullptr, nullptr,
            root_limit, fixed_site, Engine::moving_trunk, {}, takeoffs,
            {}, nullptr, numeric::mask(search["reserved"]), &takeoff_work, {}, &work, source,
            overshoot, search["takeofflimit"].asUInt64(), search["hops"].asUInt64(),
            search["shallow"].asBool(), search["initial_depth"].asUInt64());
    });
    const auto expanded = pnr::routeSearchCounts()[static_cast<size_t>(Engine::moving_trunk)] - before;
    std::cout << "Fixed-driver replay expanded " << expanded << " Moving Trunks states and charged "
              << route.expansions_used << " states\n";
    require(!route.success && route.expansion_limit_reached && expanded > 0 && expanded <= root_limit,
            "the captured search exceeded its fixed-driver work allowance");
    require(work == connection_work - root_limit && route.expansions_used == root_limit,
            "the fixed search did not charge its root allowance to the connection");
    require(!sink.cb.local_busy.nodes.testBit(sink_local) && !sink.isPinNodeLeased(sink_local),
            "the exhausted search kept its active lease on the sink LOCAL");
}
// Replay the real fixed-driver stall and bound the work over all backward depth passes.
// Called by runRoutingEngineRegression() for 8.97_moving_replays_fixed_driver_budget.
} // namespace routing_engines
