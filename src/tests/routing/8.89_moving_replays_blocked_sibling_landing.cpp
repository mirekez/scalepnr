#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteHelpers.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <format>
#include <iostream>
#include <utility>

namespace routing_engines
{
namespace
{
constexpr fpga::Coord original_site{61, 71};
constexpr fpga::Coord captured_site{52, 88};
struct SiblingLanding
{
    fpga::Tile *crossbar;
    int local;
    int arrival;

    bool held() const
    {
        return crossbar->cb.dst_busy.nodes.testBit(arrival) &&
               crossbar->cb.local_busy.nodes.testBit(local) && crossbar->isPinNodeLeased(local) &&
               fpga::findNetOwnersByNode(*crossbar, fpga::CB_NODE_DST, arrival).empty();
    }
    // Identify a temporary Landing lease for which no routed branch owns the arrival.
    // Called when finding the reserved I5 Landing and after I0 reconnection.
};

std::vector<SiblingLanding> findReservedSiblingLandings(rtl::Inst &cell)
{
    using namespace pnr::route_detail;
    std::vector<SiblingLanding> reserved;
    for (auto *crossbar : routeTileCandidates(cell, "I5", false))
    {
        const auto locals = routeTileInputNodes(*crossbar, cell, "I5");
        locals.for_each_set_bit([&](int local)
        {
            if (!crossbar->isPinNodeLeased(local))
                return false;
            for (const auto &entry : pnr::localSearchEntries(*crossbar->cb_type, local))
            {
                const SiblingLanding candidate{crossbar, local, entry.dst};
                if (candidate.held())
                    reserved.push_back(candidate);
            }
            return false;
        });
    }
    return reserved;
}
// Locate the provisional arrivals compatible with I5's reserved pin at the reached driver position.
// Called by the case889() routing observer before I0.
// The mapped pin can be on any attached Crossbar and have several possible DST entries.
} // namespace

void case889()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &move = checkpoint.trigger;
    require(move.from && move.to && move.from_port == "O" && move.to_port == "I2" &&
                move.from->makeName(FULL_NAME_LIMIT).ends_with("$29509") &&
                move.to->makeName(FULL_NAME_LIMIT).ends_with("$29525") &&
                move.from->coord == original_site && move.from->pos == 135,
            "checkpoint must precede the captured 29509 relocation");
    // Keep the two incumbents that can otherwise be displaced to route from the original site.
    checkpoint.protectArrivalDrivers({53, 90}, {3075, 3861});

    auto &cell = *move.from;
    auto &crossbar = *checkpoint.device.getTile(53, 88);
    constexpr std::array transit_dsts{260, 225, 20, 224};
    std::vector<fpga::NetRouteRef> owners_before;
    for (int dst : transit_dsts)
    {
        const auto owners = fpga::findNetOwnersByNode(crossbar, fpga::CB_NODE_DST, dst);
        require(!owners.empty(), "the capture lost a transit route at (53,88)");
        owners_before.insert(owners_before.end(), owners.begin(), owners.end());
    }
    std::vector<Route> originals;
    for (const auto &owner : owners_before)
        originals.push_back(*fpga::routeBindingStorage(owner.net->routes.at(owner.binding_index)));
    bool incumbents_intact = false;
    std::vector<SiblingLanding> provisional_landings;
    std::optional<SiblingLanding> reservation;
    fpga::Coord observed_site;
    int observed_pos = -1;
    bool reserved_after_i0 = false;
    bool i0_completed = false;
    bool reserved_before_i0 = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        const bool placed_reconnect = operation == "routeNetTask";
        const bool moved_reconnect = operation == "routeWithDriverMoving";
        if (task.to != &cell || (!placed_reconnect && !moved_reconnect))
            return;
        if (placed_reconnect && entering && task.to_port == "I0")
        {
            const bool used_original_site = cell.coord == captured_site && cell.pos == 7;
            incumbents_intact = std::ranges::all_of(transit_dsts, [&](int dst)
            {
                const auto owners = fpga::findNetOwnersByNode(crossbar, fpga::CB_NODE_DST, dst);
                return crossbar.cb.dst_busy.nodes.testBit(dst) && owners.empty() == used_original_site;
            });
            for (size_t i = 0; i < owners_before.size(); ++i)
            {
                const auto &owner = owners_before[i];
                const auto *route = fpga::routeBindingStorage(owner.net->routes.at(owner.binding_index));
                incumbents_intact &= route && fpga::isRouteComplete(*route) &&
                    (used_original_site || std::ranges::equal(*route, originals[i], pnr::samePhysicalFragment));
            }
            provisional_landings = findReservedSiblingLandings(cell);
            reserved_before_i0 = !provisional_landings.empty();
            observed_site = cell.coord;
            observed_pos = cell.pos;
            reservation.reset();
        }
        const bool observed_placement = cell.coord == observed_site && cell.pos == observed_pos;
        if (placed_reconnect && entering && task.to_port == "I5" && observed_placement)
        {
            const auto handed_off = std::ranges::find_if(provisional_landings, [](const auto &candidate)
            {
                return !candidate.crossbar->cb.dst_busy.nodes.testBit(candidate.arrival) &&
                       !candidate.crossbar->isPinNodeLeased(candidate.local);
            });
            if (handed_off != provisional_landings.end())
                reservation = *handed_off;
        }
        if (!entering && task.to_port != "I5" && observed_placement)
        {
            // Another packed input can have a distinct provisional DST that also reaches the I5 pin.
            std::erase_if(provisional_landings, [](const auto &candidate) { return !candidate.held(); });
            if (task.to_port == "I0")
            {
                reserved_after_i0 = !provisional_landings.empty();
                i0_completed = router.routeTaskIsComplete(task);
            }
        }
    };
    // Check displaced routes at I0 entry and I5's leases throughout I0 reconnection.
    // Called by TaskCongestionDiagnostic through RouteTaskObserver.
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    startMovingStageTimers(router);

    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool completed = router.routeWithDriverMoving(move, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    require(completed, "the captured move did not complete: " + reason);
    require(incumbents_intact, "a transit owner was left disconnected or a refused cut changed its path");
    require((cell.coord == captured_site && cell.pos == 7) ||
            (cell.coord == Coord{52, 91} && cell.pos == 143) ||
            (cell.coord == Coord{51, 90} && cell.pos == 3),
            std::format("unexpected driver site ({},{})/{}", cell.coord.x, cell.coord.y, cell.pos));
    require(router.routeTaskIsComplete(move), "the moved driver lost its original output to 29525/I2");
    require(cell.coord == observed_site && cell.pos == observed_pos && i0_completed,
            "I0 did not complete at the accepted placement");
    require(reserved_before_i0, "I5 had no provisional DST and pin at I0 entry");
    require(reserved_after_i0, "I0 routing consumed I5's provisional Landing");
    require(reservation.has_value(), "I5 began routing with its own Landing still reserved");

    const auto inputs = router.movingInputTasks(cell, move.net);
    require(inputs.size() == 6 && std::ranges::all_of(inputs, [&](const auto &input)
            { return router.routeTaskIsComplete(input); }),
            "Moving did not complete all six inputs in the same call");
    const auto owners = fpga::findNetOwnersByNode(*reservation->crossbar, fpga::CB_NODE_LOCAL, reservation->local);
    require(reservation->crossbar->isPinNodeLeased(reservation->local) && std::ranges::any_of(owners, [&](const auto &owner)
            {
                const auto &binding = owner.net->routes[owner.binding_index];
                return binding.to == &cell && binding.to_port == "I5";
            }), "the completed I5 route does not own its input pin");
    std::cout << std::format("29509 preserved all transit owners and finished all six inputs at ({},{})/{}. "
                             "Moving held ({},{})/DST_{} for I5 through I0 reconnection.\n",
                             cell.coord.x, cell.coord.y, cell.pos, reservation->crossbar->coord.x,
                             reservation->crossbar->coord.y, reservation->arrival);
}
// Replay the Example 1 relocation and check the live Landing leases through input reconnection.
// Called by runRoutingEngineRegression() for 8.89_moving_replays_blocked_sibling_landing.
} // namespace routing_engines
