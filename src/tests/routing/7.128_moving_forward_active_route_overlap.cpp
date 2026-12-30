#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{
namespace
{
enum class Owner { none, sibling, active };

// Vary the owner of the second JUMP in the unique corridor. For the rollback
// check, leave the terminal connected but make the only new site unpackable.
void checkForwardOverlap(Owner owner, bool allow_target = true)
{
    Mesh mesh(16, 6);
    constexpr Coord source{1, 4}, entry{3, 4}, arrival{5, 4}, target{13, 4}, old{15, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    auto &other = mesh.cell({1, 1}, "sibling", {{"I0", false}});
    driver.outline.fixed = other.outline.fixed = true;
    if (allow_target)
        mesh.packable(target);
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &shared = mesh.net(driver, "O", other, "I0", "trigger");
    require(&shared == &net, "the sibling must use the trigger net");
    auto task = mesh.task(net, driver, sink);
    auto sibling = mesh.task(net, driver, other);

    // Only the target has an input arc. The contested JUMP is outside
    // the ordinary reverse Landing window of both the target and old site.
    const Route expected = mesh.line({source, entry, arrival, {7, 4}, {9, 4}, {11, 4}, target});
    const Wire &hop = expected[2];
    mesh.finalize();
    auto &src = mesh.tile(entry).cb.src_busy.nodes;
    auto &dst = mesh.tile(arrival).cb.dst_busy.nodes;
    require(!src.testBit(hop.jump) && !dst.testBit(hop.dst),
            "the corridor must be free before registering its owner");
    if (owner != Owner::none)
    {
        const auto id = mesh.store(owner == Owner::active ? task : sibling, {hop});
        // As in 7.125 the compact JUMP has no following edge to lease its DST.
        require(!dst.testBit(hop.dst), "unexpected terminal DST lease");
        dst.setBit(hop.dst);
        require(src.testBit(hop.jump) && dst.testBit(hop.dst) &&
                    pnr::route_detail::movingConnectedPrefixSize(net.routes[id]) == 0,
                "the leased interior JUMP must not supply a retained start");
    }
    require(!mesh.router.routeTaskIsComplete(task), "trigger already complete before Moving");
    mesh.audit();

    mesh.router.moving_stage = true;
    mesh.router.route_preemption_enabled = false;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool routed = mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(work(Engine::moving_destination) > before, "Moving skipped Forward placement search");
    if (owner == Owner::sibling || !allow_target)
    {
        require(!routed && sink.coord == old && !mesh.router.routeTaskIsComplete(task),
                allow_target ? "Forward crossed the disconnected same-net sibling"
                             : "failed Forward search did not restore the original placement");
        const auto &saved = mesh.route(owner == Owner::active ? task : sibling);
        require(saved.size() == 1 && saved.front().from == entry && saved.front().to == arrival &&
                    saved.front().jump == hop.jump && saved.front().dst == hop.dst &&
                    saved.front().owns_anchor,
                "the failed move changed the original binding's leased JUMP");
    }
    else
    {
        require(routed, std::string(owner == Owner::none ? "free corridor: " : "active overlap: ") + reason);
        require(sink.coord == target && mesh.router.routeTaskIsComplete(task),
                "Forward did not complete the trigger at the only reachable site");
        const auto &path = mesh.route(task);
        require(!path.empty() && path.front().type != Wire::WIRE_FORK,
                "Forward joined a retained fragment instead of tracing the corridor");
        expectPath(path, expected);
    }
    require(src.testBit(hop.jump) && dst.testBit(hop.dst),
            "the surviving route lost a lease on the interior JUMP");
    mesh.audit();
}
} // namespace

// Exercise Forward transit rather than a retained start or a retained tail join.
// Called by runRoutingEngineRegression() for 7.128_moving_forward_active_route_overlap.
void case7128()
{
    checkForwardOverlap(Owner::none);
    checkForwardOverlap(Owner::sibling);
    checkForwardOverlap(Owner::active, false);
    checkForwardOverlap(Owner::active);
}
} // namespace routing_engines
