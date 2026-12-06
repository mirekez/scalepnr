#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkProvedReplacement()
{
    Mesh mesh;
    auto requester = connection(mesh, {3, 3}, {7, 3});
    const auto proposed = mesh.line({{3, 3}, {4, 3}, {7, 3}});
    const auto victim = occupyJump(mesh, proposed[1]);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest scope(mesh.router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&mesh.router, proposed[1], requester, true,
                                            nullptr, false, false, proposed),
            "Takeoff rejected a proved replacement");
    expectPath(mesh.route(victim.task), victim.bypass);
    require(fpga::isRouteComplete(mesh.route(victim.task)),
            "the victim's replacement was incomplete when preemption returned");
    mesh.store(requester, proposed);
    require(scope.finish(true), "the requester could not use the proved Takeoff");
    mesh.audit();
}
// Check that the victim's complete replacement is present as soon as preemption succeeds.
// Called by case51().

void checkBothVictimsAreRequired()
{
    Mesh mesh;
    auto requester = connection(mesh, {2, 1}, {5, 1});
    auto one = connection(mesh, {1, 3}, {7, 3});
    auto two = connection(mesh, {1, 5}, {7, 5});
    const auto first = mesh.line({{1, 3}, {2, 3}, {3, 3}, {5, 3}, {7, 3}});
    const auto second = mesh.line({{1, 5}, {2, 5}, {3, 5}, {5, 5}, {7, 5}});
    const auto candidate = mesh.line({{2, 1}, {5, 1}});
    mesh.store(one, first);
    mesh.store(two, second);
    const auto &hop = first[3];
    mesh.jump(hop.from, hop.to, hop.local, hop.dst, 8);
    mesh.finalize();
    const std::vector<fpga::RouteCutNode> cuts{
        {first[3].from, fpga::CB_NODE_SRC, first[3].jump},
        {second[3].from, fpga::CB_NODE_SRC, second[3].jump}};
    require(!mesh.router.replacePreemptedRoutes(requester, cuts, candidate),
            "a requester was allowed to replace only one of its two victims");
    expectPath(mesh.route(one), first);
    expectPath(mesh.route(two), second);
    require(mesh.router.route_stats.preempt_success == 0 && mesh.router.pending_route_todo.empty(),
            "a failed proof published routing changes or queued work");
    mesh.audit();
}
// Check that even a proved first victim stays unchanged if another victim has no route.
// Called by case51().

} // namespace

void case51()
{
    checkProvedReplacement();
    checkBothVictimsAreRequired();
}
// Run the success and rejection checks for proving all replacement routes.
// Called by the numbered routing regression runner.
} // namespace routing_engines
