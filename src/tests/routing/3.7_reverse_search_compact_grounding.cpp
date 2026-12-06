#include "Mesh.h"

namespace routing_engines
{

// Route from a driver LOCAL through a sink's compact ingress after reversing direction.
// Called by runRoutingEngineRegression() for 3.7_reverse_search_compact_grounding.
void case37()
{
    Mesh mesh;
    constexpr Coord driver{1, 3}, relay{3, 3}, sink{6, 3};
    auto task = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, relay, sink});
    mesh.finalize();

    const auto before_join = work(Engine::backward_join);
    require(mesh.router.routeNetTask(task),
            "the reverse search did not start from the available compact sink ingress");
    require(work(Engine::backward_join) > before_join,
            "the route did not use the reverse search");
    require(mesh.router.routeTaskIsComplete(task),
            "the reverse search did not produce a complete binding");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
