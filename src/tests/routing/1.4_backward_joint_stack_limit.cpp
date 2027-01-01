#include "Mesh.h"
#include "FastSearch.h"

#if defined(__linux__) || defined(__APPLE__)
#include <pthread.h>
#endif

namespace routing_engines
{

// Verify immediate acceptance and recovery after the first branch exhausts stack space.
// Called by runRoutingEngineRegression() for 1.4_backward_joint_stack_limit.
void case14()
{
    using namespace fpga;
    CBType crossbar;
    constexpr int src = 64, deep_arrival = 16, short_arrival = 17;
    constexpr int first_joint = 1, last_joint = 1024, short_joint = last_joint + 1;
    crossbar.dst_joint[deep_arrival].nodes.setBit(first_joint);
    for (int joint = first_joint; joint < last_joint; ++joint)
        crossbar.joint_joint[joint].nodes.setBit(joint + 1);
    crossbar.joint_src[last_joint].nodes.setBit(src);
    crossbar.dst_joint[short_arrival].nodes.setBit(short_joint);
    crossbar.joint_src[short_joint].nodes.setBit(src);
    crossbar.rebuildOutgoingSrcs();
    const auto reverse = pnr::CrossbarTraversal::backwardMasks(crossbar);
    pnr::DirectionMasks directions;
    directions[CBType::hopDirectionIndex({1, 0})].nodes.setBit(short_arrival);
    directions[CBType::hopDirectionIndex({-1, 0})].nodes.setBit(deep_arrival);
    int checks = 0, offers = 0;
    const bool accepted = pnr::visitAllBackwardTransit(crossbar, reverse, &directions, {1, 0}, src, {}, {},
        [&](int dst, const pnr::CrossbarPath *path)
        {
            ++offers;
            return dst == short_arrival && path && path->depth == 1 && path->bridge.node == short_joint;
        }, [&] { return ++checks > 16; });
    require(accepted && offers == 1 && checks <= 16,
            "backward transit scanned the deep branch before accepting an adjacent JOINT");

    CBState state;
    std::vector<int> arrivals;
    // Only count arrivals after the real recursive lease check reaches the end of the chain.
    // Called on the main thread and on the reduced-stack worker in case14().
    auto search = [&]
    {
        pnr::visitAllBackwardTransit(crossbar, reverse, &directions, {-1, 0}, src, {}, {},
            [&](int dst, const pnr::CrossbarPath *path)
            {
                return pnr::withTransitLeases(state, path, [&]
                {
                    arrivals.push_back(dst);
                    return false;
                });
            }, [] { return false; });
    };
    search();
    require(arrivals == std::vector<int>{deep_arrival, short_arrival},
            "both arrival paths must fit on the main thread stack");

#if defined(__linux__) || defined(__APPLE__)
    arrivals.clear();
    pthread_attr_t attributes;
    require(pthread_attr_init(&attributes) == 0, "could not initialize worker attributes");
    const int sized = pthread_attr_setstacksize(&attributes, 128 * 1024);
    pthread_t worker;
    // Run the same reverse search on the smaller stack.
    // Called by pthread_create() in case14().
    const auto run_on_worker = [](void *data) -> void *
    {
        (*static_cast<decltype(search) *>(data))();
        return nullptr;
    };
    const int started = sized == 0 ? pthread_create(&worker, &attributes, run_on_worker, &search) : sized;
    pthread_attr_destroy(&attributes);
    require(started == 0, "could not start the reduced-stack worker");
    require(pthread_join(worker, nullptr) == 0, "could not join the reduced-stack worker");
    require(state.joint_busy.nodes == NodeMask{}, "a refused arrival left a JOINT leased");
    require(std::ranges::find(arrivals, deep_arrival) == arrivals.end(),
            "the deep route fits on the worker stack and did not exercise the limit");
    require(arrivals == std::vector<int>{short_arrival},
            "the shorter route disappeared after the deep branch reached the stack limit");
#endif
}

} // namespace routing_engines
