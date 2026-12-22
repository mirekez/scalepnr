#pragma once

#include "RoutePreemption.h"
#include <set>

namespace pnr
{
// A placement owns this plan only until its incoming route and all new trunks are proved.
struct MovedSourceTrunks
{
    struct Branch
    {
        fpga::NetRouteRef ref;
        size_t keep_from;
        size_t parent = 0;
        size_t parent_end = 0;
    };
    struct Trunk
    {
        std::vector<Branch> branches;
        std::vector<fpga::Wire> prefix;
    };
    std::vector<Trunk> trunks;
    std::set<std::pair<rtl::Net *, size_t>> retained;

    bool planReconnections(RouteDesign &router, const std::vector<rtl::Net *> &nets,
                           const std::unordered_set<rtl::Inst *> &moving,
                           bool backward = false, const std::string &only_port = {});
    void install();
};
}
