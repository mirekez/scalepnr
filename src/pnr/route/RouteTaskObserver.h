#pragma once

#include "RouteDesign.h"

namespace pnr::route_detail
{

// Observe a connection at the boundary of each routing call. The caller owns
// the observer and must keep it alive throughout the enclosing routing call.
struct RouteTaskObserver
{
    using Callback = absl::FunctionRef<void(const RouteDesign::RouteTask &,
                                            std::string_view, bool)>;

    inline static thread_local const Callback *current = nullptr;
};

} // namespace pnr::route_detail
