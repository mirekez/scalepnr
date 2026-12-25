#pragma once

#include <string_view>

namespace pnr
{
inline bool matchesRouteFilter(std::string_view filters, std::string_view route)
{
    if (filters == "*")
        return true;
    while (!filters.empty())
    {
        const auto separator = filters.find_first_of(";\n");
        const auto filter = filters.substr(0, separator);
        if (!filter.empty() && route.find(filter) != std::string_view::npos)
            return true;
        if (separator == std::string_view::npos)
            break;
        filters.remove_prefix(separator + 1);
    }
    return false;
}
// Match a route name against the nonempty substrings in a diagnostic filter.
// Called by routeDebugMatches() and RouteTaskTiming::RouteTaskTiming().
// Each variable-length name requires a separate substring comparison.
} // namespace pnr
