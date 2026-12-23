#pragma once

#include "Net.h"
#include "Wire.h"

#include <absl/container/flat_hash_map.h>
#include <utility>
#include <string_view>
#include <tuple>
#include <vector>

namespace fpga
{
inline void discardDuplicateEmptyBindings(rtl::Net &net)
{
    if (net.routes.size() < 2)
        return;

    // Endpoint strings remain in place until all comparisons are finished.
    using Key = std::tuple<rtl::Inst *, rtl::Inst *, std::string_view, std::string_view, std::string_view>;
    std::vector<bool> discard;
    {
        absl::flat_hash_map<Key, size_t> first;
        for (size_t i = 0; i < net.routes.size(); ++i)
        {
            auto &binding = net.routes[i];
            auto [it, unique] = first.try_emplace(Key{binding.from, binding.to, binding.from_port,
                                                     binding.to_port, binding.route_name}, i);
            if (unique)
                continue;
            const auto *prior = routeBindingStorage(net.routes[it->second]);
            const auto *current = routeBindingStorage(binding);
            if (current && !current->empty() && prior && !prior->empty())
                continue;
            if (discard.empty())
                discard.resize(net.routes.size());
            if (!current || current->empty())
                discard[i] = true;
            else
            {
                discard[it->second] = true;
                it->second = i;
            }
        }
    }
    if (discard.empty())
        return;
    size_t kept = 0;
    for (size_t i = 0; i < net.routes.size(); ++i)
        if (!discard[i])
        {
            if (kept != i)
                net.routes[kept] = std::move(net.routes[i]);
            ++kept;
        }
    net.routes.resize(kept);
    net.invalidateRouteLookup();
    net.invalidateRouteIdLookup();
}
// Keep every live route or the first empty record for each exact connection on one net.
// Called by retargetNetRouteSourceBindings() and sinkMoving() after resolving source adapters.
// Each branch has its own source, sink, ports, name and storage. Compaction preserves surviving route IDs.
} // namespace fpga
