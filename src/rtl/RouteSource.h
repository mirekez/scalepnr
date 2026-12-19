#pragma once

#include "Inst.h"

#include <utility>

namespace rtl {

template <typename Stop>
inline std::pair<const Inst*, std::string> walkRouteSource(
    const Inst* inst, std::string port, Stop stop)
{
    // Cell attributes use a non-transparent string map. Construct its fixed
    // lookup key once, rather than allocating 21 bytes on every comparison.
    // Only the key is shared: attributes and alias connections remain live.
    static const std::string passthrough_attribute{"scalepnr_passthrough"};
    auto* current = const_cast<Inst*>(inst);
    for (size_t depth = 0; current && current->cell_ref.peer && depth < 64; ++depth) {
        auto kind = current->cell_ref->attributes.find(passthrough_attribute);
        if (kind == current->cell_ref->attributes.end() || kind->second != "source") break;
        Conn* input = nullptr;
        for (auto& conn : current->conns) {
            if (conn.port_ref.peer && conn.port_ref->type == Port::PORT_IN) {
                input = &conn;
                break;
            }
        }
        Conn* driver = input ? input->follow() : nullptr;
        if (!driver || !driver->inst_ref.peer || !driver->port_ref.peer ||
            driver->inst_ref.peer == current) break;
        current = driver->inst_ref.peer;
        port = driver->port_ref->makeName();
        if (stop(current, port)) break;
    }
    return {current, std::move(port)};
}
// Visit the upstream pins of generated source helpers, stopping at a requested pin.
// Called by routeSourceEndpoint() and attachNetRoute().
// Each input connection identifies the next instance and port in the chain.

inline std::pair<const Inst*, std::string> routeSourceEndpoint(
    const Inst* inst, std::string port)
{
    return walkRouteSource(inst, std::move(port), [](const Inst*, const std::string&) { return false; });
}
// Resolve the original driver through the entire generated source chain.
// Called by sameRouteSource(), sourceRouteKey(), sinkMoving(), Moving protection and diagnostics.

// Equal names or designators are insufficient: require the same resolved pin.
inline bool sameRouteSource(const Inst* left, const std::string& left_port,
                            const Inst* right, const std::string& right_port)
{
    if (!left || !right || left_port.empty() || right_port.empty()) return false;
    if (left == right && left_port == right_port) return true;
    return routeSourceEndpoint(left, left_port) == routeSourceEndpoint(right, right_port);
}

} // namespace rtl
