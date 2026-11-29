#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace fpga
{
struct Device;
}

namespace rtl
{
struct Conn;
struct Inst;
struct Net;
} // namespace rtl

namespace technology
{
struct Tech;
}

namespace pnr
{

// Discovers logical constant-one loads and gives them one stable physical-net
// identity. RouteDesign owns all path search, scheduling, and repair.
class RouteVCC
{
  public:
    struct Sink
    {
        rtl::Inst *inst = nullptr;
        std::string port;
        std::string route_name;
    };

    struct PreparedRoutes
    {
        rtl::Inst *source = nullptr;
        rtl::Net *net = nullptr;
        std::vector<Sink> sinks;

        // Test whether constant routing produced both a physical driver and a net.
        // Called by RouteDesign::routeDesign(), with calls in src/tests/pnr/pnr.cpp.
        explicit operator bool() const
        {
            return source && net;
        }

    };

    struct Stats
    {
        size_t logical_sinks = 0;
        size_t prepared_sinks = 0;
    };

    // Bind the constant-route preparer to the technology design and device.
    // Called by RouteDesign::routeDesign(), with calls in src/tests/pnr/pnr.cpp.
    RouteVCC(technology::Tech &tech, fpga::Device &device);
    // Prepare the constant-one loads and their physical source bindings.
    // Called by RouteDesign::routeDesign(), with calls in src/tests/pnr/pnr.cpp.
    PreparedRoutes prepareDesign();
    // Prepare the constant-zero loads and their physical source bindings.
    // Called by RouteDesign::routeDesign(), with calls in src/tests/pnr/pnr.cpp.
    PreparedRoutes prepareGroundDesign();

    // Return the counts collected while preparing constant routing.
    // No in-tree callers.
    const Stats &stats() const
    {
        return stats_;
    }

  private:
    technology::Tech &tech_;
    fpga::Device &device_;
    Stats stats_;

    // Build the constant nets and source-to-load bindings for the requested polarity.
    // Called by RouteVCC::prepareDesign() and RouteVCC::prepareGroundDesign().
    PreparedRoutes prepareConstantDesign(rtl::Conn *constant, bool one);
};

} // namespace pnr
