#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace clk
{
struct Clocks;
}

namespace fpga
{
struct Device;
}

namespace technology
{
struct Tech;
}

namespace pnr
{

// Routes dedicated/high-fanout nets independently from ordinary fabric nets.
class RouteClocks
{
  public:
    struct Stats
    {
        size_t clocks = 0;
        size_t buffers_placed = 0;
        size_t nets = 0;
        size_t sinks = 0;
        size_t routed = 0;
        size_t failed = 0;
        size_t graph_nodes = 0;
        size_t tile_visit_rejects = 0;
    };

    struct Failure
    {
        std::string net_name;
        int x = -1;
        int y = -1;
        uint8_t node_type = 0;
        int node = -1;

        // Test whether the clock router recorded a failed net.
        // Called by RouteClocks::routeDesign(), routeTaskTree() and routeTaskTreeBatch().
        explicit operator bool() const
        {
            return !net_name.empty();
        }

    };

    // Bind the dedicated clock router to the technology design and device.
    // Called by RouteDesign::routeDesign() and Tech::routeClocks(), with calls in multi_clock.cpp and src/tests/pnr/pnr.cpp.
    RouteClocks(technology::Tech &tech, fpga::Device &device);
    // Route the design's clock networks and collect clock routing failures and statistics.
    // Called by RouteDesign::routeDesign() and Tech::routeClocks(), with calls in multi_clock.cpp and src/tests/pnr/pnr.cpp.
    bool routeDesign(clk::Clocks &clocks);

    // Release protected clock branches before rebuilding a moved admission.
    // Called by RouteDesign::routeDesign(), with calls in 11.1_clock_repair_batches_released_branches.cpp.
    void releaseDirtyRoutes(bool preserve_routes);

    // Return the statistics from the dedicated clock routing pass.
    // Called by RouteDesign::routeDesign(), with calls in multi_clock.cpp and src/tests/pnr/pnr.cpp.
    const Stats &stats() const
    {
        return stats_;
    }

    // Return the failure details from the dedicated clock routing pass.
    // Called by RouteDesign::routeDesign().
    const Failure &failure() const
    {
        return failure_;
    }

  private:
    technology::Tech &tech_;
    fpga::Device &device_;
    Stats stats_;
    Failure failure_;
};

} // namespace pnr
