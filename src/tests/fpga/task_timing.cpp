#include "RouteTaskTiming.h"

#include <sstream>
#include <stdexcept>

int main() {
    setenv("SCALEPNR_PROFILE_TASK_NET", "signal_70;;signal_71\nsignal_73", 1);
    std::ostringstream output;
    struct Capture {
        std::streambuf* old = nullptr;
        ~Capture() { std::cout.rdbuf(old); }
    } capture{std::cout.rdbuf(output.rdbuf())};
    auto require = [](bool ok, const char* why) { if (!ok) throw std::runtime_error(why); };
    {
        // Unrelated tasks cannot enable timing or produce records.
        pnr::RouteTaskTiming ignored("move", "signal_72");
        require(!ignored.enabled() && !pnr::RouteTaskTiming::current, "unselected scope activated");
    }
    require(output.str().empty(), "disabled scope printed output");
    {
        pnr::RouteTaskTiming task("move", "prefix.signal_71");
        {
            // Nested input aliases inherit selection without enabling node traces.
            pnr::RouteTaskTiming input("input", "input_13");
            require(input.enabled() && pnr::RouteTaskTiming::current == &input, "nested input lost selection");
            input.x=4; input.y=7; input.expanded=709467; input.cached=true; input.result="failed";
        }
        // Ending a nested scope restores its live parent.
        require(pnr::RouteTaskTiming::current == &task, "parent timing scope not restored");
    }
    require(!pnr::RouteTaskTiming::current, "timing leaked to another task");
    {
        pnr::RouteTaskTiming another("move", "signal_73.output");
        require(another.enabled(), "a second selected route lost its timing records");
    }
    const auto text=output.str();
    require(text.find("parent=1 phase=\"input\"") != std::string::npos &&
            text.find("target=(4,7)") != std::string::npos &&
            text.find("cached=1 expanded=709467") != std::string::npos &&
            text.find("exclusive_seconds=") != std::string::npos, "missing attribution or counters");
    size_t records=0;
    for(char c:text) records+=c=='\n';
    // Even a large search emits only one begin/end pair, never per-node output.
    require(records==6, "unexpected number of task timing records");
}
// Verify selection of separate routes and attribution of nested input timings.
// Called by CTest as fpga.task_timing.
// Count variable-length text records by their line endings.
