#pragma once

#include "Docking.h"
#include "JumpEncoding.h"
#include "RoutePreemption.h"
#include "RouteRepair.h"
#include "Tech.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"

#include <initializer_list>
#include <list>
#include <span>
#include <string_view>

namespace routing_engines
{

using fpga::Coord;
using fpga::Wire;
using Route = std::vector<Wire>;
using Task = pnr::RouteDesign::RouteTask;
using Engine = pnr::RouteSearchEngine;

// Report the exact assertion that failed.
// Used by the fixture and all numbered routing engine regressions.
void require(bool condition, std::string_view reason);

// Keep actual physical jump identities for assertions on compact and typed routes.
struct Jump
{
    Coord from;
    Coord to;
    int src;
    int dst;
    bool operator==(const Jump &) const = default;
};

constexpr int output_local = 10;
constexpr int input_local = 20;
constexpr int secondary_local = 21;
constexpr int landing_node = 32;
constexpr int background_output = 200;
constexpr int background_input = 201;
constexpr int background_dst = 202;
constexpr int background_joint = 203;

struct Mesh
{
    technology::Tech tech;
    pnr::RouteDesign &router = tech.route;
    fpga::Device &device = fpga::Device::current();
    Referable<rtl::Module> *module;
    Referable<rtl::Module> *primitive;
    std::list<Referable<rtl::Cell>> cells;

    Mesh();
    Mesh(int width, int height);
    fpga::Tile &tile(Coord at);
    void packable(Coord at);
    rtl::Inst &cell(Coord at, std::string_view name,
                    std::initializer_list<std::pair<const char *, bool>> ports,
                    bool pack = false, std::string_view type = "LUT6", int pos = 3);
    rtl::Net &net(rtl::Inst &from, std::string_view out, rtl::Inst &to,
                  std::string_view in, std::string_view name);
    Task task(rtl::Net &signal, rtl::Inst &from, rtl::Inst &to,
              std::string_view in = "I0", std::string_view out = "O");
    void arc(Coord at, fpga::CBNodeNameType from_type, int from,
             fpga::CBNodeNameType to_type, int to);
    Wire jump(Coord from, Coord to, int input, int dst = landing_node,
              int lane = 0, bool takeoff = false, int joint = -1);
    void ground(Route &route, Coord at, int dst, int local = input_local,
                int joint = -1);
    Wire pin(Coord at, int node, bool output);
    Route line(std::initializer_list<Coord> tiles, int out = output_local,
               int in = input_local, int lane = 0);
    size_t store(const Task &task, Route route);
    const Route &route(const Task &task);
    void cut(const Task &task, size_t binding, Coord at, int src);
    void finalize();
    void audit();
};

// Require exact physical jumps in route order, ignoring compact/typed storage differences.
// Used by the numbered regressions for both committed and returned paths.
void expectPath(const Route &route, const Route &expected);

// Check the retained physical route and oriented boundaries after a failed Repair.
// Used by the GAP regressions that deliberately exhaust their search.
void expectTrimmedGap(const Route &route, const Route &before);

// Read the number of expansions for the selected engine.
// Used by the numbered regressions to distinguish engine dispatch from route success.
std::uint64_t work(Engine engine);

// Connect two placed LUT endpoints on an ordinary physical net.
// Used by the fixed wire, Docking and Repair fixtures.
Task connection(Mesh &mesh, Coord source, Coord sink);

// Install a real transit owner through the contested jump and a free bypass.
// Used by the Takeoff, Grounding and blocking Repair fixtures.
struct Transit
{
    Task task;
    Route original;
    Route bypass;
    size_t binding;
};

Transit occupyJump(Mesh &mesh, const Wire &jump, bool landing_only = false);

// Verify an exhausted cut's queued trunk and complete it through its stage dispatcher.
void routeReleasedTransit(Mesh &mesh, const Task &task, const Route &expected, bool moving);

// Run the fixed-endpoint forward search from a LOCAL or retained DST.
// Used where a test must isolate the angle-guided engine from task dispatch.
bool fixedTrace(Mesh &mesh, const Task &task, Coord start, int node, Route &route,
                bool from_dst = false, bool preempt = false);

} // namespace routing_engines
