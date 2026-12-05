#include "route/RouteDump.h"
#include "FastSearch.h"
#include "Docking.h"
#include "RoutePreemption.h"
#include "RouteHelpers.h"
#include "RegBunch.h"
#include "TimingPath.h"
#include "Device.h"
#include "JumpEncoding.h"
#include "Wire.h"
#include "RouteRepair.h"
#include "route/RouteDesign.h"
#include "route/RouteMoving.h"
#include "route/TraceRouteBackward.h"
#include "route/TraceRouteForward.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <format>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <unistd.h>

namespace {
using fpga::Coord;
using fpga::Tile;
using fpga::Wire;
using Route = std::vector<Wire>;

void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
bool same(Coord a, Coord b) { return a.x == b.x && a.y == b.y; }

// Capture existing production diagnostics; restore caller settings on failure.
struct SourceRepairTrace {
  char path[64]="/tmp/scalepnr-source-repair-XXXXXX";
  std::map<std::string,std::string> old;
  explicit SourceRepairTrace(const std::string &net) {
    int fd=mkstemp(path);
    require(fd>=0,"cannot create source-repair trace"); close(fd);
    for (const char *key:{"SCALEPNR_AUDIT_SOURCE_REACHABILITY","SCALEPNR_SOURCE_REACHABILITY_LOG"})
      if (const char *value=std::getenv(key)) old[key]=value;
    setenv("SCALEPNR_AUDIT_SOURCE_REACHABILITY",net.c_str(),1);
    setenv("SCALEPNR_SOURCE_REACHABILITY_LOG",path,1);
  }
  ~SourceRepairTrace() {
    for (const char *key:{"SCALEPNR_AUDIT_SOURCE_REACHABILITY","SCALEPNR_SOURCE_REACHABILITY_LOG"}) {
      auto it=old.find(key);
      if(it==old.end()) unsetenv(key); else setenv(key,it->second.c_str(),1);
    }
    unlink(path);
  }
};

struct RepairDecisionTrace {
  std::FILE *file=std::tmpfile();
  int saved=dup(STDERR_FILENO);
  bool had_setting=std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR")!=nullptr;
  std::string old=had_setting?std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR"):"";
  RepairDecisionTrace() {
    require(file && saved>=0,"cannot capture repair decisions");
    std::fflush(stderr);
    require(dup2(fileno(file),STDERR_FILENO)>=0,"cannot redirect repair decisions");
    setenv("SCALEPNR_DEBUG_ROUTE_REPAIR","1",1);
  }
  ~RepairDecisionTrace() {
    std::fflush(stderr); dup2(saved,STDERR_FILENO); close(saved); std::fclose(file);
    if(had_setting) setenv("SCALEPNR_DEBUG_ROUTE_REPAIR",old.c_str(),1);
    else unsetenv("SCALEPNR_DEBUG_ROUTE_REPAIR");
  }
  std::string read() {
    std::fflush(stderr); std::rewind(file);
    std::string text; char buffer[4096];
    while(size_t n=std::fread(buffer,1,sizeof(buffer),file)) text.append(buffer,n);
    return text;
  }
};

struct GapFailureTrace {
  std::ostringstream output;
  std::streambuf *saved = nullptr;
  bool had_setting = std::getenv("SCALEPNR_DEBUG_GAP_FAILURE_NET") != nullptr;
  std::string old = had_setting ? std::getenv("SCALEPNR_DEBUG_GAP_FAILURE_NET") : "";
  explicit GapFailureTrace(const char *route) {
    setenv("SCALEPNR_DEBUG_GAP_FAILURE_NET", route, 1);
    saved = std::cout.rdbuf(output.rdbuf());
  }
  ~GapFailureTrace() {
    std::cout.rdbuf(saved);
    if (had_setting) setenv("SCALEPNR_DEBUG_GAP_FAILURE_NET", old.c_str(), 1);
    else unsetenv("SCALEPNR_DEBUG_GAP_FAILURE_NET");
  }
  std::string read() const { return output.str(); }
};

// Numeric replay of the two-state failed repair recorded in Example 1.
// Preserve the victim's six paths, cut boundaries, outgoing choices and busy
// landings. All textual names are synthetic. Unrelated owner routes outside
// this frontier are short synthetic paths, not a copy of the complete chip.
// In particular, busy bits are NEVER installed without route owners.
struct Signal {
  Referable<rtl::Net> net;
  Referable<rtl::Cell> driver_cell;
  rtl::Inst driver;
  std::deque<Referable<rtl::Cell>> sink_cells;
  std::deque<rtl::Inst> sinks;
};

struct Fixture {
  fpga::Device &device = fpga::Device::current();
  std::map<int, std::unique_ptr<Signal>> signals;
  std::vector<Tile *> tiles;
  int auxiliary = 0;
  std::string node_pattern;

  explicit Fixture(int height = 40, int width = 40) {
    device.tile_grid.clear();
    device.cb_types.clear();
    device.cb_types.reserve(256);
    device.grid_spec.size = {width, height};
    device.size_width = width; device.size_height = height;
    device.tile_grid.resize(width * height);
    for (int y = 0; y < height; ++y) for (int x = 0; x < width; ++x) {
      auto &t = device.tile_grid[y * width + x];
      t.coord = t.cb_coord = {x, y};
    }
  }

  Tile &tile(Coord c) {
    auto *t = device.getTile(c.x, c.y);
    require(t != nullptr, "fixture coordinate outside grid");
    if (!t->cb_type) {
      require(device.cb_types.size() < device.cb_types.capacity(), "CB storage moved");
      const int id = device.cb_types.size();
      device.cb_types.emplace_back();
      auto &cb = device.cb_types.back();
      cb.type_id = cb.base_type_id = id;
      cb.name = "matrix_" + std::to_string(7001 + id * 31);
      t->cb_type = &cb;
      t->cb.type = &cb;
      t->full_name = "tile_" + std::to_string(c.y * device.size_width + c.x);
      tiles.push_back(t);
    }
    return *t;
  }

  void name(Coord c, fpga::CBNodeNameType kind, int id) {
    if (!node_pattern.empty()) {
      tile(c).cb_type->rememberNodeName(kind, id,
          std::format("{}_x{:02}_y{:02}_k{}_n{:04}", node_pattern, c.x, c.y, int(kind), id));
      return;
    }
    tile(c).cb_type->rememberNodeName(kind, id,
        "node_" + std::to_string((static_cast<unsigned>(id) * 2654435761U) ^
                                  (static_cast<unsigned>(kind) * 101U)));
  }

  using Node=std::tuple<int,int,int,int>;
  // Import only eligible numeric edges; resource names are generated locally.
  void arc(Node a,Node b) {
    auto [x,y,kind,id]=a; auto [nx,ny,nkind,nid]=b;
    auto &at=tile({x,y}); auto &to=tile({nx,ny}); auto &cb=*at.cb_type;
    name({x,y},static_cast<fpga::CBNodeNameType>(kind),id);
    name({nx,ny},static_cast<fpga::CBNodeNameType>(nkind),nid);
    if(kind==fpga::CB_NODE_SRC && nkind==fpga::CB_NODE_DST) {
      auto &jumps=cb.dst_by_src[id];
      for(const auto &j:jumps)
        if(same(j.delta,Coord{nx-x,ny-y}) && j.dsts.nodes.testBit(nid)) return;
      fpga::CBType::ResolvedJump j{}; j.delta={nx-x,ny-y};
      j.target_tile_coord=true; j.target_cb_type_id=to.cb_type->type_id;
      j.dsts.nodes.setBit(nid); jumps.push_back(j); return;
    }
    if(kind==fpga::CB_NODE_LOCAL && (x!=nx || y!=ny)) {
      fpga::CBType::ResolvedLocal l{}; l.delta={nx-x,ny-y};
      l.target_cb_type_id=to.cb_type->type_id;
      l.target_node_type=static_cast<fpga::CBNodeNameType>(nkind);
      l.target_nodes.setBit(nid); cb.local_by_local[id].push_back(l); return;
    }
    require(x==nx && y==ny,"unexpected cross-tile non-jump arc");
    if(kind==fpga::CB_NODE_LOCAL && nkind==fpga::CB_NODE_SRC) cb.local_src[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_LOCAL && nkind==fpga::CB_NODE_LOCAL) cb.local_local[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_LOCAL && nkind==fpga::CB_NODE_JOINT) cb.local_joint[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_DST && nkind==fpga::CB_NODE_SRC) cb.dst_src[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_DST && nkind==fpga::CB_NODE_LOCAL) cb.dst_local[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_DST && nkind==fpga::CB_NODE_JOINT) cb.dst_joint[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_SRC && nkind==fpga::CB_NODE_JOINT) cb.src_joint[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_JOINT && nkind==fpga::CB_NODE_SRC) cb.joint_src[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_JOINT && nkind==fpga::CB_NODE_LOCAL) cb.joint_local[id].nodes.setBit(nid);
    else if(kind==fpga::CB_NODE_JOINT && nkind==fpga::CB_NODE_JOINT) cb.joint_joint[id].nodes.setBit(nid);
    else require(false,"unknown snapshot arc");
  }

  // Read each typed arc of a captured frontier, checking its recorded size.
  // Used by the frontier loader and the wide replay's SRC ID assignment.
  // Each snapshot row can contain a different number of target arcs.
  template <typename Visit>
  static void readFrontier(const std::string &file, size_t expected, bool grouped,
                           Visit visit) {
    std::ifstream edges(std::filesystem::path(__FILE__).parent_path()/file);
    require(bool(edges),"missing frontier snapshot");
    int x,y,kind,id,nx,ny,nkind,nid; size_t count=0;
    while(edges>>x>>y>>kind>>id) {
      size_t targets=1;
      if(grouped) require(bool(edges>>targets) && targets<4096,"invalid frontier group");
      for(size_t i=0;i<targets;++i) {
        require(bool(edges>>nx>>ny>>nkind>>nid),"truncated frontier edge");
        visit(Node{x,y,kind,id}, Node{nx,ny,nkind,nid}); ++count;
      }
    }
    require(edges.eof() && count==expected,"incomplete frontier snapshot");
  }

  // Install a captured frontier with its recorded node identities.
  // Used by the frontier replay fixtures that keep their original IDs.
  void loadFrontier(const std::string &file,size_t expected,bool grouped=true) {
    readFrontier(file, expected, grouped, [&](Node from, Node to) { arc(from, to); });
  }

  Wire pin(Coord c, int local, bool output) {
    name(c, fpga::CB_NODE_LOCAL, local);
    Wire w;
    w.type = Wire::WIRE_TILE_PIN;
    w.from = w.to = c;
    w.local = local;
    w.setEndpoint({.resource = c, .pin_dir = output ? 1 : 0});
    return w;
  }

  Wire edge(Coord from, Coord to, int local, int src, int dst, int pos = 1) {
    auto &cb = *tile(from).cb_type;
    auto &target = tile(to);
    name(from, pos == 0 ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST, local);
    name(from, fpga::CB_NODE_SRC, src);
    name(to, fpga::CB_NODE_DST, dst);
    if (pos == 0) cb.local_src[local].nodes.setBit(src);
    else cb.dst_src[local].nodes.setBit(src);
    auto &jumps = cb.dst_by_src[src];
    if (jumps.empty()) {
      fpga::CBType::ResolvedJump jump{};
      jump.delta = to - from;
      // Fixture coordinates are physical grid coordinates. Resolve them
      // directly, including Tiles introduced by the later real-path import.
      jump.target_tile_coord = true;
      jump.target_cb_type_id = target.cb_type->type_id;
      jump.dsts.nodes.setBit(dst);
      jumps.push_back(jump);
    } else {
      require(jumps.size() == 1 && same(jumps.front().delta, to - from) &&
              jumps.front().dsts.nodes.testBit(dst), "inconsistent synthetic physical jump");
    }
    target.incoming_dst_nodes.setBit(dst);
    Wire w;
    w.from = from; w.to = to; w.local = local;
    w.jump = w.route_jump = src; w.dst = dst; w.pos = pos;
    w.owns_dst = pos != 2;
    return w;
  }

  void terminal(Route &r, Coord c, int dst, int local, int joint = -1, int joint2 = -1) {
    auto &cb = *tile(c).cb_type;
    if (joint < 0) cb.dst_local[dst].nodes.setBit(local);
    else {
      cb.dst_joint[dst].nodes.setBit(joint2 < 0 ? joint : joint2);
      if (joint2 >= 0) {
        name(c, fpga::CB_NODE_JOINT, joint2);
        cb.joint_joint[joint2].nodes.setBit(joint);
      }
      name(c, fpga::CB_NODE_JOINT, joint);
      cb.joint_local[joint].nodes.setBit(local);
    }
    Wire w;
    w.from = w.to = c; w.local = dst; w.pos = 1;
    w.joint = joint; w.joint2 = joint2;
    r.push_back(w);
    r.push_back(pin(c, local, false));
  }

  Signal &signal(int id) {
    auto &s = signals[id];
    if (!s) {
      s = std::make_unique<Signal>();
      s->net.name = "signal_" + std::to_string(id);
      s->driver_cell.type = "logic_731";
      s->driver_cell.name = "cell_" + std::to_string(id) + "_source";
      s->driver.cell_ref.set(&s->driver_cell);
    }
    return *s;
  }

  Route &install(int id, Route r, const char *from_port = "out",
                 const char *to_port = "in", const char *endpoint_type = nullptr,
                 int endpoint_pos = -1) {
    auto &s = signal(id);
    if (s.sinks.empty()) s.driver.tile.set(&device.tile_grid[r.front().from.y*device.size_width+r.front().from.x]);
    else require(same(s.sinks.front().wires.front().front().from,r.front().from) &&
                 s.sinks.front().wires.front().front().local==r.front().local,
                 "one signal has inconsistent physical source endpoints");
    s.sinks.emplace_back();
    auto &sink = s.sinks.back();
    s.sink_cells.emplace_back();
    s.sink_cells.back().type = "logic_731";
    s.sink_cells.back().name = "cell_" + std::to_string(id) + "_sink_" +
                              std::to_string(s.sinks.size());
    sink.cell_ref.set(&s.sink_cells.back());
    sink.tile.set(&device.tile_grid[r.back().from.y*device.size_width+r.back().from.x]);
    if (endpoint_type) {
      s.driver_cell.type = s.sink_cells.back().type = endpoint_type;
      s.driver.pos = sink.pos = endpoint_pos;
      for (auto [wire, port] : {std::pair{&r.front(), from_port},
                                std::pair{&r.back(), to_port}}) {
        wire->pos = endpoint_pos;
        auto endpoint = wire->endpoint();
        endpoint.cell_type = endpoint_type;
        endpoint.port = port;
        endpoint.resource_node = tile(endpoint.resource).getResourceNodeNum(
            endpoint_type, port, endpoint_pos,
            endpoint.pin_dir == fpga::TILE_PIN_OUTPUT ? fpga::TILE_PIN_OUTPUT
                                                     : fpga::TILE_PIN_INPUT,
            wire->local);
        wire->setEndpoint(endpoint);
      }
    }
    // The test starts with committed routes. Reconstruct every lease from
    // those fragments, including boundaries on both sides of explicit gaps.
    for (const auto &w : r) {
      auto &t = tile(w.from);
      if (w.type == Wire::WIRE_TILE_PIN) {
        t.cb.local_busy.nodes.setBit(w.local);
        t.pin_state.leased_nodes.setBit(w.local);
      } else if (w.type == Wire::WIRE_CROSSBAR) {
        if (w.pos != 0 && w.owns_dst) t.cb.dst_busy.nodes.setBit(w.local);
        if (w.jump >= 0) t.cb.src_busy.nodes.setBit(w.jump);
        if (w.joint >= 0) t.cb.joint_busy.nodes.setBit(w.joint);
        if (w.joint2 >= 0) t.cb.joint_busy.nodes.setBit(w.joint2);
        if (w.owns_landing) tile(w.to).cb.dst_busy.nodes.setBit(w.dst);
      }
    }
    sink.wires.push_back(std::move(r));
    const auto index = fpga::attachNetRoute(s.net, sink, 0, &s.driver, &sink,
        from_port, to_port, s.net.name + "_branch_" + std::to_string(s.sinks.size() - 1));
    fpga::registerNetRouteTiles(s.net, sink.wires.front(), index);
    return sink.wires.front();
  }

  Route prefix(size_t binding, size_t count) {
    auto &old = signal(162539).sinks[binding].wires.front();
    Route r(old.begin(), old.begin() + count);
    for (auto &w : r) w.shared = true;
    return r;
  }

  // Install the original requester tree before applying the captured cuts.
  // Used by the main Fanout gap replay.
  void victim()
  {
    Route r{pin({25,28},149,true), edge({25,28},{22,29},149,246,3843,0),
            edge({22,29},{22,29},3843,23,23)};
    terminal(r,{22,29},23,86,12,26); install(162539,std::move(r));
    r=prefix(0,2);
    r.push_back(edge({22,29},{21,30},3843,3619,3619,2));
    r.push_back(edge({21,30},{25,34},3619,819,819));
    r.push_back(edge({25,34},{22,34},819,3846,3842));
    r.push_back(edge({22,34},{22,33},3842,249,244));
    terminal(r,{22,33},244,83); install(162539,std::move(r));
    r=prefix(1,3);
    r.push_back(edge({21,30},{16,30},3619,3846,3842,2));
    r.push_back(edge({16,30},{16,29},3842,249,244));
    r.push_back(edge({16,29},{16,28},244,248,242));
    r.push_back(edge({16,28},{15,27},242,3809,3809));
    r.push_back(edge({15,27},{15,25},3809,247,241));
    r.push_back(edge({15,25},{21,25},241,1024,1024));
    r.push_back(edge({21,25},{16,25},1024,3841,3846));
    r.push_back(edge({16,25},{15,24},3846,3809,3809));
    r.push_back(edge({15,24},{11,20},3809,3537,3537));
    r.push_back(edge({11,20},{11,14},3537,161,161));
    r.push_back(edge({11,14},{12,14},161,256,256));
    r.push_back(edge({12,14},{12,15},256,16,19));
    r.push_back(edge({12,15},{12,17},19,64,64));
    terminal(r,{12,17},64,106,8,22); install(162539,std::move(r));
    r=prefix(1,4);
    r.push_back(edge({25,34},{25,28},819,163,163,2));
    r.push_back(edge({25,28},{22,27},163,3840,3845));
    r.push_back(edge({22,27},{21,25},3845,3808,3808));
    r.push_back(edge({21,25},{15,21},3808,3536,3536));
    r.push_back(edge({15,21},{11,17},3536,3536,3536));
    r.push_back(edge({11,17},{12,18},3536,240,259));
    r.push_back(edge({12,18},{15,17},259,262,260));
    terminal(r,{15,17},260,80,36,51); install(162539,std::move(r));
    r=prefix(1,5);
    r.push_back(edge({22,34},{21,33},3842,3840,3845,2));
    r.push_back(edge({21,33},{16,32},3845,3808,3808));
    r.push_back(edge({16,32},{12,28},3808,3536,3536));
    r.push_back(edge({12,28},{15,27},3536,736,736));
    r.push_back(edge({15,27},{12,27},736,3841,3846));
    r.push_back(edge({12,27},{11,28},3846,3616,3616));
    r.push_back(edge({11,28},{11,27},3616,247,241));
    r.push_back(edge({11,27},{15,27},241,1024,1024));
    r.push_back(edge({15,27},{15,29},1024,64,64));
    // This sibling transits the landing that the last preemption needs.
    r.push_back(edge({15,29},{15,30},64,3450,3450));
    terminal(r,{15,30},3450,121); install(162539,std::move(r));
    r=prefix(1,6);
    r.push_back(edge({22,33},{21,33},244,3843,3848,2));
    r.push_back(edge({21,33},{16,32},3848,3840,3845));
    r.push_back(edge({16,32},{15,32},3845,3841,3846));
    r.push_back(edge({15,32},{12,32},3846,3842,3847));
    r.push_back(edge({12,32},{11,32},3847,3843,3848));
    r.push_back(edge({11,32},{11,33},3848,22,26));
    r.push_back(edge({11,33},{12,32},26,262,260));
    terminal(r,{12,32},260,97); install(162539,std::move(r));
  }

  // A short owner route supplies a captured foreign transit or takeoff.
  // Partial owners have a genuine retained prefix, GAP and downstream island.
  void owner(int id, Coord from, int local, int src, Coord to, int dst,
             bool partial, bool takeoff = false, int copies = 1, bool extend = false) {
    const int tag = ++auxiliary;
    auto &s = signal(id);
    const Coord origin = s.sinks.empty() ? Coord{2,tag}
        : s.sinks.front().wires.front().front().from;
    Route base;
    if (takeoff) base.push_back(pin(from,local,true));
    else {
      base = {pin(origin,3000,true), edge(origin,{3,tag},3000,3000+tag,3001,0)};
      if (partial) {
        base.back().owns_landing = true;
        Wire gap; gap.type=Wire::WIRE_GAP;
        gap.from={3,tag}; gap.to=from;
        gap.from_node_type=gap.to_node_type=fpga::CB_NODE_DST;
        gap.from_node=3001; gap.to_node=local;
        base.push_back(gap);
      } else base.push_back(edge({3,tag},from,3001,3002,local));
    }
    base.push_back(edge(from,to,local,src,dst,takeoff ? 0 : 1));
    if (extend) {
      base.push_back(edge(to,{5,tag},dst,3300,3301));
      to={5,tag}; dst=3301;
    }
    for (int i=0;i<copies;++i) {
      Route r=base;
      terminal(r,to,dst,3100+tag*4+i);
      install(id,std::move(r));
    }
  }

  void blockers() {
    owner(163828,{16,28},150,193,{16,25},193,false,true);
    owner(162752,{16,28},1025,242,{16,27},246,false);
    owner(162401,{16,28},3846,247,{16,27},241,false);
    owner(163546,{16,28},261,256,{21,28},256,false);
    owner(162269,{16,28},977,737,{21,27},737,false);
    owner(162269,{16,28},246,3842,{15,28},3847,true);
    // SRC3809 at (16,28) is claimed by the actual second requester below.
    owner(161803,{22,28},24,17,{22,29},20,true);
    owner(162484,{22,28},150,65,{22,30},65,false,true);
    owner(163213,{22,28},545,97,{22,34},97,false);
    owner(163981,{22,28},817,161,{22,21},161,true);
    owner(161776,{22,28},1029,193,{22,25},193,false);
    owner(164370,{22,28},977,242,{22,27},246,true);
    owner(161893,{22,28},3809,256,{25,28},256,false);
    owner(166407,{22,28},261,258,{25,28},262,false);
    owner(166556,{22,28},154,545,{25,29},545,false,true);
    owner(163213,{22,28},545,737,{25,27},737,false);
    owner(166412,{22,28},65,817,{26,32},817,false);
    owner(161652,{22,28},193,977,{26,23},977,true);
    owner(166408,{22,28},161,1027,{32,28},1029,false);
    owner(162184,{26,28},1025,17,{26,29},20,true,false,4);
    owner(162366,{16,32},3377,3617,{15,33},3617,true);
    owner(162184,{21,28},3847,3617,{16,29},3617,true);
    edge({16,28},{22,28},242,1026,1025);
    edge({22,28},{26,28},1025,1026,1025);
    edge({22,28},{16,32},1025,3377,3377);
    edge({22,28},{21,28},1025,3842,3847);
    // Busy choices still need the exact incoming DST's topology arcs.
    for (int src : {193,242,247,256,737,3809,3842})
      tile({16,28}).cb_type->dst_src[242].nodes.setBit(src);
    for (int src : {17,65,97,161,193,242,256,258,545,737,817,977,1027})
      tile({22,28}).cb_type->dst_src[1025].nodes.setBit(src);
  }

  // Exact additional arcs observed by the full-device, input-preserving
  // source audit. No occupancy is removed, no new physical jumps invented.
  // The two LOCALs are routing intermediates, not newly created cell pins.
  void real_bypasses() {
    // Reuse the existing source tree through (25,34)/DST819, then reconnect
    // the first retained gap end. The first three physical hops already exist.
    name({25,34},fpga::CB_NODE_LOCAL,165);
    tile({25,34}).cb_type->dst_local[819].nodes.setBit(165);
    edge({25,34},{15,34},165,3078,3079,0);
    edge({15,34},{4,34},3079,3078,3079);
    edge({4,34},{4,35},3079,3617,545);
    edge({4,35},{11,31},545,977,977);
    edge({11,31},{15,27},977,977,977);
    edge({15,27},{15,25},977,247,241);

    // Separate complete source-to-sink alternative: ten physical hops, using
    // a free source exit and the already-reserved sink LOCAL106.
    edge({25,28},{36,28},149,1025,1028,0);
    edge({36,28},{36,25},1028,192,192);
    edge({36,25},{25,25},192,3072,3077);
    edge({25,25},{15,25},3077,3072,3077);
    name({15,25},fpga::CB_NODE_LOCAL,178);
    tile({15,25}).cb_type->dst_local[3077].nodes.setBit(178);
    edge({15,25},{11,30},178,3376,3376,0);
    edge({11,30},{4,30},3376,3074,3072);
    edge({4,30},{4,23},3072,161,161);
    edge({4,23},{11,19},161,977,977);
    edge({11,19},{12,18},977,737,737);
    edge({12,18},{12,17},737,242,246);
    tile({12,17}).cb_type->dst_local[246].nodes.setBit(106);
    rebuild();
  }

  void rebuild() { for (auto &cb : device.cb_types) cb.rebuildOutgoingSrcs(); }

  void cut(const std::vector<fpga::RouteCutNode> &cuts, int requester, Route replacement,
           size_t expected_victims) {
    rebuild();
    const auto victims=fpga::findNetRouteCutVictims(cuts);
    require(victims.size()==expected_victims,"cut affected unexpected route dependencies");
    const auto released=fpga::previewNetRouteCuts(victims,cuts,true);
    if (released.empty()) {
      std::ostringstream details;
      for (const auto &v : victims) fpga::dumpNetRouteHistory(*v.net,details);
      throw std::runtime_error("cut had no validated release footprint for requester " +
          std::to_string(requester) + "\n" + details.str());
    }
    if (!pnr::commitPreparedRouteWithPreemption(replacement,released,[&] {
      return fpga::unrouteNetRoutesFromNodes(victims,cuts,true);
    }))
      throw std::runtime_error("requester " + std::to_string(requester) +
          " cannot take the released transit");
    require(fpga::isRouteComplete(install(requester,std::move(replacement))),
            "requester was left unfinished");
  }

  // Reproduce the raw whole-CB cuts that form the replay starting routes.
  // Used by the captured Fanout gap fixture before exercising repair.
  void preempt() {
    // First cut: release two transit CBs and keep the sink's Grounding CB.
    Route r{pin({12,13},3200,true),edge({12,13},{12,14},3200,3200,3201,0),
            edge({12,14},{12,15},3201,16,19)};
    terminal(r,{12,15},19,3202);
    cut({{{12,14},fpga::CB_NODE_SRC,16},{{12,15},fpga::CB_NODE_DST,19}},
        94436,std::move(r),1);
    require(signal(162539).sinks[2].wires.front().size()==17,"first cut differs from replay");
    // A second victim of the same four-resource cut, already partial, owns SRC20.
    owner(93635,{15,27},1027,20,{15,28},24,true,false,1,true);
    const Wire origin=signal(162184).sinks.front().wires.front().front();
    r={origin,edge(origin.from,{17,29},origin.local,3400,3401,0),
       edge({17,29},{16,28},3401,3200,3616),
       edge({16,28},{15,27},3616,3809,3809),edge({15,27},{15,28},3809,20,24)};
    terminal(r,{15,28},24,3202);
    cut({{{16,28},fpga::CB_NODE_SRC,3809},{{15,27},fpga::CB_NODE_DST,3809},
         {{15,27},fpga::CB_NODE_SRC,20},{{15,28},fpga::CB_NODE_DST,24}},
        162184,std::move(r),2);
    require(signal(162539).sinks[2].wires.front().size()==16,"second cut differs from replay");
    // The final snapshot also contains a later, independently preempted sibling.
    r={pin({12,26},3200,true),edge({12,26},{12,27},3200,3200,3201,0),
       edge({12,27},{11,28},3201,3616,3616)};
    terminal(r,{11,28},3616,3202);
    cut({{{12,27},fpga::CB_NODE_SRC,3616},{{11,28},fpga::CB_NODE_DST,3616}},
        920476,std::move(r),1);
    r={pin({15,26},3200,true),edge({15,26},{15,27},3200,3200,3201,0),
       edge({15,27},{15,29},3201,64,64)};
    terminal(r,{15,29},64,3202);
    cut({{{15,27},fpga::CB_NODE_SRC,64},{{15,29},fpga::CB_NODE_DST,64}},
        920506,std::move(r),1);
  }

  struct State {
    std::string routing;
    std::vector<NodeMask> deadends;

    bool operator==(const State &) const = default;

    bool routingUnchangedWithLearnedDeadends(const State &before) const {
      if (routing != before.routing || deadends.size() != before.deadends.size())
        return false;
      for (size_t i = 0; i < deadends.size(); ++i)
        if ((before.deadends[i] & ~deadends[i]) != NodeMask{}) return false;
      return true;
    }
  };

  State state(size_t expected_driver_conflicts=0) {
    std::ostringstream out;
    State snapshot;
    std::vector<rtl::Net *> nets;
    for (const auto &[id,s] : signals) {
      nets.push_back(&s->net);
      fpga::dumpNetRouteHistory(s->net,out);
    }
    size_t driver_conflicts=0;
    for (auto *t : tiles) {
      snapshot.deadends.push_back(t->cb.src_deadend.nodes);
      snapshot.deadends.push_back(t->cb.dst_deadend.nodes);
      const auto a=fpga::auditTileCongestion(*t,out,nets);
      driver_conflicts+=a.conflicting_driver_nodes;
      if (a.orphan_leases || a.missing_leases || a.missing_registrations ||
          a.stale_registrations)
        throw std::runtime_error("fixture contains orphan leases or broken route registrations\n"+out.str());
    }
    if(driver_conflicts!=expected_driver_conflicts)
      throw std::runtime_error("fixture contains unexpected conflicting drivers\n"+out.str());
    std::istringstream lines(out.str());
    std::string line;
    while (std::getline(lines, line))
      if (!line.starts_with("MASK DEADEND=[") &&
          !line.starts_with("MASK DST_DEADEND=[")) {
        snapshot.routing += line;
        snapshot.routing += '\n';
      }
    return snapshot;
  }

  bool routingUnchangedWithLearnedDeadends(const State &before) {
    return state().routingUnchangedWithLearnedDeadends(before);
  }

  std::string unaffected_routes() {
    std::ostringstream out;
    for (const auto &[id,s] : signals) {
      if (id!=162539) { fpga::dumpNetRouteHistory(s->net,out); continue; }
      for (size_t i=0;i<s->sinks.size();++i) if (i!=2) {
        out << "sibling " << i << '\n';
        for (const auto &w:s->sinks[i].wires.front())
          out << w.type << ' ' << w.from.x << ' ' << w.from.y << ' ' << w.to.x << ' '
              << w.to.y << ' ' << w.local << ' ' << w.jump << ' ' << w.dst << ' '
              << w.pos << ' ' << w.joint << ' ' << w.joint2 << ' ' << w.shared << ' '
              << w.owns_dst << ' ' << w.owns_landing << ' ' << w.from_node_type << ' '
              << w.from_node << ' ' << w.to_node_type << ' ' << w.to_node << '\n';
      }
    }
    return out.str();
  }
};

// Snapshot the independent signals so a managed GAP failure can be audited after same-source release.
// Called by the failed GAP replay and the Takeoff and Grounding policy fixtures.
static std::string independentRoutes(Fixture &fixture, const rtl::Net &victim)
{
    std::ostringstream out;
    for (const auto &[id, signal] : fixture.signals)
        if (&signal->net != &victim)
            fpga::dumpNetRouteHistory(signal->net, out);
    return out.str();
}

static auto retainedFragmentFields(const Wire &wire)
{
    const auto &pin = wire.endpoint();
    return std::tie(wire.type, wire.from, wire.to, wire.local, wire.pos, wire.jump,
                    wire.route_jump, wire.dst, wire.joint, wire.joint2,
                    wire.from_node_type, wire.from_node, wire.to_node_type, wire.to_node,
                    wire.shared, wire.owns_dst, wire.owns_landing, wire.owns_from,
                    wire.landing_unrouted, pin.resource, pin.resource_node, pin.pin_dir,
                    pin.cell_type, pin.port);
}
// Compare the physical nodes and ownership of each preserved route fragment.
// Called by checkFailedRetainedGapNormalization().

static auto capturedLeaseMasks(const Fixture &fixture)
{
    std::vector<std::array<NodeMask, 5>> leases;
    leases.reserve(fixture.tiles.size());
    for (const auto *tile : fixture.tiles)
        leases.push_back({tile->cb.local_busy.nodes, tile->cb.joint_busy.nodes,
                          tile->cb.src_busy.nodes, tile->cb.dst_busy.nodes,
                          tile->pin_state.leased_nodes});
    return leases;
}
// Capture live Crossbar and pin leases in the stable order of fixture Tiles.
// Called by checkFailedRetainedGapNormalization() before and after Repair.
// Each Tile has its own independent ownership bitmaps.

static Fixture::State checkFailedRetainedGapNormalization(
    Fixture &fixture, rtl::Net &net, Route &route, size_t gap_index,
    const std::function<bool()> &repair, bool restore_driver_dst, bool release_sink_dst)
{
    using namespace fpga;
    require(gap_index > 0 && gap_index + 1 < route.size() &&
                route[gap_index].type == Wire::WIRE_GAP &&
                route[gap_index + 1].type == Wire::WIRE_CROSSBAR,
            "the normalization fixture must retain a compact sink visit");
    const auto before = fixture.state();
    const auto foreign = independentRoutes(fixture, net);
    std::vector<std::pair<size_t, Route>> siblings;
    for (size_t index = 0; index < net.routes.size(); ++index)
        if (const auto *other = fpga::routeBindingStorage(net.routes[index]); other && other != &route)
            siblings.emplace_back(index, *other);
    auto expected_leases = capturedLeaseMasks(fixture);
    auto expected = route;
    auto &gap = expected[gap_index];
    const auto compact = expected[gap_index + 1];
    const auto adjust_dst = [&](Coord at, int dst, bool leased)
    {
        const auto tile = std::ranges::find(fixture.tiles, fixture.device.getTile(at.x, at.y));
        require(tile != fixture.tiles.end(), "missing GAP endpoint Tile");
        auto &mask = expected_leases[tile - fixture.tiles.begin()][3];
        require(mask.testBit(dst) != leased, "the raw GAP did not have the recorded DST lease");
        if (leased)
            mask.setBit(dst);
        else
            mask.clearBit(dst);
    };
    // Record the exact expected DST lease transition without changing the live fixture.
    // Called for the detached driver landing and obsolete sink ingress.

    if (restore_driver_dst)
    {
        adjust_dst(gap.from, gap.from_node, true);
        auto &incoming = expected[gap_index - 1];
        incoming.landing_unrouted = false;
        incoming.owns_landing = true;
    }
    if (release_sink_dst)
        adjust_dst(gap.to, gap.to_node, false);
    if (compact.jump < 0)
    {
        require(compact.from == compact.to && gap_index + 2 < expected.size() &&
                    expected[gap_index + 2].type == Wire::WIRE_TILE_PIN,
                "the compact terminal must be followed by its retained pin");
        gap.to_node_type = CB_NODE_LOCAL;
        gap.to_node = expected[gap_index + 2].local;
        expected.erase(expected.begin() + gap_index + 1);
    }
    else
    {
        gap.to_node_type = CB_NODE_SRC;
        gap.to_node = compact.jump;
        Wire retained;
        retained.type = Wire::WIRE_ROUTE_EDGE;
        retained.from = compact.from;
        retained.to = compact.to;
        retained.from_node_type = CB_NODE_SRC;
        retained.from_node = compact.jump;
        retained.to_node_type = CB_NODE_DST;
        retained.to_node = compact.dst;
        retained.route_jump = compact.route_jump;
        retained.owns_from = true;
        retained.owns_dst = compact.owns_landing;
        retained.landing_unrouted = compact.landing_unrouted;
        expected[gap_index + 1] = retained;
    }

    require(!repair(), "free-only Repair connected the blocked retained GAP");
    const auto after = fixture.state();
    require(std::ranges::equal(route, expected, {}, retainedFragmentFields, retainedFragmentFields) &&
                capturedLeaseMasks(fixture) == expected_leases &&
                independentRoutes(fixture, net) == foreign &&
                std::ranges::equal(before.deadends, after.deadends,
                    [](const NodeMask &previous, const NodeMask &next)
                    { return (previous & ~next) == NodeMask{}; }),
            "failed GAP Repair changed routing outside its precise boundary normalization");
    for (const auto &[index, original] : siblings)
    {
        const auto *sibling = index < net.routes.size() ? fpga::routeBindingStorage(net.routes[index]) : nullptr;
        require(sibling && std::ranges::equal(*sibling, original, {},
                                              retainedFragmentFields, retainedFragmentFields),
                "failed GAP normalization changed an independent same-source sibling");
    }
    return after;
}
// Verify the first failed search preserves the captured route except for the oriented GAP boundaries.
// Called by run_gap_grounding(), retained_suffix_node_cycle(), retained_suffix_tile_reentry(),
// run_retained_suffix_replay(), gap_parent_work_regression(), gap_saturated_frontier_regression(),
// fanout_retained_frontier_regression() and the typed shared GAP wrong-arrival control.

static void checkManagedFanoutFailure(Fixture &fixture, pnr::RouteDesign &router,
                                      pnr::RouteDesign::RouteTask &task, size_t binding)
{
    const auto unaffected = independentRoutes(fixture, *task.net);
    auto &net = *task.net;
    std::vector<std::pair<size_t, Route>> siblings;
    for (size_t i = 0; i < net.routes.size(); ++i)
        if (const auto *other = fpga::routeBindingStorage(net.routes[i]); i != binding && other)
            siblings.emplace_back(i, *other);
    const auto *victim = fpga::routeBindingStorage(net.routes.at(binding));
    require(victim && !victim->empty(), "missing captured source prefix");
    const auto source = victim->front();
    require(!router.repairTaskGaps(task, binding), "the sealed GAP unexpectedly completed");
    require(!victim->empty() && victim->front().from == source.from &&
                victim->front().local == source.local && !fpga::hasRouteGaps(*victim) &&
                !fpga::isRouteComplete(*victim),
            "failed Fanouts Repair must retain the connected source prefix");
    for (const auto &[index, original] : siblings)
    {
        const auto *route = fpga::routeBindingStorage(net.routes[index]);
        require(route && std::ranges::equal(*route, original, pnr::samePhysicalFragment),
                "Fanouts Repair changed a sibling's route");
    }
    const auto &queue = router.repair_restart_todo;
    require(queue.size() == 1 && queue.front().net == task.net &&
                queue.front().from == task.from && queue.front().from_port == task.from_port &&
                queue.front().to == task.to && queue.front().to_port == task.to_port &&
                router.pending_route_todo.empty(),
            "Fanouts must queue only the cut binding");
    require(router.route_stats.preempt_success == 0 && independentRoutes(fixture, net) == unaffected,
            "GAP failure preempted or changed an independent signal");
    fixture.state();
}
// Check one exhausted Fanouts repair against the surviving branches and the retry queue.
// Called by the captured GAP, window entry, remote Takeoff and long Grounding fixtures.
// Each live sibling can have a different route and lease owner.

// Verify that a captured cut starts and ends at the required numeric nodes.
// Used by the Fanout replay fixtures before attempting repair.
void check_gap(const Wire &w, Coord from, int src, Coord to, int dst, int type) {
  if (w.type != Wire::WIRE_GAP || !same(w.from,from) || !same(w.to,to) ||
      w.from_node_type != fpga::CB_NODE_DST || w.from_node != src ||
      w.to_node_type != type || w.to_node != dst)
    throw std::runtime_error(std::format(
        "gap expected ({},{})/DST{} -> ({},{})/{}:{}, got {} ({},{})/{}:{} -> ({},{})/{}:{}",
        from.x,from.y,src,to.x,to.y,type,dst,int(w.type),w.from.x,w.from.y,
        w.from_node_type,w.from_node,w.to.x,w.to.y,w.to_node_type,w.to_node));
}

// Independently check every programmed arc, not just isRouteComplete's state
// marker. Explicit LOCAL continuations must be connected to both neighbors.
void check_complete_path(Fixture &f, const Route &route, int expected_hops=10) {
  using Node=std::tuple<int,int,int,int>;
  auto node=[](Coord at,int kind,int id) { return Node{at.x,at.y,kind,id}; };
  Node current=node(route.front().from,fpga::CB_NODE_LOCAL,route.front().local);
  int hops=0;
  auto edge=[&](Node from,Node to) {
    require(current==from,"repaired route has a discontinuity");
    const auto [x,y,kind,id]=from;
    const auto [nx,ny,next_kind,next_id]=to;
    auto &tile=f.tile({x,y}); auto &cb=*tile.cb_type;
    bool connected=false;
    if (kind==fpga::CB_NODE_SRC && next_kind==fpga::CB_NODE_DST) {
      for (const auto &target:f.device.resolveJumpTargets(tile,id))
        connected|=target.tile && same(target.tile->coord,{nx,ny}) && target.dst_node==next_id;
      hops+=(x!=nx || y!=ny);
    } else {
      require(x==nx && y==ny,"non-jump arc crossed a Tile boundary");
      if (kind==fpga::CB_NODE_LOCAL && next_kind==fpga::CB_NODE_SRC)
        connected=cb.local_src[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_DST && next_kind==fpga::CB_NODE_SRC)
        connected=cb.dst_src[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_DST && next_kind==fpga::CB_NODE_LOCAL)
        connected=cb.dst_local[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_LOCAL && next_kind==fpga::CB_NODE_LOCAL)
        connected=cb.local_local[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_LOCAL && next_kind==fpga::CB_NODE_JOINT)
        connected=cb.local_joint[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_JOINT && next_kind==fpga::CB_NODE_SRC)
        connected=cb.joint_src[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_DST && next_kind==fpga::CB_NODE_JOINT)
        connected=cb.dst_joint[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_JOINT && next_kind==fpga::CB_NODE_JOINT)
        connected=cb.joint_joint[id].nodes.testBit(next_id);
      if (kind==fpga::CB_NODE_JOINT && next_kind==fpga::CB_NODE_LOCAL)
        connected=cb.joint_local[id].nodes.testBit(next_id);
    }
    require(connected,"repaired route programmed an absent topology arc");
    current=to;
  };
  for (size_t i=1;i+1<route.size();++i) {
    const auto &w=route[i];
    if (w.type==Wire::WIRE_ROUTE_EDGE) {
      edge(node(w.from,w.from_node_type,w.from_node),node(w.to,w.to_node_type,w.to_node));
    } else {
      require(w.type==Wire::WIRE_CROSSBAR,"unexpected fragment on the imported path");
      auto input=node(w.from,w.pos?fpga::CB_NODE_DST:fpga::CB_NODE_LOCAL,w.local);
      for(int joint:{w.joint2,w.joint}) if(joint>=0) {
        auto next=node(w.from,fpga::CB_NODE_JOINT,joint);
        edge(input,next); input=next;
      }
      if (w.jump>=0) {
        auto output=node(w.from,fpga::CB_NODE_SRC,w.jump);
        edge(input,output); edge(output,node(w.to,fpga::CB_NODE_DST,w.dst));
      } else {
        edge(input,node(route.back().from,fpga::CB_NODE_LOCAL,route.back().local));
      }
    }
  }
  require(current==node(route.back().from,fpga::CB_NODE_LOCAL,route.back().local) && hops==expected_hops,
          "repair did not reach its sink through the verified path length");
}

// Exercise angle-ranked GAP exits, relay choices and terminal priority.
// Used by the angle_gap_priority modes of grounding_preemption.
void angle_gap_priority_case(int mode) {
  // These exits have encoded offsets (+6,0), (+1,+1), and (-7,0).
  constexpr int best_angle_src = 0x600;
  constexpr int middle_angle_src = 0x110;
  constexpr int worst_angle_src = 0x900;
  struct Profile {
    std::map<std::string, std::string> old;
    Profile() {
      for (const char *key : {"SCALEPNR_PROFILE_REPAIR",
                              "SCALEPNR_PROFILE_REPAIR_NET"})
        if (const char *value = std::getenv(key)) old[key] = value;
      setenv("SCALEPNR_PROFILE_REPAIR", "1", 1);
      unsetenv("SCALEPNR_PROFILE_REPAIR_NET");
    }
    ~Profile() {
      for (const char *key : {"SCALEPNR_PROFILE_REPAIR",
                              "SCALEPNR_PROFILE_REPAIR_NET"}) {
        auto found = old.find(key);
        if (found == old.end()) unsetenv(key);
        else setenv(key, found->second.c_str(), 1);
      }
    }
  } profile;
  if (mode == 6) {
    Fixture f(4, 24);
    f.node_pattern = "angle_terminal_first";
    const Coord source{11, 2}, finish{12, 2};
    auto &signal = f.signal(8116);
    signal.driver.tile.set(static_cast<Referable<fpga::Tile>*>(&f.tile(source)));
    signal.sink_cells.emplace_back();
    signal.sink_cells.back().type = "logic_731";
    signal.sink_cells.back().name = "cell_8116_sink";
    signal.sinks.emplace_back();
    auto &sink = signal.sinks.back();
    sink.cell_ref.set(&signal.sink_cells.back());
    sink.tile.set(static_cast<Referable<fpga::Tile>*>(&f.tile(finish)));
    rtl::NetRouteBinding binding;
    binding.from = &signal.driver;
    binding.to = &sink;
    binding.from_port = "out";
    binding.to_port = "in";
    binding.route_name = "signal_8116_branch_0";
    const Wire output = f.pin(source, 10, true);
    const Wire input = f.pin(finish, 22, false);
    f.arc({source.x, source.y, fpga::CB_NODE_LOCAL, 10},
          {source.x, source.y, fpga::CB_NODE_SRC, 11});
    f.arc({source.x, source.y, fpga::CB_NODE_SRC, 11},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.arc({finish.x, finish.y, fpga::CB_NODE_DST, 20},
          {finish.x, finish.y, fpga::CB_NODE_LOCAL, 22});
    for (int i = 0; i < 12; ++i) {
      const Coord dead{i, 0};
      f.arc({finish.x, finish.y, fpga::CB_NODE_DST, 20},
            {finish.x, finish.y, fpga::CB_NODE_SRC, 30 + i});
      f.arc({finish.x, finish.y, fpga::CB_NODE_SRC, 30 + i},
            {dead.x, dead.y, fpga::CB_NODE_DST, 50 + i});
      f.arc({dead.x, dead.y, fpga::CB_NODE_DST, 50 + i},
            {dead.x, dead.y, fpga::CB_NODE_LOCAL, 100 + i});
    }
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    require(f.device.resolveJumpTargets(f.tile(source), 11).size() == 1 &&
                f.device.resolveJumpTargets(f.tile(finish), 30).size() == 1 &&
                f.tile(finish).cb_type->dst_local[20].nodes.testBit(22),
            "terminal-first fixture lacks a resolved arrival or free local");
    const auto before = f.state();
    require(!fpga::routeUnboundNetFromSource(signal.net, binding, output, input,
                                             [] { return true; }, 8, 8) &&
                f.state() == before,
            "cancelled unbound terminal completion changed leases");
    fpga::resetRepairStatistics();
    const bool complete = fpga::routeUnboundNetFromSource(
        signal.net, binding, output, input, {}, 8, 8);
    const auto work = fpga::repairStatistics();
    std::printf("angle terminal first: complete=%d source_calls=%llu source_expanded=%llu source_labels=%llu\n",
                complete,
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_calls]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_expanded]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_labels]));
    require(complete && !sink.wires.empty() &&
                fpga::isRouteComplete(sink.wires.back()),
            "free sink LOCAL was deferred behind unrelated outgoing exits");
    check_complete_path(f, sink.wires.back(), 1);
    require(f.tile(finish).cb.local_busy.nodes.testBit(22) &&
                f.tile(finish).pin_state.leased_nodes.testBit(22) &&
                f.tile(finish).cb.dst_busy.nodes.testBit(20),
            "terminal-first completion did not own its reached input");
    f.state();
    require(fpga::unrouteNetRoute(signal.net, 0),
            "terminal-first route teardown failed");
    f.state();
    require(!f.tile(source).cb.src_busy.nodes.testBit(11) &&
                !f.tile(finish).cb.dst_busy.nodes.testBit(20) &&
                !f.tile(finish).cb.local_busy.nodes.testBit(22) &&
                !f.tile(finish).pin_state.leased_nodes.testBit(22),
            "terminal-first teardown leaked an arrival or pin lease");
    return;
  }
  if (mode == 5) {
    Fixture f(4, 24);
    f.node_pattern = "angle_source_retry_joint";
    const Coord source{9, 2}, start{10, 2},
                best{16, 2}, dead{17, 2}, medium{11, 3},
                worst{3, 2}, finish{20, 2};
    auto prefix = f.edge(source, start, 10, 11, 12, 0);
    prefix.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 12;
    gap.to_node = 20;
    Route request{f.pin(source, 10, true), prefix, gap};
    f.terminal(request, finish, 20, 22, 21);
    auto &route = f.install(8115, std::move(request));
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_JOINT, 31});
    f.arc({start.x, start.y, fpga::CB_NODE_JOINT, 31},
          {start.x, start.y, fpga::CB_NODE_SRC, best_angle_src});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, best_angle_src},
          {best.x, best.y, fpga::CB_NODE_DST, 50});
    f.arc({best.x, best.y, fpga::CB_NODE_DST, 50},
          {best.x, best.y, fpga::CB_NODE_SRC, 70});
    f.arc({best.x, best.y, fpga::CB_NODE_SRC, 70},
          {dead.x, dead.y, fpga::CB_NODE_DST, 71});
    f.arc({dead.x, dead.y, fpga::CB_NODE_DST, 71},
          {dead.x, dead.y, fpga::CB_NODE_LOCAL, 72});
    f.arc({start.x, start.y, fpga::CB_NODE_JOINT, 31},
          {start.x, start.y, fpga::CB_NODE_SRC, middle_angle_src});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, middle_angle_src},
          {medium.x, medium.y, fpga::CB_NODE_DST, 54});
    f.arc({medium.x, medium.y, fpga::CB_NODE_DST, 54},
          {medium.x, medium.y, fpga::CB_NODE_SRC, 37});
    f.arc({medium.x, medium.y, fpga::CB_NODE_SRC, 37},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_JOINT, 33});
    f.arc({start.x, start.y, fpga::CB_NODE_JOINT, 33},
          {start.x, start.y, fpga::CB_NODE_SRC, worst_angle_src});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, worst_angle_src},
          {worst.x, worst.y, fpga::CB_NODE_DST, 52});
    f.arc({worst.x, worst.y, fpga::CB_NODE_DST, 52},
          {worst.x, worst.y, fpga::CB_NODE_SRC, 36});
    f.arc({worst.x, worst.y, fpga::CB_NODE_SRC, 36},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    const auto &ordered = pnr::Docking::orderedSrcNodes(*(f.tile(start).cb_type),
        fpga::CB_NODE_DST, 12, finish - start);
    require(ordered.size() == 3 && ordered[0] == best_angle_src &&
                ordered[1] == middle_angle_src && ordered[2] == worst_angle_src &&
                f.device.resolveJumpTargets(f.tile(best), 70).size() == 1,
            "same-JOINT fixture lost its ordered exits or dead-end path");
    require(fpga::findNetOwnersByNode(f.tile(start), fpga::CB_NODE_SRC, best_angle_src).empty() &&
                !f.tile(start).cb.src_busy.nodes.testBit(best_angle_src),
            "best-angle source must be genuinely free before the failed trial");
    const auto before = f.state();
    std::vector<NodeMask> deadends_before;
    for (auto *tile : f.tiles) deadends_before.push_back(tile->cb.src_deadend.nodes);
    require(!fpga::repairNetRouteGaps(f.signal(8115).net, 0,
                                              [] { return true; }, 64, 8, {}, {}) &&
                f.state() == before,
            "cancelled same-JOINT source retry changed retained leases");
    for (size_t i = 0; i < f.tiles.size(); ++i)
      require(f.tiles[i]->cb.src_deadend.nodes == deadends_before[i],
              "cancelled source trace published a physical deadend");
    require(!fpga::repairNetRouteGaps(f.signal(8115).net, 0,
                                              {}, 1, 8, {}, {}) &&
                !f.tile(start).cb.src_deadend.nodes.testBit(worst_angle_src),
            "capped source trace marked an untested exit");
    struct Decisions : fpga::RouteSearchTrace {
      std::ostringstream out;
      std::ostream &stream() override { return out; }
      void snapshot(Tile &) override {}
    } decisions;
    fpga::resetRepairStatistics();
    const bool complete = fpga::repairNetRouteGaps(
        f.signal(8115).net, 0, {}, 64, 8, {}, {});
    const auto work = fpga::repairStatistics();
    const auto trace = decisions.out.str();
    const auto first = trace.find(std::format(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:{} result=exit_eligible", best_angle_src));
    const auto second = trace.find(std::format(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:{} result=exit_eligible", middle_angle_src));
    const auto worse = trace.find(std::format(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:{} result=exit_eligible", worst_angle_src));
    std::printf("angle source same joint: complete=%d source_expanded=%llu best_at=%zu medium_at=%zu worst_at=%zu\n",
                complete,
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_expanded]),
                first, second, worse);
    require(first != std::string::npos && second != std::string::npos &&
                first < second && (worse == std::string::npos || second < worse),
            "source retry lost the shared JOINT after its best exit dead-ended");
    require(complete && fpga::isRouteComplete(route),
            "same-JOINT source retry left the binding incomplete");
    require(!f.tile(start).cb.src_deadend.nodes.testBit(best_angle_src) &&
                !f.tile(start).cb.src_deadend.nodes.testBit(middle_angle_src),
            "source repair wrote deadends outside TraceRouteForward");
    check_complete_path(f, route, 3);
    require(std::any_of(route.begin(), route.end(), [&](const Wire &wire) {
              return (wire.type == Wire::WIRE_CROSSBAR &&
                      same(wire.from, start) && same(wire.to, medium) &&
                      wire.jump == middle_angle_src && wire.dst == 54) ||
                     (wire.type == Wire::WIRE_ROUTE_EDGE &&
                      same(wire.from, start) && same(wire.to, medium) &&
                      wire.from_node_type == fpga::CB_NODE_SRC &&
                      wire.from_node == middle_angle_src && wire.to_node_type == fpga::CB_NODE_DST &&
                      wire.to_node == 54);
            }),
            "same-JOINT retry chose the worse branch instead of its next exit");
    require(f.tile(source).cb.src_busy.nodes.testBit(11) &&
                f.tile(start).cb.dst_busy.nodes.testBit(12) &&
                f.tile(finish).cb.dst_busy.nodes.testBit(20) &&
                f.tile(finish).cb.joint_busy.nodes.testBit(21) &&
                f.tile(finish).pin_state.leased_nodes.testBit(22),
            "same-JOINT retry discarded a retained boundary lease");
    f.state();
    require(fpga::unrouteNetRoute(f.signal(8115).net, 0),
            "same-JOINT route teardown failed");
    f.state();
    return;
  }
  if (mode == 4) {
    Fixture f(5, 24);
    f.node_pattern = "angle_gap_revisit";
    const Coord source{9, 2}, start{10, 2},
                long_first{11, 2}, long_second{12, 2},
                short_first{10, 3}, join{14, 2}, finish{20, 2};
    auto prefix = f.edge(source, start, 10, 11, 12, 0);
    prefix.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 12;
    gap.to_node = 20;
    Route request{f.pin(source, 10, true), prefix, gap};
    f.terminal(request, finish, 20, 22, 21);
    auto &route = f.install(8114, std::move(request));
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_SRC, 30});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, 30},
          {long_first.x, long_first.y, fpga::CB_NODE_DST, 31});
    f.arc({long_first.x, long_first.y, fpga::CB_NODE_DST, 31},
          {long_first.x, long_first.y, fpga::CB_NODE_SRC, 32});
    f.arc({long_first.x, long_first.y, fpga::CB_NODE_SRC, 32},
          {long_second.x, long_second.y, fpga::CB_NODE_DST, 33});
    f.arc({long_second.x, long_second.y, fpga::CB_NODE_DST, 33},
          {long_second.x, long_second.y, fpga::CB_NODE_SRC, 34});
    f.arc({long_second.x, long_second.y, fpga::CB_NODE_SRC, 34},
          {join.x, join.y, fpga::CB_NODE_DST, 50});
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_SRC, 40});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, 40},
          {short_first.x, short_first.y, fpga::CB_NODE_DST, 41});
    f.arc({short_first.x, short_first.y, fpga::CB_NODE_DST, 41},
          {short_first.x, short_first.y, fpga::CB_NODE_SRC, 42});
    f.arc({short_first.x, short_first.y, fpga::CB_NODE_SRC, 42},
          {join.x, join.y, fpga::CB_NODE_DST, 50});
    f.arc({join.x, join.y, fpga::CB_NODE_DST, 50},
          {join.x, join.y, fpga::CB_NODE_SRC, 51});
    f.arc({join.x, join.y, fpga::CB_NODE_SRC, 51},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    const auto &ordered = pnr::Docking::orderedSrcNodes(*(f.tile(start).cb_type),
        fpga::CB_NODE_DST, 12, finish - start);
    require(ordered.size() == 2 && ordered[0] == 30 && ordered[1] == 40 &&
                f.device.resolveJumpTargets(f.tile(long_second), 34).size() == 1 &&
                f.device.resolveJumpTargets(f.tile(short_first), 42).size() == 1,
            "revisit fixture lost its ordered branches or shared landing");
    const auto before = f.state();
    require(!fpga::repairNetRouteGaps(f.signal(8114).net, 0,
                                     [] { return true; }, 64, 3) &&
                f.state() == before,
            "cancelled revisit repair changed retained leases");
    fpga::resetRepairStatistics();
    const bool complete = fpga::repairNetRouteGaps(f.signal(8114).net, 0,
                                                   {}, 64, 3);
    const auto work = fpga::repairStatistics();
    std::printf("angle gap revisit: complete=%d gap_expanded=%llu gap_labels=%llu source_calls=%llu\n",
                complete,
                static_cast<unsigned long long>(work[fpga::RepairCounter::gap_expanded]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::gap_labels]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_calls]));
    require(complete && work[fpga::RepairCounter::source_calls] == 0 &&
                fpga::isRouteComplete(route),
            "shorter sibling could not revisit a DST exhausted by the long branch");
    check_complete_path(f, route, 4);
    require(std::any_of(route.begin(), route.end(), [&](const Wire &wire) {
              return wire.type == Wire::WIRE_CROSSBAR &&
                     same(wire.from, start) && same(wire.to, short_first) &&
                     wire.jump == 40 && wire.dst == 41;
            }),
            "revisit repair did not commit the legal shorter branch");
    require(f.tile(source).cb.src_busy.nodes.testBit(11) &&
                f.tile(start).cb.dst_busy.nodes.testBit(12) &&
                f.tile(finish).cb.dst_busy.nodes.testBit(20) &&
                f.tile(finish).cb.joint_busy.nodes.testBit(21) &&
                f.tile(finish).pin_state.leased_nodes.testBit(22),
            "revisit repair discarded a retained boundary lease");
    f.state();
    require(fpga::unrouteNetRoute(f.signal(8114).net, 0),
            "revisit route teardown failed");
    f.state();
    return;
  }
  if (mode == 3) {
    Fixture f(4, 24);
    f.node_pattern = "angle_source_blocked";
    const Coord source{9, 2}, start{10, 2}, middle{11, 3},
                west{3, 2}, finish{20, 2},
                foreign_source{8, 0}, foreign_finish{16, 2};
    auto prefix = f.edge(source, start, 10, 11, 12, 0);
    prefix.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 12;
    gap.to_node = 20;
    Route request{f.pin(source, 10, true), prefix, gap};
    f.terminal(request, finish, 20, 22, 21);
    auto &route = f.install(8112, std::move(request));
    Route foreign{f.pin(foreign_source, 70, true),
                  f.edge(foreign_source, start, 70, 71, 60, 0),
                  f.edge(start, foreign_finish, 60, best_angle_src, 50)};
    f.terminal(foreign, foreign_finish, 50, 51);
    f.install(8113, std::move(foreign));

    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_JOINT, 31});
    f.arc({start.x, start.y, fpga::CB_NODE_JOINT, 31},
          {start.x, start.y, fpga::CB_NODE_SRC, best_angle_src});
    f.arc({start.x, start.y, fpga::CB_NODE_JOINT, 31},
          {start.x, start.y, fpga::CB_NODE_SRC, worst_angle_src});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, worst_angle_src},
          {west.x, west.y, fpga::CB_NODE_DST, 52});
    f.arc({west.x, west.y, fpga::CB_NODE_DST, 52},
          {west.x, west.y, fpga::CB_NODE_SRC, 36});
    f.arc({west.x, west.y, fpga::CB_NODE_SRC, 36},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_JOINT, 33});
    f.arc({start.x, start.y, fpga::CB_NODE_JOINT, 33},
          {start.x, start.y, fpga::CB_NODE_SRC, middle_angle_src});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, middle_angle_src},
          {middle.x, middle.y, fpga::CB_NODE_DST, 54});
    f.arc({middle.x, middle.y, fpga::CB_NODE_DST, 54},
          {middle.x, middle.y, fpga::CB_NODE_SRC, 37});
    f.arc({middle.x, middle.y, fpga::CB_NODE_SRC, 37},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    const auto &ordered = pnr::Docking::orderedSrcNodes(*(f.tile(start).cb_type),
        fpga::CB_NODE_DST, 12, finish - start);
    require(ordered.size() == 3 && ordered[0] == best_angle_src &&
                ordered[1] == middle_angle_src && ordered[2] == worst_angle_src,
            "blocked-source fixture lost best, middle, worst angle order");
    const auto owners = fpga::findNetOwnersByNode(f.tile(start), fpga::CB_NODE_SRC, best_angle_src);
    require(owners.size() == 1 && owners.front().net == &f.signal(8113).net,
            "blocked best-angle SRC lacks its live foreign owner");
    const auto before = f.state();
    std::ostringstream owner_before;
    fpga::dumpNetRouteHistory(f.signal(8113).net, owner_before);
    require(!fpga::repairNetRouteGaps(f.signal(8112).net, 0,
                                              [] { return true; }, 64, 8, {}, {}) &&
                f.state() == before,
            "cancelled blocked-source completion changed retained leases");
    struct Decisions : fpga::RouteSearchTrace {
      std::ostringstream out;
      std::ostream &stream() override { return out; }
      void snapshot(Tile &) override {}
    } decisions;
    fpga::resetRepairStatistics();
    const bool complete = fpga::repairNetRouteGaps(
        f.signal(8112).net, 0, {}, 64, 8, {}, {});
    const auto work = fpga::repairStatistics();
    const auto trace = decisions.out.str();
    const auto middle_exit = trace.find(std::format(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:{} result=exit_eligible", middle_angle_src));
    const auto worst_exit = trace.find(std::format(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:{} result=exit_eligible", worst_angle_src));
    std::printf("angle source blocked: complete=%d source_calls=%llu source_expanded=%llu middle_at=%zu worst_at=%zu\n",
                complete,
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_calls]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_expanded]),
                middle_exit, worst_exit);
    require(middle_exit != std::string::npos &&
                (worst_exit == std::string::npos || middle_exit < worst_exit),
            "source search took the worst exit behind a blocked best-angle SRC before the middle exit");
    require(complete && fpga::isRouteComplete(route),
            "blocked-best source completion left the binding incomplete");
    check_complete_path(f, route, 3);
    require(std::any_of(route.begin(), route.end(), [&](const Wire &wire) {
              return (wire.type == Wire::WIRE_CROSSBAR &&
                      same(wire.from, start) && same(wire.to, middle) &&
                      wire.jump == middle_angle_src && wire.dst == 54) ||
                     (wire.type == Wire::WIRE_ROUTE_EDGE &&
                      same(wire.from, start) && same(wire.to, middle) &&
                      wire.from_node_type == fpga::CB_NODE_SRC &&
                      wire.from_node == middle_angle_src && wire.to_node_type == fpga::CB_NODE_DST &&
                      wire.to_node == 54);
            }),
            "blocked-best completion did not select the middle-angle exit");
    std::ostringstream owner_after;
    fpga::dumpNetRouteHistory(f.signal(8113).net, owner_after);
    require(owner_after.str() == owner_before.str() &&
                f.tile(start).cb.src_busy.nodes.testBit(best_angle_src),
            "blocked-best completion changed the foreign owner");
    f.state();
    require(fpga::unrouteNetRoute(f.signal(8112).net, 0) &&
                f.tile(start).cb.src_busy.nodes.testBit(best_angle_src),
            "requester teardown released the foreign best-angle SRC");
    require(fpga::unrouteNetRoute(f.signal(8113).net, 0),
            "foreign owner teardown failed");
    f.state();
    return;
  }
  if (mode == 2 || mode == 7) {
    Fixture f(4, 24);
    f.node_pattern = mode == 7 ? "angle_source_preset_deadend" : "angle_source_length";
    const Coord source{9, 2}, start{10, 2}, middle{11, 2}, finish{20, 2};
    auto prefix = f.edge(source, start, 10, 11, 12, 0);
    prefix.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 12;
    gap.to_node = 20;
    Route request{f.pin(source, 10, true), prefix, gap};
    f.terminal(request, finish, 20, 22, 21);
    auto &route = f.install(8111, std::move(request));
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_SRC, 1});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, 1},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
          {start.x, start.y, fpga::CB_NODE_SRC, 30});
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, 30},
          {middle.x, middle.y, fpga::CB_NODE_DST, 40});
    f.arc({middle.x, middle.y, fpga::CB_NODE_DST, 40},
          {middle.x, middle.y, fpga::CB_NODE_SRC, 31});
    f.arc({middle.x, middle.y, fpga::CB_NODE_SRC, 31},
          {finish.x, finish.y, fpga::CB_NODE_DST, 20});
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    if (mode == 7) {
      f.tile(start).cb.src_deadend.nodes.setBit(30);
      require(!f.tile(start).cb.src_busy.nodes.testBit(30),
              "preset deadend control unexpectedly leases its SRC");
    }
    require(f.device.resolveJumpTargets(f.tile(start), 1).size() == 1 &&
                f.device.resolveJumpTargets(f.tile(start), 30).size() == 1,
            "source-length fixture has unresolved competing jumps");
    const auto &ordered = pnr::Docking::orderedSrcNodes(*(f.tile(start).cb_type),
        fpga::CB_NODE_DST, 12, finish - start);
    require(ordered.size() == 2 && ordered.front() == 30,
            "source-length fixture lost short same-angle priority");
    const auto before = f.state();
    require(!fpga::repairNetRouteGaps(f.signal(8111).net, 0,
                                              [] { return true; }, 64, 8, {}, {}) &&
                f.state() == before,
            "cancelled source completion changed retained leases");
    struct Decisions : fpga::RouteSearchTrace {
      std::ostringstream out;
      std::ostream &stream() override { return out; }
      void snapshot(Tile &) override {}
    } decisions;
    fpga::resetRepairStatistics();
    const bool complete = fpga::repairNetRouteGaps(
        f.signal(8111).net, 0, {}, 64, 8, {}, {});
    const auto work = fpga::repairStatistics();
    const auto trace = decisions.out.str();
    const auto short_exit = trace.find(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:30 result=exit_eligible");
    const auto long_exit = trace.find(
        "phase=gap_exit from=(10,2)/4:12 to=(10,2)/3:1 result=exit_eligible");
    std::printf("angle source priority: complete=%d source_calls=%llu source_expanded=%llu source_labels=%llu short_at=%zu long_at=%zu\n",
                complete,
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_calls]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_expanded]),
                static_cast<unsigned long long>(work[fpga::RepairCounter::source_labels]),
                short_exit, long_exit);
    require(mode == 7 ? (short_exit == std::string::npos && long_exit != std::string::npos)
                      : (short_exit != std::string::npos &&
                         (long_exit == std::string::npos || short_exit < long_exit)),
            "direct departures did not follow length priority or the preset deadend");
    require(complete && fpga::isRouteComplete(route),
            "angle-priority source completion left the binding incomplete");
    require(work[fpga::RepairCounter::gap_success] == 1 &&
                work[fpga::RepairCounter::source_calls] == 0,
            "direct-exit comparison did not complete in one GAP Repair");
    // Include the retained source -> start hop as well as the selected suffix.
    check_complete_path(f, route, mode == 7 ? 2 : 3);
    require(std::any_of(route.begin(), route.end(), [&](const Wire &wire) {
              return (wire.type == Wire::WIRE_CROSSBAR &&
                      same(wire.from, start) &&
                      same(wire.to, mode == 7 ? finish : middle) &&
                      wire.jump == (mode == 7 ? 1 : 30) &&
                      wire.dst == (mode == 7 ? 20 : 40)) ||
                     (wire.type == Wire::WIRE_ROUTE_EDGE &&
                      same(wire.from, start) &&
                      same(wire.to, mode == 7 ? finish : middle) &&
                      wire.from_node_type == fpga::CB_NODE_SRC &&
                      wire.from_node == (mode == 7 ? 1 : 30) &&
                      wire.to_node_type == fpga::CB_NODE_DST &&
                      wire.to_node == (mode == 7 ? 20 : 40));
            }),
            "source completion selected an exit inconsistent with its deadend mask");
    if (mode == 7)
      require(f.tile(start).cb.src_deadend.nodes.testBit(30),
              "source completion cleared a preset deadend while routing its sibling");
    require(f.tile(source).cb.src_busy.nodes.testBit(11) &&
                f.tile(start).cb.dst_busy.nodes.testBit(12) &&
                f.tile(finish).cb.dst_busy.nodes.testBit(20) &&
                f.tile(finish).cb.joint_busy.nodes.testBit(21) &&
                f.tile(finish).pin_state.leased_nodes.testBit(22),
            "source completion discarded a retained boundary lease");
    f.state();
    require(fpga::unrouteNetRoute(f.signal(8111).net, 0),
            "angle-priority source route teardown failed");
    f.state();
    return;
  }
  require(mode == 0 || mode == 1, "unknown angle-priority mode");
  const bool local_bridge = mode != 0;
  Fixture f(4, 24);
  f.node_pattern = local_bridge ? "angle_gap_local" : "angle_gap_joint";
  const Coord source{9, 2}, start{10, 2}, finish{20, 2};
  auto prefix = f.edge(source, start, 10, 11, 12, 0);
  prefix.owns_landing = true;
  Wire gap;
  gap.type = Wire::WIRE_GAP;
  gap.from = start;
  gap.to = finish;
  gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
  gap.from_node = 12;
  gap.to_node = 20;
  Route request{f.pin(source, 10, true), prefix, gap};
  f.terminal(request, finish, 20, 22, 21);
  auto &route = f.install(8110, std::move(request));

  // The direct choice fails before either bridged exit can be tried.
  f.edge(start, {9, 0}, 12, 2, 39);
  f.arc({9, 0, fpga::CB_NODE_DST, 39}, {9, 0, fpga::CB_NODE_LOCAL, 99});
  const auto bridge_kind = local_bridge ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_JOINT;
  const int bridge = local_bridge ? 32 : 31;
  f.arc({start.x, start.y, fpga::CB_NODE_DST, 12},
        {start.x, start.y, bridge_kind, bridge});
  for (int src : {1, 30})
    f.arc({start.x, start.y, bridge_kind, bridge},
          {start.x, start.y, fpga::CB_NODE_SRC, src});
  for (int i = 0; i < 18; ++i) {
    f.arc({start.x, start.y, fpga::CB_NODE_SRC, 1},
          {i % 9, i / 9, fpga::CB_NODE_DST, 40 + i});
    f.arc({i % 9, i / 9, fpga::CB_NODE_DST, 40 + i},
          {i % 9, i / 9, fpga::CB_NODE_LOCAL, 100 + i});
  }
  f.arc({start.x, start.y, fpga::CB_NODE_SRC, 30},
        {finish.x, finish.y, fpga::CB_NODE_DST, 20});
  f.rebuild();
  f.device.rebuildIncomingDstMasks();
  require(f.device.resolveJumpTargets(f.tile(start), 1).size() == 18,
          "fixture wrong-direction branch is not a resolved physical frontier");
  require(f.device.resolveJumpTargets(f.tile(start), 2).size() == 1 &&
              f.device.resolveJumpTargets(f.tile(start), 30).size() == 1 &&
              f.tile(start).cb_type->dst_src[12].nodes.testBit(2),
          "fixture lost the direct dead end or the eastward bridged exit");
  const auto before = f.state();
  std::vector<NodeMask> deadends_before;
  for (auto *tile : f.tiles) deadends_before.push_back(tile->cb.src_deadend.nodes);
  require(!fpga::repairNetRouteGaps(f.signal(8110).net, 0,
                                   [] { return true; }, 16, 8) &&
              f.state() == before,
          "cancelled angle-priority repair changed retained leases");
  for (size_t i = 0; i < f.tiles.size(); ++i)
    require(f.tiles[i]->cb.src_deadend.nodes == deadends_before[i],
            "cancelled exact-gap trace published a physical deadend");

  fpga::resetRepairStatistics();
  const bool complete = fpga::repairNetRouteGaps(f.signal(8110).net, 0,
                                                 {}, 16, 8);
  const auto work = fpga::repairStatistics();
  std::printf("angle gap priority: mode=%d complete=%d gap_labels=%llu gap_expanded=%llu gap_success=%llu source_calls=%llu source_expanded=%llu\n",
              mode, complete,
              static_cast<unsigned long long>(work[fpga::RepairCounter::gap_labels]),
              static_cast<unsigned long long>(work[fpga::RepairCounter::gap_expanded]),
              static_cast<unsigned long long>(work[fpga::RepairCounter::gap_success]),
              static_cast<unsigned long long>(work[fpga::RepairCounter::source_calls]),
              static_cast<unsigned long long>(work[fpga::RepairCounter::source_expanded]));
  require(complete && work[fpga::RepairCounter::source_calls] == 0 &&
              work[fpga::RepairCounter::gap_labels] == 3,
          "Repair did not try the direct dead end followed by the eastward bridged exit");
  require(fpga::isRouteComplete(route),
          "angle-priority repair left the binding incomplete");
  check_complete_path(f, route, 2);
  require(std::any_of(route.begin(), route.end(), [&](const Wire &wire) {
            return (wire.type == Wire::WIRE_CROSSBAR &&
                    same(wire.from, start) && same(wire.to, finish) &&
                    wire.jump == 30 && wire.dst == 20) ||
                   (wire.type == Wire::WIRE_ROUTE_EDGE &&
                    same(wire.from, start) && same(wire.to, finish) &&
                    wire.from_node_type == fpga::CB_NODE_SRC &&
                    wire.from_node == 30 && wire.to_node_type == fpga::CB_NODE_DST &&
                    wire.to_node == 20);
          }),
          "repair did not select the short eastward exit");
  require(f.tile(source).cb.src_busy.nodes.testBit(11) &&
              f.tile(start).cb.dst_busy.nodes.testBit(12) &&
              f.tile(finish).cb.dst_busy.nodes.testBit(20) &&
              f.tile(finish).cb.joint_busy.nodes.testBit(21) &&
              f.tile(finish).cb.local_busy.nodes.testBit(22) &&
              f.tile(finish).pin_state.leased_nodes.testBit(22),
          "repair discarded a retained prefix or typed terminal lease");
  f.state();
  require(fpga::unrouteNetRoute(f.signal(8110).net, 0),
          "angle-priority route teardown failed");
  f.state();
}

// Independent enumeration of the tiny free frontier, with explicit counts.
// All rejected busy nodes must have foreign, live owners; none is a hint bit.
void check_frontier(Fixture &f) {
  using Node=std::tuple<int,int,int>;
  std::vector<Node> queue{{16,28,242}};
  std::set<Node> seen(queue.begin(),queue.end());
  int busy_src=0, free_src=0, busy_dst=0, free_dst=0;
  for(size_t i=0;i<queue.size();++i) {
    const auto [x,y,dst]=queue[i]; auto &t=f.tile({x,y});
    const auto *sources=pnr::Docking::srcNodes(*(t.cb_type), fpga::CB_NODE_DST,dst);
    require(sources && sources->size()==(i==0 ? 8 : 16),"frontier candidate count differs from replay");
    for(int src:*sources) {
      auto foreign=[&](Tile &at,fpga::CBNodeNameType type,int node) {
        const auto owners=fpga::findNetOwnersByNode(at,type,node);
        require(!owners.empty(),"frontier busy bit has no owner");
        for(const auto &o:owners) require(o.net!=&f.signal(162539).net,
            "frontier accidentally blocked by the victim's own tree");
      };
      if(t.cb.src_busy.nodes.testBit(src)) { ++busy_src; foreign(t,fpga::CB_NODE_SRC,src); continue; }
      ++free_src;
      const auto targets=f.device.resolveJumpTargets(t,src);
      require(targets.size()==1,"fixture changed the number of physical jump targets");
      const auto &target=targets.front();
      if(target.tile->cb.dst_busy.nodes.testBit(target.dst_node)) {
        ++busy_dst; foreign(*target.tile,fpga::CB_NODE_DST,target.dst_node);
        for(const auto &o:fpga::findNetOwnersByNode(*target.tile,fpga::CB_NODE_DST,target.dst_node)) {
          const auto &b=o.net->routes[o.binding_index];
          require(fpga::hasRouteGaps(b.owner->wires[b.route_index]),
                  "blocked landing is not retained by a partial route");
        }
      } else {
        ++free_dst;
        Node n{target.tile->coord.x,target.tile->coord.y,target.dst_node};
        if(seen.insert(n).second) queue.push_back(n);
      }
    }
  }
  require(queue==std::vector<Node>{{16,28,242},{22,28,1025}} &&
          busy_src==20 && free_src==4 && busy_dst==3 && free_dst==1,
          "free reachability differs from the recorded two-state dead end");
}

struct Reachability {
  bool gap_end = false;
  bool sink_tile = false;
  size_t states = 0;
};

// An optimistic, read-only upper bound for a wider repair. Start at the real
// driver and allow ALL resources owned by that source to be reused, even if
// that would require replacing retained segments. Ignore joint occupancy and
// accept any arrival at the sink Tile without requiring Grounding. Thus a
// negative result proves there is no free bypass in this synthetic topology;
// a positive result alone does NOT prove a legal replacement route exists.
Reachability source_reachability(Fixture &f) {
  const auto &binding = f.signal(162539).net.routes[2];
  using Node = std::tuple<int, int, int, int>;
  std::vector<Node> queue{{25,28,fpga::CB_NODE_LOCAL,149}};
  std::set<Node> seen(queue.begin(), queue.end());
  auto available = [&](Tile &tile, fpga::CBNodeNameType type, int node) {
    const bool busy = type == fpga::CB_NODE_SRC
        ? tile.cb.src_busy.nodes.testBit(node) : tile.cb.dst_busy.nodes.testBit(node);
    if (!busy) return true;
    const auto owners = fpga::findNetOwnersByNode(tile, type, node);
    require(!owners.empty(), "source reachability found an unowned busy node");
    return std::all_of(owners.begin(), owners.end(), [&](const auto &ref) {
      const auto &other = ref.net->routes[ref.binding_index];
      return other.from == binding.from && other.from_port == binding.from_port;
    });
  };
  Reachability result;
  for (size_t i = 0; i < queue.size(); ++i) {
    const auto [x,y,kind,node] = queue[i];
    result.gap_end |= x == 15 && y == 25 && kind == fpga::CB_NODE_DST && node == 241;
    result.sink_tile |= x == 12 && y == 17 && kind == fpga::CB_NODE_DST;
    auto *tile = f.device.getTile(x,y);
    if (!tile || !tile->cb_type) continue;
    const auto *sources = pnr::Docking::srcNodes(*(tile->cb_type),
        static_cast<fpga::CBNodeNameType>(kind), node);
    if (!sources) continue;
    for (int src : *sources) {
      if (!available(*tile, fpga::CB_NODE_SRC, src)) continue;
      for (const auto &target : f.device.resolveJumpTargets(*tile, src)) {
        if (!target.tile || target.dst_node < 0 ||
            !available(*target.tile, fpga::CB_NODE_DST, target.dst_node)) continue;
        Node next{target.tile->coord.x, target.tile->coord.y,
                  fpga::CB_NODE_DST, target.dst_node};
        if (seen.insert(next).second) queue.push_back(next);
      }
    }
  }
  result.states = queue.size();
  return result;
}
} // namespace

void angle_gap_priority_regression(int mode) {
  angle_gap_priority_case(mode);
}

// Route across a captured Grounding landing and repair its dependent owners.
// Used by fanout_gap_grounding and its free and reserved terminal controls.
static void run_gap_grounding(bool free_alternative, bool joint_terminal) {
  Fixture f;
  Route r{f.pin({22,32},156,true),f.edge({22,32},{22,33},156,19,22,0),
      f.edge({22,33},{16,33},22,3079,3075),
      f.edge({16,33},{15,33},3075,3846,3842),
      f.edge({15,33},{15,31},3842,195,195),
      f.edge({15,31},{15,30},195,244,248),
      f.edge({15,30},{15,29},248,249,244),
      f.edge({15,29},{15,27},244,194,194),
      f.edge({15,27},{11,22},194,3538,3538),
      f.edge({11,22},{11,21},3538,248,242),
      f.edge({11,21},{12,21},242,256,256),
      f.edge({12,21},{16,21},256,1024,1024),
      f.edge({16,21},{16,19},1024,192,192),
      f.edge({16,19},{16,17},192,192,192),
      f.edge({16,17},{16,17},192,245,240),
      f.edge({16,17},{16,15},240,195,195),
      f.edge({16,15},{12,11},195,3539,3539),
      f.edge({12,11},{11,12},3539,3618,3618),
      f.edge({11,12},{11,13},3618,18,21),
      f.edge({11,13},{11,14},21,18,21),
      f.edge({11,14},{11,16},21,66,66)};
  f.terminal(r,{11,16},66,85);
  // Import the last gap as captured. Grounding cannot be removed by a
  // transit cut, so retain the sink LOCAL without its old terminal path.
  const Wire sink = r.back();
  const auto old_grounding = std::find_if(r.begin(), r.end(), [](const Wire &wire)
  {
    return wire.from == Coord{12,11} && wire.jump == 3618;
  });
  require(old_grounding != r.end(), "missing start of the old Grounding approach");
  r.erase(old_grounding, r.end());
  Wire gap;
  gap.type = Wire::WIRE_GAP;
  gap.from = {12,11};
  gap.from_node_type = fpga::CB_NODE_DST;
  gap.from_node = 3539;
  gap.to = sink.from;
  gap.to_node_type = fpga::CB_NODE_LOCAL;
  gap.to_node = sink.local;
  r.back().owns_landing = true;
  r.push_back(gap);
  r.push_back(sink);
  auto &route=f.install(162316,std::move(r));
  auto &s=f.signal(162316);
  f.rebuild(); f.state();
  for (const auto &cuts:std::vector<std::vector<fpga::RouteCutNode>>{
      {{{11,21},fpga::CB_NODE_SRC,256},{{12,21},fpga::CB_NODE_DST,256}},
      {{{15,29},fpga::CB_NODE_SRC,194},{{15,27},fpga::CB_NODE_DST,194}}}) {
    const auto victims=fpga::findNetRouteCutVictims(cuts);
    require(victims.size()==1 && fpga::unrouteNetRoutesFromNodes(victims,cuts,true),
            "could not reproduce retained transit holes");
  }
  require(std::count_if(route.begin(),route.end(),[](const Wire &w) {
    return w.type==Wire::WIRE_GAP;
  })==3,"snapshot must retain three disconnected gaps");
  std::vector<const Wire *> gaps;
  for(const auto &w:route) if(w.type==Wire::WIRE_GAP) gaps.push_back(&w);
  check_gap(*gaps[0],{15,29},244,{11,22},3538,fpga::CB_NODE_DST);
  check_gap(*gaps[1],{11,21},242,{16,21},1024,fpga::CB_NODE_DST);
  check_gap(*gaps[2],{12,11},3539,{11,16},85,fpga::CB_NODE_LOCAL);
  // Eight recorded exits of the first gap. Each busy node has an actual owner.
  f.owner(161940,{15,27},194,900,{17,27},900,true);
  f.owner(162972,{15,29},901,243,{17,29},901,true);
  f.owner(164144,{15,29},902,248,{17,30},902,true);
  f.owner(163027,{15,29},903,259,{17,31},903,false,true);
  f.owner(164043,{16,28},738,904,{18,28},904,true);
  f.owner(165022,{15,29},905,1028,{18,29},905,true);
  f.owner(162708,{15,29},906,3810,{18,30},906,true);
  f.owner(166407,{15,29},907,3843,{18,31},907,true);
  for(int src:{243,248,259,1028,3810,3843})
    f.tile({15,29}).cb_type->dst_src[244].nodes.setBit(src);
  f.edge({15,29},{16,28},244,738,738);
  // Exact numeric source path reached in production, including LOCAL bridges.
  f.edge({16,33},{12,33},3075,3079,3075);
  f.edge({12,33},{12,33},3075,23,23);
  f.tile({12,33}).cb_type->dst_local[23].nodes.setBit(165);
  f.tile({12,33}).cb_type->local_local[165].nodes.setBit(184);
  f.edge({12,33},{12,27},184,162,162,0);
  f.edge({12,27},{4,27},162,3078,1030);
  f.edge({4,27},{4,20},1030,162,162);
  f.edge({4,20},{4,14},162,162,162);
  f.edge({4,14},{11,14},162,1028,1026);
  f.edge({11,14},{11,16},1026,66,66);
  // Two dependent bindings share the recorded contested transit.
  f.owner(166424,{11,16},66,98,{11,22},98,true,false,2,true);
  const auto &victim_start = f.signal(166424).sinks.front().wires.front()[2];
  f.edge(victim_start.from,{11,22},victim_start.from_node,4000,98);
  f.rebuild();
  std::ostringstream audit;
  require(!fpga::auditNetRouteReachability(s.net,0,audit) &&
          audit.str().find("limited=1")==std::string::npos,
          "a free bypass unexpectedly exists in the captured terminal case");
  checkFailedRetainedGapNormalization(f, s.net, route, 7,
      [&] { return fpga::repairNetRouteGaps(s.net,0); }, true, true);
  auto &transit = f.signal(166424).net;
  if (free_alternative) {
    // Open the first two exact boundaries and enter a free DST at Grounding.
    f.edge({15,29},{11,22},244,4001,3538);
    f.edge({11,21},{16,21},242,4001,1024);
    f.edge({12,11},{11,16},3539,4001,67);
    auto &cb = *f.tile({11,16}).cb_type;
    if (joint_terminal) {
      cb.dst_joint[67].nodes.setBit(5);
      cb.joint_joint[5].nodes.setBit(20);
      cb.joint_local[20].nodes.setBit(85);
    } else {
      cb.dst_local[67].nodes.setBit(85);
    }
    f.rebuild();
    const auto untouched = independentRoutes(f, s.net);
    require(fpga::repairNetRouteGaps(s.net, 0) && fpga::isRouteComplete(route),
            "free exact GAPs did not close through the alternate sink DST");
    require(route[route.size()-2].local == 67 && route.back().local == 85 &&
                route[route.size()-2].joint == (joint_terminal ? 20 : -1) &&
                independentRoutes(f, s.net) == untouched,
            "free Grounding changed the foreign terminal owners");
    f.state();
    return;
  }

  if (joint_terminal) {
    auto &cb = *f.tile({11,16}).cb_type;
    cb.dst_local[66].nodes.clearBit(85);
    cb.dst_joint[66].nodes.setBit(5);
    cb.joint_joint[5].nodes.setBit(19);
    cb.joint_local[19].nodes.setBit(85);
    f.rebuild();
  }
  transit.route_protected = true;
  pnr::RouteDesign router;
  router.fpga = &f.device;
  router.fanout_stage = router.route_preemption_enabled = true;
  pnr::RouteDesign::RouteTask task{.from=&s.driver,.to=&s.sinks[0],.net=&s.net,
      .from_port="out",.to_port="in",.net_name=s.net.routes[0].route_name,
      .fanout=true,.endpoints_prepared=true};
  checkManagedFanoutFailure(f, router, task, 0);
}
// Compare exact free Grounding with protected terminal ownership across three retained GAPs.
// Called by fanout_gap_grounding_regression() for direct and two-JOINT controls.

void fanout_gap_grounding_regression() {
  run_gap_grounding(false,false);
  run_gap_grounding(true,false);
  run_gap_grounding(false,true);
  run_gap_grounding(true,true);
}

// Preserve a borrowed sibling landing across unequal cuts and teardown.
// Used by fanout_cut_island in both owner registration orders.
void fanout_cut_island_regression(bool reverse) {
  Fixture f(64,64);
  Route trunk{f.pin({54,31},153,true),f.edge({54,31},{54,31},153,245,240,0),
              f.edge({54,31},{57,31},240,261,258),
              f.edge({57,31},{57,33},258,66,66)};
  Route parent=trunk;
  f.terminal(trunk,{57,33},66,130);
  f.install(781,trunk);
  for(auto &w:parent) w.shared=true;
  // Normalize the omitted upstream siblings' ownership to this trunk.
  parent.push_back(f.edge({57,33},{57,34},66,18,21,2));
  parent.push_back(f.edge({57,34},{53,34},21,3077,3074));
  parent.push_back(f.edge({53,34},{53,35},3074,22,26));
  Route sibling=parent;
  for(auto &w:sibling) w.shared=true;
  parent.push_back(f.edge({53,35},{53,35},26,23,23));
  parent.push_back(f.edge({53,35},{54,35},23,257,261));
  f.terminal(parent,{54,35},261,99);
  sibling.push_back(f.edge({53,35},{50,35},26,3846,3842,2));
  sibling.push_back(f.edge({50,35},{45,35},3842,3077,3074));
  sibling.push_back(f.edge({45,35},{44,35},3074,3845,3841));
  sibling.push_back(f.edge({44,35},{40,35},3841,3076,3073));
  sibling.push_back(f.edge({40,35},{37,34},3073,3810,3810));
  f.terminal(sibling,{37,34},3810,105,48,63);
  f.install(781,reverse?sibling:parent);
  f.install(781,reverse?parent:sibling);
  auto &net=f.signal(781).net;
  const size_t si=reverse?1:2, pi=reverse?2:1;
  auto &s=f.signal(781).sinks[si].wires.front();
  auto &p=f.signal(781).sinks[pi].wires.front();
  f.rebuild(); f.state();
  require(p.size()==11 && s.size()==14,"cut-island geometry changed");
  const std::vector<fpga::RouteCutNode> cuts{
      {{57,33},fpga::CB_NODE_SRC,18},{{53,35},fpga::CB_NODE_SRC,257}};
  const auto victims=fpga::findNetRouteCutVictims(cuts);
  require(victims.size()==2,"unexpected cut-island victims");
  const auto preview=fpga::previewNetRouteCuts(victims,cuts,true);
  require(std::none_of(preview.begin(),preview.end(),[](const auto &node) {
    return same(node.tile,{53,35}) && node.type==fpga::CB_NODE_DST && node.node==26;
  }),"preview incorrectly promises the borrowed landing");
  require(fpga::unrouteNetRoutesFromNodes(victims,cuts,true),"recorded cut rejected");
  require(p.size()==7 && s.size()==14,"recorded unequal cut extents changed");
  check_gap(p[4],{57,33},66,{54,35},261,fpga::CB_NODE_DST);
  check_gap(s[4],{57,33},66,{57,34},21,fpga::CB_NODE_DST);
  require(f.tile({53,35}).cb.dst_busy.nodes.testBit(26),
          "BUG: unequal partial cuts released retained fork's borrowed DST");
  require(!fpga::findNetOwnersByNode(f.tile({53,35}),fpga::CB_NODE_DST,26).empty(),
          "retained fork's borrowed DST has no owner after cut");
  require(f.tile({53,34}).cb.src_busy.nodes.testBit(22),"retained island lost its SRC");
  require(!f.tile({57,33}).cb.src_busy.nodes.testBit(18) &&
          !f.tile({53,35}).cb.src_busy.nodes.testBit(257),"contested SRCs not freed");
  f.state();
  // Extend the hole exactly as in the later real failure. The new right
  // boundary must still have a real lease, not resurrect an already free DST.
  const std::vector<fpga::RouteCutNode> more{
      {{57,34},fpga::CB_NODE_DST,21}, {{53,34},fpga::CB_NODE_DST,3074}};
  require(fpga::unrouteNetRoutesFromNodes(fpga::findNetRouteCutVictims(more),more,true),
          "second cut rejected");
  check_gap(s[4],{57,33},66,{53,35},26,fpga::CB_NODE_DST);
  f.state();
  // A small synthetic bypass proves repair/teardown operate on real ownership.
  f.edge({57,33},{53,35},66,3001,26);
  f.rebuild();
  require(fpga::repairNetRouteGaps(net,si) && fpga::isRouteComplete(s),
          "retained branch cannot repair through valid boundary");
  f.state();
  require(fpga::unrouteNetRoute(net,pi),"parent teardown failed");
  require(fpga::isRouteComplete(s),"parent teardown damaged repaired sibling");
  f.state();
  require(fpga::unrouteNetRoute(net,si),"sibling teardown failed");
  require(!f.tile({53,35}).cb.dst_busy.nodes.testBit(26),"last borrower leaked DST");
  f.state();
  std::puts("cut island: unequal cuts preserve borrowed landing, repair and teardown");
}

// Preserve a sibling's borrowed island while closing or removing the parent's cuts.
// Called by the grounding_preemption executable's island_landing mode.
void fanout_island_landing_regression() {
  Fixture f(80,80);
  Route trunk{f.pin({57,31},159,true),f.edge({57,31},{58,31},159,257,261,0)};
  f.terminal(trunk,{58,31},261,82,49,64);
  f.install(751,trunk);
  Route parent(trunk.begin(),trunk.begin()+2);
  for(auto &w:parent) w.shared=true;
  parent.push_back(f.edge({58,31},{58,30},261,242,246,2));
  parent.push_back(f.edge({58,30},{57,29},246,3809,3809));
  parent.push_back(f.edge({57,29},{54,30},3809,3616,3616));
  parent.push_back(f.edge({54,30},{53,31},3616,246,3843));
  parent.push_back(f.edge({53,31},{50,32},3843,3619,3619));
  Route sibling=parent;
  for(auto &w:sibling) w.shared=true;
  parent.push_back(f.edge({50,32},{45,32},3619,3079,3075));
  parent.push_back(f.edge({45,32},{45,34},3075,67,67));
  parent.push_back(f.edge({45,34},{44,35},67,3619,3619));
  parent.push_back(f.edge({44,35},{45,36},3619,547,547));
  f.terminal(parent,{45,36},547,94);
  auto &p=f.install(751,parent);
  sibling.push_back(f.edge({50,32},{54,36},3619,819,819,2));
  sibling.push_back(f.edge({54,36},{50,40},819,3379,3379));
  sibling.push_back(f.edge({50,40},{45,40},3379,3079,3075));
  sibling.push_back(f.edge({45,40},{41,40},3075,3079,3075));
  sibling.push_back(f.edge({41,40},{44,39},3075,262,260));
  sibling.push_back(f.edge({44,39},{49,39},260,1024,1024));
  sibling.push_back(f.edge({49,39},{44,43},1024,3376,3376));
  sibling.push_back(f.edge({44,43},{41,44},3376,3616,3616));
  sibling.push_back(f.edge({41,44},{40,43},3616,3809,3809));
  sibling.push_back(f.edge({40,43},{40,42},3809,247,241));
  sibling.push_back(f.edge({40,42},{40,40},241,192,192));
  sibling.push_back(f.edge({40,40},{41,39},192,736,736));
  sibling.push_back(f.edge({41,39},{37,35},736,3536,3536));
  sibling.push_back(f.edge({37,35},{37,29},3536,160,160));
  sibling.push_back(f.edge({37,29},{37,29},160,245,240));
  sibling.push_back(f.edge({37,29},{37,28},240,244,248));
  sibling.push_back(f.edge({37,28},{36,27},248,3840,3845));
  sibling.push_back(f.edge({36,27},{36,27},3845,245,240));
  sibling.push_back(f.edge({36,27},{40,27},240,1030,1027));
  sibling.push_back(f.edge({40,27},{40,33},1027,99,99));
  sibling.push_back(f.edge({40,33},{41,32},99,262,260));
  f.terminal(sibling,{41,32},260,113);
  auto &s=f.install(751,sibling);
  f.rebuild();
  require(p.size()==13 && s.size()==30,"island replay changed recorded route geometry");
  auto cut=[&](std::vector<fpga::RouteCutNode> nodes) {
    require(fpga::unrouteNetRoutesFromNodes(fpga::findNetRouteCutVictims(nodes),nodes,true),
            "could not make recorded partial cut");
  };
  cut({{{57,29},fpga::CB_NODE_SRC,3616},{{54,30},fpga::CB_NODE_DST,3616}});
  cut({{{45,32},fpga::CB_NODE_DST,3075},{{45,34},fpga::CB_NODE_DST,67}});
  require(p.size()==11 && s.size()==29,"island replay changed recorded cut geometry");
  check_gap(p[4],{57,29},3809,{53,31},3843,fpga::CB_NODE_DST);
  check_gap(p[7],{45,32},3075,{44,35},3619,fpga::CB_NODE_DST);
  // Cuts now give each retained tail independent ownership. Restore the
  // recorded, still-valid shared landing arrangement here to continue testing
  // SOURCE REPLACEMENT independently of that stronger cut invariant. The
  // parent owns this DST throughout; audit before replacement proves it.
  require(p[5].owns_landing && s[5].owns_landing && s[6].owns_dst,
          "partial cuts did not independently retain their islands");
  s[5].owns_landing=false;
  s[6].owns_dst=false;
  f.state();
  require(p[5].owns_landing && !s[5].owns_landing && !s[6].owns_dst,
          "island replay did not reproduce borrowed branching DST");
  Route obstruction{f.pin({57,29},151,true),f.edge({57,29},{54,30},151,3616,3616,0)};
  f.terminal(obstruction,{54,30},3616,130);
  f.install(752,std::move(obstruction));
  // Close both exact GAP boundaries without changing the shared island.
  f.edge({57,29},{56,30},3809,3410,3401);
  f.edge({56,30},{53,31},3401,3430,3843);
  f.tile({45,32}).cb_type->dst_src[3075].nodes.clearBit(67);
  f.edge({45,32},{44,35},3075,3617,3619);
  f.rebuild(); f.state();
  auto &net=f.signal(751).net;
  const auto before=f.state();
  require(!fpga::repairNetRouteGaps(net,1,[]{return true;}) && f.state()==before,
          "cancelled island repair changed leases");
  require(fpga::repairNetRouteGaps(net,1) && fpga::isRouteComplete(p),
          "Repair did not close the two exact GAPs");
  check_complete_path(f,p,9);
  const auto &fork_tile=f.tile({50,32});
  require(fork_tile.cb.dst_busy.nodes.testBit(3619) &&
          !fpga::findNetOwnersByNode(f.tile({50,32}),fpga::CB_NODE_DST,3619).empty(),
          "closing the GAP released the sibling's island landing");
  f.state();
  require(fpga::unrouteNetRoute(net,1),"could not remove the repaired parent");
  require(fork_tile.cb.dst_busy.nodes.testBit(3619),
          "removing the parent released its remaining borrower's DST");
  const auto owners=fpga::findNetOwnersByNode(f.tile({50,32}),fpga::CB_NODE_DST,3619);
  require(std::ranges::any_of(owners,[&](const auto &owner) {
      return owner.net==&net && owner.binding_index<net.routes.size() &&
             fpga::routeBindingStorage(net.routes[owner.binding_index])==&s;
    }),"the surviving sibling did not take ownership of the island");
  f.state();
  const auto sibling_binding=std::ranges::find_if(net.routes,[&](auto &binding) {
      return fpga::routeBindingStorage(binding)==&s;
    });
  require(sibling_binding!=net.routes.end() &&
          fpga::unrouteNetRoute(net,size_t(sibling_binding-net.routes.begin())),
          "could not remove the retained sibling");
  require(!fork_tile.cb.dst_busy.nodes.testBit(3619),
          "removing the last branch left its island landing leased");
  f.state();
}

// Example 1's run-3 deadline audit found this exact retained pair:
//   fragment 3: (58,23)/DST3377 -> SRC258 -> (62,23)/DST262,
//               private FORK, owns_dst=true, owns_landing=false;
//   fragment 4: (62,23)/DST262 -> SRC260 -> (63,23)/DST263,
//               private FORK, owns_dst=false, owns_landing=false.
// DST262 had a live borrower but no lease/owner. The audit did not record
// which earlier edit removed its last owner. Exercise ordinary owner removal
// with that exact retained geometry; only the earlier prefix and donor tail
// are synthetic. A private prefix must not hide an island's borrowed landing.
// Every occupied bit comes from a registered route; names use our own pattern.
void fanout_private_island_landing_regression(bool reproduce) {
  for (int mode = 0; mode < 4; ++mode) {
    Fixture f(28, 70);
    f.node_pattern = std::format("island_owner_m{}", mode);
    constexpr int donor_id = 9750, alias_id = 9751;
    const bool alias = mode == 1, shared_prefix = mode == 2, no_borrower = mode == 3;
    const Coord source{57,23}, prefix_end{57,24}, incoming{58,23}, fork{62,23};
    auto root = f.edge(source,prefix_end,10,2010,2011,0);
    root.owns_landing = true;
    Wire hole;
    hole.type = Wire::WIRE_GAP;
    hole.from = prefix_end; hole.from_node_type = fpga::CB_NODE_DST; hole.from_node = 2011;
    hole.to = incoming; hole.to_node_type = fpga::CB_NODE_DST; hole.to_node = 3377;
    auto arrival = f.edge(incoming,fork,3377,258,262,2);
    arrival.owns_dst = true;
    arrival.owns_landing = false;
    Route prefix{f.pin(source,10,true),root,hole,arrival};
    Route donor = prefix;
    donor.push_back(f.edge(fork,{62,24},262,270,270));
    f.terminal(donor,{62,24},270,91);
    f.install(donor_id,std::move(donor));
    Route* borrower = nullptr;
    rtl::Net* borrower_net = nullptr;
    size_t borrower_binding = 0;
    if (!no_borrower) {
      Route branch = prefix;
      if (shared_prefix) {
        branch[0].shared = branch[1].shared = true;
        branch[1].owns_landing = false;
      }
      branch.push_back(f.edge(fork,{63,23},262,260,263,2));
      branch.push_back(f.edge({63,23},{66,22},263,262,260));
      f.terminal(branch,{66,22},260,90);
      borrower = &f.install(alias ? alias_id : donor_id,std::move(branch));
      borrower_net = &f.signal(alias ? alias_id : donor_id).net;
      borrower_binding = borrower_net->routes.size() - 1;
      if (alias) {
        borrower_net->routes[borrower_binding].from = &f.signal(donor_id).driver;
        borrower_net->invalidateRouteLookup();
      }
    }
    // A real free continuation makes the retained branch repairable after
    // removal. Its five inter-Tile hops must then survive independent checks.
    f.edge(prefix_end,incoming,2011,2012,3377);
    f.rebuild(); f.state();
    require(fpga::unrouteNetRoute(f.signal(donor_id).net,0),"cannot remove island donor");
    std::ostringstream proof;
    auto audit = fpga::auditTileCongestion(f.tile(fork),proof,
        {&f.signal(donor_id).net, alias ? borrower_net : nullptr});
    const bool leased = f.tile(fork).cb.dst_busy.nodes.testBit(262);
    const auto owners = fpga::findNetOwnersByNode(f.tile(fork),fpga::CB_NODE_DST,262);
    std::printf("ISLAND_OWNER mode=%d borrower=%d leased=%d owners=%zu missing=%zu\n",
                mode,!no_borrower,leased,owners.size(),audit.missing_leases);
    require(!audit.orphan_leases && !audit.missing_registrations &&
            !audit.stale_registrations && !audit.conflicting_driver_nodes,
            "donor removal introduced unrelated ownership/index corruption");
    if (reproduce && mode < 2) {
      require(!leased && owners.empty() && audit.missing_leases == 1,
              "fixture did not reproduce the recorded unowned fork input");
      continue;
    }
    require(leased == !no_borrower && audit.missing_leases == 0,
            "donor removal released a private retained island's borrowed DST262");
    if (!no_borrower) {
      require(!owners.empty(),"retained island lease has no real owning fragment");
      f.state();
      require(fpga::repairNetRouteGaps(*borrower_net,borrower_binding) &&
              fpga::isRouteComplete(*borrower),"retained island cannot repair its free gap");
      check_complete_path(f,*borrower,5); f.state();
      require(fpga::unrouteNetRoute(*borrower_net,borrower_binding),"cannot remove final island owner");
      require(!f.tile(fork).cb.dst_busy.nodes.testBit(262),"final island teardown leaked its incoming DST");
    }
    // Ordinary routing teardown leaves the placed driver's output pin
    // reserved. This fixture has no packer: release that placement-owned pin
    // separately before checking that all routing resources are now empty.
    require(!f.tile(source).cb.local_busy.nodes.testBit(10),"final teardown leaked its source LOCAL");
    f.tile(source).pin_state.leased_nodes &= ~(NodeMask{0,1} << 10);
    f.state();
  }
}


// Preserve the transit owner inside a captured Grounding window.
// Called by the grounding_preemption executable for four Takeoff and protection controls.
void fanout_window_entry_regression()
{
    for (int mode = 0; mode < 4; ++mode)
    {
        Fixture f(60, 100);
        f.node_pattern = std::format("window_entry_m{}", mode);

        struct Row
        {
            int type;
            Coord from, to;
            int local, pos, src, dst, joint, joint2, from_kind, from_node,
                to_kind, to_node, owns_dst, owns_landing;
        };

        auto import = [&](int id, std::initializer_list<Row> rows,
                          bool normalize) -> Route &
        {
            Route route;
            for (const auto &r : rows)
            {
                Wire w;
                w.type = static_cast<decltype(w.type)>(r.type);
                w.from = r.from;
                w.to = r.to;
                w.setEndpoint({.resource = r.from});
                w.local = r.local;
                w.pos = r.pos;
                w.jump = w.route_jump = r.src;
                w.dst = r.dst;
                w.joint = r.joint;
                w.joint2 = r.joint2;
                w.from_node_type =
                    static_cast<fpga::CBNodeNameType>(r.from_kind);
                w.from_node = r.from_node;
                w.to_node_type = static_cast<fpga::CBNodeNameType>(r.to_kind);
                w.to_node = r.to_node;
                w.owns_dst = normalize ? r.pos != 0 : bool(r.owns_dst);
                w.owns_landing =
                    normalize ? r.src >= 0 && r.dst >= 0 : bool(r.owns_landing);
                if (w.type == Wire::WIRE_TILE_PIN)
                {
                    f.name(w.from, fpga::CB_NODE_LOCAL, w.local);
                }

                route.push_back(w);
            }

            for (size_t i = 0; i < route.size(); ++i)
            {
                const auto &w = route[i];
                if (w.type != Wire::WIRE_CROSSBAR)
                    continue;
                Fixture::Node previous{
                    w.from.x, w.from.y,
                    w.pos ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL, w.local};
                auto add = [&](Fixture::Node next)
                {
                    f.arc(previous, next);
                    previous = next;
                };
                for (int j : {w.joint2, w.joint})
                    if (j >= 0)
                        add({w.from.x, w.from.y, fpga::CB_NODE_JOINT, j});
                if (w.jump >= 0)
                {
                    add({w.from.x, w.from.y, fpga::CB_NODE_SRC, w.jump});
                    add({w.to.x, w.to.y, fpga::CB_NODE_DST, w.dst});
                }

                else if (i + 1 < route.size() &&
                         route[i + 1].type == Wire::WIRE_TILE_PIN)
                {
                    const auto &pin = route[i + 1];
                    add({pin.from.x, pin.from.y, fpga::CB_NODE_LOCAL,
                         pin.local});
                }

            }

            return f.install(id, std::move(route));
        };
        auto &requester = import(9600,
                                 {
                                     {1,
                                      {71, 2},
                                      {71, 2},
                                      145,
                                      0,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {71, 2},
                                      {71, 4},
                                      145,
                                      0,
                                      64,
                                      64,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {71, 4},
                                      {76, 4},
                                      64,
                                      1,
                                      1024,
                                      1024,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      0,
                                      0},
                                     {0,
                                      {76, 4},
                                      {81, 3},
                                      1024,
                                      1,
                                      736,
                                      736,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {81, 3},
                                      {91, 3},
                                      736,
                                      1,
                                      1025,
                                      1028,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {91, 3},
                                      {91, 9},
                                      1028,
                                      1,
                                      96,
                                      96,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {91, 9},
                                      {91, 15},
                                      96,
                                      1,
                                      96,
                                      96,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {91, 15},
                                      {91, 16},
                                      96,
                                      1,
                                      16,
                                      19,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {91, 16},
                                      {91, 18},
                                      19,
                                      1,
                                      64,
                                      64,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {91, 18},
                                      {81, 18},
                                      64,
                                      1,
                                      3073,
                                      3078,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {81, 18},
                                      {70, 18},
                                      3078,
                                      1,
                                      3073,
                                      3078,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {70, 18},
                                      {67, 17},
                                      3078,
                                      1,
                                      3809,
                                      3809,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {67, 17},
                                      {67, 18},
                                      3809,
                                      1,
                                      20,
                                      24,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {67, 18},
                                      {67, 20},
                                      24,
                                      1,
                                      65,
                                      65,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {67, 20},
                                      {67, 22},
                                      65,
                                      1,
                                      65,
                                      65,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {67, 22},
                                      {67, 23},
                                      65,
                                      1,
                                      21,
                                      25,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {67, 23},
                                      {67, 24},
                                      25,
                                      1,
                                      18,
                                      21,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {67, 24},
                                      {70, 24},
                                      21,
                                      1,
                                      260,
                                      263,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {70, 24},
                                      {70, 23},
                                      263,
                                      1,
                                      244,
                                      248,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {70, 23},
                                      {67, 22},
                                      248,
                                      1,
                                      3811,
                                      3811,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {67, 22},
                                      {63, 27},
                                      3811,
                                      1,
                                      3378,
                                      3378,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {63, 27},
                                      {58, 22},
                                      3378,
                                      1,
                                      3539,
                                      3539,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {58, 22},
                                      {54, 27},
                                      3539,
                                      1,
                                      3378,
                                      3378,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {54, 27},
                                      {53, 27},
                                      3378,
                                      1,
                                      3845,
                                      3841,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {53, 27},
                                      {50, 27},
                                      3841,
                                      1,
                                      3844,
                                      3840,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {50, 27},
                                      {49, 25},
                                      3840,
                                      1,
                                      3809,
                                      3809,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {49, 25},
                                      {44, 25},
                                      3809,
                                      1,
                                      3074,
                                      3072,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {44, 25},
                                      {41, 27},
                                      3072,
                                      1,
                                      3616,
                                      3616,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      0,
                                      0},
                                     {0,
                                      {41, 27},
                                      {40, 25},
                                      3616,
                                      1,
                                      3809,
                                      3809,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {40, 25},
                                      {37, 25},
                                      3809,
                                      1,
                                      3842,
                                      3847,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {0,
                                      {37, 25},
                                      {36, 25},
                                      3847,
                                      1,
                                      3843,
                                      3848,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {36, 25},
                                      {32, 24},
                                      3848,
                                      1,
                                      3840,
                                      3845,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {32, 24},
                                      {32, 24},
                                      3845,
                                      1,
                                      245,
                                      240,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {32, 24},
                                      {31, 23},
                                      240,
                                      1,
                                      3840,
                                      3845,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {31, 23},
                                      {31, 23},
                                      3845,
                                      1,
                                      245,
                                      240,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {31, 23},
                                      {26, 22},
                                      240,
                                      1,
                                      3840,
                                      3845,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {26, 22},
                                      {26, 22},
                                      3845,
                                      1,
                                      245,
                                      240,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {26, 22},
                                      {25, 21},
                                      240,
                                      1,
                                      3840,
                                      3845,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {25, 21},
                                      {25, 21},
                                      3845,
                                      1,
                                      245,
                                      240,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {3,
                                      {25, 21},
                                      {25, 19},
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      4,
                                      240,
                                      4,
                                      247,
                                      1,
                                      0},
                                     {0,
                                      {25, 19},
                                      {25, 18},
                                      247,
                                      1,
                                      243,
                                      247,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {25, 18},
                                      {25, 17},
                                      247,
                                      1,
                                      243,
                                      247,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {25, 17},
                                      {22, 16},
                                      247,
                                      1,
                                      3810,
                                      3810,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {22, 16},
                                      {21, 15},
                                      3810,
                                      1,
                                      3810,
                                      3810,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {21, 15},
                                      {21, 13},
                                      3810,
                                      1,
                                      194,
                                      194,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {21, 13},
                                      {15, 9},
                                      194,
                                      1,
                                      3538,
                                      3538,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {3,
                                      {15, 9},
                                      {21, 6},
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      4,
                                      3538,
                                      4,
                                      21,
                                      1,
                                      0},
                                     {0,
                                      {21, 6},
                                      {16, 6},
                                      21,
                                      1,
                                      3845,
                                      3841,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      1},
                                     {0,
                                      {16, 6},
                                      {16, 6},
                                      3841,
                                      1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                     {1,
                                      {16, 6},
                                      {16, 6},
                                      91,
                                      3,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      -1,
                                      1,
                                      0},
                                 },
                                 false);
        import(9602,
               {
                   {1,
                    {37, 24},
                    {37, 24},
                    148,
                    12,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {37, 24},
                    {32, 20},
                    148,
                    0,
                    3539,
                    3539,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {32, 20},
                    {31, 19},
                    3539,
                    1,
                    3811,
                    3811,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {31, 19},
                    {25, 15},
                    3811,
                    1,
                    3539,
                    3539,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {25, 15},
                    {26, 14},
                    3539,
                    1,
                    739,
                    739,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {26, 14},
                    {31, 15},
                    739,
                    1,
                    547,
                    547,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {31, 15},
                    {26, 15},
                    547,
                    1,
                    3846,
                    3842,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {26, 15},
                    {26, 14},
                    3842,
                    1,
                    249,
                    244,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {26, 14},
                    {25, 14},
                    244,
                    1,
                    3843,
                    3848,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {25, 14},
                    {21, 14},
                    3848,
                    1,
                    3077,
                    3074,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {3,
                    {21, 14},
                    {21, 6},
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    4,
                    3074,
                    4,
                    3539,
                    1,
                    0},
                   {0,
                    {21, 6},
                    {21, 1},
                    3539,
                    1,
                    163,
                    96,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {21, 1},
                    {21, 7},
                    96,
                    1,
                    96,
                    96,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {21, 7},
                    {22, 8},
                    96,
                    1,
                    544,
                    544,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {22, 8},
                    {22, 7},
                    544,
                    1,
                    241,
                    245,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {22, 7},
                    {22, 6},
                    245,
                    1,
                    241,
                    245,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {22, 6},
                    {22, 4},
                    245,
                    1,
                    192,
                    192,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {22, 4},
                    {22, 4},
                    192,
                    1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {1,
                    {22, 4},
                    {22, 4},
                    81,
                    3,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
               },
               true);
        import(9601,
               {
                   {1,
                    {57, 4},
                    {57, 4},
                    155,
                    11,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {57, 4},
                    {57, 3},
                    155,
                    0,
                    162,
                    97,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {57, 3},
                    {49, 3},
                    97,
                    1,
                    3078,
                    3079,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {49, 3},
                    {44, 3},
                    3079,
                    1,
                    3076,
                    3073,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {44, 3},
                    {41, 3},
                    3073,
                    1,
                    3844,
                    3840,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {41, 3},
                    {40, 4},
                    3840,
                    1,
                    246,
                    3843,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {40, 4},
                    {37, 4},
                    3843,
                    1,
                    3846,
                    3842,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {37, 4},
                    {37, 5},
                    3842,
                    1,
                    22,
                    26,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {37, 5},
                    {37, 7},
                    26,
                    1,
                    67,
                    67,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {37, 7},
                    {41, 7},
                    67,
                    1,
                    1030,
                    1027,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {41, 7},
                    {44, 6},
                    1027,
                    1,
                    739,
                    739,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {44, 6},
                    {49, 2},
                    739,
                    2,
                    979,
                    979,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    0,
                    0},
                   {0,
                    {49, 2},
                    {57, 2},
                    979,
                    1,
                    1031,
                    1031,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {57, 2},
                    {58, 2},
                    1031,
                    1,
                    261,
                    258,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {58, 2},
                    {62, 2},
                    258,
                    1,
                    259,
                    257,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {62, 2},
                    {63, 2},
                    257,
                    1,
                    256,
                    256,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {63, 2},
                    {66, 3},
                    256,
                    1,
                    544,
                    544,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {3,
                    {66, 3},
                    {71, 8},
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    4,
                    544,
                    4,
                    816,
                    1,
                    0},
                   {0,
                    {71, 8},
                    {71, 2},
                    816,
                    1,
                    160,
                    160,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {71, 2},
                    {76, 6},
                    160,
                    1,
                    816,
                    816,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {76, 6},
                    {75, 7},
                    816,
                    1,
                    246,
                    3843,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {75, 7},
                    {75, 7},
                    3843,
                    1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {1,
                    {75, 7},
                    {75, 7},
                    87,
                    3,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
               },
               true);
        import(9601,
               {
                   {1,
                    {57, 4},
                    {57, 4},
                    155,
                    11,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {57, 4},
                    {57, 3},
                    155,
                    0,
                    162,
                    97,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {57, 3},
                    {49, 3},
                    97,
                    1,
                    3078,
                    3079,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {49, 3},
                    {44, 3},
                    3079,
                    1,
                    3076,
                    3073,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {44, 3},
                    {41, 3},
                    3073,
                    1,
                    3844,
                    3840,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {41, 3},
                    {40, 4},
                    3840,
                    1,
                    246,
                    3843,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {40, 4},
                    {37, 4},
                    3843,
                    1,
                    3846,
                    3842,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {37, 4},
                    {37, 5},
                    3842,
                    1,
                    22,
                    26,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {37, 5},
                    {37, 7},
                    26,
                    1,
                    67,
                    67,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {37, 7},
                    {41, 7},
                    67,
                    1,
                    1030,
                    1027,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {41, 7},
                    {44, 6},
                    1027,
                    1,
                    739,
                    739,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {44, 6},
                    {49, 2},
                    739,
                    2,
                    979,
                    979,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    0,
                    0},
                   {0,
                    {49, 2},
                    {57, 2},
                    979,
                    1,
                    1031,
                    1031,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {57, 2},
                    {58, 2},
                    1031,
                    1,
                    261,
                    258,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {58, 2},
                    {62, 2},
                    258,
                    1,
                    259,
                    257,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {62, 2},
                    {63, 2},
                    257,
                    1,
                    256,
                    256,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {0,
                    {63, 2},
                    {66, 3},
                    256,
                    1,
                    544,
                    544,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {3,
                    {66, 3},
                    {71, 8},
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    4,
                    544,
                    4,
                    816,
                    1,
                    0},
                   {0,
                    {71, 8},
                    {71, 2},
                    816,
                    1,
                    160,
                    160,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {71, 2},
                    {76, 6},
                    160,
                    1,
                    816,
                    816,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {76, 6},
                    {75, 7},
                    816,
                    1,
                    246,
                    3843,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    1},
                   {0,
                    {75, 7},
                    {75, 7},
                    3843,
                    1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
                   {1,
                    {75, 7},
                    {75, 7},
                    95,
                    7,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    -1,
                    1,
                    0},
               },
               true);
        const std::vector<Fixture::Node> bypass{
            {71, 2, 0, 145},   {71, 2, 3, 816},   {76, 6, 4, 816},
            {76, 6, 3, 1025},  {86, 6, 4, 1028},  {86, 6, 3, 96},
            {86, 12, 4, 96},   {86, 12, 3, 816},  {92, 16, 4, 816},
            {92, 16, 3, 96},   {92, 22, 4, 96},   {92, 22, 3, 96},
            {92, 29, 4, 96},   {92, 29, 3, 96},   {92, 35, 4, 96},
            {92, 35, 3, 96},   {92, 41, 4, 96},   {92, 41, 3, 3376},
            {86, 45, 4, 3376}, {86, 45, 3, 3073}, {76, 45, 4, 3078},
            {76, 45, 3, 3376}, {71, 49, 4, 3376}, {71, 49, 0, 165},
            {71, 49, 3, 3072}, {63, 49, 4, 3077}, {63, 49, 3, 3536},
            {58, 45, 4, 3536}, {58, 45, 3, 160},  {58, 39, 4, 160},
            {58, 39, 3, 160},  {58, 33, 4, 160},  {58, 33, 3, 3536},
            {54, 29, 4, 3536}, {54, 29, 3, 3536}, {50, 24, 4, 3536},
            {50, 24, 3, 3536}, {45, 20, 4, 3536}, {45, 20, 3, 3808},
            {44, 19, 4, 3808}, {44, 19, 3, 976},  {49, 15, 4, 976},
            {49, 15, 3, 241},  {49, 14, 4, 245},  {49, 14, 0, 178},
            {49, 14, 3, 3072}, {40, 14, 4, 3077}, {40, 14, 3, 3072},
            {31, 14, 4, 3077}, {31, 14, 0, 178},  {31, 14, 0, 128},
            {31, 14, 3, 3539}, {25, 10, 4, 3539}, {25, 10, 3, 3539},
            {21, 6, 4, 3539},  {21, 6, 3, 3845},  {16, 6, 4, 3841},
            {16, 6, 0, 91},
        };
        for (size_t i = 1; i < bypass.size(); ++i)
            f.arc(bypass[i - 1], bypass[i]);
        // The snapshot omits the victims' independent repair routes. Their
        // bypasses begin at the retained arrivals and skip the requester's
        // Takeoff and Grounding CBs.
        f.edge({66, 3}, {71, 8}, 544, 4000, 816);
        f.edge({71, 2}, {75, 7}, 160, 4000, 3843);
        f.edge({21, 14}, {21, 1}, 3074, 4000, 96);
        f.rebuild();
        f.device.rebuildIncomingDstMasks();
        for (auto &[id, s] : f.signals)
        {
            s->driver.outline.fixed = true;
            s->driver.pnr_completed = true;
            s->driver.coord = s->sinks.front().wires.front().front().from;
            f.tile(s->driver.coord)
                .pin_state.leased_nodes.clearBit(
                    s->sinks.front().wires.front().front().local);
            s->net.pnr_preserved = true;
            for (auto &sink : s->sinks)
            {
                sink.outline.fixed = true;
                sink.pnr_completed = true;
                sink.coord = sink.wires.front().back().from;
            }

        }

        // Removing the first-jump blocker isolates the middle hop. This
        // busy DST is inside the window but outside the sink CB.
        if (mode == 1)
            require(fpga::unrouteNet(f.signal(9601).net),
                    "cannot remove Takeoff control owner");
        if (mode == 2)
            f.signal(9602).net.route_protected = true;
        const auto before = f.state();
        auto &s = f.signal(9600);
        const auto binding = s.net.routes[0];
        std::ostringstream free_proof;
        require(!fpga::auditRouteCompletion(s.net, binding, requester.front(),
                                            requester.back(), free_proof, {},
                                            8192, 8192, 200),
                "snapshot unexpectedly has a free route");
        require(f.state() == before,
                "free-only proof changed recorded occupancy");
        // Independently prove all busy resources on the complete witness belong
        // to the three genuine transit victims, and that their cuts can release
        // them. An optimistic reachability result alone is insufficient.
        std::vector<fpga::RouteCutNode> cuts{
            {{21, 6}, fpga::CB_NODE_DST, 3539}};
        if (mode != 1)
        {
            cuts.push_back({{71, 2}, fpga::CB_NODE_SRC, 816});
            cuts.push_back({{76, 6}, fpga::CB_NODE_DST, 816});
        }

        const auto victims = fpga::findNetRouteCutVictims(cuts);
        require(victims.size() == (mode == 1 ? 1 : 3),
                "snapshot selected unexpected transit dependencies");
        if (mode != 2)
            for (const auto &v : victims)
                require(fpga::canPreemptNetRouteFromNodes(
                            *v.net, v.binding_index, cuts),
                        "witness cuts protected endpoint resources");
        pnr::RouteDesign router;
        router.fpga = &f.device;
        router.route_preemption_enabled = mode != 3;
        pnr::RouteDesign::RouteTask task{.from = &s.driver,
                                         .to = &s.sinks[0],
                                         .net = &s.net,
                                         .from_port = "out",
                                         .to_port = "in",
                                         .net_name = binding.route_name};
        // Moving must not launch this whole retained-gap search. Its recursive
        // cell mover owns incomplete tasks; ordinary Fanouts may repair the
        // gap.
        router.moving_stage = true;
        require(!router.repairTaskGaps(task, 0, 8192),
                "Moving launched the removed broad gap search");
        require(f.state() == before && router.pending_route_todo.empty(),
                "declining Moving gap search changed live owners");
        router.moving_stage = false;
        router.fanout_stage = true;
        checkManagedFanoutFailure(f, router, task, 0);
        require(!router.moving_focus_inst,
                "wire repair leaked its temporary focus");
        require(s.driver.outline.fixed && s.sinks[0].outline.fixed &&
                    same(s.driver.coord, {71, 2}) &&
                    same(s.sinks[0].coord, {16, 6}),
                "wire repair moved fixed cells");
        require(!requester.empty() &&
                    f.tile({21, 6}).cb.dst_busy.nodes.testBit(3539) &&
                    !fpga::findNetOwnersByNode(f.tile({21, 6}), fpga::CB_NODE_DST, 3539).empty(),
                "failed Repair released an occupied transit landing outside the sink CB");
    }

}


// Transfer an SRC when its FORK owner is removed and a TRANSIT replica survives.
// Called by the grounding_preemption executable's fork_role mode.
void fanout_fork_role_regression() {
  Fixture f(80,80);
  Route prefix{f.pin({54,35},150,true),f.edge({54,35},{54,33},150,193,193,0),
      f.edge({54,33},{57,33},193,256,256,2),
      f.edge({57,33},{58,33},256,257,261,2),
      f.edge({58,33},{62,34},261,545,545,2)};
  for(auto &w:prefix) if(w.type==Wire::WIRE_CROSSBAR) w.owns_landing=true;
  Route trunk=prefix; f.terminal(trunk,{62,34},545,3000); f.install(771,trunk);
  for(auto &w:prefix) w.shared=true;
  Route survivor=prefix;
  auto shared=f.edge({62,34},{63,35},545,545,545);
  shared.shared=true; shared.owns_dst=false; survivor.push_back(shared);
  survivor.push_back(f.edge({63,35},{62,36},545,3617,3617));
  survivor.push_back(f.edge({62,36},{53,36},3617,3078,3079));
  survivor.push_back(f.edge({53,36},{53,38},3079,65,65));
  survivor.push_back(f.edge({53,38},{57,38},65,1026,1025));
  survivor.push_back(f.edge({57,38},{53,42},1025,3377,3377));
  survivor.push_back(f.edge({53,42},{44,42},3377,3078,3079));
  survivor.push_back(f.edge({44,42},{40,42},3079,3076,3073));
  survivor.push_back(f.edge({40,42},{36,38},3073,3538,3538));
  survivor.push_back(f.edge({36,38},{31,34},3538,3538,3538));
  survivor.push_back(f.edge({31,34},{31,33},3538,248,242));
  survivor.push_back(f.edge({31,33},{31,31},242,193,193));
  f.terminal(survivor,{31,31},193,81,40,55);
  auto &kept=f.install(771,survivor);
  Route owner=prefix;
  owner.push_back(f.edge({62,34},{63,35},545,545,545,2));
  owner.push_back(f.edge({63,35},{63,29},545,161,161));
  owner.push_back(f.edge({63,29},{67,33},161,817,817));
  owner.back().owns_landing=true;
  Wire gap; gap.type=Wire::WIRE_GAP; gap.from={67,33}; gap.to={63,34};
  gap.from_node_type=gap.to_node_type=fpga::CB_NODE_DST;
  gap.from_node=817; gap.to_node=3616; owner.push_back(gap);
  owner.push_back(f.edge({63,34},{62,33},3616,3809,3809));
  owner.push_back(f.edge({62,33},{63,32},3809,737,737));
  owner.push_back(f.edge({63,32},{63,30},737,193,193));
  owner.push_back(f.edge({63,30},{67,25},193,977,977));
  owner.push_back(f.edge({67,25},{66,25},977,3842,3847));
  owner.push_back(f.edge({66,25},{63,27},3847,3617,3617));
  owner.push_back(f.edge({63,27},{58,31},3617,3377,3377));
  owner.push_back(f.edge({58,31},{50,31},3377,3078,3079));
  owner.push_back(f.edge({50,31},{50,33},3079,65,65));
  owner.push_back(f.edge({50,33},{53,33},65,258,262));
  f.terminal(owner,{53,33},262,81,39,54);
  auto &replaced=f.install(771,owner);
  // The legal bridge rejoins the detached tail at its retained DST.
  f.edge({67,33},{63,34},817,3618,3616);
  f.rebuild();
  require(kept.size()==19 && replaced.size()==21,"fork-role replay shape changed");
  auto &net=f.signal(771).net;
  const auto before=f.state();
  require(!fpga::repairNetRouteGaps(net,2,[]{return true;}) && f.state()==before,
          "cancelled fork-role repair changed live state");
  require(fpga::repairNetRouteGaps(net,2),"exact fork-role GAP did not close");
  require(f.tile({62,34}).cb.src_busy.nodes.testBit(545) && fpga::isRouteComplete(kept),
          "repair released the sibling's shared SRC");
  f.state();
  require(fpga::unrouteNetRoute(net,2),"repaired owner teardown failed");
  require(f.tile({62,34}).cb.src_busy.nodes.testBit(545) &&
              !kept[5].shared && fpga::isRouteComplete(kept),
          "the surviving transit did not inherit physical fork ownership");
  f.state();
}

// Dedicated endpoints can lease a resource tile pin beside the route CB.
// The audit must find that owner through endpoint metadata, not invent a leak.
void resource_pin_audit_regression() {
  Fixture f;
  Route route{f.pin({1,1},10,true),f.edge({1,1},{3,3},10,20,30,0)};
  f.terminal(route,{3,3},30,40);
  auto endpoint = route.back().endpoint();
  endpoint.resource = {4, 3};
  endpoint.resource_node = 8;
  route.back().setEndpoint(endpoint);
  auto &stored=f.install(763,std::move(route));
  auto &resource=f.tile({4,3});
  resource.pin_state.leased_nodes.setBit(40);
  auto &net=f.signal(763).net;
  for(bool indexed:{false,true}) {
    auto audit=[&] {
      std::ostringstream out;
      return indexed ? fpga::auditTileCongestion(resource,out,fpga::CongestionAuditIndex({&net})) :
          fpga::auditTileCongestion(resource,out,std::vector<rtl::Net *>{&net});
    };
    // Both authoritative design scans and their spatial index must see the
    // resource-side pin even though route registrations live on the CB tile.
    auto result=audit();
    require(result.leased_nodes==1 && result.orphan_leases==0 &&
        result.missing_registrations==0,"resource-side endpoint falsely reported as orphan lease");
    // A genuinely unrelated pin still has no owner; do not whitelist a tile.
    resource.pin_state.leased_nodes.setBit(41);
    require(audit().orphan_leases==1,"resource audit hid an unrelated leaked pin");
    resource.pin_state.leased_nodes.clearBit(41);
    // Removing the endpoint association must expose the now-unowned lease.
    auto without_resource = endpoint;
    without_resource.resource = {};
    stored.back().setEndpoint(without_resource);
    require(audit().orphan_leases==1,"resource audit retained a stale endpoint claim");
    stored.back().setEndpoint(endpoint);
    // Endpoint metadata does not mandate a second resource-side lease for
    // generic routing, whose pin is leased only on its attached crossbar.
    resource.pin_state.leased_nodes.clearBit(40);
    require(audit().missing_leases==0,"annotation alone required a resource-side lease");
    resource.pin_state.leased_nodes.setBit(40);
  }
}

void fanout_island_audit_regression() {
  Fixture f;
  Route a{f.pin({1,1},10,true),f.edge({1,1},{3,3},10,20,30,0)};
  f.terminal(a,{3,3},30,40);
  f.install(761,a);
  Route b{f.pin({2,2},11,true),f.edge({2,2},{3,3},11,21,30,0)};
  f.terminal(b,{3,3},30,41);
  f.install(762,b);
  auto &one=f.signal(761).net;
  auto &two=f.signal(762).net;
  auto audit=[&] {
    std::ostringstream out;
    fpga::auditTileCongestion(f.tile({3,3}),out,{&one,&two});
    return out.str();
  };
  // Diagnostic-only corruption fixture: both claims have live objects, valid
  // indices and a lease. They still cannot be called VERIFIED: two drivers
  // feed the same DST, just as after the captured island landing was lost.
  require(audit().find("status=CONFLICTING_DRIVERS")!=std::string::npos,
          "BUG: congestion audit calls two different drivers on one node VERIFIED");
  two.routes[0].from=one.routes[0].from;
  two.routes[0].from_port=one.routes[0].from_port;
  require(audit().find("status=CONFLICTING_DRIVERS")==std::string::npos,
          "audit rejects legitimate same-source aliases");
  two.routes[0].from_port="other_output";
  require(audit().find("status=CONFLICTING_DRIVERS")!=std::string::npos,
          "audit ignores different output ports on the same driver");
  // A borrowed incoming DST is required even though the FORK does not own
  // it. Corrupt the owner/lease deliberately to test the audit independently
  // of exactly the ownership flags that caused the real cleanup bug.
  f.signal(761).sinks[0].wires[0][2].owns_dst=false;
  f.signal(762).sinks[0].wires[0][2].owns_dst=false;
  f.tile({3,3}).cb.dst_busy.nodes.clearBit(30);
  require(audit().find("status=MISSING_LEASE")!=std::string::npos,
          "BUG: audit hides a missing borrowed incoming DST behind owns_dst=false");
  std::puts("island audit: incompatible drivers and missing borrowed DST detected");
}

// Preserve foreign transit when a captured long Grounding is outside the GAP.
// Used by the fanout_long_grounding regression.
void fanout_long_grounding_regression() {
  Fixture f(80,80);
  Route r{f.pin({45,38},154,true),f.edge({45,38},{45,39},154,17,20,0),
      f.edge({45,39},{45,41},20,65,65),f.edge({45,41},{41,41},65,3076,3073),
      f.edge({41,41},{45,37},3073,978,978),f.edge({45,37},{45,38},978,18,21)};
  f.terminal(r,{45,38},21,88,49,64);
  auto &route=f.install(162186,std::move(r),"O","I0","LUT6",0);
  auto &s=f.signal(162186);
  fpga::TileType endpoint_type{"mapped_endpoint",0};
  endpoint_type.pin_map.output_nodes[16].setBit(154);
  endpoint_type.pin_map.nodes[{"LUT6","I0",0}].setBit(88);
  auto &endpoint_tile=f.tile({45,38});
  endpoint_tile.tile_type=&endpoint_type;
  endpoint_tile.cb_type->local_output_nodes.setBit(154);
  endpoint_tile.cb_type->local_input_nodes.setBit(88);
  f.rebuild();
  const std::vector<fpga::RouteCutNode> cuts{{{45,39},fpga::CB_NODE_SRC,65},
      {{45,41},fpga::CB_NODE_DST,65}};
  require(fpga::unrouteNetRoutesFromNodes(fpga::findNetRouteCutVictims(cuts),cuts,true),
          "could not reproduce the middle preemption");
  require(route.size()==7,"long Grounding replay lost requester fragments");
  check_gap(route[2],{45,39},20,{41,41},3073,fpga::CB_NODE_DST);
  Route takeoff{f.pin({45,39},154,true),f.edge({45,39},{45,41},154,65,65,0)};
  f.terminal(takeoff,{45,41},65,126);
  f.install(163088,std::move(takeoff));
  auto gap=[&](Route &v,Coord a,int dst,Coord b,int next) {
    v.back().owns_landing=true;
    Wire w; w.type=Wire::WIRE_GAP; w.from=a; w.to=b;
    w.from_node_type=w.to_node_type=fpga::CB_NODE_DST;
    w.from_node=dst; w.to_node=next; v.push_back(w);
  };
  Route owner{f.pin({58,32},156,true),f.edge({58,32},{57,33},156,3619,3619,0),
      f.edge({57,33},{57,34},3619,19,22),f.edge({57,34},{58,35},22,547,547)};
  gap(owner,{58,35},547,{62,40},544);
  owner.push_back(f.edge({62,40},{66,40},544,1024,1024));
  owner.push_back(f.edge({66,40},{63,40},1024,3841,3846));
  owner.push_back(f.edge({63,40},{62,39},3846,3809,3809));
  owner.push_back(f.edge({62,39},{58,40},3809,246,3843));
  gap(owner,{58,40},3843,{49,39},3841);
  owner.push_back(f.edge({49,39},{45,38},3841,3810,3810));
  owner.push_back(f.edge({45,38},{41,38},3810,3076,3073));
  owner.push_back(f.edge({41,38},{41,37},3073,248,242));
  f.terminal(owner,{41,37},242,102,12,26);
  require(owner.size()==15,"long Grounding replay lost owner fragments");
  f.install(162283,std::move(owner));
  f.edge({58,35},{62,40},547,4000,544);
  f.edge({58,40},{49,39},3843,4000,3841);
  f.edge({45,38},{41,37},3810,4000,242);
  f.edge({45,38},{41,38},154,3076,3073,0);
  f.edge({41,38},{44,38},3073,258,262);
  f.edge({44,38},{45,38},262,259,257);
  auto &cb=*f.tile({45,38}).cb_type;
  for(int j:{26,12}) f.name({45,38},fpga::CB_NODE_JOINT,j);
  cb.dst_joint[257].nodes.setBit(26);
  cb.joint_joint[26].nodes.setBit(12);
  cb.joint_joint[12].nodes.setBit(64);
  f.rebuild();
  std::ostringstream witness;
  require(!fpga::auditNetRouteReachability(s.net, 0, witness),
          "the source bypass did not cross the occupied transit");
  checkFailedRetainedGapNormalization(f, s.net, route, 2,
      [&] { return fpga::repairNetRouteGaps(s.net, 0); }, true, true);
  pnr::RouteDesign router;
  router.fpga = &f.device;
  router.fanout_stage = router.route_preemption_enabled = true;
  pnr::RouteDesign::RouteTask task{.from=&s.driver,.to=&s.sinks[0],.net=&s.net,
      .from_port="O",.to_port="I0",.net_name=s.net.routes[0].route_name,
      .fanout=true,.endpoints_prepared=true};
  checkManagedFanoutFailure(f, router, task, 0);
}

// Compare the fixed-endpoint fast trace with a free path beyond its first jump.
// Used by the open fanout_remote_takeoff regression before the bound repair case.
static void fixed_trace_stops_before_remote_takeoff()
{
    Fixture f(3, 9);
    const Coord source_coord{1, 1}, sink_coord{8, 1};
    const Coord dead_leaf{2, 0};
    auto &source_tile = f.tile(source_coord);
    auto &sink_tile = f.tile(sink_coord);
    fpga::TileType source_type{"source_resource", 0};
    fpga::TileType sink_type{"sink_resource", 0};
    source_type.pin_map.output_nodes[16].setBit(10);
    sink_type.pin_map.nodes[{"LUT6", "I0", 0}].setBit(80);
    source_tile.tile_type = &source_type;
    sink_tile.tile_type = &sink_type;
    source_tile.cb_type->local_output_nodes.setBit(10);
    sink_tile.cb_type->local_input_nodes.setBit(80);

    Route owner{f.pin({0, 1}, 30, true), f.edge({0, 1}, source_coord, 30, 41, 40, 0),
                f.edge(source_coord, {2, 1}, 40, 11, 20),
                f.edge({2, 1}, dead_leaf, 20, 50, 51)};
    f.terminal(owner, dead_leaf, 51, 52);
    f.install(9601, std::move(owner));
    f.edge(source_coord, dead_leaf, 40, 61, 51);
    const Wire takeoff = f.edge(source_coord, {2, 1}, 10, 11, 20, 0);
    f.edge({2, 1}, {7, 1}, 20, 62, 21);
    Route terminal{f.edge({7, 1}, sink_coord, 21, 63, 22)};
    f.terminal(terminal, sink_coord, 22, 80);
    f.rebuild();
    f.device.rebuildIncomingDstMasks();

    auto &signal = f.signal(9602);
    signal.driver_cell.type = "LUT6";
    signal.driver.tile.set(static_cast<Referable<Tile> *>(&source_tile));
    signal.driver.pos = 0;
    Referable<rtl::Cell> sink_cell;
    sink_cell.type = "LUT6";
    rtl::Inst sink;
    sink.cell_ref.set(&sink_cell);
    sink.tile.set(static_cast<Referable<Tile> *>(&sink_tile));
    sink.pos = 0;
    pnr::RouteDesign router;
    router.fpga = &f.device;
    router.complete_routes_only = router.route_preemption_enabled = true;
    pnr::RouteDesign::RouteTask task{&signal.driver, &sink, &signal.net,
                                   "O", "I0", signal.net.name};
    pnr::RouteDesign::BlockingRouteRepair repair(router, task, true);
    std::vector<fpga::RouteCutNode> released;
    require(pnr::RouteDesign::preemptTakeoff(&router, takeoff, task, true, &released),
            "remote first jump has no eligible transit owner");

    Route route;
    bool complete = false;
    const auto trace = [&]
    {
        return pnr::route_detail::traceFixedConnection(
            source_tile, sink_tile, 10, sink, "I0", route, 20, false, {},
            &complete, &router.route_stats, &router, &signal.net, false,
            &signal.driver, "O", task.net_name, NodeMask{0, 1} << 80,
            false, nullptr, true, true);
    };
    const auto before = f.state();
    require(!trace() && !complete && route.empty() && f.state() == before &&
                router.route_stats.preempt_success == 0,
            "fixed trace restarted beyond the Grounding window");
    require(fpga::unrouteNetRoute(f.signal(9601).net, 0) && trace() && complete,
            "free control could not reach the Grounding window from the same start");
    fpga::releaseRouteLeases(route);
    f.state();
}
// Check that the free control can backtrack from a dead leaf outside the Grounding window.
// Called by fanout_remote_takeoff_regression().

// A remote sink lies outside the source's five-Tile Grounding window.
// Real failure: two preemptions left nine fragments and a trapped prefix.
// Retain that geometry, the 27-fragment transit owner and the six-hop bypass
// proved by the read-only live probe. Seven unrelated owner bindings and other
// blocked alternatives are omitted; shared ownership is normalized accordingly.
// All names are synthetic; all busy resources have registered route owners.
// Keep a captured distant Takeoff outside the scope of exact GAP Repair.
// Used by the remote Takeoff positive and blocked-transit controls.
void fanout_remote_takeoff_regression(bool remote_blocked) {
  if (!remote_blocked)
    fixed_trace_stops_before_remote_takeoff();
  Fixture f(90,90);
  Route r{f.pin({54,37},163,true),f.edge({54,37},{54,38},163,20,24,0)};
  r.back().owns_landing=true;
  Wire gap; gap.type=Wire::WIRE_GAP; gap.from={54,38}; gap.to={57,41};
  gap.from_node_type=gap.to_node_type=fpga::CB_NODE_DST; gap.from_node=24; gap.to_node=547;
  r.push_back(gap);
  r.push_back(f.edge({57,41},{58,42},547,547,547));
  r.push_back(f.edge({58,42},{58,48},547,99,99));
  r.push_back(f.edge({58,48},{54,48},99,3079,3075));
  r.push_back(f.edge({54,48},{57,47},3075,262,260));
  f.terminal(r,{57,47},260,88,36,51);
  require(r.size()==9,"remote Takeoff snapshot lost requester fragments");
  auto &route = f.install(162349,std::move(r),"O","I0","LUT6",0);
  auto &s=f.signal(162349);
  fpga::TileType driver_type{"mapped_driver",0};
  fpga::TileType sink_type{"mapped_sink",0};
  f.tile({54,37}).tile_type=&driver_type;
  f.tile({57,47}).tile_type=&sink_type;
  driver_type.pin_map.output_nodes[16].setBit(163);
  sink_type.pin_map.nodes[{"LUT6","I0",0}].setBit(88);
  f.tile({54,37}).cb_type->local_output_nodes.setBit(163);
  f.tile({57,47}).cb_type->local_input_nodes.setBit(88);
  // The old prefix cannot continue: its next physical hop is a newer Takeoff.
  Route newer{f.pin({54,38},154,true),f.edge({54,38},{54,39},154,21,25,0)};
  f.terminal(newer,{54,39},25,95);
  f.install(7001,std::move(newer));
  f.edge({54,38},{54,39},24,21,25);

  Route owner{f.pin({53,40},148,true),
      f.edge({53,40},{62,40},148,1031,1031,0),
      f.edge({62,40},{62,39},1031,244,248),
      f.edge({62,39},{62,38},248,244,248),
      f.edge({62,38},{63,38},248,261,258),
      f.edge({63,38},{66,39},258,546,546),
      f.edge({66,39},{70,43},546,818,818),
      f.edge({70,43},{71,43},818,259,257),
      f.edge({71,43},{75,44},257,545,545),
      f.edge({75,44},{75,46},545,65,65),
      f.edge({75,46},{75,53},65,97,97),
      f.edge({75,53},{70,48},97,3538,3538),
      f.edge({70,48},{75,44},3538,978,978),
      f.edge({75,44},{75,38},978,162,162),
      f.edge({75,38},{76,38},162,259,257),
      f.edge({76,38},{81,38},257,256,256),
      f.edge({81,38},{81,40},256,64,64),
      f.edge({81,40},{70,40},64,3073,3078),
      f.edge({70,40},{62,40},3078,3073,3078),
      f.edge({62,40},{58,41},3078,3616,3616),
      f.edge({58,41},{54,37},3616,3537,3537),
      f.edge({54,37},{50,41},3537,3376,3376),
      f.edge({50,41},{53,41},3376,257,261),
      f.edge({53,41},{53,42},261,17,20),
      f.edge({53,42},{54,42},20,258,262)};
  f.terminal(owner,{54,42},262,95,11,25);
  require(owner.size()==27,"remote Takeoff snapshot lost transit owner fragments");
  f.install(166839,std::move(owner));
  f.edge({54,37},{53,41},3537,4000,261);
  // Exact six-hop replacement from the live probe: only the first SRC and
  // landing require a cut. The intermediate LOCAL bridge is routing topology.
  f.edge({54,37},{50,41},163,3376,3376,0);
  f.name({50,41},fpga::CB_NODE_LOCAL,183);
  f.tile({50,41}).cb_type->dst_local[3376].nodes.setBit(183);
  f.edge({50,41},{54,45},183,819,819,0);
  f.edge({54,45},{53,46},819,3619,3619);
  f.edge({53,46},{53,47},3619,19,22);
  f.edge({53,47},{54,48},22,547,547);
  f.edge({54,48},{57,47},547,262,260);
  if(remote_blocked) {
    // An occupied SECOND hop is transit, not Takeoff, even though its input
    // uses an intermediate LOCAL bridge. It is also outside Grounding.
    Route middle{f.pin({49,41},159,true),f.edge({49,41},{50,41},159,900,910,0),
        f.edge({50,41},{54,45},910,819,819)};
    f.terminal(middle,{54,45},819,96);
    f.install(7002,std::move(middle));
  }
  f.rebuild();
  checkFailedRetainedGapNormalization(f, s.net, route, 2,
      [&] { return fpga::repairNetRouteGaps(s.net, 0); }, false, true);
  pnr::RouteDesign router;
  router.fpga = &f.device;
  router.fanout_stage = router.route_preemption_enabled = true;
  pnr::RouteDesign::RouteTask task{.from=&s.driver,.to=&s.sinks[0],.net=&s.net,
      .from_port="O",.to_port="I0",.net_name=s.net.routes[0].route_name,
      .fanout=true,.endpoints_prepared=true};
  checkManagedFanoutFailure(f, router, task, 0);
}

// A failed bound task must be audited as a repair, not as a new connection.
// Its private terminal lease is reusable and must remain untouched by probes.
// Compare the broader reachability audit with Repair of the exact retained DST.
// Called by the grounding_preemption executable's retained_audit mode.
void fanout_retained_audit_regression() {
  Fixture f(10,10);
  Route r{f.pin({1,1},3,true),f.edge({1,1},{2,1},3,10,20,0)};
  r.back().owns_landing=true;
  Wire gap;
  gap.type=Wire::WIRE_GAP; gap.from={2,1}; gap.to={4,1};
  gap.from_node_type=gap.to_node_type=fpga::CB_NODE_DST;
  gap.from_node=20; gap.to_node=21;
  r.push_back(gap);
  f.terminal(r,{4,1},21,4,7);
  auto &route=f.install(701,std::move(r));
  auto &s=f.signal(701);
  f.edge({2,1},{4,1},20,11,22);
  auto &cb=*f.tile({4,1}).cb_type;
  cb.dst_joint[22].nodes.setBit(7);
  f.rebuild();
  const auto before=f.state();
  std::ostringstream trace;
  // A real free repair exists despite the already-leased private terminal.
  require(fpga::auditNetRouteReachability(s.net,0,trace),"retained audit fixture has no free path");
  // The old caller lost private-tail permissions by passing only endpoints.
  require(!fpga::auditUnroutedReachability(s.net,s.net.routes[0],route.front(),route.back(),
      trace,64),"fixture does not distinguish bound and unbound ownership");
  trace.str(""); trace.clear();
  // Reproduce failRouting's completion probe with an existing binding.
  require(fpga::auditRouteCompletion(s.net,s.net.routes[0],route.front(),route.back(),
      trace,{},64,64,8),"BUG: failed-task completion audit silently skips a retained route");
  require(trace.str().find("SOURCE_DIAGNOSTIC_COMPLETE")!=std::string::npos,
      "retained completion audit did not print a witness");
  // Neither the positive probe nor its owner lookups may repair or unlease anything.
  require(f.state()==before && fpga::hasRouteGaps(route),"read-only audit mutated retained routing");
  trace.str(""); trace.clear();
  // Exhaust the small captures and require the larger probe to retain its
  // replay edges too, without committing the retained route's repair.
  require(fpga::auditRouteCompletion(s.net,s.net.routes[0],route.front(),route.back(),
      trace,{},1,64,8,true),"larger captured audit failed to find the free repair");
  const auto larger=trace.str().rfind("SOURCE_SEARCH begin");
  require(larger!=std::string::npos &&
      trace.str().find("SOURCE_SEARCH_EDGE ",larger)!=std::string::npos &&
      trace.str().find("SOURCE_SEARCH_NODE ",larger)!=std::string::npos,
      "larger completion probe omitted the frontier needed for replay");
  require(f.state()==before,"larger captured audit mutated routing");
  auto wrong_sink=route.back(); ++wrong_sink.local;
  // The retained binding must not authorize a different candidate endpoint.
  require(!fpga::auditRouteCompletion(s.net,s.net.routes[0],route.front(),wrong_sink,
      trace,{},64,64,8),"retained audit accepted a different physical sink");
  require(f.state()==before,"mismatched endpoint audit changed routing");
  cb.dst_joint[22].nodes.clearBit(7);
  trace.str(""); trace.clear();
  // A genuinely disconnected terminal must fail, still with an actual search trace.
  require(!fpga::auditRouteCompletion(s.net,s.net.routes[0],route.front(),route.back(),
      trace,{},64,64,8),"disconnected retained audit succeeded");
  require(trace.str().find("SOURCE_SEARCH begin")!=std::string::npos,
      "negative retained audit silently skipped its search");
  require(f.state()==before,"negative audit changed leases or bindings");
  cb.dst_joint[22].nodes.setBit(7);
  // Normalize the sink boundary to its mapped input LOCAL, then enter via DST22.
  require(fpga::repairNetRouteGaps(s.net,0,{},64,8) && fpga::isRouteComplete(route),
          "Repair missed the alternate arrival to the retained input LOCAL");
  require(route[1].route_jump == 10 && route[1].dst == 20 &&
              route.back().local == 4 && f.tile({4,1}).isPinNodeLeased(4) &&
              f.tile({4,1}).cb.dst_busy.nodes.testBit(22) &&
              !f.tile({4,1}).cb.dst_busy.nodes.testBit(21) &&
              f.tile({4,1}).cb.joint_busy.nodes.testBit(7),
          "Repair changed the source prefix or failed to transfer terminal Grounding");
  f.state();
}
// Compare bound and unbound audits, then reconnect to the exact retained input LOCAL.
// Called by grounding_preemption in retained_audit mode.

// Keep the captured numeric topology and leases for a fanout whose whole-route
// witness can reach the sink even when bounded exact Repair cannot reconnect to its retained jump.
void fanout_retained_frontier_regression(bool bounded_failure)
{
    Fixture f(207, 144);
    f.device.cb_types.reserve(1024);
    const Coord source{82, 162}, sink{58, 89};
    const int source_local = 142, sink_local = 84;
    using Node = std::tuple<int, int, int, int>;
    const auto directory = std::filesystem::path(__FILE__).parent_path();
    const std::string prefix = "fanout_retained";
    int x, y, nx, ny;
    std::ifstream saved(directory / (prefix + "_route.txt"));
    require(bool(saved), "missing retained binding snapshot");
    Route route;
    int type, local, src, dst, joint, joint2, pos, fkind, fid, tkind, tid;
    while (saved >> type >> x >> y >> nx >> ny >> local >> src >> dst >>
           joint >> joint2 >> pos >> fkind >> fid >> tkind >> tid)
    {
        Wire w;
        w.type = static_cast<decltype(w.type)>(type);
        w.from = {x, y};
        w.to = {nx, ny};
        w.local = local;
        w.jump = src;
        w.dst = dst;
        w.joint = joint;
        w.joint2 = joint2;
        w.pos = pos == 2 ? 1 : pos;
        w.owns_dst = true;
        w.shared = false;
        w.from_node_type = static_cast<fpga::CBNodeNameType>(fkind);
        w.from_node = fid;
        w.to_node_type = static_cast<fpga::CBNodeNameType>(tkind);
        w.to_node = tid;
        route.push_back(w);
    }

    require(saved.eof() && route.size() == 39,
            "incomplete retained binding snapshot");
    auto arc = [&](Node from, Node to) { f.arc(from, to); };
    Fixture::readFrontier(prefix + "_frontier.txt", 105671, false, arc);
    for (auto &w : route)
    {
        const auto [x, y] = w.from;
        const auto [nx, ny] = w.to;
        if (w.type == Wire::WIRE_TILE_PIN)
            w = f.pin(w.from, w.local, &w == &route.front());
        else if (w.type == Wire::WIRE_CROSSBAR)
        {
            Node previous{x, y,
                          w.pos == 0 ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST,
                          w.local};
            auto add = [&](Node next)
            {
                arc(previous, next);
                previous = next;
            };

            if (w.joint2 >= 0)
                add({x, y, fpga::CB_NODE_JOINT, w.joint2});
            if (w.joint >= 0)
                add({x, y, fpga::CB_NODE_JOINT, w.joint});
            if (w.jump >= 0)
            {
                const Node exit{x, y, fpga::CB_NODE_SRC, w.jump};
                add(exit);
                add({nx, ny, fpga::CB_NODE_DST, w.dst});
                w.owns_landing = true;
            }

            else
                add({x, y, fpga::CB_NODE_LOCAL, sink_local});
        }

        else
            require(w.type == Wire::WIRE_GAP, "unexpected retained fragment");
    }

    auto &installed = f.install(712, std::move(route));
    if (!bounded_failure)
    {
        for (const auto &gap : installed)
            if (gap.type == Wire::WIRE_GAP)
                f.edge(gap.from, gap.to, gap.from_node, 4001, gap.to_node);
    }
    // Output pins are not input-pin leases in production.
    f.tile(source).pin_state.leased_nodes.clearBit(source_local);
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    auto &net = f.signal(712).net;
    constexpr size_t retained_completion_states = 3 * 1024 * 1024;
    const size_t budget = bounded_failure ? 30000 : retained_completion_states;
    std::unique_ptr<SourceRepairTrace> trace;
    if (bounded_failure)
        trace = std::make_unique<SourceRepairTrace>(net.name);
    const auto repair = [&] { return fpga::repairNetRouteGaps(net, 0, {}, budget, 200); };
    // Apply the same hop and state bounds to each captured topology.
    // Called by the bounded normalization check and the exact-connection control.
    if (trace)
    {
        const auto first_gap = std::ranges::find(installed, Wire::WIRE_GAP, &Wire::type);
        const auto after_failure = checkFailedRetainedGapNormalization(
            f, net, installed, first_gap - installed.begin(), repair, false, true);
        std::ifstream log(trace->path);
        for (std::string line; std::getline(log, line);)
            if (line.starts_with("SOURCE_SEARCH begin") ||
                line.starts_with("SOURCE_SEARCH end") ||
                line.starts_with("SOURCE_SEARCH_SUFFIX"))
                std::cout << line << '\n';
        std::ostringstream witness;
        // Use independent read-only reachability, not another capped attempt
        // by the production source trace whose failure is being diagnosed.
        // This sole binding may reconnect its own detached island from a new
        // input arc; no sibling input needs to be preserved in this fixture.
        require(net.routes.size() == 1 && f.signals.size() == 1,
                "capacity witness unexpectedly shares retained routing");
        const bool reachable = fpga::auditNetRouteReachability(
            net, 0, witness, false, 40000);
        if (!reachable)
            throw std::runtime_error(
                "capacity failure has no independent sink witness\n" + witness.str());
        bool sink_goal = false;
        unsigned witness_nodes = 0, witness_hops = 0;
        Coord previous = source;
        std::istringstream lines(witness.str());
        for (std::string line; std::getline(lines, line);)
        {
            int goal, reached, x, y, kind, id;
            size_t step;
            if (std::sscanf(line.c_str(),
                            "SOURCE_GOAL goal=%d reached=%d tile=%d,%d kind=%d node=%d",
                            &goal, &reached, &x, &y, &kind, &id) == 6)
                sink_goal = reached && same(Coord{x, y}, sink) &&
                            kind == fpga::CB_NODE_LOCAL && id == sink_local;
            if (sink_goal && std::sscanf(line.c_str(),
                            "SOURCE_PATH goal=%d step=%zu tile=%d,%d",
                            &goal, &step, &x, &y) == 4)
            {
                witness_hops += !same(previous, Coord{x, y});
                previous = {x, y};
                ++witness_nodes;
            }

        }

        require(witness_nodes > 1 && witness_hops <= 200 && same(previous, sink),
                "independent sink witness exceeded the repair hop bound");
        std::cout << "capacity witness: nodes=" << witness_nodes
                  << " hops=" << witness_hops << '\n';
        require(f.state() == after_failure,
                "completion witness changed retained state");
        return;
    }

    require(repair() && fpga::isRouteComplete(installed) &&
                same(installed.front().from, source) && same(installed.back().from, sink) &&
                std::ranges::any_of(installed, [](const auto &wire) { return wire.jump == 4001; }),
            "positive control did not join the exact GAP with the original endpoints");
    // Removing the repaired binding must free all its leases and registrations.
    require(fpga::unrouteNetRoute(net, 0), "cannot remove repaired binding");
    f.state();
}
// Check captured bounded GAP Repair against an independent sink witness and an explicit connection.
// Called by grounding_preemption in retained_frontier and retained_frontier_capacity modes.

// A depth-first source trace should complete a dense reconvergent corridor
// without expanding every lane. Compare work across widths and verify that
// diagnostics preserve the selected route and the real foreign owner.
void source_dense_work_regression()
{
    constexpr int length = 48;
    std::map<int, std::string> paths;
    for (bool exhaustive_trace : {false, true})
        for (int lanes : {1, 8, 32})
        {
            Fixture f(4, length + 2);
            const Coord start{1, 1}, finish{length, 1};
            for (int x = 1; x < length; ++x)
                for (int lane = 0; lane < lanes; ++lane)
                {
                    if (x == 1)
                        f.edge({x, 1}, {x + 1, 1}, 144, 200 + lane, 500 + lane,
                               0);
                    else
                        for (int incoming = 0; incoming < lanes; ++incoming)
                            f.edge({x, 1}, {x + 1, 1}, 500 + incoming,
                                   200 + lane, 500 + lane);
                }

            for (int lane = 0; lane < lanes; ++lane)
                f.arc({length, 1, fpga::CB_NODE_DST, 500 + lane},
                      {length, 1, fpga::CB_NODE_LOCAL, 91});
            // The wide cases must select a different arrival at this real busy
            // wire.
            if (lanes > 1)
            {
                Route busy{f.pin({24, 2}, 3990, true),
                           f.edge({24, 2}, {24, 1}, 3990, 3990, 500, 0)};
                f.terminal(busy, {24, 1}, 500, 3990);
                f.install(714, std::move(busy));
                f.tile({24, 2}).pin_state.leased_nodes.clearBit(3990);
            }

            const Wire from = f.pin(start, 144, true),
                       to = f.pin(finish, 91, false);
            auto &s = f.signal(713);
            s.driver.tile.set(
                &f.device.tile_grid[start.y * f.device.size_width + start.x]);
            s.sinks.emplace_back();
            s.sink_cells.emplace_back();
            auto &sink = s.sinks.back();
            s.sink_cells.back().name = "receiver_713";
            s.sink_cells.back().type = "logic_731";
            sink.cell_ref.set(&s.sink_cells.back());
            sink.tile.set(
                &f.device.tile_grid[finish.y * f.device.size_width + finish.x]);
            rtl::NetRouteBinding endpoints;
            endpoints.from = &s.driver;
            endpoints.to = &sink;
            endpoints.from_port = "out";
            endpoints.to_port = "in";
            endpoints.route_name = "branch_713";
            f.rebuild();
            f.device.rebuildIncomingDstMasks();
            const auto before = f.state();
            auto foreign_state = [&]
            {
                std::ostringstream out;
                if (lanes > 1)
                    fpga::dumpNetRouteHistory(f.signal(714).net, out);
                return out.str();
            };

            const auto original_owner = foreign_state();
            // Even a dense frontier must not leak speculative leases on
            // cancellation.
            unsigned polls = 0;
            require(!fpga::routeUnboundNetFromSource(
                        s.net, endpoints, from, to,
                        [&] { return ++polls > 100; }, 32768),
                    "cancelled dense search unexpectedly completed");
            require(f.state() == before && sink.wires.empty(),
                    "cancelled dense search mutated ownership");
            std::string decisions;
            std::unique_ptr<SourceRepairTrace> frontier;
            if (exhaustive_trace)
                frontier = std::make_unique<SourceRepairTrace>(s.net.name);
            {
                RepairDecisionTrace trace;
                require(fpga::routeUnboundNetFromSource(s.net, endpoints, from,
                                                        to, {}, 32768),
                        "dense reconvergent fabric failed to route");
                decisions = trace.read();
            }

            std::cout << "dense source lanes=" << lanes
                      << " exhaustive_trace=" << exhaustive_trace << '\n'
                      << decisions;
            // Check completion and teardown before checking the work bound.
            require(s.net.routes.size() == 1 && sink.wires.size() == 1 &&
                        fpga::isRouteComplete(sink.wires.front()),
                    "dense search left a partial route");
            check_complete_path(f, sink.wires.front(), length - 1);
            // Diagnostics must not change selection or drop eligible replay
            // edges.
            std::ostringstream path;
            for (const auto &w : sink.wires.front())
                path << w.type << ' ' << w.from.x << ' ' << w.from.y << ' '
                     << w.to.x << ' ' << w.to.y << ' ' << w.local << ' '
                     << w.jump << ' ' << w.dst << ' ' << w.joint << '\n';
            if (exhaustive_trace)
            {
                require(paths.at(lanes) == path.str(),
                        "diagnostics changed the chosen dense route");
                std::ifstream log(frontier->path);
                std::string line;
                size_t edges = 0;
                while (std::getline(log, line))
                    if (line.starts_with("SOURCE_SEARCH_EDGE "))
                        ++edges;
                require(edges >= size_t(2 * (length - 1)) &&
                            edges <= size_t(4 * length),
                        "diagnostics omitted the traversed corridor or "
                        "expanded unrelated lanes");
            }

            else
                paths[lanes] = path.str();
            f.state();
            require(fpga::unrouteNetRoute(s.net, 0),
                    "dense requester did not unroute");
            // Empty binding metadata survives unrouting; audit leases, not that
            // metadata.
            f.state();
            require(sink.wires.front().empty() &&
                        foreign_state() == original_owner,
                    "dense requester changed another route or retained its "
                    "fragments");
            size_t states = 0, eligibility = 0, parents = 0;
            std::istringstream lines(decisions);
            std::string line;
            while (std::getline(lines, line))
            {
                size_t n, limit, e, p, d;
                int reached, hops;
                if (std::sscanf(line.c_str(),
                                "REPAIR source states=%zu limit=%zu reached=%d "
                                "hops=%d eligibility_checks=%zu "
                                "parent_checks=%zu dominated=%zu",
                                &n, &limit, &reached, &hops, &e, &p, &d) == 7)
                {
                    states += n;
                    eligibility += e;
                    parents += p;
                }

            }

            require(states > 0, "missing dense search work counters");
            require(states <= 3 * length,
                    "dense trace expanded unrelated lanes before completing "
                    "the corridor");
            // Work follows the selected corridor rather than all lane
            // combinations.
            require(exhaustive_trace || eligibility <= 4 * states,
                    "dense exits repeated eligibility work");
            require(parents == 0,
                    "source trace walked its prefix instead of checking live leases");
        }

}

// Chunk 4 repeatedly probes the same occupied resources from different edges.
// Use real neutral-named transit owners; every attempt must be read-only and
// a new attempt after an unroute must not inherit the previous owner's answer.
// Check the same source corridor with Grounding transit cuts allowed or refused.
// Cancellation and a small source cap preserve route ownership; a successful
// completion cuts only the terminal obstruction and keeps the sibling trunk.
void source_grounding_cut_policy_regression()
{
    for (int length : {8, 24, 48})
        for (bool allow_cut : {false, true})
        {
            Fixture f(5, length + 2);
            Route seed{f.pin({1, 1}, 144, true),
                       f.edge({1, 1}, {2, 1}, 144, 200, 500, 0)};
            seed.push_back(f.edge({2, 1}, {2, 2}, 500, 201, 501));
            f.terminal(seed, {2, 2}, 501, 90);
            f.install(713, std::move(seed));
            f.tile({1, 1}).pin_state.leased_nodes.clearBit(144);
            for (int x = 2; x < length; ++x)
                f.edge({x, 1}, {x + 1, 1}, 500, 200, 500);
            f.arc({length, 1, fpga::CB_NODE_DST, 500},
                  {length, 1, fpga::CB_NODE_LOCAL, 91});
            Route victim{f.pin({length, 3}, 3990, true),
                         f.edge({length, 3}, {length, 2}, 3990, 3990, 3990, 0),
                         f.edge({length, 2}, {length, 1}, 3990, 3990, 500),
                         f.edge({length, 1}, {length, 0}, 500, 3990, 3990)};
            f.terminal(victim, {length, 0}, 3990, 3990);
            f.install(714, std::move(victim));
            f.tile({length, 3}).pin_state.leased_nodes.clearBit(3990);
            auto &s = f.signal(713);
            s.sinks.emplace_back();
            s.sink_cells.emplace_back();
            auto &sink = s.sinks.back();
            s.sink_cells.back().name = "receiver_713";
            s.sink_cells.back().type = "logic_731";
            sink.cell_ref.set(&s.sink_cells.back());
            sink.tile.set(&f.device.tile_grid[length + f.device.size_width]);
            rtl::NetRouteBinding binding;
            binding.from = &s.driver;
            binding.to = &sink;
            binding.from_port = "out";
            binding.to_port = "in";
            binding.route_name = "branch_713_extra";
            const auto from = f.pin({1, 1}, 144, true),
                       to = f.pin({length, 1}, 91, false);
            f.rebuild();
            f.device.rebuildIncomingDstMasks();
            const auto before = f.state();
            int commits = 0;
            auto preempt = [&](fpga::Tile &grounding_tile, int,
                       const pnr::GroundingTerminalPath &entry, bool commit,
                       std::vector<fpga::RouteCutNode> &released)
    {
      const auto cuts = pnr::groundingTerminalCuts(grounding_tile, entry);
                if (!allow_cut)
                    return false;
                for (const auto &cut : cuts)
                    if (!same(cut.tile, {length, 1}) ||
                        cut.type != fpga::CB_NODE_DST || cut.node != 500)
                        return false;
                const auto victims = fpga::findNetRouteCutVictims(cuts);
                if (victims.empty())
                    return false;
                released = fpga::previewNetRouteCuts(victims, cuts, true);
                if (!commit)
                    return !released.empty();
                ++commits;
                return fpga::unrouteNetRoutesFromNodes(victims, cuts, true);
            };

            require(!fpga::routeUnboundNetFromSource(
                        s.net, binding, from, to, [] { return true; }, 4096,
                        100, preempt),
                    "cancelled source completion installed a route");
            require(f.state() == before,
                    "cancelled source completion changed leases");
            {
                const char *key = "SCALEPNR_FREE_SEARCH_STATES";
                const bool present = std::getenv(key) != nullptr;
                const std::string original = present ? std::getenv(key) : "";

                struct Restore
                {
                    const char *key;
                    bool present;
                    std::string value;

                    ~Restore()
                    {
                        if (present)
                            setenv(key, value.c_str(), 1);
                        else
                            unsetenv(key);
                    }

                } restore{key, present, original};

                setenv(key, "4", 1);
                RepairDecisionTrace trace;
                // A small free-search cap must fail without allocating a route
                // or clearing the retained trunk/victim. The normal retry below
                // must work.
                require(!fpga::routeUnboundNetFromSource(s.net, binding, from,
                                                         to, {}, 4096, 100),
                        "free-source search ignored its smaller state cap");
                require(f.routingUnchangedWithLearnedDeadends(before) &&
                            sink.wires.empty(),
                        "capped search changed routing state");
                require(trace.read().find("states=4 limit=4") !=
                            std::string::npos,
                        "free-source search did not report the effective cap");
            }

            std::string decisions;
            bool done = false;
            {
                RepairDecisionTrace trace;
                done = fpga::routeUnboundNetFromSource(s.net, binding, from, to,
                                                       {}, 4096, 100, preempt);
                decisions = trace.read();
            }

            std::cout << "source Grounding policy length=" << length
                      << " cut=" << allow_cut << '\n'
                      << decisions;
            require(done == allow_cut,
                    "source completion changed terminal cut policy");
            f.state();
            require(commits == int(allow_cut),
                    "search committed a preview or missed the winning cut");
            require(allow_cut ? fpga::isRouteComplete(sink.wires.front())
                              : f.routingUnchangedWithLearnedDeadends(before),
                    "failed completion changed leases or successful completion "
                    "left a partial route");
            // The accepted Grounding cut must complete the same physical
            // corridor.
            if (allow_cut)
            {
                check_complete_path(f, sink.wires.front(), length - 1);
                require(!f.tile({length - 1, 1}).cb.src_deadend.nodes.testBit(200),
                        "source repair wrote a deadend outside TraceRouteForward");
            }

        }

}

// Example 1's Moving timeout spent hundreds of seconds in GAP source searches.
// The early free probe and the later Grounding fallback see identical leases:
// an exact-boundary search between them is read-only. Reproduce that ordering
// with a long free corridor ending at a genuinely owned transit obstruction.
// This isolates repeated work, rather than pretending to copy the whole chip.

// The recorded fixed-endpoint recovery repeated three completed connections
// thousands of times. Its short approach takes two other signals' transit
// resources, although this exact 65-node, resolved-LOCAL bypass is free.
// Preserve those paths and real owners; add a wide irrelevant free branch
// to scale the production label pressure down to a deterministic small test.
// All resource/instance names come from the abstract fixture.

// Example 1's destination routing alternated these two real paths hundreds
// of times: one repair took (49,21)/SRC978 and its (53,17)/DST978 landing,
// then the displaced peer took them back. Occupancy was correct: both had
// registered owners. The failure snapshot also proved a FREE 140-node bypass
// through arbitrary LOCAL bridges. Import that bypass and both retained paths
// with neutral names. A broad, dead free frontier reproduces budget pressure;
// checking only the first completed repair would hide the repeated exchange.
// Finish a gapped route over a fast-search bypass while its peer stays leased.
// Used by fpga.moving_gap_free_before_cut with preemption enabled and disabled.
void moving_gap_free_before_cut_regression() {
  for(bool preemption : {true,false}) {
  Fixture f(104,80);
  const std::vector<Fixture::Node> free_path{
      {36,36,0,143},
      {36,36,3,3843},
      {32,36,4,3848},
      {32,36,0,184},
      {32,36,3,98},
      {32,42,4,98},
      {32,42,3,98},
      {32,48,4,98},
      {32,48,3,98},
      {32,55,4,98},
      {32,55,3,1029},
      {54,55,4,1030},
      {54,55,3,98},
      {54,61,4,98},
      {54,61,3,98},
      {54,67,4,98},
      {54,67,3,98},
      {54,73,4,98},
      {54,73,3,98},
      {54,80,4,98},
      {54,80,3,98},
      {54,86,4,98},
      {54,86,3,98},
      {54,92,4,98},
      {54,92,3,818},
      {58,96,4,818},
      {58,96,3,818},
      {63,100,4,818},
      {63,100,3,1029},
      {71,100,4,1030},
      {71,100,3,1028},
      {76,100,4,1026},
      {76,100,0,108},
      {77,100,0,76},
      {78,103,0,179},
      {78,103,0,54},
      {78,103,0,44},
      {78,103,0,92},
      {78,99,0,60},
      {78,98,0,60},
      {78,97,0,60},
      {78,96,0,60},
      {78,95,0,60},
      {78,94,0,60},
      {78,93,0,60},
      {78,92,0,60},
      {78,91,0,60},
      {78,91,0,95},
      {78,89,0,60},
      {78,88,0,60},
      {78,87,0,60},
      {78,86,0,60},
      {78,85,0,60},
      {78,84,0,60},
      {78,83,0,60},
      {78,78,0,416},
      {78,73,0,60},
      {78,72,0,60},
      {78,71,0,60},
      {78,70,0,60},
      {78,69,0,60},
      {78,68,0,60},
      {78,67,0,60},
      {78,66,0,60},
      {78,66,0,95},
      {78,64,0,60},
      {78,63,0,60},
      {78,62,0,60},
      {78,61,0,60},
      {78,60,0,60},
      {78,59,0,60},
      {78,58,0,60},
      {78,57,0,60},
      {78,56,0,60},
      {78,55,0,60},
      {78,54,0,60},
      {78,53,0,60},
      {78,52,0,28},
      {78,51,0,60},
      {78,50,0,60},
      {78,49,0,60},
      {78,48,0,60},
      {78,47,0,60},
      {78,46,0,60},
      {78,45,0,60},
      {78,44,0,60},
      {78,43,0,60},
      {78,42,0,60},
      {78,41,0,60},
      {78,40,0,60},
      {78,39,0,60},
      {78,39,0,95},
      {78,37,0,60},
      {78,36,0,60},
      {78,35,0,60},
      {78,34,0,60},
      {78,33,0,60},
      {78,32,0,60},
      {78,31,0,60},
      {78,26,0,416},
      {78,26,0,341},
      {78,26,0,277},
      {78,26,0,117},
      {77,26,0,5},
      {76,26,0,5},
      {75,26,0,41},
      {74,26,0,5},
      {73,26,0,5},
      {72,26,0,5},
      {71,26,0,5},
      {70,26,0,41},
      {69,26,0,5},
      {68,26,0,5},
      {67,26,0,5},
      {66,26,0,41},
      {65,26,0,5},
      {64,26,0,5},
      {63,26,0,5},
      {62,26,0,41},
      {61,26,0,5},
      {60,26,0,5},
      {59,26,0,5},
      {58,26,0,5},
      {57,26,0,41},
      {56,26,0,5},
      {55,26,0,5},
      {54,26,0,5},
      {54,26,0,31},
      {54,25,0,66},
      {54,24,0,66},
      {54,23,0,66},
      {54,22,0,66},
      {54,21,0,66},
      {54,20,0,66},
      {54,19,0,66},
      {54,18,0,66},
      {54,17,0,66},
      {54,16,0,66},
      {54,16,0,77},
      {54,16,0,83},
  };
  for(size_t i=1;i<free_path.size();++i) f.arc(free_path[i-1],free_path[i]);
  const std::vector<Fixture::Node> short_path{
      {36,36,0,143},
      {36,36,3,3843},
      {32,36,4,3848},
      {32,36,3,3840},
      {31,35,4,3845},
      {31,35,0,196},
      {31,35,3,99},
      {31,41,4,99},
      {31,41,0,128},
      {31,41,3,3539},
      {25,37,4,3539},
      {25,37,3,739},
      {26,36,4,739},
      {26,36,0,128},
      {26,36,0,184},
      {26,36,3,978},
      {32,32,4,978},
      {32,32,3,738},
      {36,31,4,738},
      {36,31,3,259},
      {37,31,4,257},
      {37,31,3,737},
      {40,30,4,737},
      {40,30,3,161},
      {40,23,4,161},
      {40,23,3,247},
      {40,22,4,241},
      {40,22,3,245},
      {40,22,4,240},
      {40,22,3,244},
      {40,21,4,248},
      {40,21,0,165},
      {40,21,3,1029},
      {49,21,4,1030},
      {49,21,3,978},
      {53,17,4,978},
      {53,17,3,194},
      {53,15,4,194},
      {53,15,3,243},
      {53,14,4,247},
      {53,14,3,259},
      {54,14,4,257},
      {54,14,3,545},
      {57,15,4,545},
      {57,15,3,3617},
      {54,16,4,3617},
      {54,16,0,83},
  };
  for(size_t i=1;i<short_path.size();++i) f.arc(short_path[i-1],short_path[i]);
  auto graph=[&](Coord a,int ak,int ai,Coord b,int bk,int bi) {
    f.arc({a.x,a.y,ak,ai},{b.x,b.y,bk,bi});
    Wire w; w.type=Wire::WIRE_ROUTE_EDGE; w.from=a; w.to=b;
    w.from_node_type=ak; w.from_node=ai; w.to_node_type=bk; w.to_node=bi; return w;
  };
  auto gap=[](Coord a,int ak,int ai,Coord b,int bk,int bi) {
    Wire w; w.type=Wire::WIRE_GAP; w.from=a; w.to=b;
    w.from_node_type=ak; w.from_node=ai; w.to_node_type=bk; w.to_node=bi; return w;
  };
  auto ground=[](Coord at,int dst) { Wire w; w.from=w.to=at; w.local=dst; w.pos=1; return w; };
  Route route_901{
      f.pin({36,36},143,true),
      f.edge({36,36},{32,36},143,3843,3848,0),
      f.edge({32,36},{31,35},3848,3840,3845,1),
      graph({31,35},4,3845,{31,35},0,196),
      graph({31,35},0,196,{31,35},3,99),
      graph({31,35},3,99,{31,41},4,99),
      graph({31,41},4,99,{31,41},0,128),
      graph({31,41},0,128,{31,41},3,3539),
      graph({31,41},3,3539,{25,37},4,3539),
      f.edge({25,37},{26,36},3539,739,739,1),
      graph({26,36},4,739,{26,36},0,128),
      graph({26,36},0,128,{26,36},0,184),
      graph({26,36},0,184,{26,36},3,978),
      graph({26,36},3,978,{32,32},4,978),
      f.edge({32,32},{36,31},978,738,738,1),
      f.edge({36,31},{37,31},738,259,257,1),
      f.edge({37,31},{40,30},257,737,737,1),
      f.edge({40,30},{40,23},737,161,161,1),
      f.edge({40,23},{40,22},161,247,241,1),
      f.edge({40,22},{40,22},241,245,240,1),
      f.edge({40,22},{40,21},240,244,248,1),
      graph({40,21},4,248,{40,21},0,165),
      graph({40,21},0,165,{40,21},3,1029),
      graph({40,21},3,1029,{49,21},4,1030),
      gap({49,21},4,1030,{53,15},4,194),
      f.edge({53,15},{53,14},194,243,247,1),
      f.edge({53,14},{54,14},247,259,257,1),
      f.edge({54,14},{57,15},257,545,545,1),
      f.edge({57,15},{54,16},545,3617,3617,1),
      ground({54,16},3617),
      f.pin({54,16},83,false)};
  f.arc({54,16,4,3617},{54,16,0,83});
  Route route_902{
      f.pin({41,16},142,true),
      f.edge({41,16},{44,16},142,256,256,0),
      f.edge({44,16},{44,18},256,64,64,1),
      f.edge({44,18},{41,19},64,3616,3616,1),
      f.edge({41,19},{41,20},3616,20,24,1),
      f.edge({41,20},{41,22},24,65,65,1),
      f.edge({41,22},{40,22},65,3844,3840,1),
      f.edge({40,22},{37,23},3840,246,3843,1),
      f.edge({37,23},{32,23},3843,3079,3075,1),
      f.edge({32,23},{32,23},3075,23,23,1),
      f.edge({32,23},{32,25},23,64,64,1),
      f.edge({32,25},{36,27},64,544,544,1),
      f.edge({36,27},{36,25},544,241,245,1),
      graph({36,25},4,245,{36,25},0,178),
      graph({36,25},0,178,{36,25},3,816),
      graph({36,25},3,816,{40,30},4,816),
      f.edge({40,30},{41,31},816,240,259,1),
      f.edge({41,31},{45,31},259,1030,1027,1),
      f.edge({45,31},{45,29},1027,195,195,1),
      f.edge({45,29},{49,28},195,739,739,1),
      f.edge({49,28},{49,21},739,163,163,1),
      graph({49,21},4,163,{49,21},0,165),
      graph({49,21},0,165,{49,21},3,978),
      graph({49,21},3,978,{53,17},4,978),
      f.edge({53,17},{53,18},978,18,21,1),
      f.edge({53,18},{54,19},21,546,546,1),
      ground({54,19},546),
      f.pin({54,19},108,false)};
  f.arc({54,19,4,546},{54,19,0,108});
  // The production Moving trace resolves endpoints from placed resource pins,
  // not from the disconnected route's historical first and last fragments.
  fpga::TileType driver_type, receiver_type;
  driver_type.name="bypass_driver_resource";
  receiver_type.name="bypass_receiver_resource";
  auto &driver_tile=f.tile({36,36});
  auto &receiver_tile=f.tile({54,16});
  driver_tile.tile_type=&driver_type;
  receiver_tile.tile_type=&receiver_type;
  driver_type.pin_map.output_nodes[driver_tile.getNodeNum("LUT6","O",3)].setBit(143);
  receiver_type.pin_map.nodes[{"LUT6","I0",3}].setBit(83);
  // These are real registered leases, including the internal LOCAL bridges.
  auto install=[&](int id,Route route)->Route& {
    auto lease=[&](Coord at,int kind,int node) {
      auto &cb=f.tile(at).cb;
      switch(kind) {
        case fpga::CB_NODE_LOCAL:cb.local_busy.nodes.setBit(node);break;
        case fpga::CB_NODE_JOINT:cb.joint_busy.nodes.setBit(node);break;
        case fpga::CB_NODE_SRC:cb.src_busy.nodes.setBit(node);break;
        case fpga::CB_NODE_DST:cb.dst_busy.nodes.setBit(node);break;
      }
    };
    for(auto &w:route) {
      if(w.type==Wire::WIRE_CROSSBAR && w.jump>=0) w.owns_landing=true;
      if(w.type==Wire::WIRE_ROUTE_EDGE) {
        lease(w.from,w.from_node_type,w.from_node);lease(w.to,w.to_node_type,w.to_node);
      }
    }
    auto &out=id==901 ? f.install(id,std::move(route),"O","I0","LUT6",3)
                     : f.install(id,std::move(route));
    f.tile(out.front().from).pin_state.leased_nodes.clearBit(out.front().local);
    return out;
  };
  auto &interrupted=install(901,std::move(route_901));
  auto &peer=install(902,std::move(route_902));
  f.edge({49,21},{49,22},1030,1900,1900);
  for(int i=0;i<512;++i) {
    f.edge({49,22},{49,23},1900,2050+i,2050+i);
    f.arc({49,23,fpga::CB_NODE_DST,2050+i},{49,23,fpga::CB_NODE_LOCAL,3000+i});
  }
  f.rebuild(); f.device.rebuildIncomingDstMasks();
  const auto before=f.state();
  auto &s=f.signal(901);const auto binding=s.net.routes[0];
  std::ostringstream witness;
  require(fpga::auditRouteCompletion(s.net,binding,interrupted.front(),interrupted.back(),
      witness,{},4096,4096,200),"captured free 140-node bypass is not feasible");
  require(f.state()==before,"read-only bypass audit changed real owners");
  // The captured bypass uses inter-Tile LOCAL arcs. The production fast
  // trace needs a physical SRC-to-DST corridor from the same retained prefix.
  f.edge({32,36},{38,32},3848,fpga::jumpIndexForDelta(6,-4,8),3201);
  f.edge({38,32},{44,27},3201,fpga::jumpIndexForDelta(6,-5,8),3202);
  f.edge({44,27},{50,22},3202,fpga::jumpIndexForDelta(6,-5,8),3203);
  f.edge({50,22},{54,18},3203,fpga::jumpIndexForDelta(4,-4,8),3204);
  f.edge({54,18},{54,16},3204,fpga::jumpIndexForDelta(0,-2,8),3205);
  f.arc({54,16,fpga::CB_NODE_DST,3205},{54,16,fpga::CB_NODE_LOCAL,83});
  f.rebuild();
  f.device.rebuildIncomingDstMasks();
  auto peer_history=[&] { std::ostringstream out;
    fpga::dumpNetRouteHistory(f.signal(902).net,out);return out.str(); };
  const auto peer_before=peer_history();
  pnr::RouteDesign router;router.fpga=&f.device;router.moving_stage=true;
  router.route_preemption_enabled=preemption;
  for(auto &[id,signal]:f.signals) {
    signal->driver.outline.fixed=true;
    for(auto &sink:signal->sinks) sink.outline.fixed=true;
  }
  pnr::RouteDesign::RouteTask task{.from=&s.driver,.to=&s.sinks[0],.net=&s.net,
      .from_port="O",.to_port="I0",.net_name=binding.route_name};
  // Exercise the real angle-led Moving entry, not its retired broad gap proof.
  // Replacement may retire old storage; completion belongs to the live binding.
  const bool done=pnr::route_detail::traceMovingConnection(router, task);
  std::cout << "Queued gap free-first: preemption=" << preemption << " complete=" << done
      << " cuts=" << router.route_stats.preempt_success
      << " peer_complete=" << fpga::isRouteComplete(peer) << '\n';
  require(done && router.routeTaskIsComplete(task),"queued repair missed the free bypass");
  require(fpga::isRouteComplete(peer) && router.route_stats.preempt_success==0 &&
      router.pending_route_todo.empty(),"queued repair evicted its peer despite a free bypass");
  require(peer_history()==peer_before,"free repair changed its peer geometry or ownership");
  require(s.driver.tile.peer==f.device.getTile(36,36) &&
      s.sinks[0].tile.peer==f.device.getTile(54,16),"wire repair moved a fixed endpoint");
  require(!router.moving_focus_inst,"queued repair did not restore caller focus");
  f.state();
  }
}

// Resolve the fixed connection without repeating the recorded three-route cut cycle.
// Used by fpga.moving_fixed_local_cycle.
void moving_fixed_local_cycle_regression() {
  Fixture f(32,86);
  using Node=Fixture::Node;
  const std::vector<Node> free_path{
      {57,19,0,149},
      {57,19,3,1024},
      {62,19,4,1024},
      {62,19,3,544},
      {63,20,4,544},
      {63,20,3,1025},
      {71,20,4,1028},
      {71,20,3,544},
      {75,21,4,544},
      {75,21,3,3376},
      {70,25,4,3376},
      {70,25,3,1025},
      {81,25,4,1028},
      {81,25,3,3841},
      {76,25,4,3846},
      {76,25,0,30},
      {77,25,0,80},
      {78,26,0,361},
      {78,26,0,298},
      {78,26,0,337},
      {78,26,0,273},
      {78,26,0,113},
      {77,26,0,1},
      {76,26,0,1},
      {75,26,0,37},
      {74,26,0,1},
      {73,26,0,1},
      {72,26,0,1},
      {71,26,0,1},
      {70,26,0,37},
      {69,26,0,1},
      {68,26,0,1},
      {67,26,0,1},
      {66,26,0,37},
      {65,26,0,1},
      {64,26,0,1},
      {63,26,0,1},
      {62,26,0,37},
      {61,26,0,1},
      {60,26,0,1},
      {59,26,0,1},
      {58,26,0,1},
      {57,26,0,37},
      {56,26,0,1},
      {55,26,0,1},
      {54,26,0,1},
      {54,26,0,31},
      {54,25,0,66},
      {54,24,0,66},
      {54,23,0,66},
      {54,22,0,66},
      {54,21,0,66},
      {54,20,0,66},
      {54,19,0,66},
      {54,18,0,66},
      {54,17,0,66},
      {54,16,0,66},
      {54,15,0,66},
      {54,14,0,66},
      {54,13,0,66},
      {54,12,0,66},
      {54,11,0,66},
      {54,11,0,78},
      {54,11,1,29},
      {54,11,0,7},
  };
  const std::vector<Node> short_path{
      {57,19,0,149},
      {57,19,3,96},
      {57,25,4,96},
      {57,25,3,544},
      {58,27,4,544},
      {58,27,3,241},
      {58,25,4,245},
      {58,25,3,192},
      {58,23,4,192},
      {58,23,3,3808},
      {57,22,4,3808},
      {57,22,3,3072},
      {49,22,4,3077},
      {49,22,3,160},
      {49,16,4,160},
      {49,16,3,160},
      {49,10,4,160},
      {49,10,3,240},
      {50,11,4,259},
      {50,11,3,1030},
      {54,11,4,1027},
      {54,11,1,29},
      {54,11,0,7},
  };
  auto topology=[&](const std::vector<Node> &nodes) {
    for(size_t i=1;i<nodes.size();++i) {
      auto [x,y,kind,id]=nodes[i-1]; auto [nx,ny,nkind,nid]=nodes[i];
      if(kind==fpga::CB_NODE_LOCAL && nkind==fpga::CB_NODE_LOCAL) {
        f.name({x,y},fpga::CB_NODE_LOCAL,id); f.name({nx,ny},fpga::CB_NODE_LOCAL,nid);
        fpga::CBType::ResolvedLocal link; link.delta={nx-x,ny-y};
        link.target_cb_type_id=f.tile({nx,ny}).cb_type->type_id;
        link.target_node_type=fpga::CB_NODE_LOCAL; link.target_nodes.setBit(nid);
        f.tile({x,y}).cb_type->local_by_local[id].push_back(link);
      } else f.arc(nodes[i-1],nodes[i]);
    }
  };
  topology(free_path); topology(short_path);
  // Configure the concrete endpoint before its route and PINs are registered.
  fpga::TileType driver_type, receiver_type;
  driver_type.name="driver_resource_730";
  receiver_type.name="receiver_resource_730";
  auto &driver_tile=f.tile({57,19});
  auto &receiver_tile=f.tile({54,11});
  driver_tile.tile_type=&driver_type;
  receiver_tile.tile_type=&receiver_type;
  driver_type.pin_map.output_nodes[driver_tile.getNodeNum("LUT6","O",3)].setBit(149);
  receiver_type.pin_map.nodes[{"LUT6","I0",3}].setBit(7);
  // Import the interrupted route and its two completed competitors, including
  // the second competitor's internal LOCAL bridge. No fabricated busy bits.
  auto lease=[&](Coord at,int kind,int node) {
    auto &cb=f.tile(at).cb;
    switch(kind) {
      case fpga::CB_NODE_LOCAL: cb.local_busy.nodes.setBit(node); break;
      case fpga::CB_NODE_JOINT: cb.joint_busy.nodes.setBit(node); break;
      case fpga::CB_NODE_SRC: cb.src_busy.nodes.setBit(node); break;
      case fpga::CB_NODE_DST: cb.dst_busy.nodes.setBit(node); break;
    }
  };
  auto install=[&](int id,Route route, const char *from_port = "out",
                   const char *to_port = "in", const char *endpoint_type = nullptr,
                   int endpoint_pos = -1) -> Route& {
    for(auto &w:route) {
      if(w.type==Wire::WIRE_CROSSBAR && w.jump>=0) w.owns_landing=true;
      if(w.type==Wire::WIRE_ROUTE_EDGE) {
        lease(w.from,w.from_node_type,w.from_node);
        lease(w.to,w.to_node_type,w.to_node);
      }
    }
    auto &out=f.install(id,std::move(route),from_port,to_port,endpoint_type,
                        endpoint_pos);
    f.tile(out.front().from).pin_state.leased_nodes.clearBit(out.front().local);
    return out;
  };
  Route route_730;
  route_730.push_back(f.pin({57,19},149,true));
  route_730.push_back(f.edge({57,19},{57,25},149,96,96,0));
  route_730.push_back(f.edge({57,25},{58,27},96,544,544,1));
  route_730.push_back(f.edge({58,27},{58,25},544,241,245,1));
  route_730.push_back(f.edge({58,25},{58,23},245,192,192,1));
  route_730.push_back(f.edge({58,23},{57,22},192,3808,3808,1));
  route_730.push_back(f.edge({57,22},{49,22},3808,3072,3077,1));
  route_730.push_back(f.edge({49,22},{49,16},3077,160,160,1));
  route_730.push_back(f.edge({49,16},{49,10},160,160,160,1));
  { Wire w; w.type=Wire::WIRE_GAP; w.from={49,10}; w.to={54,11};
    w.from_node_type=4; w.from_node=160; w.to_node_type=0; w.to_node=7; route_730.push_back(w); }
  route_730.push_back(f.pin({54,11},7,false));
  auto &installed_730=install(730,std::move(route_730),"O","I0","LUT6",3);
  Route route_731;
  route_731.push_back(f.pin({53,14},159,true));
  route_731.push_back(f.edge({53,14},{49,10},159,3536,3536,0));
  route_731.push_back(f.edge({49,10},{50,11},3536,240,259,1));
  route_731.push_back(f.edge({50,11},{50,10},259,244,248,1));
  f.terminal(route_731,{50,10},248,119,-1,-1); route_731.pop_back();
  route_731.push_back(f.pin({50,10},119,false));
  auto &installed_731=install(731,std::move(route_731));
  Route route_732;
  route_732.push_back(f.pin({45,7},150,true));
  route_732.push_back(f.edge({45,7},{37,7},150,3073,3078,0));
  route_732.push_back(f.edge({37,7},{32,11},3078,3376,3376,1));
  { Wire w; w.type=Wire::WIRE_ROUTE_EDGE; w.from={32,11}; w.to={32,11};
    w.from_node_type=4; w.from_node=3376; w.to_node_type=0; w.to_node=183; route_732.push_back(w); }
  f.arc({32,11,4,3376},{32,11,0,183});
  { Wire w; w.type=Wire::WIRE_ROUTE_EDGE; w.from={32,11}; w.to={32,11};
    w.from_node_type=0; w.from_node=183; w.to_node_type=3; w.to_node=1031; route_732.push_back(w); }
  f.arc({32,11,0,183},{32,11,3,1031});
  { Wire w; w.type=Wire::WIRE_ROUTE_EDGE; w.from={32,11}; w.to={41,11};
    w.from_node_type=3; w.from_node=1031; w.to_node_type=4; w.to_node=1031; route_732.push_back(w); }
  f.arc({32,11,3,1031},{41,11,4,1031});
  route_732.push_back(f.edge({41,11},{50,11},1031,1031,1031,1));
  route_732.push_back(f.edge({50,11},{54,11},1031,1030,1027,1));
  route_732.push_back(f.edge({54,11},{54,10},1027,244,248,1));
  f.terminal(route_732,{54,10},248,86,-1,-1); route_732.pop_back();
  route_732.push_back(f.pin({54,10},86,false));
  auto &installed_732=install(732,std::move(route_732));
  f.edge({49,10},{54,14},160,1900,1900);
  for(int n=0;n<512;++n) {
    f.edge({54,14},{54,13},1900,2000+n,2000+n);
    f.arc({54,13,fpga::CB_NODE_DST,2000+n},{54,13,fpga::CB_NODE_LOCAL,3000+n});
  }
  f.rebuild(); f.device.rebuildIncomingDstMasks();
  auto &signal=f.signal(730);
  auto history=[&] {
    std::ostringstream out;
    fpga::dumpNetRouteHistory(f.signal(731).net,out);
    fpga::dumpNetRouteHistory(f.signal(732).net,out);
    return out.str();
  };
  const auto before=f.state();
  const auto other_before=history();
  std::ostringstream witness;
  const auto &binding=signal.net.routes[0];
  require(fpga::auditRouteCompletion(signal.net,binding,installed_730.front(),
      installed_730.back(),witness,{},4096,4096,200) &&
      witness.str().find("SOURCE_DIAGNOSTIC_COMPLETE nodes=65 cuts=0")!=std::string::npos,
      "captured free 65-node bypass is not a complete legal route");
  require(f.state()==before,"read-only witness changed the three-signal snapshot");
  // Give the reached GAP boundary a free approach inside the Docking window.
  f.edge({49,10},{52,12},160,fpga::jumpIndexForDelta(3,2,8),3201);
  f.edge({52,12},{54,11},3201,fpga::jumpIndexForDelta(2,-1,8),3202);
  f.arc({54,11,fpga::CB_NODE_DST,3202},{54,11,fpga::CB_NODE_LOCAL,7});
  f.rebuild();
  f.device.rebuildIncomingDstMasks();
  pnr::RouteDesign router; router.fpga=&f.device;
  router.moving_stage=true; router.route_preemption_enabled=true;
  router.moving_focus_inst=&signal.sinks[0];
  for(auto &[id,s]:f.signals) {s->driver.outline.fixed=true; for(auto &sink:s->sinks) sink.outline.fixed=true;}
  pnr::RouteDesign::RouteTask task{.from=&signal.driver,.to=&signal.sinks[0],.net=&signal.net,
      .from_port="O",.to_port="I0",.net_name=binding.route_name};
  // Moving uses its production angle-led trace, not the retired broad gap
  // repair entry. Preserve the captured typed bypass and competitor audits.
  const bool done=pnr::route_detail::traceMovingConnection(router, task);
  std::cout << "Fixed Moving LOCAL probe: complete=" << done
      << " cuts=" << router.route_stats.preempt_success << '\n';
  require(done,"Moving did not find its free bounded approach past the GAP");
  require(router.routeTaskIsComplete(task) && fpga::isRouteComplete(installed_731) &&
      fpga::isRouteComplete(installed_732),"Moving repeated the three-route preemption cycle");
  require(router.route_stats.preempt_success==0 && router.pending_route_todo.empty() &&
      history()==other_before,"a free Moving repair displaced a completed competitor");
  f.state();
  std::cout << "Fixed Moving LOCAL cycle: all three complete; no cuts\n";
}

// Check that GAP Repair only expands a route with a usable Grounding entry.
// Called by the grounding_preemption executable's blocked_terminal_gap case.
void blocked_terminal_gap_regression() {
  for (int joints : {0, 1, 2}) for (int mode : {0, 1, 2, 3}) {
    Fixture f(5, 6);
    auto first = f.edge({1,1},{2,1},144,200,500,0);
    first.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = {2,1}; gap.from_node_type = fpga::CB_NODE_DST; gap.from_node = 500;
    gap.to = {4,1}; gap.to_node_type = fpga::CB_NODE_LOCAL; gap.to_node = 91;
    auto &route = f.install(811, {f.pin({1,1},144,true), first, gap, f.pin({4,1},91,false)});
    f.tile({1,1}).pin_state.leased_nodes.clearBit(144);
    auto middle = f.edge({2,1},{3,1},500,200,500);
    auto last = f.edge({3,1},{4,1},500,200,500);
    Route terminal;
    f.terminal(terminal,{4,1},500,91,joints ? 31 : -1,joints == 2 ? 32 : -1);
    if (mode == 2) {
      // A sibling owns the exact approach, but not the target local. It must
      // remain reusable by this signal instead of being treated as foreign.
      Route sibling{f.pin({1,1},144,true),first,middle,last,
          f.edge({4,1},{4,0},500,3990,3990)};
      f.terminal(sibling,{4,0},3990,3990);
      f.install(811,std::move(sibling));
      for (size_t i=0;i<2;++i) route[i].shared=true;
    } else {
      Route victim{f.pin({4,3},3990,true),
          f.edge({4,3},{4,2},3990,3990,3990,0),
          f.edge({4,2},{4,1},3990,3990,500),
          f.edge({4,1},{4,0},500,3990,3990)};
      f.terminal(victim,{4,0},3990,3990);
      f.install(812,std::move(victim));
      f.tile({4,3}).pin_state.leased_nodes.clearBit(3990);
    }
    if (mode == 1) {
      // One free alternative is sufficient to forbid the blocked-terminal
      // shortcut, even when every other terminal entry is occupied.
      f.edge({3,1},{4,1},500,201,501);
      Route alternative;
      f.terminal(alternative,{4,1},501,91,joints ? 31 : -1,joints == 2 ? 32 : -1);
    }
    for (int n=0;n<256;++n) {
      f.edge({2,1},{2,2},500,1000+n,1000+n);
      f.arc({2,2,fpga::CB_NODE_DST,1000+n},{2,2,fpga::CB_NODE_LOCAL,2000+n});
    }
    f.rebuild(); f.device.rebuildIncomingDstMasks();
    const auto before = f.state(); // Every busy bit must have an installed owner.
    int preemption_requests = 0;
    auto preempt = [&](auto &, int, const auto &, bool, auto &)
    {
      ++preemption_requests;
      return mode == 0;
    };
    struct Trace : fpga::RouteSearchTrace {
      std::ostringstream out;
      std::ostream& stream() override { return out; }
      void snapshot(Tile&) override {}
    } trace;
    auto& net=f.signal(811).net;
    // Cancellation must not preempt anything, release retained fragments, or
    // reinterpret the caller's search budget as permission to change leases.
    require(!fpga::repairNetRouteGaps(net,0,[]{return true;},4096,200,{},preempt) &&
        f.state()==before && preemption_requests == 0,"cancelled blocked-terminal probe changed state");
    const bool done=fpga::repairNetRouteGaps(net,0,{},4096,200,{},preempt);
    require(done == (mode == 1 || mode == 2) && fpga::isRouteComplete(route) == done,
        "GAP search accepted an occupied foreign terminal or missed a free approach");
    const bool expanded = trace.out.str().find("phase=gap_pop") != std::string::npos;
    std::cout << "Blocked terminal joints=" << joints << " mode=" << mode
        << " gap_expanded=" << expanded << " preemption_requests=" << preemption_requests << '\n';
    // The two blocked fixtures have no eligible Grounding entry.
    require(expanded == (mode == 1 || mode == 2),"blocked terminal flooded impossible free-only gap search");
    require(preemption_requests == 0, "GAP repair requested terminal preemption");
    if (done) check_complete_path(f,route,3);
    // Preserve the retained fragments and the foreign terminal owner on failure.
    else require(f.routingUnchangedWithLearnedDeadends(before),
                 "refused terminal cut changed routes or leases");
    f.state(); // Check leases against the complete and retained routes.
  }
}

// Exercise a retained terminal GAP with a reachable or unreachable free entry.
// Called by grounding_preemption's gap_source_completion_policy and Repair profiling.
void gap_source_completion_policy_regression()
{
    for (int length : {72, 96})
        for (bool terminal_occupied : {false, true})
        {
            Fixture f(5, length + 2);
            auto first = f.edge({1, 1}, {2, 1}, 144, 200, 500, 0);
            first.owns_landing = true;
            Wire gap;
            gap.type = Wire::WIRE_GAP;
            gap.from = {2, 1};
            gap.from_node_type = fpga::CB_NODE_DST;
            gap.from_node = 500;
            gap.to = {length, 1};
            gap.to_node_type = fpga::CB_NODE_LOCAL;
            gap.to_node = 91;
            auto &route = f.install(718, {f.pin({1, 1}, 144, true), first, gap,
                                          f.pin({length, 1}, 91, false)});
            f.tile({1, 1}).pin_state.leased_nodes.clearBit(144);
            for (int x = 2; x < length; ++x)
                f.edge({x, 1}, {x + 1, 1}, 500, 200, 500);
            f.arc({length, 1, fpga::CB_NODE_DST, 500},
                  {length, 1, fpga::CB_NODE_LOCAL, 91});
            // This free terminal entry is disconnected from the retained start.
            f.edge({length + 1, 2}, {length, 1}, 700, 700, 701, 0);
            f.arc({length, 1, fpga::CB_NODE_DST, 701},
                  {length, 1, fpga::CB_NODE_LOCAL, 91});
            if (terminal_occupied)
            {
                Route victim{f.pin({length, 3}, 3990, true),
                             f.edge({length, 3}, {length, 2}, 3990, 3990, 3990, 0),
                             f.edge({length, 2}, {length, 1}, 3990, 3990, 500),
                             f.edge({length, 1}, {length, 0}, 500, 3990, 3990)};
                f.terminal(victim, {length, 0}, 3990, 3990);
                f.install(719, std::move(victim));
                f.tile({length, 3}).pin_state.leased_nodes.clearBit(3990);
            }
            f.rebuild();
            f.device.rebuildIncomingDstMasks();
            const auto before = f.state();
            int cut_probes = 0;
            auto preempt = [&](auto &, int, const auto &, bool, auto &)
            {
                ++cut_probes;
                return false;
            };
            auto &net = f.signal(718).net;

            struct Cancel
            {
                int polls = 0;

                bool operator()()
                {
                    ++polls;
                    return true;
                }

            };

            std::function<bool()> cancel = Cancel{};
            require(!fpga::repairNetRouteGaps(net, 0, cancel, 4096, 200, {},
                                              preempt) &&
                        f.state() == before,
                    "cancelled GAP probe changed routing state");
            // Profiling must call the original stateful callback, not a copied
            // target.
            require(cancel.target<Cancel>()->polls == 1,
                    "profiling copied or repolled cancellation");
            const bool done =
                fpga::repairNetRouteGaps(net, 0, {}, 4096, 200, {}, preempt);
            require(
                done != terminal_occupied && cut_probes == 0,
                "GAP repair bypassed the terminal lease or opened a cut request");
            if (done)
            {
                require(fpga::isRouteComplete(route),
                        "GAP completion left an incomplete route");
                check_complete_path(f, route, length - 1);
            }

            else
                require(f.routingUnchangedWithLearnedDeadends(before),
                        "refused GAP cut changed leases or fragments");
            f.state(); // Audit every installed lease against its real route
                       // owners.
        }
}

// Close a retained corridor GAP only when its source-reachable terminal is free.
// Called by the gap_source_completion_policy mode and repair_statistics_regression().

static constexpr Coord gap_cost_local_finish{6, 6};

static void gapCostFabric(Fixture &f, int fanout, bool nearby) {
  std::array<Coord, 99> corridor;
  if (nearby) {
    constexpr int radius = fpga::FULL_SEARCH_START_RADIUS;
    size_t layer = 0;
    for (int row = 0; row <= 2 * radius && layer < corridor.size(); ++row) {
      for (int offset = 0; offset <= 2 * radius && layer < corridor.size(); ++offset) {
        const int column = row % 2 ? 2 * radius - offset : offset;
        const Coord tile = gap_cost_local_finish + Coord{column - radius, row - radius};
        if (tile != gap_cost_local_finish)
          corridor[layer++] = tile;
      }
    }
    require(layer == corridor.size(), "local GAP window cannot hold the convergent fabric");
  } else {
    for (size_t i = 0; i < corridor.size(); ++i)
      corridor[i] = {static_cast<int>(i) + 1, 1};
  }
  for (size_t i = 0; i < 32; ++i)
    f.edge(corridor[i], corridor[i + 1], 500, 200, 500);
  for (int lane = 0; lane < 4096; ++lane)
    f.edge(corridor[32], corridor[33], 500, lane, lane);
  for (size_t i = 33; i + 1 < corridor.size(); ++i) {
    auto &cb = *f.tile(corridor[i]).cb_type;
    for (int lane = 0; lane < 4096; ++lane) {
      f.edge(corridor[i], corridor[i + 1], lane, lane, lane);
      for (int offset = 1; offset < fanout; ++offset)
        cb.dst_src[lane].nodes.setBit((lane + offset) % 4096);
    }
  }
}
// Load a deep stem and 65 convergent 4,096-lane layers in the selected search window.
// Called by gap_parent_work_regression().
// Each layer has its own physical links and per-DST exit masks.

struct GapCostProfile {
  std::map<std::string, std::string> old;
  GapCostProfile() {
    for (const char *key : {"SCALEPNR_PROFILE_REPAIR", "SCALEPNR_FREE_SEARCH_STATES"})
      if (const char *value = std::getenv(key))
        old[key] = value;
    setenv("SCALEPNR_PROFILE_REPAIR", "1", 1);
    setenv("SCALEPNR_FREE_SEARCH_STATES", "64", 1);
    fpga::resetRepairStatistics();
  }
  ~GapCostProfile() {
    for (const char *key : {"SCALEPNR_PROFILE_REPAIR", "SCALEPNR_FREE_SEARCH_STATES"}) {
      auto it = old.find(key);
      if (it == old.end())
        unsetenv(key);
      else
        setenv(key, it->second.c_str(), 1);
    }
  }
};

static Wire gapCostHole(Coord retained) {
  Wire gap;
  gap.type = Wire::WIRE_GAP;
  gap.from = {1, 1};
  gap.from_node_type = fpga::CB_NODE_DST;
  gap.from_node = 500;
  gap.to = retained;
  gap.to_node_type = fpga::CB_NODE_DST;
  gap.to_node = 700;
  return gap;
}
// End a GAP ancestry fixture at its explicitly retained DST.
// Called by gap_parent_work_regression() for the deep fabric and the return control.

void gap_parent_work_regression()
{
    GapCostProfile profile;
    constexpr size_t ancestry_label_limit = 32768;
    for (bool nearby : {false, true})
    {
        Fixture f(nearby ? 12 : 8, nearby ? 12 : 102);
        const Coord retained = nearby ? gap_cost_local_finish : Coord{3, 7};
        auto first = f.edge({0, 1}, {1, 1}, 144, 200, 500, 0);
        first.owns_landing = true;
        Route r{f.pin({0, 1}, 144, true), first, gapCostHole(retained)};
        f.terminal(r, retained, 700, 91);
        auto &route = f.install(840, std::move(r));
        f.tile({0, 1}).pin_state.leased_nodes.clearBit(144);
        gapCostFabric(f, 32, nearby);
        f.rebuild();
        auto &net = f.signal(840).net;
        fpga::resetRepairStatistics();
        checkFailedRetainedGapNormalization(f, net, route, 2,
            [&] { return fpga::repairNetRouteGaps(net, 0, {}, ancestry_label_limit, 200); },
            false, true);
        using C = fpga::RepairCounter;
        const auto stats = fpga::repairStatistics();
        fpga::printRepairStatistics(std::cout, nearby ? "local GAP ancestry" : "distant GAP ancestry");
        require(stats[C::gap_expanded] == ancestry_label_limit &&
                    stats[C::gap_labels] == ancestry_label_limit &&
                    stats[C::gap_limit] == 1 &&
                    stats[C::gap_reexpanded] > stats[C::gap_unique] &&
                    stats[C::gap_edges] >= stats[C::gap_expanded] - 1,
                "convergent GAP search did not exhaust one label allowance");
        // The corridor's Tiles are distinct, so no frame has an earlier visit to its Tile.
        require(stats[C::gap_tile_path_steps] <= stats[C::gap_expanded],
                "gap search inspected path steps in other Tiles");
    }

    for (bool alternate : {false, true})
    {
        // Reject a JOINT and SRC used in an earlier visit, and allow a return
        // through the free resources in the same Tile.
        Fixture small(3, 5);
        auto takeoff = small.edge({0, 1}, {1, 1}, 144, 200, 500, 0);
        takeoff.owns_landing = true;
        auto hole = gapCostHole({3, 1});
        hole.to_node = 900;
        Route path{small.pin({0, 1}, 144, true), takeoff, hole};
        small.terminal(path, {3, 1}, 900, 91);
        auto &complete = small.install(843, std::move(path));
        small.tile({0, 1}).pin_state.leased_nodes.clearBit(144);
        small.edge({1, 1}, {2, 1}, 500, 20, 600);
        small.tile({1, 1}).cb_type->dst_src[500].nodes.clearBit(20);
        small.arc({1, 1, fpga::CB_NODE_DST, 500},
                  {1, 1, fpga::CB_NODE_JOINT, 7});
        small.arc({1, 1, fpga::CB_NODE_JOINT, 7},
                  {1, 1, fpga::CB_NODE_SRC, 20});
        small.edge({2, 1}, {1, 1}, 600, 20, 501);
        small.arc({1, 1, fpga::CB_NODE_DST, 501},
                  {1, 1, fpga::CB_NODE_JOINT, 7});
        small.arc({1, 1, fpga::CB_NODE_DST, 501},
                  {1, 1, fpga::CB_NODE_SRC, 20});
        small.edge({1, 1}, {4, 1}, 501, 21, 901);
        small.tile({1, 1}).cb_type->dst_src[501].nodes.clearBit(21);
        small.arc({1, 1, fpga::CB_NODE_JOINT, 7},
                  {1, 1, fpga::CB_NODE_SRC, 21});
        if (alternate)
        {
            small.edge({1, 1}, {3, 1}, 501, 22, 900);
            small.tile({1, 1}).cb_type->dst_src[501].nodes.clearBit(22);
            small.arc({1, 1, fpga::CB_NODE_DST, 501},
                      {1, 1, fpga::CB_NODE_JOINT, 8});
            small.arc({1, 1, fpga::CB_NODE_JOINT, 8},
                      {1, 1, fpga::CB_NODE_SRC, 22});
        }

        small.rebuild();

        struct Trace : fpga::RouteSearchTrace
        {
            std::ostringstream out;

            std::ostream &stream() override
            {
                return out;
            }

            void snapshot(Tile &) override
            {
            }

        } trace;

        if (!alternate)
        {
            require(
                !fpga::repairNetRouteGaps(small.signal(843).net, 0, {}, 64, 10),
                "GAP repair reused an occupied prefix SRC or JOINT");
            // Check the specific claims passed to the shared selector in the
            // returning CB. The exact DST check can also reject this route.
            const auto decision = "phase=gap_claim from=(1,1)/" +
                                  std::to_string(fpga::CB_NODE_DST) +
                                  ":501 to=(1,1)/";
            require(trace.out.str().find(decision + std::to_string(fpga::CB_NODE_SRC) +
                                         ":20 result=used_by_path") !=
                            std::string::npos &&
                        trace.out.str().find(decision + std::to_string(fpga::CB_NODE_JOINT) +
                                             ":7 result=used_by_path") !=
                            std::string::npos,
                    "ancestry scratch lost a temporary SRC or joint from the "
                    "earlier visit");
            small.state();
            continue;
        }

        require(fpga::repairNetRouteGaps(small.signal(843).net, 0, {}, 64, 10),
                "ancestry scratch rejected the legal second visit");
        check_complete_path(small, complete, 4);
        require(std::any_of(complete.begin(), complete.end(),
                            [](const Wire &w)
                            {
                                return same(w.from, {1, 1}) && w.jump == 22 &&
                                       w.joint == 8;
                            }),
                "ancestry scratch allowed the already-used joint instead of "
                "its free alternative");
        small.state();
    }

}
// Check ancestry work in one bounded GAP search and verify path claims on Tile re-entry.
// Called by grounding_preemption for fpga.gap_parent_work.

// Measure the reverse Repair walk that reconnects a private retained Grounding.
// Called by repair_statistics_regression().
static void retained_grounding_repair_profile()
{
    using namespace fpga;
    Fixture fixture(8, 8);
    const Coord driver{1, 1}, start{1, 2}, relay{2, 2}, sink{3, 1};
    Route route{fixture.pin(driver, 10, true),
                fixture.edge(driver, start, 10, 11, 12, 0)};
    route.back().owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = sink;
    gap.from_node_type = gap.to_node_type = CB_NODE_DST;
    gap.from_node = 12;
    gap.to_node = 16;
    route.push_back(gap);
    fixture.terminal(route, sink, 16, 17);
    auto &installed = fixture.install(719, std::move(route));
    fixture.edge(start, relay, 12, 13, 14);
    fixture.edge(relay, sink, 14, 15, 16);
    fixture.rebuild();
    fixture.state();

    auto &net = fixture.signal(719).net;
    setenv("SCALEPNR_PROFILE_REPAIR_NET", net.name.c_str(), 1);
    RepairDecisionTrace profile;
    std::ostringstream decisions;
    {
        pnr::RouteCongestionTrace trace(net.name, "Repair", {&net}, &decisions);
        require(repairNetRouteGaps(net, 0, {}, 64, 8),
                "Repair did not bridge the GAP to the retained Grounding");
    }
    check_complete_path(fixture, installed, 3);
    fixture.state();
    require(repairStatistics()[RepairCounter::gap_success] == 1 &&
                repairStatistics()[RepairCounter::source_calls] == 0,
            "retained Grounding opened a separate driver search");
    require(profile.read().find("kind=gap") != std::string::npos &&
                decisions.str().find(std::format(
                    "phase=gap_jump from=(2,2)/{}:15 to=(3,1)/{}:16 result=descend",
                    int(CB_NODE_SRC), int(CB_NODE_DST))) != std::string::npos,
            "the GAP profile did not identify the physical landing");
    resetRepairStatistics();
}
// Verify the GAP trace and profile while preserving the original Grounding.
// Called by repair_statistics_regression().

// Verify GAP expansion and Tile path counters with profiling on and off.
// Called by the grounding_preemption executable's repair_statistics mode.
void repair_statistics_regression()
{
    struct ProfileEnvironment
    {
        bool present = std::getenv("SCALEPNR_PROFILE_REPAIR") != nullptr;
        std::string value =
            present ? std::getenv("SCALEPNR_PROFILE_REPAIR") : "";
        bool filter_present =
            std::getenv("SCALEPNR_PROFILE_REPAIR_NET") != nullptr;
        std::string filter =
            filter_present ? std::getenv("SCALEPNR_PROFILE_REPAIR_NET") : "";

        ~ProfileEnvironment()
        {
            if (present)
                setenv("SCALEPNR_PROFILE_REPAIR", value.c_str(), 1);
            else
                unsetenv("SCALEPNR_PROFILE_REPAIR");
            if (filter_present)
                setenv("SCALEPNR_PROFILE_REPAIR_NET", filter.c_str(), 1);
            else
                unsetenv("SCALEPNR_PROFILE_REPAIR_NET");
        }

    } environment;

    unsetenv("SCALEPNR_PROFILE_REPAIR");
    unsetenv("SCALEPNR_PROFILE_REPAIR_NET");
    fpga::resetRepairStatistics();
    gap_source_completion_policy_regression();
    require(fpga::repairStatistics()[fpga::RepairCounter::gap_calls] == 0,
            "disabled profiling recorded repair calls");
    setenv("SCALEPNR_PROFILE_REPAIR", "1", 1);
    // Profiling one failed connection must not collect other nets' frontiers.
    setenv("SCALEPNR_PROFILE_REPAIR_NET", "absent_signal_999", 1);
    gap_source_completion_policy_regression();
    require(fpga::repairStatistics()[fpga::RepairCounter::gap_calls] == 0 &&
                fpga::repairStatistics()[fpga::RepairCounter::source_calls] ==
                    0,
            "repair profiling ignored the selected net filter");
    // Match the binding name, not just its underlying logical net name.
    setenv("SCALEPNR_PROFILE_REPAIR_NET", "signal_718_branch_0", 1);
    gap_source_completion_policy_regression();
    using C = fpga::RepairCounter;
    const auto &stats = fpga::repairStatistics();
    // Four cancelled calls and four real GAP searches share the same filter.
    require(stats[C::gap_calls] == 8 && stats[C::cancelled] == 4 &&
                stats[C::gap_success] == 2,
            "GAP call, cancellation or completion counts are incorrect");
    require(stats[C::source_calls] == 0 && stats[C::source_expanded] == 0,
            "a retained GAP began a separate driver search");
    require(stats[C::gap_expanded] == stats[C::gap_unique] &&
                stats[C::gap_reexpanded] == 0 && stats[C::gap_tile_path_steps] > 0,
            "the straight GAP corridor unexpectedly repeated an expansion");
    std::ostringstream out;
    fpga::printRepairStatistics(out, "neutral regression");
    require(
        out.str().starts_with("REPAIR_TOTAL context=\"neutral regression\"") &&
            out.str().find("gap_calls=8") != std::string::npos,
        "repair totals cannot be parsed from the log");
    std::cout << out.str();
    fpga::resetRepairStatistics();
    require(fpga::repairStatistics()[C::gap_calls] == 0,
            "repair totals did not reset");
    retained_grounding_repair_profile();
}
// Match binding-scoped GAP counters and diagnostics to complete retained routes.
// Called by the repair_statistics mode in grounding_preemption().

// Separate capped source traces from proved deadends on an abstract tree.
// The fully open disconnected graph has exactly 64,304 reachable states.
void source_budget_deadends_regression()
{
    struct Environment
    {
        std::map<std::string, std::string> old;

        Environment()
        {
            for (const char *key :
                 {"SCALEPNR_PROFILE_REPAIR", "SCALEPNR_FREE_SEARCH_STATES"})
                if (const char *value = std::getenv(key))
                    old[key] = value;
            setenv("SCALEPNR_PROFILE_REPAIR", "1", 1);
            setenv("SCALEPNR_FREE_SEARCH_STATES", "65536", 1);
        }

        ~Environment()
        {
            for (const char *key :
                 {"SCALEPNR_PROFILE_REPAIR", "SCALEPNR_FREE_SEARCH_STATES"})
            {
                auto it = old.find(key);
                if (it == old.end())
                    unsetenv(key);
                else
                    setenv(key, it->second.c_str(), 1);
            }

        }

    } environment;

    Fixture f(5, 20);
    f.arc({0, 0, fpga::CB_NODE_LOCAL, 0}, {0, 0, fpga::CB_NODE_JOINT, 0});
    f.arc({0, 0, fpga::CB_NODE_JOINT, 0}, {0, 0, fpga::CB_NODE_SRC, 0});
    f.arc({0, 0, fpga::CB_NODE_SRC, 0}, {1, 0, fpga::CB_NODE_DST, 0});
    for (int branch = 0; branch < 16; ++branch)
    {
        f.edge({1, 0}, {branch + 2, 1}, 0, branch, 0);
        for (int leaf = 0; leaf < 2008 + (branch == 0 ? 6 : 0); ++leaf)
        {
            f.edge({branch + 2, 1}, {branch + 2, 2}, 0, leaf, leaf);
            f.arc({branch + 2, 2, fpga::CB_NODE_DST, leaf},
                  {branch + 2, 2, fpga::CB_NODE_LOCAL, 0});
        }

    }

    // Four root states, 32 branch states, 32,134 SRC/DST leaf pairs. Every
    // SRC has a real numeric landing leading to an unrelated terminal input;
    // terminal-input pruning excludes those LOCALs, not their incoming DSTs.
    constexpr size_t reachable = 4 + 32 + 2 * 32134;
    static_assert(reachable == 64304);
    auto &s = f.signal(730);
    const auto from = f.pin({0, 0}, 0, true), to = f.pin({19, 4}, 91, false);
    s.driver.tile.set(&f.device.tile_grid[0]);
    s.sinks.emplace_back();
    s.sink_cells.emplace_back();
    auto &sink = s.sinks.back();
    s.sink_cells.back().name = "receiver_730";
    s.sink_cells.back().type = "logic_731";
    sink.cell_ref.set(&s.sink_cells.back());
    sink.tile.set(&f.device.tile_grid[4 * 20 + 19]);
    rtl::NetRouteBinding binding;
    binding.from = &s.driver;
    binding.to = &sink;
    binding.from_port = "out";
    binding.to_port = "in";
    binding.route_name = "branch_730";
    f.rebuild();
    const auto initial = f.state();
    bool budget_limited = false;
    auto attempt =
        [&](const Wire &target, size_t budget,
            const std::function<bool()> &cancel = std::function<bool()>{})
    {
        return fpga::routeUnboundNetFromSource(s.net, binding, from, target, cancel,
                                             budget, 200, {}, {}, &budget_limited);
    };

    // The first four labels cannot reach even the closest complete path.
    // A later sufficient budget must still follow that same usable source.
    sink.tile.set(&f.device.tile_grid[2 * 20 + 2]);
    const auto reachable_pin = f.pin({2, 2}, 0, false);
    require(!attempt(reachable_pin, 4) && budget_limited,
            "small source cap did not report its unfinished continuation");
    require(!f.tile({0, 0}).cb.src_deadend.nodes.testBit(0) &&
                f.routingUnchangedWithLearnedDeadends(initial),
            "small cap poisoned the usable source or changed ownership");
    require(attempt(reachable_pin, 65536),
            "capped attempt prevented the larger successful source trace");
    require(s.net.routes.size() == 1 && sink.wires.size() == 1 &&
                fpga::isRouteComplete(sink.wires.front()),
            "successful budget retry left a partial route");
    check_complete_path(f, sink.wires.front(), 3);
    f.state();
    require(fpga::unrouteNet(s.net), "cannot release successful source retry");
    f.state();

    sink.tile.set(&f.device.tile_grid[4 * 20 + 19]);
    const auto before = f.state();
    const auto revision = fpga::routeMutationRevision();
    require(!attempt(to, 65536, [] { return true; }) && f.state() == before,
            "immediately cancelled source attempt changed routing");
    require(!attempt(to, 32768) && budget_limited,
            "partial exploration of the disconnected graph lost its cap flag");
    require(!f.tile({0, 0}).cb.src_deadend.nodes.testBit(0),
            "capped search marked its unfinished root exit dead");
    require(f.routingUnchangedWithLearnedDeadends(before),
            "capped source search changed routes or leases");

    require(!attempt(to, 65536) && !budget_limited,
            "sufficient source budget did not exhaust the disconnected graph");
    require(f.state() == before,
            "source repair wrote deadends or changed ownership after exhaustion");
    // Supply an existing trace mark: repair reads it without clearing it.
    f.tile({0, 0}).cb.src_deadend.nodes.setBit(0);
    const auto exhausted = f.state();
    for (size_t budget : {131072, 524288})
    {
        fpga::resetRepairStatistics();
        require(
            !attempt(to, budget) && !budget_limited,
            "larger budget invented a continuation beyond a proved deadend");
        const auto &stats = fpga::repairStatistics();
        require(
            stats[fpga::RepairCounter::reused_frontiers] == 0 &&
                stats[fpga::RepairCounter::source_expanded] <=
                    2 * stats[fpga::RepairCounter::source_calls],
            "persistent root deadend was re-expanded or reported as a cache");
        require(f.state() == exhausted &&
                    fpga::routeMutationRevision() == revision,
                "exhausted source retry changed routing or erased deadends");
    }

    require(f.routingUnchangedWithLearnedDeadends(before),
            "failed source retries changed installed ownership");
}

// Example 1 run 4 ended with an EMPTY active queue and only fixed endpoints
// in deferred work. The relocation-only admission gate rejected them before
// the existing wire-only handler ran. Preserve the exact eighteen-node free
// witness (seven jumps and two terminal JOINTs), with abstract names. Unlike
// the older fixed-endpoint tests, start with no active routing task or binding.
void moving_deferred_fixed_wire_regression() {
  for(bool io : {false,true}) {
    Fixture f(30,44);
    const Coord from{40,8}, to{36,27};
    f.edge(from,{36,12},147,3378,3378,0);
    f.edge({36,12},{36,14},3378,66,66);
    f.edge({36,14},{32,14},66,3845,3841);
    f.edge({32,14},{31,15},3841,3617,3617);
    f.edge({31,15},{31,21},3617,97,97);
    f.edge({31,21},{36,25},97,817,817);
    f.edge({36,25},to,817,17,20);
    Route terminal;
    f.terminal(terminal,to,20,87,5,19);
    auto &s=f.signal(723);
    s.driver.tile.set(&f.device.tile_grid[from.y*f.device.size_width+from.x]);
    s.driver.coord=from; s.driver.outline.fixed=true;
    s.sinks.emplace_back(); s.sink_cells.emplace_back();
    auto &sink=s.sinks.back();
    s.sink_cells.back().name="receiver_723";
    s.sink_cells.back().type=io?"IOBUF":"logic_731";
    sink.cell_ref.set(&s.sink_cells.back());
    sink.tile.set(&f.device.tile_grid[to.y*f.device.size_width+to.x]);
    sink.coord=to; sink.outline.fixed=!io;
    f.rebuild(); f.device.rebuildIncomingDstMasks();
    const Wire source=f.pin(from,147,true), input=f.pin(to,87,false);
    rtl::NetRouteBinding binding;
    binding.from=&s.driver; binding.to=&sink; binding.from_port="out";
    binding.to_port="in"; binding.route_name="deferred_723";
    const auto before=f.state();
    std::ostringstream witness;
    require(fpga::auditRouteCompletion(s.net,binding,source,input,witness,{},32768,32768,200) &&
        witness.str().find("SOURCE_DIAGNOSTIC_COMPLETE nodes=18 cuts=0")!=std::string::npos,
        "deferred fixed fixture lost the captured eighteen-node free approach");
    require(sink.wires.empty() && f.state()==before,"read-only deferred witness changed occupancy");
    require(!pnr::movingDeferredTaskEligible(true,false,true,true,false) &&
        !pnr::movingDeferredTaskEligible(false,false,false,true,false) &&
        !pnr::movingDeferredTaskEligible(false,false,true,false,false),
        "deferred admission bypassed source, placement or cooldown restrictions");
    pnr::RouteDesign::RouteTask task{.from=&s.driver,.to=&sink,.net=&s.net,
        .from_port="out",.to_port="in",.net_name=binding.route_name};
    std::vector<pnr::RouteDesign::RouteTask> active, deferred{task};
    require(active.empty() && deferred.size()==1 && s.net.routes.empty(),
        "deferred regression unexpectedly started with active or installed work");
    const auto &candidate=deferred.back();
    const bool movable=!candidate.to->outline.fixed && !io;
    if(pnr::movingDeferredTaskEligible(false,movable,candidate.to->tile.peer!=nullptr,
                                     candidate.to->outline.fixed,io)) {
      active.push_back(std::move(deferred.back())); deferred.pop_back();
    }
    require(active.size()==1 && deferred.empty(),
        "no movable endpoint hid a deferred fixed/IO task with a proven free wire path");
    require(fpga::routeUnboundNetFromSource(s.net,binding,source,input,{},32768,200) &&
        sink.wires.size()==1 && fpga::isRouteComplete(sink.wires.front()),
        "selected deferred fixed task did not finish its free source-to-input route");
    check_complete_path(f,sink.wires.front(),7);
    require(same(s.driver.coord,from) && same(sink.coord,to) && s.driver.outline.fixed &&
        sink.outline.fixed==!io,"deferred wire recovery changed fixed/IO placement");
    f.state();
    std::cout << "deferred fixed wire io=" << io << " seven_hops=1 active=0->1 complete=1\n";
  }
}

// A retained hole must honor the same explicit recovery budget as an unbound
// connection. The LOCAL relay prevents exact-gap DST traversal from masking
// the capped source-completion defect seen during the fixed-endpoint repair.
void retained_gap_budget_escalation_regression()
{
    const char *key = "SCALEPNR_FREE_SEARCH_STATES";
    const bool present = std::getenv(key) != nullptr;
    const std::string original = present ? std::getenv(key) : "";

    struct Restore
    {
        const char *key;
        bool present;
        std::string value;

        ~Restore()
        {
            if (present)
                setenv(key, value.c_str(), 1);
            else
                unsetenv(key);
        }

    } restore{key, present, original};

        for (int length : {12, 24, 48})
            for (int cap : {4, std::min(16, length - 2)})
                for (bool offer_preemption : {false, true})
                    for (bool connected : {false, true})
                    {
                        setenv(key, std::to_string(cap).c_str(), 1);
                        Fixture f(6, length + 2);
                        auto first = f.edge({1, 2}, {2, 2}, 144, 200, 500, 0);
                        first.owns_landing = true;
                        Wire gap;
                        gap.type = Wire::WIRE_GAP;
                        gap.from = {2, 2};
                        gap.from_node_type = fpga::CB_NODE_DST;
                        gap.from_node = 500;
                        gap.to = {length, 2};
                        gap.to_node_type = fpga::CB_NODE_LOCAL;
                        gap.to_node = 91;
                        auto &route = f.install(
                            917, {f.pin({1, 2}, 144, true), first, gap,
                                  f.pin({length, 2}, 91, false)});
                        f.tile({1, 2}).pin_state.leased_nodes.clearBit(144);
                        auto &signal = f.signal(917);
                        signal.driver.outline.fixed =
                            signal.sinks.front().outline.fixed = true;
                        for (int x = 2; x < length; ++x)
                            f.edge({x, 2}, {x + 1, 2}, 500, 200, 500);
                        const int middle = length / 2;
                        f.tile({middle, 2})
                            .cb_type->dst_src[500]
                            .nodes.clearBit(200);
                        f.arc({middle, 2, fpga::CB_NODE_DST, 500},
                              {middle, 2, fpga::CB_NODE_LOCAL, 180});
                        f.arc({middle, 2, fpga::CB_NODE_LOCAL, 180},
                              {middle, 2, fpga::CB_NODE_SRC, 200});
                        f.arc({length, 2, fpga::CB_NODE_DST, 500},
                              {length, 2, fpga::CB_NODE_JOINT, 54});
                        f.arc({length, 2, fpga::CB_NODE_JOINT, 54},
                              {length, 2, fpga::CB_NODE_JOINT, 39});
                        f.arc({length, 2, fpga::CB_NODE_JOINT, 39},
                              {length, 2, fpga::CB_NODE_LOCAL, 91});
                        // Every occupied alternative belongs to a real
                        // independently routed signal.
                        Route other{
                            f.pin({length, 4}, 3990, true),
                            f.edge({length, 4}, {length, 2}, 3990, 3990, 501,
                                   0),
                            f.edge({length, 2}, {length, 1}, 501, 3990, 3990)};
                        f.terminal(other, {length, 1}, 3990, 3990);
                        f.install(918, std::move(other));
                        f.tile({length, 4})
                            .pin_state.leased_nodes.clearBit(3990);
                        f.arc({length, 2, fpga::CB_NODE_DST, 501},
                              {length, 2, fpga::CB_NODE_JOINT, 39});
                        if (!connected)
                            f.tile({length, 2})
                                .cb_type->joint_local[39]
                                .nodes.clearBit(91);
                        f.rebuild();
                        f.device.rebuildIncomingDstMasks();
                        const auto before = f.state();
                        fpga::RepairGroundingPreemption preempt;
                        if (offer_preemption)
                            preempt = [](auto &, int, const auto &, bool commit, auto &)
                            {
                                require(!commit, "free retained repair tried "
                                                 "to preempt a transit");
                                return false;
                            };
                        auto repair =
                            [&](size_t budget,
                                const std::function<bool()> &cancel = {})
                        {
                            return fpga::repairNetRouteGaps(signal.net, 0, cancel,
                                                            budget, 100, {}, preempt);
                        };
                        RepairDecisionTrace trace;
                        // Respect the caller's small bound and preserve every
                        // retained lease on failure.
                        require(!repair(cap) && f.state() == before,
                                "small retained budget changed ownership");
                        // A cancelled recovery must not use the later
                        // larger-budget attempt.
                        require(!repair(4096, [] { return true; }) &&
                                    f.state() == before,
                                "cancelled retained repair mutated state");
                        // The disconnected control has its own fabric:
                        // persistent deadends from that search must not be
                        // erased before the connected positive control.
                        if (!connected)
                        {
                            require(!repair(4096) &&
                                        f.routingUnchangedWithLearnedDeadends(
                                            before),
                                    "disconnected retained repair changed "
                                    "ownership");
                            continue;
                        }

                        std::ostringstream witness;
                        // Independently establish that the same retained route
                        // and leases admit a free completion.
                        require(fpga::auditRouteCompletion(
                                    signal.net, signal.net.routes[0],
                                    route.front(), route.back(), witness, {},
                                    4096, 4096, 100) &&
                                    f.state() == before,
                                "read-only witness failed or mutated leases");
                        std::ostringstream owner_before;
                        fpga::dumpNetRouteHistory(f.signal(918).net,
                                                  owner_before);
                        const bool done = repair(4096);
                        std::printf("retained-budget length=%d cap=%d "
                                    "preemption=%d complete=%d\n",
                                    length, cap, offer_preemption,
                                    done);
                        // A retained binding must not silently repeat the fast
                        // cap at the larger caller budget.
                        require(done, "BUG: retained-gap completion never uses "
                                      "the caller's full recovery budget");
                        const auto decisions = trace.read();
                        // Verify that the initial fast miss was followed by an
                        // explicit-budget success.
                        require(decisions.find("limit=" + std::to_string(cap) +
                                               " reached=0") !=
                                    std::string::npos,
                                "retained regression did not exercise the fast "
                                "cap");
                        if (!offer_preemption)
                            require(decisions.find("limit=4096 reached=1") !=
                                        std::string::npos,
                                    "retained completion did not honor the "
                                    "explicit caller budget");
                        check_complete_path(f, route, length - 1);
                        require(
                            signal.driver.outline.fixed &&
                                signal.sinks.front().outline.fixed,
                            "wire-only completion changed fixed placements");
                        std::ostringstream owner_after;
                        fpga::dumpNetRouteHistory(f.signal(918).net,
                                                  owner_after);
                        require(owner_before.str() == owner_after.str(),
                                "retained repair damaged foreign ownership");
                        f.state(); // Audit every committed node against its
                                   // real owner.
                        require(fpga::unrouteNet(signal.net),
                                "retained repair could not be unrouted");
                        f.state(); // Teardown must preserve foreign leases and
                                   // clear private leases.
                    }

}

// A 50K failure exhausted the fast 65536-label cap on EVERY retry even when
// the caller allowed 524288 labels. A read-only probe found a free 96-node
// completion at 411120 labels, with clean ownership at both endpoints.
// Scale that mismatch down: a shared trunk, a free corridor longer than the
// fast cap, and an independently owned alternate destination entry.
void source_free_budget_escalation_regression()
{
    const char *key = "SCALEPNR_FREE_SEARCH_STATES";
    const bool present = std::getenv(key) != nullptr;
    const std::string original = present ? std::getenv(key) : "";

    struct Restore
    {
        const char *key;
        bool present;
        std::string value;

        ~Restore()
        {
            if (present)
                setenv(key, value.c_str(), 1);
            else
                unsetenv(key);
        }

    } restore{key, present, original};

    for (int length : {8, 24, 48})
        for (int cap : {4, 16})
            for (bool offer_preemption : {false, true})
                for (bool disconnected : {false, true})
                {
                    setenv(key, std::to_string(cap).c_str(), 1);
                    Fixture f(6, length + 2);
                    Route seed{f.pin({1, 2}, 144, true),
                               f.edge({1, 2}, {2, 2}, 144, 200, 500, 0),
                               f.edge({2, 2}, {2, 3}, 500, 201, 501)};
                    f.terminal(seed, {2, 3}, 501, 90);
                    f.install(715, std::move(seed));
                    f.tile({1, 2}).pin_state.leased_nodes.clearBit(144);
                    for (int x = 2; x < length; ++x)
                        f.edge({x, 2}, {x + 1, 2}, 500, 200, 500);
                    // The recorded free witness crosses an internal LOCAL and
                    // three JOINTs.
                    const int middle = length / 2;
                    f.tile({middle, 2})
                        .cb_type->dst_src[500]
                        .nodes.clearBit(200);
                    f.arc({middle, 2, fpga::CB_NODE_DST, 500},
                          {middle, 2, fpga::CB_NODE_LOCAL, 180});
                    f.arc({middle, 2, fpga::CB_NODE_LOCAL, 180},
                          {middle, 2, fpga::CB_NODE_SRC, 200});
                    f.arc({length, 2, fpga::CB_NODE_DST, 500},
                          {length, 2, fpga::CB_NODE_JOINT, 54});
                    f.arc({length, 2, fpga::CB_NODE_JOINT, 54},
                          {length, 2, fpga::CB_NODE_JOINT, 39});
                    f.arc({length, 2, fpga::CB_NODE_JOINT, 39},
                          {length, 2, fpga::CB_NODE_JOINT, 19});
                    f.arc({length, 2, fpga::CB_NODE_JOINT, 19},
                          {length, 2, fpga::CB_NODE_LOCAL, 91});
                    Route victim{
                        f.pin({length, 4}, 3990, true),
                        f.edge({length, 4}, {length, 2}, 3990, 3990, 501, 0),
                        f.edge({length, 2}, {length, 1}, 501, 3990, 3990)};
                    f.terminal(victim, {length, 1}, 3990, 3990);
                    f.install(716, std::move(victim));
                    f.tile({length, 4}).pin_state.leased_nodes.clearBit(3990);
                    f.arc({length, 2, fpga::CB_NODE_DST, 501},
                          {length, 2, fpga::CB_NODE_JOINT, 19});
                    auto &s = f.signal(715);
                    s.sinks.emplace_back();
                    s.sink_cells.emplace_back();
                    auto &sink = s.sinks.back();
                    s.sink_cells.back().name = "receiver_715";
                    s.sink_cells.back().type = "logic_731";
                    sink.cell_ref.set(&s.sink_cells.back());
                    sink.tile.set(
                        &f.device.tile_grid[2 * f.device.size_width + length]);
                    rtl::NetRouteBinding binding;
                    binding.from = &s.driver;
                    binding.to = &sink;
                    binding.from_port = "out";
                    binding.to_port = "in";
                    binding.route_name = "branch_715_extra";
                    const auto from = f.pin({1, 2}, 144, true),
                               to = f.pin({length, 2}, 91, false);
                    f.rebuild();
                    f.device.rebuildIncomingDstMasks();
                    const auto before = f.state();
                    // The caller's actual bound is never exceeded, and failure
                    // leases nothing.
                    require(!fpga::routeUnboundNetFromSource(
                                s.net, binding, from, to, {}, cap, 100) &&
                                f.routingUnchangedWithLearnedDeadends(before) &&
                                sink.wires.empty(),
                            "small caller budget changed routing");
                    const auto after_limited = f.state();
                    // Cancellation must also stop the last-chance free retry
                    // without mutation.
                    require(!fpga::routeUnboundNetFromSource(
                                s.net, binding, from, to, [] { return true; },
                                4096, 100) &&
                                f.state() == after_limited,
                            "cancelled escalation changed routing");
                    if (disconnected)
                    {
                        f.tile({length, 2})
                            .cb_type->joint_local[19]
                            .nodes.clearBit(91);
                        f.rebuild();
                        // Keep this topology and its proved deadends in an
                        // independent fixture.
                        require(
                            !fpga::routeUnboundNetFromSource(
                                s.net, binding, from, to, {}, 4096, 100) &&
                                f.routingUnchangedWithLearnedDeadends(before),
                            "disconnected escalation changed routing");
                        continue;
                    }

                    std::ostringstream owner_before;
                    fpga::dumpNetRouteHistory(f.signal(716).net, owner_before);
                    RepairDecisionTrace trace;
                    fpga::RepairGroundingPreemption preempt;
                    if (offer_preemption)
                        preempt = [](auto &, int, const auto &, bool commit, auto &)
                        {
                            // A declined preview never authorizes changing this
                            // real transit owner.
                            require(!commit, "free-only escalation tried to "
                                             "commit a transit cut");
                            return false;
                        };

                    const bool done = fpga::routeUnboundNetFromSource(
                        s.net, binding, from, to, {}, 4096, 100, preempt);
                    std::printf("free-budget escalation length=%d cap=%d "
                                "preemption=%d complete=%d\n",
                                length, cap, offer_preemption, done);
                    // The larger explicit request must not silently repeat the
                    // small cap forever.
                    require(done, "BUG: fast free-search cap hides a free path "
                                  "within the caller's larger budget");
                    check_complete_path(f, sink.wires.front(), length - 1);
                    require(
                        fpga::isRouteComplete(s.sinks.front().wires.front()),
                        "escalation damaged the trunk");
                    std::ostringstream owner_after;
                    fpga::dumpNetRouteHistory(f.signal(716).net, owner_after);
                    require(owner_before.str() == owner_after.str(),
                            "free escalation changed the transit owner");
                    f.state(); // Every installed busy node must still have its
                               // real route owner.
                    const auto decisions = trace.read();
                    require(decisions.find("limit=" + std::to_string(cap) +
                                           " reached=0") != std::string::npos,
                            "regression did not exercise the initial capped "
                            "failure");
                    // Existing completion searches can already solve a short
                    // free corridor when offered a cut callback. Preserve that
                    // success; without the callback only the new final
                    // free-only retry can honor the caller's larger budget.
                    if (!offer_preemption)
                        require(decisions.find("limit=4096 reached=1") !=
                                    std::string::npos,
                                "free-only regression did not exercise "
                                "full-budget completion");
                    require(fpga::unrouteNet(s.net),
                            "cannot tear down the repaired signal");
                    f.state(); // Shared trunk/branch cleanup must not leak or
                               // clear foreign leases.
                }

}

// Check that a larger free search finds an approach to the occupied Grounding DST.
// Used by fpga.source_grounding_budget_escalation.
void source_grounding_budget_escalation_regression() {
  const char *key="SCALEPNR_FREE_SEARCH_STATES";
  const bool present=std::getenv(key)!=nullptr;
  const std::string original=present?std::getenv(key):"";
  struct Restore {
    const char *key; bool present; std::string value;
    ~Restore() { if(present) setenv(key,value.c_str(),1); else unsetenv(key); }
  } restore{key,present,original};
  // At this budget the free frontier reaches Grounding; the separate Takeoff
  // fallback does not reach the same witness before its own limit.
  constexpr size_t budget=64;
  // Long synthetic jumps use representative offsets within the angle range.
  constexpr int east = fpga::jumpIndexForDelta(1, 0, 0);
  constexpr int south = fpga::jumpIndexForDelta(0, 1, 0);
  constexpr int detour_south = fpga::jumpIndexForDelta(0, 7, 0);
  constexpr int detour_east = fpga::jumpIndexForDelta(7, -1, 0);
  constexpr int north_two = fpga::jumpIndexForDelta(0, -2, 0);
  constexpr int north_four = fpga::jumpIndexForDelta(0, -4, 0);
  constexpr int north_one = fpga::jumpIndexForDelta(0, -1, 0);
  for(int cap:{4,8}) for(bool allow_cut:{false,true}) {
    setenv(key,std::to_string(cap).c_str(),1);
    Fixture f(16,44);
    Route seed{f.pin({1,2},144,true),f.edge({1,2},{2,2},144,east,500,0),
        f.edge({2,2},{2,3},500,south,501)};
    f.terminal(seed,{2,3},501,90);
    f.install(717,std::move(seed));
    f.tile({1,2}).pin_state.leased_nodes.clearBit(144);
    // The productive free detour initially moves away, then jumps close to
    // the sink. The fast cap cannot reach it; the explicit budget can.
    f.edge({2,2},{2,12},500,detour_south,500);
    f.edge({2,12},{40,4},500,detour_east,500);
    f.edge({40,4},{40,2},500,north_two,500);
    f.arc({40,2,fpga::CB_NODE_DST,500},{40,2,fpga::CB_NODE_JOINT,24});
    f.arc({40,2,fpga::CB_NODE_JOINT,24},{40,2,fpga::CB_NODE_LOCAL,91});
    // Eighteen sibling JOINTs outlast the quick 4/8-state probes. Each
    // approaches the same SRC without repair writing persistent marks.
    f.edge({2,2},{3,2},500,east,500);
    f.arc({3,2,fpga::CB_NODE_DST,500},{3,2,fpga::CB_NODE_JOINT,0});
    for(int j=0;j<12;++j)
      f.arc({3,2,fpga::CB_NODE_JOINT,j},{3,2,fpga::CB_NODE_JOINT,j+1});
    for(int j=20;j<38;++j) {
      f.arc({3,2,fpga::CB_NODE_JOINT,12},{3,2,fpga::CB_NODE_JOINT,j});
      f.arc({3,2,fpga::CB_NODE_JOINT,j},{3,2,fpga::CB_NODE_SRC,east});
    }
    f.arc({3,2,fpga::CB_NODE_SRC,east},{4,2,fpga::CB_NODE_DST,502});
    Route victim{f.pin({40,8},3990,true),f.edge({40,8},{40,6},3990,north_two,3990,0),
        f.edge({40,6},{40,2},3990,north_four,500),
        f.edge({40,2},{40,1},500,north_one,3990)};
    f.terminal(victim,{40,1},3990,3990);
    f.install(718,std::move(victim));
    f.tile({40,8}).pin_state.leased_nodes.clearBit(3990);
    auto &s=f.signal(717);
    s.sinks.emplace_back(); s.sink_cells.emplace_back();
    auto &sink=s.sinks.back();
    s.sink_cells.back().name="receiver_717"; s.sink_cells.back().type="logic_731";
    sink.cell_ref.set(&s.sink_cells.back());
    sink.tile.set(&f.device.tile_grid[2*f.device.size_width+40]);
    rtl::NetRouteBinding binding;
    binding.from=&s.driver; binding.to=&sink;
    binding.from_port="out"; binding.to_port="in"; binding.route_name="branch_717_extra";
    const auto from=f.pin({1,2},144,true), to=f.pin({40,2},91,false);
    f.rebuild(); f.device.rebuildIncomingDstMasks();
    const auto before=f.state();
    int commits=0;
    auto preempt=[&](fpga::Tile &grounding_tile, int,
                       const pnr::GroundingTerminalPath &entry, bool commit,
                       std::vector<fpga::RouteCutNode> &released)
    {
      const auto cuts = pnr::groundingTerminalCuts(grounding_tile, entry);
      if(!allow_cut || cuts.size()!=1 || !same(cuts.front().tile,{40,2}) ||
          cuts.front().type!=fpga::CB_NODE_DST || cuts.front().node!=500) return false;
      const auto victims=fpga::findNetRouteCutVictims(cuts);
      // Only the real transit owner at the final input is an eligible victim.
      if(victims.empty()) return false;
      for(const auto &v:victims)
        require(v.net==&f.signal(718).net,"grounding selected a different signal");
      released=fpga::previewNetRouteCuts(victims,cuts,true);
      if(!commit) return !released.empty();
      ++commits;
      return fpga::unrouteNetRoutesFromNodes(victims,cuts,true);
    };
    auto run=[&](const std::function<bool()> &cancel,size_t limit) {
      return fpga::routeUnboundNetFromSource(s.net,binding,from,to,cancel,limit,100,preempt);
    };
    // Cancellation and the small explicit bound must leave every owner intact;
    // source repair must not write either persistent deadend mask.
    require(!run([]{return true;},budget)
        && f.routingUnchangedWithLearnedDeadends(before) && !commits,
        "cancelled grounding escalation mutated routing");
    require(!run({},cap)
        && f.routingUnchangedWithLearnedDeadends(before) && !commits,
        "small-budget grounding escalation mutated routing");
    RepairDecisionTrace trace;
    const bool done=run({},budget);
    std::cout << "grounding-budget escalation cap=" << cap << " budget=" << budget
        << " allow_cut=" << allow_cut << " complete=" << done << '\n' << trace.read();
    require(!f.tile({3,2}).cb.src_deadend.nodes.testBit(east),
        "source repair wrote a mark for its exhausted side corridor");
    require(!f.tile({1,2}).cb.src_deadend.nodes.testBit(east) &&
            !f.tile({40,4}).cb.src_deadend.nodes.testBit(north_two),
        "usable source prefix was marked as a deadend");
    // Reaching a free prefix is useful even when the last DST requires a cut.
    require(done==allow_cut,"BUG: expanded free frontier discarded its legal grounding completion");
    require(commits==int(allow_cut),"grounding escalation committed the wrong number of cuts");
    if(done) {
      check_complete_path(f,sink.wires.front(),4);
      // The shared original trunk stays complete; every remaining bit has an owner.
      require(fpga::isRouteComplete(s.sinks.front().wires.front()),"grounding damaged original trunk");
      f.state();
      require(fpga::unrouteNet(s.net),"cannot remove grounded signal");
      f.state(); // Cleanup cannot leave unowned leases or erase the transit prefix.
    } else {
      require(sink.wires.empty() && f.routingUnchangedWithLearnedDeadends(before),
          "declined grounding changed leases");
    }
  }
}

// Replay the free unbound frontier captured near a routing deadline.
// The test uses explicit label budgets and a registered foreign owner.
void unbound_deadline_frontier_regression()
{
    Fixture f(208, 144);
    f.device.cb_types.reserve(4096);
    f.loadFrontier("unbound_deadline_frontier.txt", 81225);
    const Wire from = f.pin({82, 115}, 146, true);
    const Wire to = f.pin({71, 48}, 81, false);
    auto &s = f.signal(713);
    s.driver.tile.set(&f.device.tile_grid[from.from.y * 144 + from.from.x]);
    s.sinks.emplace_back();
    s.sink_cells.emplace_back();
    auto &sink = s.sinks.back();
    s.sink_cells.back().name = "receiver_713";
    s.sink_cells.back().type = "logic_731";
    sink.cell_ref.set(&s.sink_cells.back());
    sink.tile.set(&f.device.tile_grid[to.from.y * 144 + to.from.x]);
    rtl::NetRouteBinding endpoints;
    endpoints.from = &s.driver;
    endpoints.to = &sink;
    endpoints.from_port = "out";
    endpoints.to_port = "in";
    endpoints.route_name = "branch_713";

    // A busy destination alternative must stay leased to its original route.
    const Coord owner_source{to.from.x, to.from.y + 1};
    Route occupied{f.pin(owner_source, 3990, true),
                   f.edge(owner_source, to.from, 3990, 3990, 3811, 0)};
    f.terminal(occupied, to.from, 3811, 3990);
    f.install(714, std::move(occupied));
    auto owner_state = [&]
    {
        std::ostringstream out;
        fpga::dumpNetRouteHistory(f.signal(714).net, out);
        return out.str();
    };
    const auto original = owner_state();
    f.tile(owner_source).pin_state.leased_nodes.clearBit(3990);
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    const auto before = f.state();

    // Cancellation cannot manufacture a binding or leave a partial lease.
    require(!fpga::routeUnboundNetFromSource(
                s.net, endpoints, from, to, [] { return true; },
                fpga::UNBOUND_ROUTE_STATE_BUDGETS.back()),
            "cancelled completion succeeded");
    require(f.state() == before && sink.wires.empty(),
            "cancelled completion mutated state");
    RepairDecisionTrace trace;
    auto attempt = [&](size_t budget)
    {
        if (fpga::routeUnboundNetFromSource(s.net, endpoints, from, to, {},
                                          budget))
            return true;
        // Failed attempts retain routes and leases, and keep learned deadends.
        require(f.routingUnchangedWithLearnedDeadends(before) &&
                    sink.wires.empty(),
                "bounded failure leaked a partial route");
        return false;
    };

    bool done = std::any_of(fpga::UNBOUND_ROUTE_STATE_BUDGETS.begin(),
                            fpga::UNBOUND_ROUTE_STATE_BUDGETS.end(), attempt);
    constexpr size_t deadline_fixture_states = 2 * 1024 * 1024;
    if (!done)
        done = attempt(deadline_fixture_states);

    std::cout << trace.read();
    require(
        done,
        "fixture budget exhausted before the recorded free completion");
    // The committed route must reach the requested pin, with no gaps or cuts.
    require(s.net.routes.size() == 1 && sink.wires.size() == 1 &&
                fpga::isRouteComplete(sink.wires.front()),
            "completion did not create one full binding");
    const auto &route = sink.wires.front();
    require(same(route.front().from, from.from) &&
                route.front().local == from.local &&
                same(route.back().from, to.from) &&
                route.back().local == to.local,
            "completion moved endpoints");
    require(owner_state() == original,
            "free completion changed the foreign destination owner");
    f.state();
    // Teardown must release only the requester; the foreign route survives.
    require(fpga::unrouteNetRoute(s.net, 0),
            "cannot unroute completed request");
    f.state();
    require(f.tile(to.from).cb.dst_busy.nodes.testBit(3811),
            "unroute released a foreign destination");
    require(fpga::unrouteNetRoute(f.signal(714).net, 0),
            "cannot remove fixture owner");
    f.state();
}

// Scaling regression for the next Example 1 stop (Fanouts deadline). Samples
// repeatedly found exact-gap repair scanning every Tile-registered route's
// fragments for busy SRCs that have no reusable same-source incoming arc.
// Keep its (50,34)/DST256 -> (54,42)/DST544 gap, but reduce the unrelated
// fabric to 32 real transit owners crossing 16 search Tiles. No naked busy
// bits or vendor node names. Assert expensive-query counts, not wall time.
// The second case requires genuine same-source reuse and its owner checks.

// Fanouts' expensive tail repeatedly filled the exact-gap state table, then
// scanned every remaining queued state's outgoing wires/owners even though
// no new label could fit. The captured stage made 19 million such capacity
// rejections. This abstract fan-in fills 64 labels at the first expansion;
// its 63 queued arrivals each expose 128 more exits. Keep those real free
// arcs: failure must preserve route ownership, and queued completion must
// succeed at saturation, including a two-JOINT terminal Grounding.
// Called by the grounding_preemption executable's gap_saturated_frontier mode.
void gap_saturated_frontier_regression()
{
    struct ProfileScope
    {
        bool had = std::getenv("SCALEPNR_PROFILE_REPAIR") != nullptr;
        std::string old = had ? std::getenv("SCALEPNR_PROFILE_REPAIR") : "";

        ProfileScope()
        {
            setenv("SCALEPNR_PROFILE_REPAIR", "1", 1);
        }

        ~ProfileScope()
        {
            if (had)
                setenv("SCALEPNR_PROFILE_REPAIR", old.c_str(), 1);
            else
                unsetenv("SCALEPNR_PROFILE_REPAIR");
        }

    } profile;

    for (int mode = 0; mode < 4; ++mode)
    {
        Fixture f(8, 8);
        const Coord target = mode ? Coord{2, 0} : Coord{7, 7};
        // Put the terminal at the fourth direct departure in Repair's angle order.
        for (int n = 0; n < 256; ++n)
            f.edge({1, 0}, {2, 0}, 102, 1000 + n, 1000 + n);
        f.rebuild();
        std::array<int, 4> first{};
        size_t ordered = 0;
        pnr::fastSearch(f.tile({1, 0}), 102, {}, [&](pnr::CrossbarExit exit)
        {
            first[ordered++] = exit.src;
            return ordered == first.size();
        }, -1, false, target - Coord{1, 0}, [] { return false; }, pnr::CrossbarTransit::direct);
        require(ordered == first.size(), "fixture has fewer than four direct exits");

        const int terminal_dst = first.back();
        Route r{f.pin({0, 0}, 100, true),
                f.edge({0, 0}, {1, 0}, 100, 101, 102, 0)};
        r.back().owns_landing = true;
        Wire gap;
        gap.type = Wire::WIRE_GAP;
        gap.from = {1, 0};
        gap.from_node_type = fpga::CB_NODE_DST;
        gap.from_node = 102;
        gap.to = target;
        gap.to_node_type = mode >= 2 ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
        gap.to_node = mode >= 2 ? 90 : terminal_dst;
        r.push_back(gap);
        if (mode >= 2)
            r.push_back(f.pin(target, 90, false));
        else
            f.terminal(r, target, terminal_dst, 90);
        auto &route = f.install(9701, std::move(r));
        // Three failed subtrees use 21 + 20 + 21 labels; with the root,
        // the next arrival is label 64 and must complete at the exact cap.
        for (int n = 0; n < 256; ++n)
        {
            const auto position =
                std::find(first.begin(), first.end(), 1000 + n);
            const int rank = position - first.begin();
            const int exits =
                mode == 1 || mode == 2 ? (rank == 1 ? 19 : 20) : 128;
            for (int j = 0; j < exits; ++j)
                f.edge({2, 0}, {3, 0}, 1000 + n, 2000 + j, 2000 + j);
        }

        for (int j = 0; j < 128; ++j)
            f.arc({3, 0, fpga::CB_NODE_DST, 2000 + j},
                  {3, 0, fpga::CB_NODE_LOCAL, 3000 + j});

        if (mode >= 2)
        {
            f.arc({2, 0, fpga::CB_NODE_DST, terminal_dst},
                  {2, 0, fpga::CB_NODE_JOINT, 31});
            f.arc({2, 0, fpga::CB_NODE_JOINT, 31},
                  {2, 0, fpga::CB_NODE_JOINT, 32});
            if (mode == 2)
                f.arc({2, 0, fpga::CB_NODE_JOINT, 32},
                      {2, 0, fpga::CB_NODE_LOCAL, 90});
        }

        f.rebuild();
        auto &net = f.signal(9701).net;
        fpga::resetRepairStatistics();
        constexpr size_t label_limit = 64;
        const auto repair = [&] { return fpga::repairNetRouteGaps(net, 0, {}, label_limit, 200); };
        const bool expected = mode == 1 || mode == 2;
        if (expected)
        {
            require(repair() && fpga::isRouteComplete(route),
                    "state saturation skipped a reached Grounding goal");
            check_complete_path(f, route, 2);
        }
        else if (mode == 0)
            checkFailedRetainedGapNormalization(f, net, route, 2, repair, false, true);
        else
        {
            const auto before = f.state();
            require(!repair() && f.routingUnchangedWithLearnedDeadends(before),
                    "invalid terminal Grounding changed the normalized GAP");
        }
        const auto stats = fpga::repairStatistics();
        std::printf(
            "Saturated gap: mode=%d complete=%d labels=%llu edges=%llu "
            "tile_path_steps=%llu\n",
            mode, expected,
            (unsigned long long)stats[fpga::RepairCounter::gap_labels],
            (unsigned long long)stats[fpga::RepairCounter::gap_edges],
            (unsigned long long)stats[fpga::RepairCounter::gap_tile_path_steps]);
        // The distant failure and both successful controls reach the label cap once.
        const auto expected_labels = mode == 3 ? 0 : label_limit;
        require(stats[fpga::RepairCounter::gap_labels] == expected_labels,
                "fixture did not respect the label cap for one search");
        if (mode == 0)
            require(stats[fpga::RepairCounter::gap_limit] == 1,
                    "disconnected GAP did not stop at its first label limit");
        require(stats[fpga::RepairCounter::gap_edges] <= 256,
                "full gap state table still scans queued outgoing edges that "
                "cannot be admitted");
        f.state();
    }

}
// Check exact saturation and preserve normalized Grounding when no terminal path exists.
// Called by grounding_preemption for fpga.gap_saturated_frontier.

// Keep the parent DST's owner proof while exploring two blocked children.
// Called by busy_src_eligibility_work_regression().
static void gapFrameOwnerProofRegression()
{
    using namespace fpga;
    Fixture fixture(6, 6);
    GapCostProfile profile;
    const Coord source{0, 2}, start{1, 2}, child{2, 2}, another_child{2, 1}, finish{4, 2};
    auto prefix = fixture.edge(source, start, 50, 50, 52, 0);
    prefix.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = CB_NODE_DST;
    gap.to_node_type = CB_NODE_LOCAL;
    gap.from_node = 52;
    gap.to_node = 80;
    Route requester{fixture.pin(source, 50, true), prefix, gap, fixture.pin(finish, 80, false)};
    fixture.tile(finish).cb_type->dst_local[72].nodes.setBit(80);
    auto &route = fixture.install(9786, std::move(requester));

    Route sibling{fixture.pin(source, 50, true), prefix,
                  fixture.edge(start, child, 52, 100, 60)};
    sibling[0].shared = sibling[1].shared = true;
    fixture.terminal(sibling, child, 60, 81);
    fixture.install(9786, std::move(sibling));
    Route another_sibling{fixture.pin(source, 50, true), prefix,
                          fixture.edge(start, another_child, 52, 103, 63)};
    another_sibling[0].shared = another_sibling[1].shared = true;
    fixture.terminal(another_sibling, another_child, 63, 84);
    fixture.install(9786, std::move(another_sibling));

    Route root_owner{fixture.pin(start, 90, true),
                     fixture.edge(start, {1, 3}, 90, 101, 61, 0)};
    fixture.terminal(root_owner, {1, 3}, 61, 82);
    fixture.install(9787, std::move(root_owner));
    fixture.arc({1, 2, CB_NODE_DST, 52}, {1, 2, CB_NODE_SRC, 101});
    Route child_owner{fixture.pin(child, 91, true),
                      fixture.edge(child, {2, 3}, 91, 102, 62, 0)};
    fixture.terminal(child_owner, {2, 3}, 62, 83);
    fixture.install(9788, std::move(child_owner));
    fixture.arc({2, 2, CB_NODE_DST, 60}, {2, 2, CB_NODE_SRC, 102});
    Route other_owner{fixture.pin(another_child, 92, true),
                      fixture.edge(another_child, {3, 1}, 92, 104, 64, 0)};
    fixture.terminal(other_owner, {3, 1}, 64, 85);
    fixture.install(9789, std::move(other_owner));
    fixture.arc({2, 1, CB_NODE_DST, 63}, {2, 1, CB_NODE_SRC, 104});
    fixture.rebuild();
    fixture.device.rebuildIncomingDstMasks();

    const auto *exits = pnr::CrossbarTraversal::srcNodes(
        *fixture.tile(start).cb_type, CB_NODE_DST, 52);
    require(exits && exits->size() == 3 && exits->front() == 100 && exits->back() == 103,
            "both shared departures and the foreign SRC must be available in the parent topology");
    const auto before = fixture.state();
    const size_t expected_visits = fixture.tile(start).routed_bindings.size() +
                                   fixture.tile(child).routed_bindings.size() +
                                   fixture.tile(another_child).routed_bindings.size();
    resetRepairStatistics();
    require(!repairNetRouteGaps(fixture.signal(9786).net, 0, {}, 32, 5) &&
                hasRouteGaps(route) && fixture.routingUnchangedWithLearnedDeadends(before),
            "the closed branches changed the GAP or its lease owners");
    const auto stats = repairStatistics();
    require(stats[RepairCounter::gap_expanded] == 3 &&
                stats[RepairCounter::shared_edge_checks] == 2 &&
                stats[RepairCounter::shared_binding_visits] == expected_visits,
            std::format("GAP owner proof: {} expansions, {} edge checks, {} owner visits (expected {})",
                        stats[RepairCounter::gap_expanded], stats[RepairCounter::shared_edge_checks],
                        stats[RepairCounter::shared_binding_visits], expected_visits).c_str());
    fixture.state();
    resetRepairStatistics();
}
// Verify both blocked children reuse the parent GAP frame's ownership proof.
// Called by busy_src_eligibility_work_regression().
// The two child branches must be searched independently to count their owner scans.
// Measure busy-SRC eligibility and owner scans at exact GAP boundaries and arrivals.
// Called by the busy_src_work mode in grounding_preemption().
void busy_src_eligibility_work_regression(bool reproduce)
{
    if (!reproduce)
        gapFrameOwnerProofRegression();
    using C = fpga::RepairCounter;

    for (int scale = 0; scale < 3; ++scale)
        for (int mode = 0; mode < 4; ++mode)
        {
            GapCostProfile profile;
            const int arrivals = 8 << scale, exits = 32 << scale;
            const bool shared = mode >= 2, alias = mode == 3;
            const bool expected_complete = mode != 1;
            Fixture f(4, 6);
            f.node_pattern = std::format("busy_s{}_m{}", scale, mode);
            const Coord source{0, 1}, start{1, 1}, hub{2, 1}, out{3, 1},
                finish{4, 1};
            constexpr int requester = 9703;
            auto prefix = f.edge(source, start, 50, 50, 500, 0);
            prefix.owns_landing = true;
            Wire hole;
            hole.type = Wire::WIRE_GAP;
            hole.from = start;
            hole.to = finish;
            hole.from_node_type = fpga::CB_NODE_DST;
            hole.to_node_type = fpga::CB_NODE_LOCAL;
            hole.from_node = 500;
            hole.to_node = 80;
            Route request{f.pin(source, 50, true), prefix, hole, f.pin(finish, 80, false)};
            f.tile(finish).cb_type->dst_local[700].nodes.setBit(80);
            f.name(finish, fpga::CB_NODE_DST, 700);
            auto &route = f.install(requester, std::move(request));
            // Give the shared branch one specific incoming DST. Reusing its
            // SRC from a different arrival must fail, whatever the loaded
            // equal-angle ordering of the incoming branches.
            for (int n = 0; n < arrivals; ++n)
            {
                const int dst = 600 + ((n + 1) % arrivals);
                f.edge(start, hub, 500, 200 + n, dst);
                for (int lane = 0; lane < exits; ++lane)
                    f.arc({hub.x, hub.y, fpga::CB_NODE_DST, dst},
                          {hub.x, hub.y, fpga::CB_NODE_SRC, 1000 + lane});
                if (mode == 0)
                    f.edge(hub, finish, dst, 3000, 700);
            }

            auto install_foreign = [&](int id, int node, Coord origin)
            {
                Route owner{f.pin(origin, node, true),
                            f.edge(origin, hub, node, node, node, 0),
                            f.edge(hub, out, node, node, node)};
                f.terminal(owner, out, node, node);
                f.install(id, std::move(owner));
            };
            const int shared_src = 1000 + exits - 1;
            for (int lane = 0; lane < exits; ++lane)
            {
                if (!shared || lane != exits - 1)
                    install_foreign(10000 + lane, 1000 + lane, {2, 0});
                // These real owner bindings do not own any SRC tested by the
                // requester.
                install_foreign(20000 + lane, 2000 + lane, {2, 2});
            }

            Route *sibling = nullptr;
            if (shared)
            {
                Route branch{f.pin(source, 50, true), prefix,
                             f.edge(start, hub, 500, 200 + arrivals - 1, 600),
                             f.edge(hub, out, 600, shared_src, shared_src)};
                branch[0].shared = branch[1].shared = true;
                f.terminal(branch, out, shared_src, 3500);
                sibling =
                    &f.install(alias ? 9704 : requester, std::move(branch));
                if (alias)
                {
                    f.signal(9704).net.routes.front().from =
                        &f.signal(requester).driver;
                    f.signal(9704).net.invalidateRouteLookup();
                }

                f.edge(out, finish, shared_src, 3001, 700);
            }

            f.rebuild();
            f.device.rebuildIncomingDstMasks();
            require(f.tile(hub).routed_bindings_authoritative &&
                        f.tile(hub).routed_bindings.size() == size_t(2 * exits),
                    "busy-SRC fixture lost its authoritative real-owner "
                    "population");
            for (int lane = 0; lane < exits; ++lane)
            {
                const auto *name = f.tile(hub).cb_type->nodeName(
                    fpga::CB_NODE_SRC, 1000 + lane);
                require(name && name->starts_with(f.node_pattern),
                        "busy SRC lacks its patterned node name");
            }

            auto route_signature = [](const Route &wires)
            {
                std::ostringstream out;
                for (const auto &w : wires)
                    out << w.type << ':' << w.from.x << ',' << w.from.y << ':'
                        << w.to.x << ',' << w.to.y << ':' << w.local << ':'
                        << w.jump << ':' << w.dst << ':' << w.joint << ':'
                        << w.joint2 << ':' << w.pos << ':' << w.shared << ':'
                        << w.owns_dst << ':' << w.owns_landing << '\n';
                return out.str();
            };
            auto other_history = [&]
            {
                std::ostringstream history;
                for (const auto &[id, signal] : f.signals)
                    if (id != requester)
                        fpga::dumpNetRouteHistory(signal->net, history);
                return history.str();
            };
            const auto before = f.state();
            const auto owners_before = other_history();
            const auto sibling_before =
                sibling ? route_signature(*sibling) : std::string{};
            fpga::resetRepairStatistics();
            require(!fpga::repairNetRouteGaps(
                        f.signal(requester).net, 0, [] { return true; }, 4096,
                        100) &&
                        fpga::repairStatistics()[C::shared_binding_visits] ==
                            0 &&
                        f.state() == before,
                    "cancelled busy-SRC search scanned bindings or modified "
                    "real owners");
            const uint64_t expected_visits = shared
                ? f.tile(start).routed_bindings.size() + f.tile(hub).routed_bindings.size()
                : 0;
            fpga::resetRepairStatistics();
            const bool complete = fpga::repairNetRouteGaps(
                f.signal(requester).net, 0, {}, 4096, 100);
            const auto stats = fpga::repairStatistics();
            require(complete == expected_complete,
                    "busy-SRC search changed routing feasibility");
            // Exact ownership keeps the retained branch eligible. Its root
            // departure and hub departure are the two occupied SRCs visited.
            // An unowned arrival never scans the hub bindings for foreign SRCs.
            const uint64_t expected_checks = shared ? 2 : 0;
            const uint64_t expected_expansions = shared ? 4 : mode == 0 ? 3 : arrivals + 1;
            require(stats[C::shared_edge_checks] == expected_checks &&
                        stats[C::gap_expanded] == expected_expansions &&
                        stats[C::gap_limit] == 0 && stats[C::gap_busy_src] == 0,
                    "GAP Repair skipped a live arrival or inspected a masked foreign SRC");
            require(
                other_history() == owners_before &&
                    (!sibling || route_signature(*sibling) == sibling_before),
                "busy-SRC search damaged a foreign transit or retained shared "
                "branch");
            if (complete)
            {
                check_complete_path(f, route, shared ? 4 : 3);
                if (shared)
                    require(std::any_of(route.begin(), route.end(),
                                        [&](const Wire &w)
                                        {
                                            return w.type ==
                                                       Wire::WIRE_CROSSBAR &&
                                                   same(w.from, hub) &&
                                                   w.jump == shared_src &&
                                                   w.local == 600 && !w.shared;
                                        }),
                            "gap repair did not own the reused exit at its "
                            "correct incoming DST");
            }

            else
                require(
                    f.routingUnchangedWithLearnedDeadends(before),
                    "failed busy-SRC search changed leases or registrations");
            f.state();
            std::printf("BUSY_SRC_WORK arrivals=%d exits=%d owners=%d mode=%d "
                        "complete=%d "
                        "checks=%llu binding_visits=%llu source_checks=%llu "
                        "fragment_checks=%llu expected_binding_visits=%llu\n",
                        arrivals, exits, 2 * exits, mode, complete,
                        (unsigned long long)stats[C::shared_edge_checks],
                        (unsigned long long)stats[C::shared_binding_visits],
                        (unsigned long long)stats[C::shared_source_checks],
                        (unsigned long long)stats[C::shared_fragment_checks],
                        (unsigned long long)expected_visits);
            if (reproduce)
                require(stats[C::shared_binding_visits] >=
                            uint64_t(arrivals) * exits * (2 * exits),
                        "busy-SRC fixture did not reproduce repeated full Tile-binding scans");
            else
                require(stats[C::shared_binding_visits] == expected_visits &&
                            stats[C::shared_source_checks] <= expected_visits &&
                            stats[C::shared_fragment_checks] <= uint64_t(16 * (arrivals + 3)),
                        "GAP Repair repeated binding or fragment inspection");
        }
}
// Measure owner queries and edge coverage across three busy-SRC topologies.
// Called by grounding_preemption in busy_src_work and busy_src_work_reproduce modes.

static void sharedGapWithTwoLandings(int finish_x, bool useful_landing_first)
{
    Fixture f(3, finish_x + 1);
    constexpr int signal_id = 9783;
    const Coord source{0, 1}, start{1, 1}, hub{2, 1}, useful{3, 1}, other{3, 2}, finish{finish_x, 1};
    const auto source_pin = f.pin(source, 50, true);
    auto takeoff = f.edge(source, start, 50, 51, 52, 0);
    takeoff.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 52;
    gap.to_node = 72;
    Route request{source_pin, takeoff, gap};
    f.terminal(request, finish, 72, 80);
    auto &route = f.install(signal_id, std::move(request));

    const auto arrival = f.edge(start, hub, 52, 53, 60);
    const auto departure = f.edge(hub, useful, 60, 61, 62);
    f.arc({hub.x, hub.y, fpga::CB_NODE_SRC, 61},
          {other.x, other.y, fpga::CB_NODE_DST, 64});
    const auto put_donor = [&](Coord landing, int dst)
    {
        Route donor{source_pin, takeoff, arrival, departure};
        donor.back().to = landing;
        donor.back().dst = dst;
        donor[0].shared = donor[1].shared = true;
        f.terminal(donor, landing, dst, 90);
        f.install(signal_id, std::move(donor));
    };
    // Put the useful landing in each registration position independently.
    // Called for each registered donor in sharedGapWithTwoLandings().
    if (useful_landing_first)
    {
        put_donor(useful, 62);
        put_donor(other, 64);
    }
    else
    {
        put_donor(other, 64);
        put_donor(useful, 62);
    }
    f.edge(useful, finish, 62, 63, 72);
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    auto &net = f.signal(signal_id).net;
    require(fpga::findNetOwnersByNode(f.tile(hub), fpga::CB_NODE_SRC, 61).size() == 2,
            "shared departure must have two registered landing proofs");
    f.state();
    require(fpga::repairNetRouteGaps(net, 0, {}, 16, 8),
            "shared departure lost the only landing that reaches the GAP end");
    check_complete_path(f, route, 4);
    require(std::ranges::any_of(route, [&](const Wire &wire)
            { return wire.type == Wire::WIRE_CROSSBAR && wire.from == hub &&
                     wire.jump == 61 && wire.to == useful && wire.dst == 62; }),
            "the bridge used the wrong landing on its shared departure");
    f.state();
}
// Keep both physical landing proofs of a shared SRC regardless of registration order.
// Called by typed_shared_gap_reuse_regression().

// Verify typed same-source reuse and skip an occupied SRC reached through a different DST.
// Called by the grounding_preemption executable's typed_shared_gap_reuse mode.
void typed_shared_gap_reuse_regression() {
  for (int finish_x : {4, 10}) {
    sharedGapWithTwoLandings(finish_x, true);
    sharedGapWithTwoLandings(finish_x, false);
  }
  using C = fpga::RepairCounter;
  using TileMasks = std::array<NodeMask, 5>;
  const Coord source{0, 0}, start{1, 0}, hub{2, 0}, landing{3, 0}, finish{4, 0};
  const std::array<Coord, 5> coords{source, start, hub, landing, finish};
  auto arc = [](Coord from, int from_type, int from_node,
                Coord to, int to_type, int to_node) {
    Wire w;
    w.type = Wire::WIRE_ROUTE_EDGE;
    w.from = from; w.to = to;
    w.from_node_type = static_cast<fpga::CBNodeNameType>(from_type);
    w.from_node = from_node;
    w.to_node_type = static_cast<fpga::CBNodeNameType>(to_type);
    w.to_node = to_node;
    return w;
  };
  for (int joints : {0, 1, 2}) {
    std::vector<TileMasks> crossbar_masks;
    for (bool typed : {false, true}) {
    GapCostProfile profile;
    Fixture f(2, 5);
    f.node_pattern = "shared_gap_variant";
    auto prefix = f.edge(source, start, 50, 51, 52, 0);
    prefix.owns_landing = true;
    Wire hole;
    hole.type = Wire::WIRE_GAP;
    hole.from = start; hole.to = finish;
    hole.from_node_type = hole.to_node_type = fpga::CB_NODE_DST;
    hole.from_node = 52; hole.to_node = 72;
    Route request{f.pin(source, 50, true), prefix, hole};
    f.terminal(request, finish, 72, 80);
    auto &route = f.install(9781, std::move(request));

    Route donor{f.pin(source, 50, true), prefix,
                f.edge(start, hub, 52, 53, 60)};
    donor[0].shared = donor[1].shared = true;
    donor.back().owns_landing = typed;
    if (joints == 0)
      f.arc({hub.x, hub.y, fpga::CB_NODE_DST, 60},
            {hub.x, hub.y, fpga::CB_NODE_SRC, 61});
    else {
      f.arc({hub.x, hub.y, fpga::CB_NODE_DST, 60},
            {hub.x, hub.y, fpga::CB_NODE_JOINT, 70});
      if (joints == 2)
        f.arc({hub.x, hub.y, fpga::CB_NODE_JOINT, 70},
              {hub.x, hub.y, fpga::CB_NODE_JOINT, 71});
      f.arc({hub.x, hub.y, fpga::CB_NODE_JOINT, 70 + joints - 1},
            {hub.x, hub.y, fpga::CB_NODE_SRC, 61});
    }
    f.arc({hub.x, hub.y, fpga::CB_NODE_SRC, 61},
          {landing.x, landing.y, fpga::CB_NODE_DST, 62});
    Wire donor_jump;
    donor_jump.from = hub; donor_jump.to = landing;
    donor_jump.local = 60; donor_jump.jump = donor_jump.route_jump = 61;
    donor_jump.dst = 62; donor_jump.pos = 1;
    donor_jump.joint = joints ? 70 + joints - 1 : -1;
    donor_jump.joint2 = joints == 2 ? 70 : -1;
    if (typed) {
      int kind = fpga::CB_NODE_DST, node = 60;
      for (int joint = 0; joint < joints; ++joint) {
        donor.push_back(arc(hub, kind, node, hub, fpga::CB_NODE_JOINT, 70 + joint));
        kind = fpga::CB_NODE_JOINT; node = 70 + joint;
      }
      donor.push_back(arc(hub, kind, node, hub, fpga::CB_NODE_SRC, 61));
      donor.push_back(arc(hub, fpga::CB_NODE_SRC, 61,
                          landing, fpga::CB_NODE_DST, 62));
    } else donor.push_back(donor_jump);
    f.terminal(donor, landing, 62, 90);
    if (typed) donor[donor.size() - 2].owns_dst = false;
    auto &donor_route = f.install(9782, std::move(donor));
    auto &request_signal = f.signal(9781);
    auto &donor_signal = f.signal(9782);
    donor_signal.net.routes[0].from = &request_signal.driver;
    donor_signal.net.invalidateRouteLookup();
    if (typed) {
      f.tile(hub).cb.src_busy.nodes.setBit(61);
      f.tile(landing).cb.dst_busy.nodes.setBit(62);
      for (int joint = 0; joint < joints; ++joint)
        f.tile(hub).cb.joint_busy.nodes.setBit(70 + joint);
    }
    f.edge(landing, finish, 62, 63, 72);
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    require(donor_signal.net.routes[0].from == &request_signal.driver &&
                donor_signal.net.routes[0].from_port ==
                    request_signal.net.routes[0].from_port,
            "shared-gap donor does not have the requester's physical source");
    const auto owners = fpga::findNetOwnersByNode(f.tile(hub), fpga::CB_NODE_SRC, 61);
    require(owners.size() == 1 && owners.front().net == &donor_signal.net,
            "shared-gap busy SRC lacks its registered donor owner");
    check_complete_path(f, donor_route, 3);
    f.state();
    std::vector<TileMasks> masks;
    for (Coord coord : coords) {
      auto &tile = f.tile(coord);
      masks.push_back({tile.cb.src_busy.nodes, tile.cb.dst_busy.nodes,
                       tile.cb.joint_busy.nodes, tile.cb.local_busy.nodes,
                       tile.pin_state.leased_nodes});
    }
    if (typed) require(masks == crossbar_masks,
                       "typed and crossbar donors have different physical leases");
    else crossbar_masks = masks;
    std::ostringstream donor_before;
    fpga::dumpNetRouteHistory(donor_signal.net, donor_before);

    fpga::resetRepairStatistics();
    const bool complete = fpga::repairNetRouteGaps(request_signal.net, 0, {}, 16, 8);
    const auto stats = fpga::repairStatistics();
    require(complete && stats[C::gap_success] == 1 &&
                stats[C::source_calls] == 0 && stats[C::owner_checks] > 0 &&
                stats[C::shared_edge_checks] > 0,
            "equivalent donor did not repair the exact shared gap before source fallback");
    check_complete_path(f, route, 4);
    require(std::any_of(route.begin(), route.end(), [&](const Wire &w) {
      return w.type == Wire::WIRE_CROSSBAR && same(w.from, hub) &&
             same(w.to, landing) && w.local == 60 && w.jump == 61 && w.dst == 62 &&
             w.joint == (joints ? 70 + joints - 1 : -1) &&
             w.joint2 == (joints == 2 ? 70 : -1);
    }), "shared-gap repair changed the donor's exact joint order");
    std::ostringstream donor_after;
    fpga::dumpNetRouteHistory(donor_signal.net, donor_after);
    require(donor_after.str() == donor_before.str(),
            "shared-gap repair changed its donor binding");
    f.state();
    require(fpga::unrouteNetRoute(donor_signal.net, 0) &&
                fpga::unrouteNetRoute(request_signal.net, 0),
            "shared-gap teardown failed");
    f.state();
    for (Coord coord : coords) {
      auto &tile = f.tile(coord);
      require(tile.cb.src_busy.nodes == NodeMask{} && tile.cb.dst_busy.nodes == NodeMask{} &&
                  tile.cb.joint_busy.nodes == NodeMask{} && tile.cb.local_busy.nodes == NodeMask{} &&
                  tile.pin_state.leased_nodes == NodeMask{},
              "shared-gap teardown leaked a lease");
    }
    std::printf("typed shared gap: joints=%d typed=%d exact=1 expanded=%llu owner_checks=%llu\n",
                joints, typed, static_cast<unsigned long long>(stats[C::gap_expanded]),
                static_cast<unsigned long long>(stats[C::owner_checks]));
    }
  }

  GapCostProfile profile;
  Fixture f(2, 5);
  f.node_pattern = "shared_gap_wrong_arrival";
  auto prefix = f.edge(source, start, 50, 51, 52, 0);
  prefix.owns_landing = true;
  Wire hole;
  hole.type = Wire::WIRE_GAP;
  hole.from = start; hole.to = finish;
  hole.from_node_type = hole.to_node_type = fpga::CB_NODE_DST;
  hole.from_node = 52; hole.to_node = 72;
  Route request{f.pin(source, 50, true), prefix, hole};
  f.terminal(request, finish, 72, 80);
  auto &route = f.install(9781, std::move(request));
  f.edge(start, hub, 52, 53, 60);
  Route donor{f.pin(source, 50, true), f.edge(source, hub, 50, 55, 64, 0)};
  donor.back().owns_landing = true;
  f.arc({hub.x, hub.y, fpga::CB_NODE_DST, 60},
        {hub.x, hub.y, fpga::CB_NODE_SRC, 61});
  f.arc({hub.x, hub.y, fpga::CB_NODE_DST, 64},
        {hub.x, hub.y, fpga::CB_NODE_SRC, 61});
  f.arc({hub.x, hub.y, fpga::CB_NODE_SRC, 61},
        {landing.x, landing.y, fpga::CB_NODE_DST, 62});
  donor.push_back(arc(hub, fpga::CB_NODE_DST, 64, hub, fpga::CB_NODE_SRC, 61));
  donor.push_back(arc(hub, fpga::CB_NODE_SRC, 61, landing, fpga::CB_NODE_DST, 62));
  f.terminal(donor, landing, 62, 90);
  donor[donor.size() - 2].owns_dst = false;
  auto &donor_route = f.install(9782, std::move(donor));
  auto &request_signal = f.signal(9781);
  auto &donor_signal = f.signal(9782);
  donor_signal.net.routes[0].from = &request_signal.driver;
  donor_signal.net.invalidateRouteLookup();
  f.tile(hub).cb.src_busy.nodes.setBit(61);
  f.tile(landing).cb.dst_busy.nodes.setBit(62);
  f.edge(landing, finish, 62, 63, 72);
  f.rebuild();
  f.device.rebuildIncomingDstMasks();
  check_complete_path(f, donor_route, 2);
  require(fpga::findNetOwnersByNode(f.tile(hub), fpga::CB_NODE_SRC, 61).size() == 1 &&
              donor_signal.net.routes[0].from == &request_signal.driver,
          "wrong-arrival donor lacks its real same-source SRC owner");
  std::ostringstream donor_before;
  fpga::dumpNetRouteHistory(donor_signal.net, donor_before);
  fpga::resetRepairStatistics();
  std::string gap_failure;
  checkFailedRetainedGapNormalization(f, request_signal.net, route, 2, [&]
  {
    GapFailureTrace trace("signal_9781_branch_0");
    const bool complete = fpga::repairNetRouteGaps(request_signal.net, 0, {}, 16, 8);
    gap_failure = trace.read();
    return complete;
  }, false, true);
  const auto stats = fpga::repairStatistics();
  require(gap_failure.find("GAP_FAILURE_FRONTIER net=\"signal_9781\"") != std::string::npos &&
              gap_failure.find("states=2 shown=2") != std::string::npos &&
              gap_failure.find("GAP_FAILURE_STATE index=1 parent=0 depth=1 via_src=53") != std::string::npos &&
              gap_failure.find("GAP_FAILURE_NODE tile=(2,0) type=4 node=60") != std::string::npos &&
              gap_failure.find("GAP_FAILURE_NODE tile=(2,0) type=3 node=61") != std::string::npos &&
              gap_failure.find("GAP_FAILURE_OWNER net=\"signal_9782\"") != std::string::npos &&
              gap_failure.find("same_source=1") != std::string::npos,
          "wrong-arrival failure diagnostic missed the same-source donor at the reached hub");
  require(stats[C::gap_edges] == 1 && stats[C::gap_unique] == 2 &&
              stats[C::gap_reexpanded] == 0 && stats[C::gap_expanded] == 2 &&
              stats[C::shared_edge_checks] == 0 && stats[C::source_calls] == 0,
          "Repair did not exhaust the two free states in one search");
  require(fpga::hasRouteGaps(route), "rejected wrong-arrival bridge removed the retained GAP");
  std::ostringstream donor_after;
  fpga::dumpNetRouteHistory(donor_signal.net, donor_after);
  require(donor_after.str() == donor_before.str(),
          "wrong-arrival probe changed its donor binding");
  f.state();
  require(fpga::unrouteNetRoute(donor_signal.net, 0) &&
              fpga::unrouteNetRoute(request_signal.net, 0),
          "wrong-arrival teardown failed");
  f.state();
  for (Coord coord : coords) {
    auto &tile = f.tile(coord);
    require(tile.cb.src_busy.nodes == NodeMask{} && tile.cb.dst_busy.nodes == NodeMask{} &&
                tile.cb.joint_busy.nodes == NodeMask{} && tile.cb.local_busy.nodes == NodeMask{} &&
                tile.pin_state.leased_nodes == NodeMask{},
            "wrong-arrival teardown leaked a lease");
  }
  std::printf("typed shared gap: wrong_arrival exact_rejected=1 expanded=%llu source_calls=%llu\n",
              static_cast<unsigned long long>(stats[C::gap_expanded]),
              static_cast<unsigned long long>(stats[C::source_calls]));
}
// Check live same-source reuse across typed departures and refuse reuse from a different DST.
// Called by the typed_shared_gap_reuse mode in grounding_preemption().

// Audit occupied exits during exact GAP repair, with direct and LOCAL relay starts.
// Called by the grounding_preemption executable's gap_owner_scan and gap_owner_local_relay modes.
void fanout_gap_owner_scan_regression(bool local_relay) {
  for(bool shared:{false,true}) {
    if(local_relay && shared) continue;
    Fixture f(80,80);
    Route r{f.pin({49,34},154,true),f.edge({49,34},{50,34},154,256,256,0)};
    r.back().owns_landing=true;
    Wire gap; gap.type=Wire::WIRE_GAP; gap.from={50,34}; gap.to={54,42};
    gap.from_node_type=gap.to_node_type=fpga::CB_NODE_DST;
    gap.from_node=256; gap.to_node=544; r.push_back(gap);
    f.terminal(r,{54,42},544,110);
    auto &route=f.install(900001,std::move(r));
    auto &s=f.signal(900001);
    Route sibling{f.pin({49,34},154,true),f.edge({49,34},{50,34},154,256,256,0)};
    for(int x=50;x<65;++x) {
      // The LOCAL variant must use the valid relay through the same GAP.
      if(local_relay && x==50) {
        f.tile({50,34}).cb_type->dst_local[256].nodes.setBit(3901);
        sibling.push_back(f.edge({50,34},{51,34},3901,3000,3001,0));
      } else sibling.push_back(f.edge({x,34},{x+1,34},x==50?256:3001,3000,3001));
    }
    f.edge({65,34},{54,42},3001,3000,544);
    if(shared) {
      sibling.push_back(f.edge({65,34},{66,34},3001,3002,3002));
      f.terminal(sibling,{66,34},3002,3900);
      f.install(900001,std::move(sibling));
    }
    for(int n=0;n<32;++n) {
      const int node=1000+n;
      Route owner{f.pin({49,33},100+n,true),
          f.edge({49,33},{50,34},100+n,node,node,0)};
      for(int x=50;x<=65;++x) {
        owner.push_back(f.edge({x,34},{x+1,34},node,node,node));
        f.tile({x,34}).cb_type->dst_src[x==50?256:3001].nodes.setBit(node);
      }
      f.terminal(owner,{66,34},node,200+n);
      f.install(910000+n,std::move(owner));
    }
    f.rebuild(); f.state();
    std::ostringstream owners_before;
    for(int n=0;n<32;++n) fpga::dumpNetRouteHistory(f.signal(910000+n).net,owners_before);
    std::string decisions;
    {
      RepairDecisionTrace capture;
      require(fpga::repairNetRouteGaps(s.net,0),"dense-owner gap repair failed");
      decisions=capture.read();
    }
    check_complete_path(f,route,17);
    if(shared) check_complete_path(f,s.sinks[1].wires.front(),17);
    std::ostringstream owners_after;
    for(int n=0;n<32;++n) fpga::dumpNetRouteHistory(f.signal(910000+n).net,owners_after);
    require(owners_before.str()==owners_after.str(),"gap repair changed a foreign transit owner");
    f.state();
    size_t queries=0, at=0;
    while((at=decisions.find("REPAIR verify_shared_src=",at))!=std::string::npos) {++queries; ++at;}
    size_t source_queries=0; at=0;
    while((at=decisions.find("REPAIR verify_source_owner=",at))!=std::string::npos) {++source_queries; ++at;}
    std::printf("dense-owner gap repair: shared=%d local_relay=%d complete=1 owner_queries=%zu source_queries=%zu\n",
        shared,local_relay,queries,source_queries);
    require(shared ? queries>0 && queries<=16 : queries==0,
            "BUG: busy foreign SRCs trigger full owner scans without a reusable same-source arc");
    require(source_queries==0, "an exact GAP started a separate driver search");
    if (local_relay)
        require(std::ranges::any_of(route, [](const Wire &wire) {
              return wire.type == Wire::WIRE_ROUTE_EDGE &&
                     wire.from_node_type == fpga::CB_NODE_DST &&
                     wire.to_node_type == fpga::CB_NODE_LOCAL && wire.to_node == 3901;
            }), "Repair did not use the LOCAL relay at the GAP start");
  }
}

// Reproduce the next recorded failure: a reached, free DST has a direct arc
// to this binding's own sink, but the old two-JOINT input remains protected.
// Numeric coordinates/arcs are captured; all textual names are synthetic.
enum class SinkGuard
{
    None,
    Shared,
    Alias,
    Foreign
};

static bool run_private_grounding_replay(bool retain_grounding,
                                         SinkGuard guard = SinkGuard::None,
                                         bool retain_joints = false,
                                         bool missing_final_arc = false)
{
    if (!missing_final_arc)
        require(!run_private_grounding_replay(retain_grounding, guard,
                                              retain_joints, true),
                "disconnected private Grounding control unexpectedly routed");
    Fixture f(42);
    auto gap = [](Coord from, int dst, Coord to, int kind, int node)
    {
        Wire w;
        w.type = Wire::WIRE_GAP;
        w.from = from;
        w.to = to;
        w.from_node_type = fpga::CB_NODE_DST;
        w.from_node = dst;
        w.to_node_type = kind;
        w.to_node = node;
        return w;
    };

    Route r{f.pin({22, 32}, 156, true),
            f.edge({22, 32}, {22, 33}, 156, 19, 22, 0),
            f.edge({22, 33}, {16, 33}, 22, 3079, 3075),
            f.edge({16, 33}, {12, 33}, 3075, 3079, 3075),
            f.edge({12, 33}, {5, 37}, 3075, 3379, 3379),
            f.edge({5, 37}, {4, 37}, 3379, 3079, 1027),
            f.edge({4, 37}, {11, 37}, 1027, 1030, 1027),
            f.edge({11, 37}, {15, 33}, 1027, 979, 979),
            f.edge({15, 33}, {15, 31}, 979, 195, 195),
            f.edge({15, 31}, {15, 30}, 195, 244, 248),
            f.edge({15, 30}, {15, 29}, 248, 249, 244)};
    r.back().owns_landing = true;
    r.push_back(gap({15, 29}, 244, {11, 22}, fpga::CB_NODE_DST, 3538));
    r.push_back(f.edge({11, 22}, {11, 21}, 3538, 248, 242));
    r.back().owns_landing = true;
    if (retain_grounding)
    {
        r.push_back(gap({11, 21}, 242, {16, 21}, fpga::CB_NODE_DST, 1024));
        r.push_back(f.edge({16, 21}, {16, 19}, 1024, 192, 192));
        r.push_back(f.edge({16, 19}, {22, 23}, 192, 816, 816));
        r.push_back(f.edge({22, 23}, {21, 24}, 816, 3616, 3616));
        r.push_back(f.edge({21, 24}, {15, 29}, 3616, 3376, 3376));
        r.push_back(f.edge({15, 29}, {11, 33}, 3376, 3376, 3376));
        r.push_back(f.edge({11, 33}, {11, 39}, 3376, 96, 96));
        r.push_back(f.edge({11, 39}, {11, 40}, 96, 20, 24));
        r.push_back(f.edge({11, 40}, {12, 40}, 24, 258, 262));
        r.push_back(f.edge({12, 40}, {15, 39}, 262, 738, 738));
        r.push_back(f.edge({15, 39}, {15, 37}, 738, 194, 194));
        r.push_back(f.edge({15, 37}, {12, 37}, 194, 3843, 3848));
        f.terminal(r, {12, 37}, 3848, 111, 11, 25);
        require(
            r.size() == 27,
            "private Grounding replay must retain the captured 27 fragments");
    }

    else
    {
        // Separate positive control: same source/sink and source prefix, but no
        // retained terminal input. Keep the sink pin leased in BOTH fixtures.
        r.push_back(gap({11, 21}, 242, {12, 37}, fpga::CB_NODE_LOCAL, 111));
        r.push_back(f.pin({12, 37}, 111, false));
    }

    // A complete sibling keeps the four-hop source prefix live independently.
    Route sibling(r.begin(), r.begin() + 5);
    for (auto &w : sibling)
        w.shared = true;
    f.terminal(sibling, {5, 37}, 3379, 3100);
    auto &route = f.install(162316, std::move(r));
    f.install(162316, std::move(sibling));
    auto &s = f.signal(162316);
    if (guard != SinkGuard::None)
    {
        Route preserved = route;
        for (auto &w : preserved)
        {
            w.shared = true;
            w.owns_landing = false;
        }

        // Negative control: a separate complete path conflicts ONLY at the
        // sink, not a copy of the entire source tree under another driver's
        // identity.
        if (guard == SinkGuard::Foreign)
        {
            preserved = {f.pin({13, 37}, 3004, true),
                         f.edge({13, 37}, {12, 37}, 3004, 3004, 3005, 0)};
            f.terminal(preserved, {12, 37}, 3005, 111);
        }

        const int id = guard == SinkGuard::Shared ? 162316 : 162317;
        f.install(id, std::move(preserved));
        if (guard == SinkGuard::Alias)
            f.signal(id).net.routes.front().from = &s.driver;
    }

    // The deliberate foreign-owner corruption is exactly one conflicting
    // LOCAL. All positive fixtures must have zero driver conflicts.
    auto state = [&] { return f.state(guard == SinkGuard::Foreign ? 1 : 0); };

    // Last two hops and intermediate LOCALs of the actual six-hop alternative.
    f.name({5, 37}, fpga::CB_NODE_LOCAL, 128);
    f.name({5, 37}, fpga::CB_NODE_LOCAL, 184);
    f.tile({5, 37}).cb_type->dst_local[3379].nodes.setBit(128);
    f.tile({5, 37}).cb_type->local_local[128].nodes.setBit(184);
    f.edge({5, 37}, {11, 37}, 184, 3078, 1030, 0);
    f.edge({11, 37}, {12, 37}, 1030, 260, 263);
    auto &sink = f.tile({12, 37});
    auto final_arc = [&](bool enable)
    {
        auto &mask = retain_joints ? sink.cb_type->dst_joint[263].nodes
                                   : sink.cb_type->dst_local[263].nodes;
        const int node = retain_joints ? 25 : 111;
        if (enable)
            mask.setBit(node);
        else
            mask.clearBit(node);
    };

    final_arc(true);
    f.rebuild();
    require(std::count_if(route.begin(), route.end(), [](const Wire &w)
                          { return w.type == Wire::WIRE_GAP; }) == 2,
            "private Grounding replay must retain two gaps");
    const auto owners =
        fpga::findNetOwnersByNode(sink, fpga::CB_NODE_LOCAL, 111);
    require(
        owners.size() == (guard == SinkGuard::Foreign ? 2u : 1u) &&
            std::any_of(
                owners.begin(), owners.end(), [&](const auto &owner)
                { return owner.net == &s.net && owner.binding_index == 0; }) &&
            sink.isPinNodeLeased(111) && !sink.cb.dst_busy.nodes.testBit(263) &&
            !f.tile({11, 37}).cb.src_busy.nodes.testBit(260),
        "captured private sink ownership/free approach differs from fixture");
    const auto before = state();
    std::ostringstream strict, relaxed;
    const bool strict_reachable =
        fpga::auditNetRouteReachability(s.net, 0, strict);
    require(
        strict_reachable == (guard == SinkGuard::None),
        "strict reachability disagrees with private/shared terminal policy");
    require(fpga::auditNetRouteReachability(s.net, 0, relaxed, false) ==
                    (guard != SinkGuard::Foreign) &&
                relaxed.str().find("limited=1") == std::string::npos,
            "independent audit missed the captured direct completion");
    const auto independent_before = independentRoutes(f, s.net);
    const auto check_first_cut = [&]
    {
        require(route.size() >= 14, "normalization discarded the retained suffix");
        check_gap(route[11], {15, 29}, 244, {11, 22}, 248, fpga::CB_NODE_SRC);
        const auto &jump = route[12];
        require(jump.type == Wire::WIRE_ROUTE_EDGE && jump.from == Coord{11, 22} &&
                    jump.from_node_type == fpga::CB_NODE_SRC && jump.from_node == 248 &&
                    jump.to == Coord{11, 21} && jump.to_node_type == fpga::CB_NODE_DST &&
                    jump.to_node == 242 && jump.owns_from && jump.owns_dst,
                "normalization changed the retained physical jump");
        require(!f.tile({11, 22}).cb.dst_busy.nodes.testBit(3538) &&
                    f.tile({11, 22}).cb.src_busy.nodes.testBit(248) &&
                    route.back().local == 111 && sink.isPinNodeLeased(111) &&
                    sink.cb.joint_busy.nodes.testBit(25) == retain_grounding &&
                    sink.cb.joint_busy.nodes.testBit(11) == retain_grounding &&
                    (guard == SinkGuard::Alias || independentRoutes(f, s.net) == independent_before),
                "normalization changed leases outside the first cut");
        check_complete_path(f, s.sinks[1].wires.front(), 4);
        if (guard == SinkGuard::Alias)
        {
            const auto &alias_route = f.signal(162317).sinks.front().wires.front();
            require(alias_route.size() == route.size(),
                    "normalization discarded the alias suffix");
            check_gap(alias_route[11], {15, 29}, 244, {11, 22}, 248, fpga::CB_NODE_SRC);
        }
    };
    // Verify the normalized cut while preserving the jump, input Grounding and independent routes.
    // Called for disconnected and hop-limited attempts in run_private_grounding_replay().
    // Run the disconnected topology in its own fixture: proved deadends
    // persist.
    if (missing_final_arc)
    {
        final_arc(false);
        std::ostringstream broken;
        require(!fpga::auditNetRouteReachability(s.net, 0, broken, false),
                "fixture contains an accidental alternate sink path");
        require(!fpga::repairNetRouteGaps(s.net, 0),
                "repair crossed a missing final arc");
        check_first_cut();
        state();
        return false;
    }

    require(!fpga::repairNetRouteGaps(s.net, 0, [] { return true; }) &&
                state() == before,
            "cancelled private sink repair changed routing");
    require(!fpga::repairNetRouteGaps(s.net, 0, {}, 32768, 5),
            "private sink repair bypassed the total hop bound");
    check_first_cut();
    const auto normalized = state();
    auto &bridge = f.tile({5, 37});
    bridge.input_joint_reservations_initialized = true;
    bridge.input_local_reservations.emplace(128, nullptr);
    const auto reserved = state();
    require(!fpga::repairNetRouteGaps(s.net, 0) &&
                state().routingUnchangedWithLearnedDeadends(reserved),
            "private sink exception leaked into an intermediate packed LOCAL");
    bridge.input_local_reservations.erase(128);

    require(!fpga::repairNetRouteGaps(s.net, 0) &&
                state().routingUnchangedWithLearnedDeadends(normalized),
            "GAP Repair restarted from the driver's alternate route");
    if (guard == SinkGuard::Foreign)
        return false;

    // Preserve the original terminal and reconnect both exact GAPs.
    f.edge({15, 29}, {11, 22}, 244, 4001, 3538);
    if (retain_grounding)
        f.edge({11, 21}, {16, 21}, 242, 4001, 1024);
    else
        f.edge({11, 21}, {12, 37}, 242, 4001, 263);
    f.rebuild();
    require(fpga::repairNetRouteGaps(s.net, 0), "free exact GAPs did not reconnect the private input");
    const int hops = retain_grounding ? 24 : 13;
    check_complete_path(f, route, hops);
    require(route[route.size() - 2].local == (retain_grounding ? 3848 : 263) &&
                route.back().local == 111 && sink.isPinNodeLeased(111),
            "Repair did not preserve the mapped input");
    require(sink.cb.joint_busy.nodes.testBit(25) == retain_grounding &&
                sink.cb.joint_busy.nodes.testBit(11) == retain_grounding,
            "Repair changed the retained terminal JOINT leases");
    if (guard == SinkGuard::Shared)
        check_complete_path(f, s.sinks[2].wires.front(), hops);
    if (guard == SinkGuard::Alias)
        check_complete_path(f, f.signal(162317).sinks[0].wires.front(), hops);
    check_complete_path(f, s.sinks[1].wires.front(), 4);
    state();
    return true;
}
// Replay unavailable and exact bridges to a private mapped input and its replicas.
// Called by the private Grounding regressions and recursively for the disconnected control.

void fanout_private_grounding_regression()
{
    // Keep private Grounding while closing exact GAPs and updating same-source replicas.
    for (auto guard : {SinkGuard::None, SinkGuard::Shared, SinkGuard::Alias,
                       SinkGuard::Foreign})
        require(
            run_private_grounding_replay(true, guard, true) ==
                (guard != SinkGuard::Foreign),
            "private/shared terminal JOINT replacement policy was violated");
    require(run_private_grounding_replay(true, SinkGuard::Shared),
            "repair did not update the interrupted sibling");
    require(run_private_grounding_replay(true, SinkGuard::Alias),
            "repair did not update the interrupted alias");
    require(!run_private_grounding_replay(true, SinkGuard::Foreign),
            "repair consumed a foreign-owned sink");
    const bool repaired = run_private_grounding_replay(true);
    require(run_private_grounding_replay(false),
            "same leased sink without old Grounding could not route");
    require(repaired, "fanout GAP Repair lost its private two-JOINT Grounding");
}

static void retained_suffix_node_cycle()
{
    Fixture f;
    const Coord source{10, 10}, trapped{11, 10}, turn{12, 10}, sink{13, 10};
    Route r{f.pin(source, 100, true), f.edge(source, trapped, 100, 90, 90, 0)};
    r.back().owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = trapped;
    gap.to = source;
    gap.from_node_type = fpga::CB_NODE_DST;
    gap.from_node = 90;
    gap.to_node_type = fpga::CB_NODE_LOCAL;
    gap.to_node = 100;
    r.push_back(gap);
    r.push_back(f.edge(source, turn, 100, 110, 111, 0));
    r.push_back(f.edge(turn, source, 111, 112, 113));
    r.back().owns_landing = true;
    Wire back;
    back.type = Wire::WIRE_ROUTE_EDGE;
    back.from = back.to = source;
    back.from_node_type = fpga::CB_NODE_DST;
    back.from_node = 113;
    back.to_node_type = fpga::CB_NODE_LOCAL;
    back.to_node = 100;
    r.push_back(back);
    f.tile(source).cb_type->dst_local[113].nodes.setBit(100);
    r.push_back(f.edge(source, sink, 100, 114, 115, 0));
    f.terminal(r, sink, 115, 116);
    auto &route = f.install(732, std::move(r));
    f.rebuild();
    // A small budget cannot append a cyclic tail to the retained prefix.
    auto &net = f.signal(732).net;
    const auto before = checkFailedRetainedGapNormalization(f, net, route, 2,
        [&] { return fpga::repairNetRouteGaps(net, 0, {}, 1, 200); }, false, false);
    require(!fpga::repairNetRouteGaps(net, 0, {}, 128, 200) &&
                fpga::hasRouteGaps(route) && f.routingUnchangedWithLearnedDeadends(before),
            "GAP Repair used a separate path from the driver or changed the cyclic suffix");
}
// Reject a cyclic tail after normalizing its retained outgoing SRC.
// Called by fanout_retained_suffix_regression() for exhausted searches at two budgets.

// Keep retained Tile visits independent of the new GAP path.
static void retained_suffix_tile_reentry(bool fourth_visit)
{
    Fixture f;
    const Coord source{10, 10}, trapped{11, 10}, join{12, 10}, middle{14, 10},
        sink{15, 10};
    const Coord extra_turn{10, 11};
    Route r{f.pin(source, 100, true),
            f.edge(source, trapped, 100, 100, 101, 0)};
    r.back().owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = trapped;
    gap.to = join;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 101;
    gap.to_node = 201;
    r.push_back(gap);
    r.push_back(f.edge(join, source, 201, 201, 202));
    r.push_back(f.edge(source, middle, 202, 202, 203));
    r.push_back(f.edge(middle, source, 203, 203, 204));
    if (fourth_visit)
    {
        r.push_back(f.edge(source, extra_turn, 204, 207, 207));
        r.push_back(f.edge(extra_turn, source, 207, 208, 208));
    }
    r.push_back(f.edge(source, sink, fourth_visit ? 208 : 204, 204, 205));
    f.terminal(r, sink, 205, 206, 19, 20);
    auto &route = f.install(731, std::move(r));
    // The exact gap is sealed; only a different source exit reaches the tail.
    f.edge(source, join, 100, 111, 201, 0);
    f.rebuild();
    auto &net = f.signal(731).net;
    checkFailedRetainedGapNormalization(f, net, route, 2,
        [&] { return fpga::repairNetRouteGaps(net, 0, {}, 128, 200); }, false, true);
    f.edge(trapped, join, 101, 112, 201);
    f.rebuild();
    const auto before_open = f.state();
    const bool repaired = fpga::repairNetRouteGaps(f.signal(731).net, 0, {}, 128, 200);
    if (fourth_visit)
    {
        require(!repaired && f.routingUnchangedWithLearnedDeadends(before_open),
                "GAP replacement created a fourth Tile entrance through its retained path");
        return;
    }
    require(repaired, "exact repair rejected the retained Tile re-entry");
    check_complete_path(f, route, 6);
    require(std::ranges::count_if(route, [&](const Wire &fragment)
        { return fragment.to == source && fragment.from != source; }) == 2,
        "completed GAP did not preserve both returns to its starting Tile");
    f.state();
}
// Verify that exact GAP Repair accepts a third Tile visit and rejects a fourth.
// Called by fanout_retained_suffix_regression() for both visit-count controls.

// Third failure: source search reaches a terminal-connected retained suffix,
// but spends its remaining state budget rediscovering that suffix. Preserve
// the recorded numeric route; replace unrelated chip fabric by dead-end load.
static void run_retained_suffix_replay(bool broken_tail)
{
    Fixture f;
    Route r{f.pin({22, 32}, 156, true),
            f.edge({22, 32}, {22, 33}, 156, 19, 22, 0),
            f.edge({22, 33}, {16, 33}, 22, 3079, 3075),
            f.edge({16, 33}, {15, 33}, 3075, 3846, 3842),
            f.edge({15, 33}, {15, 31}, 3842, 195, 195),
            f.edge({15, 31}, {15, 30}, 195, 244, 248),
            f.edge({15, 30}, {15, 29}, 248, 249, 244),
            f.edge({15, 29}, {12, 28}, 244, 3810, 3810),
            f.edge({12, 28}, {12, 25}, 3810, 194, 194),
            f.edge({12, 25}, {12, 19}, 194, 162, 162),
            f.edge({12, 19}, {16, 15}, 162, 978, 978),
            f.edge({16, 15}, {16, 14}, 978, 248, 242),
            f.edge({16, 14}, {15, 13}, 242, 3809, 3809),
            f.edge({15, 13}, {12, 14}, 3809, 3616, 3616),
            f.edge({12, 14}, {12, 15}, 3616, 16, 19)};
    f.terminal(r, {12, 15}, 19, 80);
    require(r.size() == 17,
            "retained-suffix original route must have 17 fragments");
    Route sibling(r.begin(), r.begin() + 3);
    for (auto &w : sibling)
        w.shared = true;
    f.terminal(sibling, {16, 33}, 3075, 86);
    auto &route = f.install(162316, std::move(r));
    f.install(162316, std::move(sibling));
    auto &s = f.signal(162316);
    f.rebuild();
    f.state();
    const std::vector<fpga::RouteCutNode> cuts{
        {{15, 29}, fpga::CB_NODE_SRC, 3810},
        {{12, 19}, fpga::CB_NODE_DST, 162}};
    const auto victims = fpga::findNetRouteCutVictims(cuts);
    require(victims.size() == 1 && victims.front().binding_index == 0 &&
                fpga::unrouteNetRoutesFromNodes(victims, cuts, true),
            "could not reproduce the retained-suffix gap by real preemption");
    require(std::count_if(route.begin(), route.end(), [](const Wire &w)
                          { return w.type == Wire::WIRE_GAP; }) == 1,
            "retained-suffix replay must contain exactly one gap");
    for (const auto &w : route)
        if (w.type == Wire::WIRE_GAP)
            check_gap(w, {15, 29}, 244, {16, 15}, 978, fpga::CB_NODE_DST);
    require(fpga::isRouteComplete(s.sinks[1].wires.front()),
            "cut damaged completed sibling");

    // All eight blocked exact-gap exits have real foreign route owners.
    f.owner(161940, {15, 27}, 194, 900, {17, 27}, 900, true);
    f.owner(162972, {15, 29}, 901, 243, {17, 29}, 901, true);
    f.owner(164144, {15, 29}, 902, 248, {17, 30}, 902, true);
    f.owner(163027, {15, 29}, 903, 259, {17, 31}, 903, false, true);
    f.owner(164043, {16, 28}, 738, 904, {18, 28}, 904, true);
    f.owner(165022, {15, 29}, 905, 1028, {18, 29}, 905, true);
    f.owner(162708, {15, 29}, 906, 3810, {12, 28}, 3810, true);
    f.owner(166407, {15, 29}, 907, 3843, {18, 31}, 907, true);
    for (int src : {243, 248, 259, 1028, 3810, 3843})
        f.tile({15, 29}).cb_type->dst_src[244].nodes.setBit(src);
    f.edge({15, 29}, {16, 28}, 244, 738, 738);
    f.edge({15, 29}, {15, 27}, 244, 194, 194);

    // The nine-hop source-to-gap-end path actually reached in the failure.
    f.edge({16, 33}, {21, 32}, 3075, 262, 260);
    f.tile({21, 32}).cb_type->dst_local[260].nodes.setBit(178);
    f.edge({21, 32}, {11, 32}, 178, 3072, 3077, 0);
    f.tile({11, 32}).cb_type->dst_local[3077].nodes.setBit(196);
    f.edge({11, 32}, {4, 28}, 196, 3539, 3539, 0);
    f.edge({4, 28}, {4, 21}, 3539, 163, 163);
    f.tile({4, 21}).cb_type->dst_local[163].nodes.setBit(165);
    f.edge({4, 21}, {12, 21}, 165, 3078, 1030, 0);
    f.edge({12, 21}, {12, 19}, 1030, 194, 194);
    f.edge({12, 19}, {16, 15}, 194, 978, 978);

    // Synthetic background load, NOT claimed to reproduce the full chip.
    // At the recorded search costs these eight landings have priority 75:
    // after the retained second-hop arrival is queued, before it is expanded
    // (priority 79). Their free, terminal-less LOCALs fill the default 32768
    // state budget. No arbitrary busy bits or reduced production limits.
    const std::array<Coord, 8> load_tiles{{{12, 9},
                                           {11, 10},
                                           {10, 11},
                                           {9, 12},
                                           {8, 13},
                                           {7, 14},
                                           {6, 15},
                                           {7, 16}}};
    for (size_t i = 0; i < load_tiles.size(); ++i)
    {
        const auto at = load_tiles[i];
        f.edge({16, 15}, at, 978, 100 + i, 100);
        for (int n = 0; n < CB_MAX_NODES; ++n)
        {
            f.name(at, fpga::CB_NODE_LOCAL, n);
            f.tile(at).cb_type->dst_local[100].nodes.setBit(n);
        }

    }

    f.rebuild();
    auto other_routes = [&]
    {
        std::ostringstream out;
        for (const auto &[id, signal] : f.signals)
            if (id != 162316)
                fpga::dumpNetRouteHistory(signal->net, out);
        // Successful replacement may promote the sibling to primary lease
        // owner. Its physical path must stay identical; f.state() checks the
        // new leases.
        for (const auto &w : s.sinks[1].wires.front())
            out << int(w.type) << ':' << w.from.x << ',' << w.from.y << ':'
                << w.to.x << ',' << w.to.y << ':' << w.local << ':' << w.jump
                << ':' << w.dst << ':' << w.pos << ':' << w.joint << ':'
                << w.joint2 << ':' << w.from_node_type << ':' << w.from_node
                << ':' << w.to_node_type << ':' << w.to_node << ':' << w.endpoint().pin_dir
                << ';';
        return out.str();
    };

    const auto others = other_routes();
    std::ostringstream audit;
    require(fpga::auditNetRouteReachability(s.net, 0, audit) &&
                audit.str().find("limited=1") == std::string::npos,
            "independent input-preserving audit could not reach the sink");
    if (broken_tail)
    {
        f.tile({12, 15}).cb_type->dst_local[19].nodes.clearBit(80);
        std::ostringstream broken;
        require(
            !fpga::auditNetRouteReachability(s.net, 0, broken),
            "fixture has an accidental shortcut around the retained suffix");
        checkFailedRetainedGapNormalization(f, s.net, route, 7,
            [&] { return fpga::repairNetRouteGaps(s.net, 0); }, true, true);
        return;
    }

    const auto before = checkFailedRetainedGapNormalization(f, s.net, route, 7,
        [&] { return fpga::repairNetRouteGaps(s.net, 0, {}, 32768, 12); }, true, true);
    require(!fpga::repairNetRouteGaps(s.net, 0, [] { return true; }) &&
                f.state().routingUnchangedWithLearnedDeadends(before),
            "cancelled suffix repair changed routing");

    require(!fpga::repairNetRouteGaps(s.net, 0) &&
                f.routingUnchangedWithLearnedDeadends(before),
            "GAP Repair followed the diagnostic witness from the driver");
    f.edge({15, 29}, {16, 15}, 244, 4001, 978);
    f.rebuild();
    require(fpga::repairNetRouteGaps(s.net, 0, {}, 64, 200),
            "Repair did not join the exact retained suffix");
    check_complete_path(f, route, 11);
    require(other_routes() == others && fpga::isRouteComplete(s.sinks[1].wires.front()),
            "exact Repair changed a completed sibling or foreign owner");
    f.state();
}
// Verify the captured suffix, including physical reachability and failed-search boundaries.
// Called by fanout_retained_suffix_regression() with intact and broken terminal connections.

void fanout_retained_suffix_regression()
{
    retained_suffix_node_cycle();
    retained_suffix_tile_reentry(true);
    retained_suffix_tile_reentry(false);
    run_retained_suffix_replay(true);
    run_retained_suffix_replay(false);
}

// Retain the recorded 14-fragment shape and two-JOINT input. The unrecorded
// fabric is synthetic: a broad dead-end region competes with a short, free
// GAP bypass. This tests repair starvation, not device
// reachability.
void fanout_gap_budget_regression(bool failure_location, bool wide_frontier)
{
    Fixture f;
    Route r{f.pin({11, 6}, 149, true),
            f.edge({11, 6}, {15, 6}, 149, 1024, 1024, 0),
            f.edge({15, 6}, {16, 7}, 1024, 544, 544),
            f.edge({16, 7}, {16, 8}, 544, 16, 19),
            f.edge({16, 8}, {17, 8}, 19, 901, 910),
            f.edge({17, 8}, {5, 6}, 910, 911, 3537),
            f.edge({5, 6}, {11, 6}, 3537, 902, 1029),
            f.edge({11, 6}, {15, 6}, 1029, 1026, 1025),
            f.edge({15, 6}, {15, 4}, 1025, 193, 193),
            f.edge({15, 4}, {15, 3}, 193, 903, 99),
            f.edge({15, 3}, {15, 4}, 99, 904, 24),
            f.edge({15, 4}, {12, 5}, 24, 905, 3619),
            f.edge({12, 5}, {12, 7}, 3619, 67, 67)};
    f.terminal(r, {12, 7}, 67, 107, 45, 60);
    auto &route = f.install(741, std::move(r));
    require(route.size() == 15 && fpga::isRouteComplete(route),
            "budget replay did not start with the recorded complete shape");
    require(fpga::unrouteNetRoutesFromNodes({{&f.signal(741).net, 0}},
                                            {{{16, 8}, fpga::CB_NODE_SRC, 901},
                                             {{17, 8}, fpga::CB_NODE_DST, 910}},
                                            true),
            "could not preempt the replay transit");
    require(route.size() == 14, "preempted route must have fourteen fragments");
    check_gap(route[4], {16, 8}, 19, {5, 6}, 3537, fpga::CB_NODE_DST);
    // A real Takeoff owner now holds the cut resource. No naked occupied bits.
    f.owner(742, {16, 8}, 150, 901, {17, 8}, 910, false, true);
    const unsigned gap_exit_count = wide_frontier ? 2000 : 256;
    for (int n = 1000; n < 1000 + int(gap_exit_count); ++n)
    {
        f.edge({16, 8}, {20, 20}, 19, n, n);
        f.name({20, 20}, fpga::CB_NODE_LOCAL, n);
        f.tile({20, 20}).cb_type->dst_local[n].nodes.setBit(n);
    }

    constexpr int bypass_src = 4001;
    f.edge({16, 8}, {5, 6}, 19, bypass_src, 3537);
    f.rebuild();
    auto &s = f.signal(741);
    require(f.device.resolveJumpTargets(f.tile({16, 8}), 1000).size() == 1,
            "background load has no physical landing");
    const auto before = f.state();
    if (failure_location)
    {
        pnr::RouteDesign router;
        router.fpga = &f.device;
        router.fanout_stage = true;
        pnr::RouteDesign::RouteTask task{.from = &s.driver,
                                         .to = &s.sinks[0],
                                         .net = &s.net,
                                         .from_port = "out",
                                         .to_port = "in",
                                         .net_name = s.net.routes[0].route_name,
                                         .fanout = true,
                                         .endpoints_prepared = true};
        router.route_stage_deadline_enabled = true;
        router.route_stage_deadline =
            std::chrono::steady_clock::now() - std::chrono::seconds(1);
        const auto unaffected = independentRoutes(f, s.net);
        require(!router.repairTaskGaps(task, 0) && router.route_stage_deadline_expired,
                "the expired stage attempted to repair the GAP");
        require(f.routingUnchangedWithLearnedDeadends(before) && router.repair_restart_todo.empty() &&
                    independentRoutes(f, s.net) == unaffected,
                "deadline changed live ownership or queued work into a stopped stage");
        f.state();
        std::printf("gap cancellation: reported=(%d,%d) kind=%d node=%d\n",
                    task.failure_coord.x, task.failure_coord.y,
                    int(task.failure_node_type), task.failure_node);
        require(same(task.failure_coord, {16, 8}) &&
                    task.failure_node_type == fpga::CB_NODE_DST &&
                    task.failure_node == 19,
                "BUG: cancelled gap repair was reported at the retained sink's "
                "invalid DST");
        return;
    }

    unsigned polls = 0;
    const unsigned cancellation_budget = wide_frontier ? 2500 : 200;
    // A candidate and its child can each poll cancellation.
    const unsigned work_budget = 16 * (gap_exit_count + 16);
    require(!fpga::repairNetRouteGaps(s.net, 0, [] { return true; }) &&
                f.state().routingUnchangedWithLearnedDeadends(before),
            "cancelled repair modified the retained route");
    const auto unaffected = independentRoutes(f, s.net);
    require(!fpga::repairNetRouteGaps(s.net, 0, {}, 1, 200),
            "repair bypassed the caller's state limit");
    check_gap(route[4], {16, 8}, 19, {5, 6}, 902, fpga::CB_NODE_SRC);
    const auto &retained_jump = route[5];
    require(retained_jump.type == Wire::WIRE_ROUTE_EDGE &&
                retained_jump.from == Coord{5, 6} && retained_jump.from_node_type == fpga::CB_NODE_SRC &&
                retained_jump.from_node == 902 && retained_jump.to == Coord{11, 6} &&
                retained_jump.to_node_type == fpga::CB_NODE_DST && retained_jump.to_node == 1029,
            "normalization released the sink-side physical jump");
    require(f.tile({16, 8}).cb.dst_busy.nodes.testBit(19) &&
                f.tile({5, 6}).cb.src_busy.nodes.testBit(902) &&
                !f.tile({5, 6}).cb.dst_busy.nodes.testBit(3537) &&
                independentRoutes(f, s.net) == unaffected,
            "normalization changed leases outside the cut visits");
    const auto normalized = f.state();
    require(!fpga::repairNetRouteGaps(s.net, 0, {}, 32768, 0) &&
                f.state().routingUnchangedWithLearnedDeadends(normalized),
            "zero-hop repair closed or changed the normalized GAP");
    auto &exits = f.tile({16, 8}).cb_type->dst_src[19].nodes;
    exits.clearBit(bypass_src);
    f.rebuild();
    require(!fpga::repairNetRouteGaps(
                s.net, 0, [&] { return ++polls > cancellation_budget; }) &&
                polls > cancellation_budget &&
                f.state().routingUnchangedWithLearnedDeadends(normalized),
            "cancelled unreachable repair changed routes or their owners");
    exits.setBit(bypass_src);
    f.rebuild();
    std::ostringstream owner_before;
    fpga::dumpNetRouteHistory(f.signal(742).net, owner_before);
    polls = 0;
    // Allow enough work to find the free hop from the retained DST.
    const bool repaired = fpga::repairNetRouteGaps(
        s.net, 0, [&] { return ++polls > work_budget; });
    std::printf("gap budget: success=%d cancellation_polls=%u\n", repaired,
                polls);
    require(repaired,
            "GAP work budget missed the free bypass");
    check_complete_path(f, route, 11);
    require(route[4].jump == bypass_src && route[4].dst == 3537,
            "repaired path did not join the exact retained DST");
    require(fpga::isRouteComplete(f.signal(742).sinks.front().wires.front()),
            "repair damaged the preempting owner");
    std::ostringstream owner_after;
    fpga::dumpNetRouteHistory(f.signal(742).net, owner_after);
    require(owner_before.str() == owner_after.str(),
            "free-only repair changed the foreign owner");
    require(f.tile({12, 7}).isPinNodeLeased(107), "repair lost the sink pin");
    f.state();
}
// Check cancellation and bounded GAP search against a captured cut with a synthetic frontier.
// Called by grounding_preemption.cpp for fanout_gap_budget, fanout_gap_probe_budget and gap_failure_location.

enum class GapReplayTopology
{
    Captured,
    CompleteBypass,
    MissingBridge,
    PackedBridge
};

// Verify that first-GAP normalization keeps the original numeric boundary JUMPs.
// Called by run_gap_replay() after its first failed search.
static void checkNormalizedReplayGap(const Route &route)
{
    using namespace fpga;
    require(route.size() > 7 && route[5].from == Coord{16, 29} &&
                route[5].to == Coord{16, 28} && route[5].jump == 248 &&
                route[5].dst == 242, "Repair removed the physical driver arrival");
    const auto &gap = route[6];
    require(gap.type == Wire::WIRE_GAP && gap.from == Coord{16, 28} &&
                gap.from_node_type == CB_NODE_DST && gap.from_node == 242 &&
                gap.to == Coord{15, 25} && gap.to_node_type == CB_NODE_SRC &&
                gap.to_node == 1024, "Repair changed the retained driver DST or sink SRC");
    const auto &outgoing = route[7];
    require(outgoing.type == Wire::WIRE_ROUTE_EDGE && outgoing.from == gap.to &&
                outgoing.from_node_type == CB_NODE_SRC && outgoing.from_node == 1024 &&
                outgoing.to == Coord{21, 25} && outgoing.to_node_type == CB_NODE_DST &&
                outgoing.to_node == 1024, "Repair removed the physical sink departure");
}

static void run_gap_replay(GapReplayTopology topology)
{
    Fixture f;
    f.victim();
    f.blockers();
    f.rebuild();
    auto &s = f.signal(162539);
    for (auto &sink : s.sinks)
        require(fpga::isRouteComplete(sink.wires.front()),
                "victim did not start fully routed");
    require(s.sinks[2].wires.front().size() == 18,
            "initial victim path was not 18 fragments");
    const auto initially_reachable = source_reachability(f);
    require(initially_reachable.gap_end && initially_reachable.sink_tile,
            "source reachability missed the original complete path");
    std::ostringstream full_audit;
    require(fpga::auditNetRouteReachability(s.net, 2, full_audit),
            "node-level audit missed the original complete path");
    f.state(); // All initial occupancy already has real owners.
    f.preempt();
    f.rebuild();
    auto &route = s.sinks[2].wires.front();
    check_gap(route[6], {16, 28}, 242, {15, 25}, 241, fpga::CB_NODE_DST);
    check_gap(route[13], {12, 14}, 256, {12, 17}, 64, fpga::CB_NODE_DST);
    for (size_t i = 0; i < s.sinks.size(); ++i)
        require(fpga::isRouteComplete(s.sinks[i].wires.front()) ==
                    (i != 2 && i != 4),
                "final sibling routing states differ from recorded snapshot");
    check_frontier(f);
    const auto before = f.state();
    require(!fpga::auditNetRouteReachability(s.net, 2, full_audit) &&
                !fpga::auditNetRouteReachability(s.net, 2, full_audit, false),
            "node-level audit found an unexpected captured bypass");
    require(full_audit.str().find("limited=1") == std::string::npos,
            "node-level audit hit its limit instead of exhausting the graph");
    const auto reachable = source_reachability(f);
    require(!reachable.gap_end && !reachable.sink_tile,
            "captured topology now contains a possible wider free bypass");
    require(f.state().routingUnchangedWithLearnedDeadends(before),
            "read-only source reachability changed routing");
    std::printf(
        "gap replay: optimistic whole-source search exhausted %zu states; "
        "gap end unreachable; sink Tile unreachable\n",
        reachable.states);
    pnr::RouteDesign router;
    router.fpga = &f.device;
    router.fanout_stage = true;
    pnr::RouteDesign::RouteTask task{.from = &s.driver,
                                     .to = &s.sinks[2],
                                     .net = &s.net,
                                     .from_port = "out",
                                     .to_port = "in",
                                     .net_name = s.net.routes[2].route_name,
                                     .fanout = true,
                                     .endpoints_prepared = true};
    if (topology == GapReplayTopology::Captured)
    {
        const auto unaffected = f.unaffected_routes();
        GapCostProfile profile;
        std::set<std::pair<int, int>> audited;
        require(!fpga::repairNetRouteGaps(
                    s.net, 2, {}, 32768, 200,
                    [&](Tile &t) { audited.emplace(t.coord.x, t.coord.y); }),
                "recorded trapped gap unexpectedly repaired");
        using C = fpga::RepairCounter;
        const auto stats = fpga::repairStatistics();
        require(stats[C::gap_expanded] == 2 && stats[C::gap_unique] == 2 &&
                    stats[C::gap_reexpanded] == 0,
                "local GAP Repair did not exhaust the starting DST and its only free arrival");
        const std::set<std::pair<int, int>> expected_audit{{16, 28}, {15, 25}, {22, 28},
                                                          {26, 28}, {16, 32}, {21, 28}};
        require(audited == expected_audit,
                "the audit must show both boundaries and the free arrival with its three blocked targets");
        checkNormalizedReplayGap(route);
        require(f.unaffected_routes() == unaffected,
                "failed repair changed a sibling or foreign route");
        const auto normalized = f.state();
        require(!fpga::repairNetRouteGaps(s.net, 2, {}, 65536, 400),
                "larger budgets changed a genuinely exhausted frontier");
        require(f.routingUnchangedWithLearnedDeadends(normalized),
                "failed retry changed a normalized route, lease or owner");
        checkManagedFanoutFailure(f, router, task, 2);
        require(
            same(task.failure_coord, {16, 28}) &&
                task.failure_node_type == fpga::CB_NODE_DST &&
                task.failure_node == 242,
            "failed repair did not report its first unresolved gap boundary");
        std::puts(
            "gap replay: local Repair audited both retained boundaries; "
            "production fanout failed; ownership audit clean");
        return;
    }

    const auto original_routes = f.unaffected_routes();
    f.real_bypasses();
    check_frontier(
        f); // The exact cut boundary remains trapped, as on the chip.
    const auto imported_state = f.state();
    std::ostringstream real_audit;
    if (!fpga::auditNetRouteReachability(s.net, 2, real_audit))
        throw std::runtime_error(
            "imported real source-to-sink bypass is not reachable\n" +
            real_audit.str());
    require(real_audit.str().find("SOURCE_GOAL goal=0 reached=1") !=
                    std::string::npos &&
                real_audit.str().find("SOURCE_GOAL goal=1 reached=0") !=
                    std::string::npos &&
                real_audit.str().find("SOURCE_GOAL goal=2 reached=1") !=
                    std::string::npos,
            "imported paths did not reach the first gap and the sink through its alternate DST");
    require(!fpga::repairNetRouteGaps(s.net, 2, [] { return true; }) &&
                f.routingUnchangedWithLearnedDeadends(imported_state),
            "cancelled repair changed the raw cut route or occupancy");
    // Remove each recorded intra-CB intermediate connection in turn: the
    // corresponding path must disappear. This excludes accidental shortcuts
    // introduced by the import or by shortened foreign owner routes.
    f.tile({25, 34}).cb_type->dst_local[819].nodes.clearBit(165);
    std::ostringstream without_gap_bridge;
    require(fpga::auditNetRouteReachability(s.net, 2, without_gap_bridge) &&
                without_gap_bridge.str().find("SOURCE_GOAL goal=0 reached=0") !=
                    std::string::npos,
            "gap bypass did not require its real intermediate LOCAL");
    f.tile({25, 34}).cb_type->dst_local[819].nodes.setBit(165);
    f.tile({15, 25}).cb_type->dst_local[3077].nodes.clearBit(178);
    std::ostringstream without_sink_bridge;
    require(!fpga::auditNetRouteReachability(s.net, 2, without_sink_bridge) &&
                without_sink_bridge.str().find(
                    "SOURCE_GOAL goal=0 reached=1") != std::string::npos,
            "sink bypass did not require its real intermediate LOCAL");
    f.tile({15, 25}).cb_type->dst_local[3077].nodes.setBit(178);
    require(f.routingUnchangedWithLearnedDeadends(imported_state),
            "source-to-sink witness changed occupancy");
    require(!fpga::repairNetRouteGaps(s.net, 2, {}, 1),
            "state-limited repair succeeded");
    checkNormalizedReplayGap(route);
    require(f.unaffected_routes() == original_routes,
            "GAP normalization changed a sibling or foreign route");
    const auto normalized = f.state();
    require(!fpga::repairNetRouteGaps(s.net, 2, {}, 32768, 9) &&
                !fpga::repairNetRouteGaps(s.net, 2) &&
                f.routingUnchangedWithLearnedDeadends(normalized),
            "GAP Repair followed the bypass from a different source anchor");

    // Preserve both retained boundaries and give the first GAP a LOCAL relay.
    constexpr int relay = 178, bypass = 4002;
    const Coord start{16, 28}, end{15, 25};
    f.edge(start, end, relay, bypass, 241, 0);
    if (topology != GapReplayTopology::MissingBridge)
        f.arc({start.x, start.y, fpga::CB_NODE_DST, 242},
              {start.x, start.y, fpga::CB_NODE_LOCAL, relay});
    f.edge({12, 14}, {12, 17}, 256, bypass, 64);
    f.rebuild();
    if (topology == GapReplayTopology::PackedBridge)
    {
        auto &tile = f.tile(start);
        tile.input_joint_reservations_initialized = true;
        tile.input_local_reservations.emplace(relay, nullptr);
    }

    const auto before_relay = f.state();
    if (topology != GapReplayTopology::CompleteBypass)
    {
        require(!fpga::repairNetRouteGaps(s.net, 2) &&
                    f.routingUnchangedWithLearnedDeadends(before_relay),
                "GAP Repair used a missing or packed LOCAL relay");
        return;
    }

    require(router.repairTaskGaps(task, 2) && fpga::isRouteComplete(route),
            "production Repair did not close the two exact GAPs");
    require(f.tile(start).cb.local_busy.nodes.testBit(relay) &&
                !f.tile(start).isPinNodeLeased(relay),
            "intermediate LOCAL was not leased as a routing wire");
    require(f.unaffected_routes() == original_routes,
            "exact Repair changed a sibling or foreign route");
    check_complete_path(f, route, 13);
    f.state();

    const std::vector<fpga::RouteCutNode> cuts{{start, fpga::CB_NODE_LOCAL, relay}};
    const auto victims = fpga::findNetRouteCutVictims(cuts);
    require(victims.size() == 1 && victims.front().net == &s.net &&
                victims.front().binding_index == 2 &&
                fpga::unrouteNetRoutesFromNodes(victims, cuts, true),
            "repaired LOCAL did not have one eligible transit owner");
    require(fpga::hasRouteGaps(route) && !f.tile(start).cb.local_busy.nodes.testBit(relay) &&
                f.unaffected_routes() == original_routes,
            "cutting the LOCAL left the lease behind or changed a sibling");
    f.state();
    require(router.repairTaskGaps(task, 2), "preempted LOCAL bridge could not be repaired again");
    require(fpga::unrouteNetRoute(s.net, 2) && !f.tile(start).cb.local_busy.nodes.testBit(relay),
            "unrouting leaked the intermediate LOCAL");
    f.state();
}
// Replay a trapped local GAP and test exact retained repairs through a LOCAL bridge.
// Called by fanout_gap_replay_regression().

void fanout_gap_replay_regression()
{
    for (const auto topology :
         {GapReplayTopology::Captured, GapReplayTopology::MissingBridge,
          GapReplayTopology::PackedBridge, GapReplayTopology::CompleteBypass})
        run_gap_replay(topology);
}

// Example 067's audit found three SRCs and two intermediate DSTs free on a
// completed repaired segment. Reproduce the ownership hazard with that segment
// geometry: a gap repair borrows an intact same-source island after a sibling's
// different GAP. The two routes therefore do not have a common physical prefix
// through the borrowed hops. Retiring or rerouting the donor must not release
// the newly completed connection. All node names are generated patterns.
void gap_repair_island_ownership_regression(int mode)
{
    const bool alias = mode & 1, replace_donor = mode & 2, replica = mode & 4;
    GapCostProfile profile;
    Fixture f(12, 60);
    f.node_pattern = "pattern_gap_owner_" + std::to_string(mode);
    const Coord source{45, 1}, upper{40, 1}, start{40, 7}, mid{36, 7},
        lower{36, 9}, finish{36, 8}, out{37, 8};
    auto first = f.edge(source, upper, 144, 3079, 3075, 0);
    first.owns_landing = true;
    auto second = f.edge(upper, start, 3075, 99, 99);
    second.owns_landing = true;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start;
    gap.to = finish;
    gap.from_node_type = gap.to_node_type = fpga::CB_NODE_DST;
    gap.from_node = 99;
    gap.to_node = 248;
    Route request{f.pin(source, 144, true), first, second, gap};
    f.terminal(request, finish, 248, 100);
    auto &repaired = f.install(7001, std::move(request));
    if (replica)
    {
        // Same physical prefix represented by numeric edges. A common-prefix
        // comparison stops at its first difference from the CROSSBAR vector.
        auto numeric = [](Coord a, int ak, int an, Coord b, int bk, int bn)
        {
            Wire w;
            w.type = Wire::WIRE_ROUTE_EDGE;
            w.from = a;
            w.to = b;
            w.from_node_type = ak;
            w.from_node = an;
            w.to_node_type = bk;
            w.to_node = bn;
            return w;
        };
        Route second_request{
            f.pin(source, 144, true), numeric(source, 0, 144, source, 3, 3079),
            numeric(source, 3, 3079, upper, 4, 3075), second, gap};
        f.terminal(second_request, finish, 248, 100);
        f.install(7001, std::move(second_request));
        // Two registered representations of the same physical connection.
        auto &net = f.signal(7001).net;
        net.routes[1].to = net.routes[0].to;
        net.invalidateRouteLookup();
    }

    Wire island = gap;
    island.from = upper;
    island.from_node = 3075;
    island.to = start;
    island.to_node = 99;
    Route donor{f.pin(source, 144, true),
                first,
                island,
                f.edge(start, mid, 99, 3079, 3075),
                f.edge(mid, lower, 3075, 67, 67),
                f.edge(lower, finish, 67, 244, 248),
                f.edge(finish, out, 248, 261, 258)};
    donor[0].shared = donor[1].shared = true;
    f.terminal(donor, out, 258, 101);
    const int donor_id = alias ? 7002 : 7001;
    auto &donor_route = f.install(donor_id, std::move(donor));
    auto &donor_net = f.signal(donor_id).net;
    const size_t donor_index = alias ? 0 : (replica ? 2 : 1);
    if (alias)
    {
        donor_net.routes[donor_index].from = &f.signal(7001).driver;
        donor_net.invalidateRouteLookup();
    }

    // Give the donor an independent free one-hop replacement. Exact GAP repair
    // must still use the three existing island hops, with no source restart.
    f.edge(source, out, 144, 3600, 3601, 0);
    f.arc({out.x, out.y, fpga::CB_NODE_DST, 3601},
          {out.x, out.y, fpga::CB_NODE_LOCAL, 101});
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    auto signature = [](const Route &r)
    {
        std::ostringstream s;
        for (const auto &w : r)
            s << w.type << ':' << w.from.x << ',' << w.from.y << ':' << w.to.x
              << ',' << w.to.y << ':' << w.local << ':' << w.jump << ':'
              << w.dst << ':' << w.pos << ':' << w.shared << ':' << w.owns_dst
              << ':' << w.owns_landing << ':' << w.from_node_type << ':'
              << w.from_node << ':' << w.to_node_type << ':' << w.to_node
              << ';';
        return s.str();
    };
    const auto before = f.state();
    const auto donor_before = signature(donor_route);
    require(!fpga::repairNetRouteGaps(
                f.signal(7001).net, 0, [] { return true; }, 64, 200) &&
                before == f.state(),
            "cancelled gap repair changed owners or leases");
    fpga::resetRepairStatistics();
    require(fpga::repairNetRouteGaps(f.signal(7001).net, 0, {}, 64, 200),
            "three-hop borrowed island did not repair");
    const auto work = fpga::repairStatistics();
    require(work[fpga::RepairCounter::gap_expanded] == 4 &&
                work[fpga::RepairCounter::source_expanded] == 0,
            "island ownership fix changed the bounded local search");
    require(signature(donor_route) == donor_before &&
                fpga::hasRouteGaps(donor_route),
            "gap repair rewrote its different incomplete donor");
    check_complete_path(f, repaired, 5);
    f.state();
    if (replace_donor)
    {
        // This control needs the independent one-hop replacement so donor
        // teardown cannot borrow the repaired island again. Constrain that
        // route explicitly instead of assuming a shortest-path search.
        const auto binding = donor_net.routes[donor_index];
        const auto source_pin = donor_route.front();
        const auto sink_pin = donor_route.back();
        require(fpga::unrouteNetRoute(donor_net, donor_index), "donor teardown failed");
        require(fpga::routeUnboundNetFromSource(donor_net, binding, source_pin, sink_pin,
                                                {}, 64, 1),
                "ordinary routing did not use the independent donor replacement");
        check_complete_path(f, donor_route, 1);
    }

    else
        require(fpga::unrouteNetRoute(donor_net, donor_index),
                "donor teardown failed");
    require(
        f.tile(start).cb.src_busy.nodes.testBit(3079) &&
            f.tile(mid).cb.src_busy.nodes.testBit(67) &&
            f.tile(lower).cb.src_busy.nodes.testBit(244) &&
            f.tile(mid).cb.dst_busy.nodes.testBit(3075) &&
            f.tile(lower).cb.dst_busy.nodes.testBit(67),
        "donor replacement released the completed gap's five live resources");
    check_complete_path(f, repaired, 5);
    f.state();
    // Retiring this connection in turn must release its now-private segment;
    // the donor's independent replacement, if present, must remain intact.
    require(fpga::unrouteNetRoute(f.signal(7001).net, 0),
            "repaired connection teardown failed");
    if (replica)
    {
        auto &other = f.signal(7001).sinks[1].wires[0];
        check_complete_path(f, other, 5);
        require(
            f.tile(start).cb.src_busy.nodes.testBit(3079) &&
                f.tile(mid).cb.src_busy.nodes.testBit(67) &&
                f.tile(lower).cb.src_busy.nodes.testBit(244) &&
                f.tile(mid).cb.dst_busy.nodes.testBit(3075) &&
                f.tile(lower).cb.dst_busy.nodes.testBit(67),
            "primary teardown released its differently represented replica");
        require(fpga::unrouteNetRoute(f.signal(7001).net, 1),
                "replica teardown failed");
    }

    require(!f.tile(start).cb.src_busy.nodes.testBit(3079) &&
                !f.tile(mid).cb.src_busy.nodes.testBit(67) &&
                !f.tile(lower).cb.src_busy.nodes.testBit(244) &&
                !f.tile(mid).cb.dst_busy.nodes.testBit(3075) &&
                !f.tile(lower).cb.dst_busy.nodes.testBit(67),
            "retired gap left orphan transit leases");
    if (replace_donor)
    {
        require(f.tile(source).cb.src_busy.nodes.testBit(3600) &&
                    f.tile(out).cb.dst_busy.nodes.testBit(3601),
                "retiring the gap damaged its donor's replacement");
        check_complete_path(f, donor_route, 1);
    }

    std::printf("gap island ownership: alias=%d replace=%d replica=%d "
                "gap_expanded=%llu source_expanded=0 passed\n",
                alias, replace_donor, replica,
                static_cast<unsigned long long>(
                    work[fpga::RepairCounter::gap_expanded]));
}

// A former sink LOCAL remains in use by an intact same-source fabric path.
// Retiring the sink must preserve that path; retiring its last continuation
// must release both the CB bit and the old pin bit. This models the orphan
// LOCAL observed after destination moving, using synthetic topology/names.
void retired_local_pin_lease_regression(int mode) {
  const bool alias = mode & 1, whole_tree = mode & 2;
  Fixture f(12,52);
  f.node_pattern = "pattern_local_retirement";
  const Coord source{40,4}, middle{41,4}, sink{42,4};
  Route first{f.pin(source,144,true), f.edge(source,middle,144,10,11,0)};
  first.back().owns_landing = true;
  f.terminal(first,middle,11,113);
  auto &terminal = f.install(8001,std::move(first));
  auto graph = [&](Coord a, int ak, int an, Coord b, int bk, int bn) {
    f.arc({a.x,a.y,ak,an},{b.x,b.y,bk,bn});
    Wire w; w.type = Wire::WIRE_ROUTE_EDGE; w.from = a; w.to = b;
    w.from_node_type = ak; w.from_node = an;
    w.to_node_type = bk; w.to_node = bn;
    return w;
  };
  Route other{terminal[0],terminal[1]};
  for (auto &w : other) w.shared = true;
  other.push_back(graph(middle,4,11,middle,0,113));
  other.push_back(graph(middle,0,113,middle,3,12));
  other.push_back(graph(middle,3,12,sink,4,13));
  other.push_back(graph(sink,4,13,sink,0,114));
  other.push_back(f.pin(sink,114,false));
  const int continuation_id = alias ? 8002 : 8001;
  auto &continuation = f.install(continuation_id,std::move(other));
  auto &continuation_net = f.signal(continuation_id).net;
  const size_t continuation_index = alias ? 0 : 1;
  if (alias) {
    continuation_net.routes[continuation_index].from = &f.signal(8001).driver;
    continuation_net.invalidateRouteLookup();
  }
  // Install the committed numeric-edge leases as well as the PIN/CROSSBAR
  // leases reconstructed by Fixture::install(). No unowned busy bits are used.
  for (const auto &w : continuation) if (w.type == Wire::WIRE_ROUTE_EDGE) {
    auto &t = f.tile(w.to);
    if (w.to_node_type == fpga::CB_NODE_LOCAL) t.cb.local_busy.nodes.setBit(w.to_node);
    if (w.to_node_type == fpga::CB_NODE_SRC) t.cb.src_busy.nodes.setBit(w.to_node);
    if (w.to_node_type == fpga::CB_NODE_DST) t.cb.dst_busy.nodes.setBit(w.to_node);
  }
  f.rebuild(); f.device.rebuildIncomingDstMasks();
  check_complete_path(f,terminal,1);
  check_complete_path(f,continuation,2);
  f.state();
  require(fpga::unrouteNetRoute(f.signal(8001).net,0),"sink retirement failed");
  require(f.tile(middle).cb.local_busy.nodes.testBit(113),
          "sink retirement broke the live continuation");
  check_complete_path(f,continuation,2);
  f.state();
  require(whole_tree
      ? fpga::unrouteSourceRouteTree({{&continuation_net,continuation_index}})
      : fpga::unrouteNetRoute(continuation_net,continuation_index),
      "continuation retirement failed");
  require(!f.tile(middle).cb.local_busy.nodes.testBit(113) &&
          !f.tile(middle).pin_state.leased_nodes.testBit(113),
          "last continuation left an orphan pin lease");
  require(fpga::findNetOwnersByNode(f.tile(middle),fpga::CB_NODE_LOCAL,113).empty(),
          "retired LOCAL still has an owner");
  f.state();
  std::printf("retired local pin: alias=%d whole_tree=%d passed\n",alias,whole_tree);
}

// Exercise the SRC destination exception through forward tracing, not just a
// mask.
void directional_deadend_destination_regression()
{
    for (int mode : {0, 1, 2, 3, 4})
    {
        Fixture f(3, 5);
        Route topology{f.pin({0, 1}, 50, true),
                       f.edge({0, 1}, {1, 1}, 50, 10, 11, 0),
                       f.edge({1, 1}, {2, 1}, 11, 20, 21)};
        f.terminal(topology, {2, 1}, 21, 90);
        if (mode != 2)
            f.arc({1, 1, fpga::CB_NODE_DST, 11},
                  {1, 1, fpga::CB_NODE_LOCAL, 91});
        else
        {
            f.edge({3, 1}, {1, 1}, 23, 30, 24);
            f.arc({1, 1, fpga::CB_NODE_DST, 24},
                  {1, 1, fpga::CB_NODE_LOCAL, 91});
        }

        f.edge({1, 1}, {3, 1}, 11, 22, 23);
        f.rebuild();
        f.device.rebuildIncomingDstMasks();
        auto &source = f.tile({0, 1});
        source.cb.src_deadend.nodes.setBit(10);
        const bool destination_landing = mode != 0;
        const Coord goal = destination_landing ? Coord{1, 1} : Coord{2, 1};
        require(pnr::TraceRouteForward::isDeadend(source, 10, goal) !=
                    destination_landing,
                "SRC destination exception chose the wrong landing");
        if (mode == 4)
            f.tile({4, 1}).cb_coord = {1, 1};
        pnr::Docking docking;
        docking.local_terminal = [&](Tile &tile, int local, Route &terminal)
        {
            if (tile.coord != goal || local != (destination_landing ? 91 : 90))
                return false;
            terminal = {f.pin(goal, local, false)};
            return true;
        };
        if (mode == 3)
            docking.sink = [&](Tile &tile, int dst, bool, Route &terminal)
            {
                if (tile.coord != Coord{1, 1} || dst != 11)
                    return false;
                terminal = {f.pin({1, 1}, 91, false)};
                return true;
            };
        pnr::TraceRouteForward trace;
        trace.docking = &docking;
        require(
            trace.run(&source, fpga::CB_NODE_LOCAL, 50,
                      mode >= 3 ? Coord{4, 1} : goal) ==
                (mode == 1 || mode >= 3),
            "forward trace did not distinguish terminal and transit deadends");
        require(source.cb.src_deadend.nodes.testBit(10),
                "destination exception cleared a persistent SRC mark");
        // One free SRC in the reached Tile forbids learning an incoming mark.
        source.cb.src_deadend.nodes.clearBit(10);
        require(!pnr::TraceRouteForward::markDeadend(source, 10),
                "one failed continuation marked a Tile with a free SRC");
        f.tile({1, 1}).cb.src_deadend.nodes.setBit(20);
        require(!pnr::TraceRouteForward::markDeadend(source, 10),
                "one marked SRC hid another free SRC in the reached Tile");
        f.tile({1, 1}).cb.src_busy.nodes.setBit(22);
        require(!pnr::TraceRouteForward::markDeadend(source, 10),
                "changeable SRC occupancy established a persistent deadend");
        f.tile({1, 1}).cb.src_deadend.nodes.setBit(22);
        require(pnr::TraceRouteForward::markDeadend(source, 10),
                "all persistently marked SRCs did not establish the "
                "incoming deadend");
    }
    // An ineligible intermediate Tile remains usable for an unmarked jump.
    // A marked jump is admitted only when that very landing can host the sink.
    for (bool marked : {false, true})
    {
        for (bool place_in_middle : {false, true})
        {
            Fixture f(3, 4);
            Route topology{f.pin({0, 1}, 50, true),
                           f.edge({0, 1}, {1, 1}, 50, 10, 11, 0),
                           f.edge({1, 1}, {2, 1}, 11, 20, 21)};
            f.terminal(topology, {2, 1}, 21, 90);
            f.arc({1, 1, fpga::CB_NODE_DST, 11},
                  {1, 1, fpga::CB_NODE_LOCAL, 90});
            f.rebuild();
            if (marked)
                f.tile({0, 1}).cb.src_deadend.nodes.setBit(10);
            const Coord endpoint = place_in_middle ? Coord{1, 1} : Coord{2, 1};
            size_t probes = 0;
            pnr::Docking docking;
            docking.placement_allowed = [&](Tile &tile)
            {
                return tile.coord == endpoint;
            };
            docking.sink = [&](Tile &tile, int, bool, Route &terminal)
            {
                require(tile.coord == endpoint,
                        "Moving probed placement in an ineligible Tile");
                ++probes;
                terminal = {f.pin(endpoint, 90, false)};
                return true;
            };
            pnr::TraceRouteForward trace;
            trace.docking = &docking;
            const bool expected = !marked || place_in_middle;
            require(trace.run(&f.tile({0, 1}), fpga::CB_NODE_LOCAL, 50, {3, 1}) == expected,
                    "Moving confused placement eligibility with free transit");
            require(probes == (expected ? 1u : 0u),
                    "Moving called placement before checking eligibility");
        }
    }

}

// Check reverse marking, mask restoration, and angle-guided DST filtering.
void backward_dst_deadends_regression()
{
    Fixture f(3, 5);
    Route topology{f.pin({0, 1}, 50, true),
                   f.edge({0, 1}, {1, 1}, 50, 10, 11, 0),
                   f.edge({1, 1}, {2, 1}, 11, 20, 21)};
    f.terminal(topology, {2, 1}, 21, 90);
    f.edge({3, 1}, {1, 1}, 50, 30, 12, 0);
    f.arc({1, 1, fpga::CB_NODE_DST, 12}, {1, 1, fpga::CB_NODE_SRC, 20});
    f.rebuild();
    f.device.rebuildIncomingDstMasks();
    auto index = pnr::buildBackwardResolveIndex(f.device, {2, 1}, 5);
    auto &sink = f.tile({2, 1});
    auto &middle = f.tile({1, 1});
    require(!pnr::TraceRouteBackward::markDeadend(sink, 21, index),
            "free predecessor DST was marked as exhausted");
    const auto saved = middle.cb;
    middle.cb.dst_deadend.nodes.setBit(11);
    middle.cb.restoreLeases(saved);
    require(middle.cb.dst_deadend.nodes.testBit(11),
            "lease restoration erased a DST deadend");
    require(!pnr::TraceRouteBackward::markDeadend(sink, 21, index),
            "one marked DST hid another free DST in the predecessor Tile");
    middle.cb.dst_busy.nodes.setBit(12);
    require(!pnr::TraceRouteBackward::markDeadend(sink, 21, index),
            "changeable DST occupancy established a persistent deadend");
    middle.cb.dst_deadend.nodes.setBit(12);
    require(pnr::TraceRouteBackward::markDeadend(sink, 21, index),
            "all persistently marked predecessor DSTs did not mark the reverse jump");
    require(sink.cb.src_deadend.nodes == NodeMask{},
            "reverse exhaustion wrote the forward deadend mask");
    require(!pnr::TraceRouteBackward::isDeadend(sink, 21, {1, 1}, index),
            "reverse destination landing was rejected");
    pnr::BackwardTakeoffProbe probe =
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = 50;
        return tile.coord == Coord{0, 1} && src == 10;
    };
    auto result = pnr::traceBackwardToTakeoff(sink, NodeMask{0, 1} << 90,
                                              {0, 1}, index, probe);
    require(!result.success, "backward angle trace ignored a DST deadend");
    sink.cb.dst_deadend.nodes = {};
    middle.cb.dst_deadend.nodes = {};
    middle.cb.src_deadend.nodes.setBit(20);
    f.tile({0, 1}).cb.src_deadend.nodes.setBit(10);
    result = pnr::traceBackwardToTakeoff(sink, NodeMask{0, 1} << 90, {0, 1},
                                         index, probe);
    require(result.success,
            "backward angle trace incorrectly used SRC deadends");
    middle.cb.dst_deadend.nodes.setBit(11);
    result = pnr::traceBackwardToTakeoff(sink, NodeMask{0, 1} << 90, {4, 1},
                                         index, probe);
    require(result.success,
            "reverse destination exception used the old angle hint");
    for (bool marked : {false, true})
    {
        for (bool place_in_middle : {false, true})
        {
            Fixture transit(3, 4);
            Route route{transit.pin({0, 1}, 50, true),
                        transit.edge({0, 1}, {1, 1}, 50, 10, 11, 0),
                        transit.edge({1, 1}, {2, 1}, 11, 20, 21)};
            transit.terminal(route, {2, 1}, 21, 90);
            transit.arc({1, 1, fpga::CB_NODE_LOCAL, 51},
                        {1, 1, fpga::CB_NODE_SRC, 20});
            transit.rebuild();
            transit.device.rebuildIncomingDstMasks();
            auto reverse = pnr::buildBackwardResolveIndex(transit.device, {2, 1}, 4);
            if (marked)
                transit.tile({2, 1}).cb.dst_deadend.nodes.setBit(21);
            const Coord endpoint = place_in_middle ? Coord{1, 1} : Coord{0, 1};
            size_t probes = 0;
            pnr::BackwardTakeoffProbe driver =
                [&](Tile &tile, int, pnr::BackwardTakeoffChoice &choice)
            {
                require(tile.coord == endpoint,
                        "reverse Moving probed an ineligible placement Tile");
                ++probes;
                choice.local = place_in_middle ? 51 : 50;
                return true;
            };
            const auto traced = pnr::traceBackwardToTakeoff(
                transit.tile({2, 1}), NodeMask{0, 1} << 90, {3, 1}, reverse,
                driver, {}, nullptr, nullptr, 32768,
                [&](Tile &tile) { return tile.coord == endpoint; });
            const bool expected = !marked || place_in_middle;
            require(traced.success == expected,
                    "reverse Moving confused placement eligibility with transit");
            require(probes == (expected ? 1u : 0u),
                    "reverse Moving called an ineligible driver probe");
        }
    }

}

// Full reverse Takeoff uses DST marks, including its direct-source exception.
void takeoff_dst_deadends_regression()
{
    for (int mode : {0, 1, 2, 3})
    {
        Fixture f(3, 5);
        Route topology{f.pin({0, 1}, 50, true),
                       f.edge({0, 1}, {1, 1}, 50, 10, 11, 0),
                       f.edge({1, 1}, {2, 1}, 11, 20, 21)};
        f.terminal(topology, {2, 1}, 21, 90);
        f.arc({1, 1, fpga::CB_NODE_LOCAL, 51}, {1, 1, fpga::CB_NODE_SRC, 20});
        f.rebuild();
        f.device.rebuildIncomingDstMasks();
        auto &sink = f.tile({2, 1});
        f.tile({0, 1}).cb.src_deadend.nodes.setBit(10);
        f.tile({1, 1}).cb.src_deadend.nodes.setBit(20);
        if (mode != 0)
            sink.cb.dst_deadend.nodes.setBit(21);
        const Coord goal = mode >= 2 ? Coord{1, 1} : Coord{0, 1};
        auto index = pnr::buildBackwardResolveIndex(f.device, {2, 1}, 5);
        pnr::BackwardTakeoffProbe probe =
            [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = mode >= 2 ? 51 : 50;
            return tile.coord == goal && src == (mode >= 2 ? 20 : 10);
        };
        auto result = pnr::routeBackwardToTakeoff(
            sink, NodeMask{0, 1} << 90, mode == 3 ? Coord{4, 1} : goal, 16, 5,
            5, probe, &index);
        require(result.success == (mode != 1),
                "full Takeoff did not use directional deadends and destination "
                "exception");
        require(sink.cb.dst_deadend.nodes.testBit(21) == (mode != 0),
                "full Takeoff changed a DST deadend mark");
    }
}
