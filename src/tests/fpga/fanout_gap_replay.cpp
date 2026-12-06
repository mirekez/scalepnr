#include "route/RouteDump.h"
#include "FastSearch.h"
#include "RouteEndpoints.h"
#include "RoutePreemption.h"
#include "RouteHelpers.h"
#include "RegBunch.h"
#include "TimingPath.h"
#include "Device.h"
#include "JumpEncoding.h"
#include "Wire.h"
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
 else base.push_back(edge({3,tag},from,3001,3002,local));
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
))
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


// Verify the first failed search preserves the captured route except for the oriented GAP boundaries.
// Called by run_gap_grounding(), retained_suffix_node_cycle(), retained_suffix_tile_reentry(),
// run_retained_suffix_replay(), gap_parent_work_regression(), gap_saturated_frontier_regression(),
// fanout_retained_frontier_regression() and the typed shared GAP wrong-arrival control.


// Check one exhausted Fanouts repair against the surviving branches and the retry queue.
// Called by the captured GAP, window entry, remote Takeoff and long Grounding fixtures.
// Each live sibling can have a different route and lease owner.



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
    const auto *sources = pnr::RouteEndpoints::srcNodes(*(tile->cb_type),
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




// Compare exact free Grounding with protected terminal ownership across three retained GAPs.
// Called by fanout_gap_grounding_regression() for direct and two-JOINT controls.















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
    pnr::RouteDesign::ActiveRouteRequest repair(router, task, true);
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




// Compare bound and unbound audits, then reconnect to the exact retained input LOCAL.
// Called by grounding_preemption in retained_audit mode.


// Check captured bounded GAP Repair against an independent sink witness and an explicit connection.
// Called by grounding_preemption in retained_frontier and retained_frontier_capacity modes.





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









// Close a retained corridor GAP only when its source-reachable terminal is free.
// Called by the gap_source_completion_policy mode and repair_statistics_regression().

static constexpr Coord gap_cost_local_finish{6, 6};

static void gapCostFabric(Fixture &f, int fanout, bool nearby) {
  std::array<Coord, 99> corridor;
  if (nearby) {
    constexpr int radius = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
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


// End a GAP ancestry fixture at its explicitly retained DST.
// Called by gap_parent_work_regression() for the deep fabric and the return control.


// Check ancestry work in one bounded GAP search and verify path claims on Tile re-entry.
// Called by grounding_preemption for fpga.gap_parent_work.


// Verify the GAP trace and profile while preserving the original Grounding.
// Called by repair_statistics_regression().


// Match binding-scoped GAP counters and diagnostics to complete retained routes.
// Called by the repair_statistics mode in grounding_preemption().













// Scaling regression for the next Example 1 stop (Fanouts deadline). Samples
// repeatedly found exact-gap repair scanning every Tile-registered route's
// fragments for busy SRCs that have no reusable same-source incoming arc.
// Keep its (50,34)/DST256 -> (54,42)/DST544 gap, but reduce the unrelated
// fabric to 32 real transit owners crossing 16 search Tiles. No naked busy
// bits or vendor node names. Assert expensive-query counts, not wall time.
// The second case requires genuine same-source reuse and its owner checks.


// Check exact saturation and preserve normalized Grounding when no terminal path exists.
// Called by grounding_preemption for fpga.gap_saturated_frontier.



// Measure owner queries and edge coverage across three busy-SRC topologies.
// Called by grounding_preemption in busy_src_work and busy_src_work_reproduce modes.


// Keep both physical landing proofs of a shared SRC regardless of registration order.
// Called by typed_shared_gap_reuse_regression().


// Check live same-source reuse across typed departures and refuse reuse from a different DST.
// Called by the typed_shared_gap_reuse mode in grounding_preemption().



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


// Replay unavailable and exact bridges to a private mapped input and its replicas.
// Called by the private Grounding regressions and recursively for the disconnected control.




// Reject a cyclic tail after normalizing its retained outgoing SRC.
// Called by fanout_retained_suffix_regression() for exhausted searches at two budgets.


// Verify that exact GAP Repair accepts a third Tile visit and rejects a fourth.
// Called by fanout_retained_suffix_regression() for both visit-count controls.


// Verify the captured suffix, including physical reachability and failed-search boundaries.
// Called by fanout_retained_suffix_regression() with intact and broken terminal connections.




// Check cancellation and bounded GAP search against a captured cut with a synthetic frontier.
// Called by grounding_preemption.cpp for fanout_gap_budget, fanout_gap_probe_budget and gap_failure_location.

enum class GapReplayTopology
{
    Captured,
    CompleteBypass,
    MissingBridge,
    PackedBridge
};




// Replay a trapped local GAP and test exact retained repairs through a LOCAL bridge.
// Called by fanout_gap_replay_regression().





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
        pnr::RouteEndpoints docking;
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
            pnr::RouteEndpoints docking;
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
