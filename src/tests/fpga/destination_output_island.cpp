#include "route/RouteDump.h"
#include "RoutePreemption.h"
#include "SourceInputFixture.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <tuple>

using namespace routing_tests;
namespace {
using C=fpga::Coord;
using W=fpga::Wire;
using N=std::tuple<int,int,int,int>;
void init(SourceInputFixture& f,C at) {
  auto& t=f.tile(at);if(t.cb_type)return;
  auto& cb=f.device.cb_types.emplace_back();cb.type_id=cb.base_type_id=f.device.cb_types.size()-1;
  cb.name="FILL_ISLAND_MATRIX_"+std::to_string(cb.type_id);
  auto& tt=f.device.tile_types.emplace_back();tt.name="FILL_ISLAND_RESOURCE_"+std::to_string(cb.type_id);
  tt.type=t.type=fpga::Tile::TILE_LUTS;t.tile_type=&tt;t.cb_type=t.cb.type=&cb;
}
void slots(SourceInputFixture& f,C at,C cb_at,int bit) {
  init(f,at);init(f,cb_at);auto& t=f.tile(at);t.cb_coord=cb_at;
  if(at!=cb_at)f.tile(cb_at).attached_resource_tiles.push_back(&t);
  for(auto type:{fpga::ELEMENT_LUT5,fpga::ELEMENT_LUT1,fpga::ELEMENT_MUXF7}) {
    fpga::Element e;e.name="FILL_SLOT_"+std::to_string(type);e.type=type;e.bitmap_pos=bit;
    e.elements_to_left=int(type);
    t.tile_type->elements.push_back(e);
  }
  for(int site=0;site<2;++site)t.tile_type->sites.push_back(
      fpga::SiteModel{.name="FILL_SITE_"+std::to_string(site),.type="LOGIC",.pos=site});
}
void arc(SourceInputFixture& f,N a,N b) {
  auto[x,y,k,n]=a;auto[u,v,l,m]=b;init(f,{x,y});init(f,{u,v});
  SourceInputFixture::name(f.tile({x,y}),fpga::CBNodeNameType(k),n);
  SourceInputFixture::name(f.tile({u,v}),fpga::CBNodeNameType(l),m);
  auto& cb=*f.tile({x,y}).cb_type;
  if(k==3 && l==4) {
    fpga::CBType::ResolvedJump j;j.delta={u-x,v-y};j.target_tile_coord=true;
    j.target_cb_type_id=f.tile({u,v}).cb_type->type_id;j.node = m;
    auto& links=cb.dst_by_src[n];
    if(links.empty())links.push_back(j);
    else require(links.front().delta==j.delta && links.front().node==j.node,"conflicting captured jump");
    return;
  }
  require(x==u && y==v,"unexpected non-jump captured arc");
  if(k==0 && l==3)cb.local_src[n].nodes.setBit(m);
  else if(k==0 && l==1)cb.local_joint[n].nodes.setBit(m);
  else if(k==0 && l==0)cb.local_local[n].nodes.setBit(m);
  else if(k==4 && l==3)cb.dst_src[n].nodes.setBit(m);
  else if(k==4 && l==1)cb.dst_joint[n].nodes.setBit(m);
  else if(k==4 && l==0)cb.dst_local[n].nodes.setBit(m);
  else if(k==1 && l==1)cb.joint_joint[n].nodes.setBit(m);
  else if(k==1 && l==3)cb.joint_src[n].nodes.setBit(m);
  else if(k==1 && l==0)cb.joint_local[n].nodes.setBit(m);
  else require(false,"unsupported captured arc");
}
void install(SourceInputFixture& f,rtl::Net& net,rtl::Inst* from,const char* output,
             rtl::Inst* to,const char* input,std::vector<W> route) {
  require(pnr::commitPreparedRoute(route),"cannot install reference route");
  to->wires.push_back(std::move(route));auto& ws=to->wires.back();
  auto i=fpga::attachNetRoute(net,*to,to->wires.size()-1,from,to,output,input,
      SourceInputFixture::port(*to,input).makeNetName());fpga::registerNetRouteTiles(net,ws,i);
}

// Drain accepted angle-led suffixes as the scheduler does. A failed attempt
// without progress ends the task; no removed whole-route proof is invoked.
bool traceAffected(pnr::RouteDesign& router,pnr::RouteDesign::RouteTask& task) {
  for(size_t pass=0;pass<4*fpga::Device::current().tile_grid.size();++pass) {
    router.route_progress=false;
    router.route_recursion_budget=router.route_suffix_depth_limit;
    if(router.routeNetTask(task))return true;
    if(!router.route_progress) {
      std::cout<<"AFFECTED_TRACE_FAILED net="<<task.net_name<<" fanout="<<task.fanout
               <<" pass="<<pass<<" attempt="<<task.attempt
               <<" changed="<<router.route_changed<<" moving="<<router.moving_stage
               <<" prepared="<<task.endpoints_prepared<<'\n';
      if(task.net)fpga::dumpNetRouteHistory(*task.net,std::cout);
      return false;
    }
  }
  require(false,"angle-led affected output did not terminate");
  return false;
}
}

// Example 059, run 6: Destination Moving accepted a LUT5 at (38,1)/131.
// Its rehomed output endpoint had free Takeoffs, but all 527 reachable free
// nodes formed an island short of the unchanged load at (64,17). The next
// affected output failed immediately. Preserve the captured free component,
// resource/CB split, trigger arrival and output pin. Unrelated occupied exits
// are omitted, rather than represented by ownerless busy bits. This isolates
// a legal local Takeoff with a disconnected downstream route. Moving completes
// the trigger, tries placed Repair for the output and then tries moving its sink.
// The open control adds one bridge out of that same island. Textual names are
// synthetic throughout. Both cases exercise production Destination Moving.
// Exercise a closed island, an open bridge, a moved load, or one of two displaced GAPs.
// Called by destination_output_island_regression().
static void checkDestinationOutputIsland(int mode) {
  const bool move_load = mode == 3;
  const bool open = mode != 0;
  const bool preempt = mode == 2 || mode == 4;
  const bool exact_victim_gap = mode == 4;
  SourceInputFixture f(false,0,16,70,25);
  const C old{52,17},old_cb{53,17},candidate{38,1},cb{37,1},load{64,17},load_cb{63,17};
  const C alternate_load{65,18};
  slots(f,old,old_cb,6);slots(f,candidate,cb,4);slots(f,load,load_cb,0);
  slots(f,{42,1},{41,1},0);init(f,{58,12});
  auto input=[&](C at,const char* type,const char* port,int pos,int pin) {
    f.tile(at).tile_type->pin_map.nodes[{type,port,pos}].setBit(pin);
    f.tile(f.tile(at).cb_coord).cb_type->local_input_nodes.setBit(pin);
  };
  auto output=[&](C at,const char* type,int pos,int pin) {
    auto& t=f.tile(at);const int site=t.tile_type->sitePosForPlacedPos(pos);
    t.tile_type->pin_map.output_nodes[t.getNodeNum(type,"O",pos)+(site>=0?site*256:0)].setBit(pin);
    f.tile(t.cb_coord).cb_type->local_output_nodes.setBit(pin);
  };
  input(old,"LUT5","I4",139,89);input(candidate,"LUT5","I4",131,89);
  input(load,"LUT5","I0",3,87);input({42,1},"LUT5","I0",3,3900);
  if (move_load) {
    slots(f, alternate_load, alternate_load, 0);
    input(alternate_load, "LUT5", "I0", 3, 87);
  }
  output(old,"MUXF7",137,157);output(candidate,"MUXF7",129,157);
  auto* moving=f.cell("FILL_MOVING_31402","LUT5",{{"I4",false},{"O",true}},old,139);
  auto* sink=f.cell("FILL_LOAD_31403","LUT5",{{"I0",false}},load,3);
  auto* sibling=f.cell("FILL_BRANCH_LOAD","LUT5",{{"I0",false}},{42,1},3);
  auto* endpoint=f.cell("FILL_OUTPUT_ENDPOINT_2643","MUXF7",{{"I1",false},{"O",true}},old,137);
  endpoint->cell_ref->attributes["scalepnr_passthrough"]="source";
  auto* local=f.connect(*moving,"O",*endpoint,"I1");local->void_net=true;
  // Reproduce the generated endpoint too: its output LOCAL is reachable only
  // through the linked element, and it must move with its LUT while the load
  // stays put. Initialize reciprocal links after connecting the live cells.
  for (auto [at,bit] : {std::pair{old,6},std::pair{candidate,4}}) {
    auto& tile=f.tile(at);
    for(auto& element:tile.tile_type->elements) {
      if(element.type==fpga::ELEMENT_LUT5)element.right_blockers[bit]|=1u<<bit;
      if(element.type==fpga::ELEMENT_MUXF7)element.left_blockers[bit]|=1u<<bit;
    }
    tile.elements_right[fpga::ELEMENT_LUT5][bit]|=1u<<bit;
    tile.elements_left[fpga::ELEMENT_MUXF7][bit]|=1u<<bit;
  }
  auto* trigger=f.connect(*f.control,"O",*moving,"I4");
  auto* signal=f.connect(*endpoint,"O",*sink,"I0");
  auto& peer=SourceInputFixture::port(*sibling,"I0");
  peer.set(&rtl::Conn::fromBase(SourceInputFixture::port(*f.control,"O")));
  peer.port_ref->designator=SourceInputFixture::port(*f.control,"O").port_ref->designator;
  std::ifstream file(std::filesystem::path(__FILE__).parent_path()/"destination_output_island_frontier.txt");
  require(bool(file),"missing captured output frontier");size_t edges=0;
  for(std::string line;std::getline(file,line);) {
    if(line.empty() || line[0]=='#')continue;
    std::istringstream row(line);
    int x,y,k,n,u,v,l,m;require(bool(row>>x>>y>>k>>n>>u>>v>>l>>m),"invalid captured arc");
    arc(f,{x,y,k,n},{u,v,l,m});++edges;
  }
  require(edges==805,"captured output component lost edges");
  auto control_cb=f.control->tile->cb_coord;const int control_pin=f.control->tile->getOutputPinNodes("LUT6","O",f.control->pos).firstSetBit();
  // Keep a completed trigger trunk and its real ownership before relocation.
  auto prefix=f.edge(control_cb,{41,1},control_pin,3901,3378,true);
  install(f,*trigger,f.control,"O",sibling,"I0",{f.pin(control_cb,control_pin,true),prefix,
      f.terminal({41,1},3378,3900),f.pin({41,1},3900,false)});
  f.edge({41,1},cb,3378,3077,3074);
  arc(f,{37,1,4,3074},{37,1,1,62});arc(f,{37,1,1,62},{37,1,1,47});arc(f,{37,1,1,47},{37,1,0,89});
  install(f,*signal,endpoint,"O",sink,"I0",{f.pin(old_cb,157,true),
      f.edge(old_cb,load_cb,157,3902,3902,true),f.terminal(load_cb,3902,87),f.pin(load_cb,87,false)});
  if (open) {
    const auto output_arrival = move_load ? alternate_load : load_cb;
    f.edge({58,7},output_arrival,818,3903,3903);
    f.terminal(output_arrival,3903,87);
  }
  rtl::Net* victim=nullptr;
  if(preempt) {
    // The bridge needs Landing preemption. Compare bypasses that reach
    // the mapped input through the original DST and through an alternate DST.
    const C va{62,16},vb{65,18};slots(f,va,va,0);slots(f,vb,vb,0);
    output(va,"LUT5",3,201);input(vb,"LUT5","I0",3,202);
    auto* a=f.cell("FILL_TRANSIT_DRIVER","LUT5",{{"O",true}},va,3);
    auto* b=f.cell("FILL_TRANSIT_LOAD","LUT5",{{"I0",false}},vb,3);
    victim=f.connect(*a,"O",*b,"I0");
    auto transit=f.edge(load_cb,vb,3910,3911,3911);transit.joint=3904;
    auto& fabric=*f.tile(load_cb).cb_type;
    fabric.dst_src[3910].nodes.clearBit(3911);
    fabric.dst_local[3903].nodes.clearBit(87);
    arc(f,{63,17,4,3910},{63,17,1,3904});
    arc(f,{63,17,4,3903},{63,17,1,3904});
    arc(f,{63,17,1,3904},{63,17,0,87});
    fabric.joint_src[3904].nodes.setBit(3911);
    const int bypass_dst = exact_victim_gap ? 3911 : 3912;
    f.edge(load_cb, vb, 3910, 3912, bypass_dst);
    if (!exact_victim_gap)
      f.terminal(vb, bypass_dst, 202);
    install(f,*victim,a,"O",b,"I0",{f.pin(va,201,true),
        f.edge(va,load_cb,201,3910,3910,true),transit,
        f.terminal(vb,3911,202),f.pin(vb,202,false)});
  }
  for(auto& type:f.device.cb_types)type.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  auto& router=f.tech.route;router.moving_stage=router.complete_routes_only=router.preserve_routes=true;
  router.moving_focus_inst=moving;
  router.route_preemption_enabled=preempt;
  router.iteration_limit=router.route_recursion_budget=router.route_suffix_depth_limit=200;
  router.indexSourceRoute(trigger,f.control,"O");router.indexSourceRoute(signal,endpoint,"O");
  f.auditAll();
  pnr::RouteDesign::RouteTask task{f.control,moving,trigger,"O","I4",SourceInputFixture::port(*moving,"I4").makeNetName()};
  task.fanout=task.endpoints_prepared=true;
  std::vector<pnr::RouteDesign::RouteTask> affected;std::string reason;
  pnr::RouteDesign::RouteTask output_task{
      endpoint, sink, signal, "O", "I0",
      SourceInputFixture::port(*sink, "I0").makeNetName()};
  bool moved = false;
  std::string failure;
  try {
    moved = router.moveSinkAndReconnect(task, &affected, &task, &reason);
  } catch (const std::runtime_error &error) {
    failure = error.what();
  }
  require(router.routeTaskIsComplete(task) == open,
      "the trigger's completion disagrees with the parent placement result");
  require(router.routeTaskIsComplete(output_task),
      "failed move did not restore the output or successful move left it disconnected");
  require(std::none_of(affected.begin(), affected.end(), [&](const auto &next) {
        return next.net == signal && next.from == endpoint && next.to == sink;
      }), "Moving duplicated the output in its list of affected tasks");
  if (open) {
    require(moved && !router.route_stage_failed && failure.empty(),
        "Moving rejected the completed trigger: " + reason);
    require(router.pending_route_todo.empty(),
        "the repaired output was queued again");
    if (move_load)
      require(!f.tile(load_cb).isPinNodeLeased(87), "Moving retained the old Landing lease");
  } else {
    const auto &binding = signal->routes.at(0);
    require(binding.owner && fpga::isRouteComplete(binding.owner->wires.at(binding.route_index)) &&
            f.tile(load_cb).isPinNodeLeased(87) && moving->tile.peer == &f.tile(old),
        "closed output island lost the original route or its Landing");
    require(!f.tile(cb).isPinNodeLeased(89) &&
            std::ranges::any_of(trigger->routes, [&](auto &branch) {
              const auto *route = fpga::routeBindingStorage(branch);
              return branch.to == sibling && route && fpga::isRouteComplete(*route);
            }), "exhausted parent retries must release the trigger's Landing and keep its trunk");
    require(!moved && !router.route_stage_failed && failure.empty() &&
            reason.starts_with("recursive output") && reason.contains(output_task.net_name),
        "Moving did not report the isolated output after exhausting sink placements");
    require(router.pending_route_todo.empty(),
        "Moving requeued the exhausted output");
  }
  if (victim) {
    auto &binding = victim->routes.front();
    const auto *repaired = fpga::routeBindingStorage(binding);
    const int bypass_dst = exact_victim_gap ? 3911 : 3912;
    require(router.route_stats.preempt_success && repaired &&
            fpga::isRouteComplete(*repaired) && repaired->size() >= 3 &&
            repaired->front().from == C{62,16} && repaired->front().local == 201 &&
            (*repaired)[1].jump == 3910 && (*repaired)[1].dst == 3910 &&
            std::ranges::any_of(*repaired, [&](const W &wire) {
              const int src = wire.type == W::WIRE_CROSSBAR ? wire.jump :
                  wire.type == W::WIRE_ROUTE_EDGE &&
                      wire.from_node_type == fpga::CB_NODE_SRC ? wire.from_node : -1;
              return wire.from == load_cb && src == 3912 &&
                     fpga::routeAnchorDst(wire) == bypass_dst;
            }) && f.tile({65,18}).isPinNodeLeased(202),
        "preemption did not reconnect the transit owner's mapped input through its bypass");
    require(router.routeTaskIsComplete(task) && router.routeTaskIsComplete(output_task),
            "transit replacement disturbed the completed input or output");
  }
  require(moving->tile.peer==&f.tile(open ? candidate : old),"unexpected selected placement");
  require(endpoint->tile.peer==moving->tile.peer && endpoint->pos==(open ? 129 : 137),
      "generated endpoint was not rehomed/restored with its driver");
  require(sink->tile.peer==&f.tile(move_load ? alternate_load : load),
      "the affected output did not select the expected sink placement");
  f.auditAll();
}
// Check output rerouting and sink Moving after the selected Landing.
// Called by the three destination_output_island cases in landing_preemption().
void destination_output_island_regression(int mode) {
  checkDestinationOutputIsland(mode);
  if (mode == 0)
    checkDestinationOutputIsland(3);
  if (mode == 2)
    checkDestinationOutputIsland(4);
}
