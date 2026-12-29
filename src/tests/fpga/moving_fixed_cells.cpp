#include "SourceInputFixture.h"
#include "RouteEndpoints.h"
#include <cmath>

using namespace routing_tests;

// Older runs freeze placement, but later routing can preempt their transit.
// A fixed register must still be eligible for backward route-first relocation.
// The original position cannot route Q; (1,0) can route both Q and CE.
void moving_fixed_source_regression() {
  SourceInputFixture f(false);
  auto &router=f.tech.route;
  router.moving_stage=router.moving_trunks_stage=true;
  router.route_preemption_enabled=false;
  router.iteration_limit=router.route_suffix_depth_limit=200;
  f.source->outline.fixed=f.source->pnr_completed=true;
  for(auto &cb:f.device.cb_types) cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  pnr::RouteDesign::RouteTask task{f.source,f.sink,f.signal,"Q","I0","fixed_register_output"};
  task.endpoints_prepared=true;
  bool moved=false;std::string reason;
  require(router.moveUnfinishedTrunk(task,nullptr,&reason,nullptr,&moved),
      "fixed register was excluded from backward relocation: "+reason);
  require(moved && f.source->tile.peer==&f.tile({1,0}),
      "backward search missed the only feasible fixed-register placement");
  require(f.source->outline.fixed && !f.source->pnr_completed,
      "relocated register lost placement protection or kept stale run completion");
  require(std::isfinite(f.source->outline.x) && std::isfinite(f.source->outline.y),
      "standalone source move produced an invalid placement target");
  require(f.sink->tile.peer==&f.tile({0,0}) && f.control->tile.peer==&f.tile({6,0}),
      "source routing displaced an unrelated fixed endpoint");
  bool signal=false,enable=false;
  for(auto *net:{f.signal,f.enable})for(auto &binding:net->routes) {
    require(binding.owner && binding.route_index<binding.owner->wires.size() &&
        fpga::isRouteComplete(binding.owner->wires[binding.route_index]),
        "fixed source move left an incomplete output or CE input");
    signal|=net==f.signal;enable|=net==f.enable;
  }
  require(signal && enable,"fixed-source test missed output/control routing");
  require(router.route_stats.preempt_success==0,"free fixed-source move preempted another signal");
  f.audit();
}

// Reproduce the policy gate from the failed old-run LUT: the current position
// has no incoming path, while a reached nearby Tile has a free complete LUT6
// pair. Run the public destination-routing entry, not just a packing helper.
void moving_fixed_destination_regression() {
  SourceInputFixture f(false,0,16);
  auto logic=[&](fpga::Coord at) {
    for(auto type:{fpga::ELEMENT_LUT5,fpga::ELEMENT_LUT1}) {
      fpga::Element e;e.name="logic_pair_"+std::to_string(type);e.type=type;
      f.tile(at).tile_type->elements.push_back(e);
    }
    f.tile(at).tile_type->pin_map.nodes[{"LUT6","I0",3}].setBit(87);
    f.tile(at).cb_type->local_input_nodes.setBit(87);
  };
  logic({0,1});logic({4,1});
  auto *load=f.cell("completed_logic_83","LUT6",
      {{"I0",false},{"I1",false},{"I2",false},{"I3",false},
       {"I4",false},{"I5",false},{"O",true}},{0,1});
  auto &input=SourceInputFixture::port(*load,"I0");
  input.port_ref->designator=SourceInputFixture::port(*f.source,"Q").port_ref->designator;
  input.set(&rtl::Conn::fromBase(SourceInputFixture::port(*f.source,"Q")));
  load->outline.fixed=load->pnr_completed=true;
  f.source->outline.fixed=f.source->pnr_completed=true;
  f.edge({7,0},{4,1},141,201,202,true);f.terminal({4,1},202,87);
  for(auto &cb:f.device.cb_types)cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  auto &router=f.tech.route;
  router.moving_stage=router.complete_routes_only=true;
  router.route_preemption_enabled=false;
  router.iteration_limit=router.route_suffix_depth_limit=200;
  pnr::RouteDesign::RouteTask task{f.source,load,f.signal,"Q","I0","fixed_logic_input"};
  task.endpoints_prepared=true;
  std::vector<pnr::RouteDesign::RouteTask> affected;std::string reason;
  require(router.moveUnfinishedDestination(task,&affected,&reason,false),
      "fixed LUT was excluded from forward relocation: "+reason);
  require(load->tile.peer==&f.tile({4,1}) && load->pos==3,
      "forward search missed the only reached full-LUT placement");
  require(load->outline.fixed && !load->pnr_completed,
      "relocated LUT lost placement protection or kept stale run completion");
  require(std::isfinite(load->outline.x) && std::isfinite(load->outline.y),
      "standalone destination move produced an invalid placement target");
  require(f.source->tile.peer==&f.tile({7,0}) && f.source->pnr_completed,
      "destination routing moved or reopened its untouched fixed driver");
  const auto binding=f.signal->findRouteBinding(f.source,load,"Q","I0",task.net_name);
  require(binding.index<f.signal->routes.size(),"fixed destination move omitted its route binding");
  const auto &b=f.signal->routes[binding.index];
  require(b.owner && fpga::isRouteComplete(b.owner->wires[b.route_index]),
      "fixed destination move published an incomplete connection");
  require(router.route_stats.preempt_success==0,"free fixed-destination move preempted another signal");
  f.audit();
}

// §3.1.11: the only Q path must retrace a leased interior JUMP. Neither
// joining a source-connected prefix nor starting at a retained sink can win.
static void checkActiveRouteOverlap(bool typed) {
  SourceInputFixture f(false);
  auto &router=f.tech.route;
  router.moving_stage=router.moving_trunks_stage=true;
  router.complete_routes_only=true;
  router.route_preemption_enabled=false;
  router.iteration_limit=router.route_suffix_depth_limit=200;

  // Close all 33 default Landings. The old register has no Q exit; only
  // (1,0) can drive this corridor and receive the control input.
  const fpga::Coord candidate{1,0},a{1,2},b{0,2},sink{0,0};
  auto &landing=*f.tile(sink).cb_type;
  for(int n=0;n<32;++n) landing.dst_local[500+n].nodes.clearBit(87);
  landing.dst_local[800].nodes.clearBit(87);
  f.edge(candidate,a,141,3300,3301,true);
  const auto middle=f.edge(a,b,3301,3302,3303);
  f.edge(b,sink,3303,3304,3305);
  f.terminal(sink,3305,87);
  for(auto &cb:f.device.cb_types) cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();

  pnr::RouteDesign::RouteTask task{f.source,f.sink,f.signal,"Q","I0","backward_active_route_overlap"};
  task.endpoints_prepared=true;
  std::vector<fpga::Wire> partial{middle};
  if (typed) {
    partial = {pnr::makeRouteEdge(a,fpga::CB_NODE_DST,middle.local,a,fpga::CB_NODE_SRC,middle.jump),
               pnr::makeRouteEdge(a,fpga::CB_NODE_SRC,middle.jump,b,fpga::CB_NODE_DST,middle.dst)};
    partial.front().owns_from=true;
    partial.back().route_jump=middle.jump;
  }
  require(!fpga::isRouteComplete(partial),"overlap fixture unexpectedly has a complete route");
  require(pnr::commitPreparedRoute(partial),"cannot lease the interior JUMP");
  // A final compact JUMP has no following fragment to lease its arrival.
  // Reserve the unfinished route's anchor explicitly, as in moving_test.cpp.
  auto &arrival=f.tile(b).cb.dst_busy.nodes;
  if (!typed) {
    require(!arrival.testBit(middle.dst),"overlap fixture's arrival DST is already occupied");
    partial.back().owns_anchor=true;
    arrival.setBit(middle.dst);
  }
  f.sink->wires.push_back(std::move(partial));
  const auto index=fpga::attachNetRoute(*f.signal,*f.sink,0,f.source,f.sink,"Q","I0",task.net_name);
  fpga::registerNetRouteTiles(*f.signal,f.sink->wires.front(),index);
  router.indexSourceRoute(f.signal,f.source,"Q");
  auto leased=[&] {
    return f.tile(a).cb.dst_busy.nodes.testBit(middle.local) &&
           f.tile(a).cb.src_busy.nodes.testBit(middle.jump) &&
           f.tile(b).cb.dst_busy.nodes.testBit(middle.dst);
  };
  // Check both arrival nodes and the departure of the retained JUMP.
  // Called by checkActiveRouteOverlap() before and after the driver moves.
  require(leased(),"the existing JUMP must occupy both SRC and arrival DST before search");
  f.auditAll();

  bool moved=false;
  std::string reason;
  const bool routed=router.moveUnfinishedTrunk(task,nullptr,&reason,nullptr,&moved);
  require(routed,"Backward failed to retrace the active binding's JUMP: "+reason);
  require(moved && f.source->tile.peer==&f.tile(candidate),
      "Backward did not reach the only possible driver through the occupied corridor");
  const auto found=f.signal->findRouteBinding(f.source,f.sink,"Q","I0",task.net_name);
  require(found.index<f.signal->routes.size(),"missing replacement output binding");
  const auto &binding=f.signal->routes[found.index];
  require(binding.owner && binding.route_index<binding.owner->wires.size(),
      "replacement binding has no route storage");
  const auto &route=binding.owner->wires[binding.route_index];
  require(fpga::isRouteComplete(route),"repeated path did not complete the active fanout");
  require(std::count_if(route.begin(),route.end(),[&](const fpga::Wire &w) {
    return w.type==middle.type && w.from==middle.from && w.to==middle.to &&
           w.local==middle.local && w.jump==middle.jump && w.dst==middle.dst;
  })==1,"completed route must contain the exact original interior JUMP once");
  require(leased() && router.route_stats.preempt_success==0,
      "repeated JUMP lost its leases or required preemption");
  f.auditAll();
}
// Force a backward retrace over a leased interior JUMP in either wire encoding.
// Called by backward_active_route_overlap_regression().
// Each default Landing has a separate destination mask to disconnect from the test pin.

void backward_active_route_overlap_regression() {
  checkActiveRouteOverlap(false);
  checkActiveRouteOverlap(true);
}
// Verify that an active route can retrace its own compact or typed island.
// Called by the landing_preemption test runner for fpga.backward_active_route_overlap.
