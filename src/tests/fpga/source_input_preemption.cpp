#include "RoutePreemption.h"
#include "SourceInputFixture.h"

using namespace routing_tests;

// Prove and repair a cut at the CE input of a fixed or newly placed sink.
// Used by the Moving Trunks preemption, reference Grounding, and closed controls.
void source_input_preemption_regression(int mode) {
  const bool control_only=mode==1;
  SourceInputFixture f(false,0,8);
  for (auto [at,type]:std::vector<std::pair<fpga::Coord,fpga::ElementType>>{
      {{4,2},fpga::ELEMENT_FD},{{5,2},fpga::ELEMENT_LUT5},{{5,2},fpga::ELEMENT_LUT1}}) {
    fpga::Element e;e.name="transit_owner_slot_"+std::to_string(type);e.type=type;
    f.tile(at).tile_type->elements.push_back(e);
  }
  f.tile({4,2}).tile_type->pin_map.output_nodes[f.tile({4,2}).getNodeNum("FDRE","Q",0)].setBit(170);
  f.tile({4,2}).cb_type->local_output_nodes.setBit(170);
  auto* driver=f.cell("transit_driver_47","FDRE",{{"Q",true}},{4,2});
  auto* receiver=f.cell("transit_receiver_53","LUT6",{{"I0",false}},{5,2});
  auto* victim=f.connect(*driver,"Q",*receiver,"I0");
  std::vector<fpga::Wire> route{SourceInputFixture::pin({4,2},170,true),
      f.edge({4,2},{6,0},170,1500,1503,true),
      f.edge({6,0},{1,0},1503,900,700),
      f.edge({1,0},{5,2},700,1501,1502),
      f.terminal({5,2},1502,87),SourceInputFixture::pin({5,2},87,false)};
  // Rejoin the retained Grounding at the exact DST held by the victim.
  f.edge({6,0},{5,2},1503,1504,1502);
  if(control_only)f.edge({6,0},{1,0},169,901,700,true);
  if(mode==2)f.tile({6,0}).cb_type->local_src[169].nodes.clearBit(900);
  for(auto&cb:f.device.cb_types)cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  require(pnr::commitPreparedRoute(route),"cannot install CE transit obstruction");
  receiver->wires.push_back(std::move(route));
  auto id=fpga::attachNetRoute(*victim,*receiver,0,driver,receiver,"Q","I0",victim->name);
  fpga::registerNetRouteTiles(*victim,receiver->wires[0],id);f.auditAll();
  auto& router=f.tech.route;router.moving_stage=router.moving_trunks_stage=!control_only;
  router.complete_routes_only=router.preserve_routes=true;
  router.route_preemption_enabled=true;
  router.iteration_limit=router.route_suffix_depth_limit=200;router.route_recursion_budget=200;
  if(control_only) {
    auto* probe=f.cell("control_input_probe_59","FDRE",{{"CE",false}},{1,0});
    auto& input=SourceInputFixture::port(*probe,"CE");
    input.port_ref->designator=SourceInputFixture::port(*f.control,"O").port_ref->designator;
    input.set(&rtl::Conn::fromBase(SourceInputFixture::port(*f.control,"O")));
    pnr::RouteDesign::RouteTask task{f.control,probe,f.enable,"O","CE","control_grounding_reference"};
    require(router.routeTaskOrFail(task,"control grounding reference",200),
        "ordinary routing cannot preempt the CE transit in the reference");
  } else {
    pnr::RouteDesign::RouteTask task{f.source,f.sink,f.signal,"Q","I0","register_output_61"};
    std::string reason;size_t released=0;bool moved=false,retryable=false;
    bool done = false;
    std::string failure;
    try {
      done = router.moveUnfinishedTrunk(
          task, nullptr, &reason, &released, &moved, &retryable);
    } catch (const std::runtime_error &error) {
      if (mode != 2)
        throw;
      failure = error.what();
    }
    f.auditAll();
    if (mode == 2) {
      require(!done && moved && router.route_stage_failed && !failure.empty(),
          "Moving did not stop when it could not repair the relocated CE");
      require(std::none_of(router.pending_route_todo.begin(), router.pending_route_todo.end(),
          [&](const auto &task){return task.net==f.enable || task.net==victim;}),
          "Moving deferred the failed input or its transit owner to a later pass");
      const auto &binding = victim->routes[id];
      require(binding.owner && binding.route_index < binding.owner->wires.size(),
          "hard routing failure lost the cut binding");
      const auto &retained = binding.owner->wires[binding.route_index];
      require(retained.size() >= 2 && retained.front().from == fpga::Coord{4,2} &&
          f.tile({4,2}).cb.src_busy.nodes.testBit(1500),
          "hard routing failure released the cut binding's Takeoff");
      return;
    }
    require(done,"Moving Trunks rejected the only legal bank: CE needs eligible transit preemption: "+reason);
    require(f.source->tile.peer==&f.tile({1,0}),"Moving Trunks missed the reference register bank");
    auto complete=[&](rtl::Net& net,rtl::Inst* from,rtl::Inst* to,const char* input) {
      return std::any_of(net.routes.begin(),net.routes.end(),[&](const auto& binding) {
        return binding.from==from && binding.to==to && binding.to_port==input &&
            binding.owner && binding.route_index<binding.owner->wires.size() &&
            fpga::isRouteComplete(binding.owner->wires[binding.route_index]);
      });
    };
    require(complete(*f.signal,f.source,f.sink,"I0"),"moved register output stayed unfinished");
    require(complete(*f.enable,f.control,f.source,"CE"),"moved register CE stayed unfinished");
  }
  if (control_only) {
    require(router.repair_restart_todo.size()==1 &&
        router.repair_restart_todo.front().net==victim,
        "foreign boundary did not schedule the released transit binding");
    std::vector<pnr::RouteDesign::RouteTask> retries;
    const auto resumed = router.routeRepairRestarts("control grounding reference",200,
                                                   false,nullptr,retries);
    require(!resumed.failed && retries.empty(),
        "ordinary Grounding could not route the released transit");
  }
  require(router.route_stats.preempt_success>0,"reference did not actually preempt CE transit");
  require(fpga::isRouteComplete(receiver->wires[victim->routes[0].route_index]),
      "source input routing returned before repairing the cut transit binding");
  require(router.pending_route_todo.empty(),
      "source input routing scheduled work after its blocking repairs");
  f.auditAll();
}
