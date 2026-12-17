#include "RoutePreemption.h"
#include "SourceInputFixture.h"
#include <tuple>
using namespace routing_tests;
namespace {
using C=fpga::Coord;
using W=fpga::Wire;
using Route=std::vector<W>;
using Node=std::tuple<int,int,int,int>;
void init(SourceInputFixture& f,C c) {
  auto& t=f.tile(c);if(t.cb_type)return;
  auto& cb=f.device.cb_types.emplace_back();cb.type_id=cb.base_type_id=f.device.cb_types.size()-1;
  cb.name="output_matrix_"+std::to_string(cb.type_id);
  auto& type=f.device.tile_types.emplace_back();type.name="output_resource_"+std::to_string(cb.type_id);
  type.type=t.type=fpga::Tile::TILE_LUTS;t.tile_type=&type;t.cb_type=t.cb.type=&cb;
}
void slots(SourceInputFixture& f,C c) {
  init(f,c);for(int bit=0;bit<8;++bit)for(auto type:{fpga::ELEMENT_LUT5,fpga::ELEMENT_LUT1}) {
    fpga::Element e;e.type=type;e.bitmap_pos=bit;e.name="slot_"+std::to_string(bit)+"_"+std::to_string(type);
    f.tile(c).tile_type->elements.push_back(e);
  }
}
void arc(SourceInputFixture& f,Node a,Node b) {
  auto[x,y,k,n]=a;auto[u,v,l,m]=b;init(f,{x,y});init(f,{u,v});auto& cb=*f.tile({x,y}).cb_type;
  SourceInputFixture::name(f.tile({x,y}),fpga::CBNodeNameType(k),n);
  SourceInputFixture::name(f.tile({u,v}),fpga::CBNodeNameType(l),m);
  if(k==fpga::CB_NODE_SRC && l==fpga::CB_NODE_DST) {
    auto& targets=cb.dst_by_src[n];if(!targets.empty())return;
    fpga::CBType::ResolvedJump j;j.delta={u-x,v-y};j.target_tile_coord=true;
    j.target_cb_type_id=f.tile({u,v}).cb_type->type_id;j.node = m;targets.push_back(j);return;
  }
  require(x==u && y==v,"unexpected non-jump coordinate change");
  if(k==0 && l==3)cb.local_src[n].nodes.setBit(m);
  else if(k==0 && l==0)cb.local_local[n].nodes.setBit(m);
  else if(k==4 && l==3)cb.dst_src[n].nodes.setBit(m);
  else if(k==4 && l==0)cb.dst_local[n].nodes.setBit(m);
  else if(k==4 && l==1)cb.dst_joint[n].nodes.setBit(m);
  else if(k==1 && l==1)cb.joint_joint[n].nodes.setBit(m);
  else if(k==1 && l==0)cb.joint_local[n].nodes.setBit(m);
  else require(false,"unsupported recorded edge");
}
Node node(C c,int kind,int id){return {c.x,c.y,kind,id};}
void install(SourceInputFixture& f,rtl::Net& net,rtl::Inst* source,rtl::Inst* sink,
             const char* port,Route route) {
  // Reconstruct the captured committed prefix / disconnected downstream
  // islands. Every bit is backed by a binding; no anonymous busy masks.
  auto lease=[&](C c,int kind,int id) {
    if(id<0)return;
    init(f,c);auto& cb=f.tile(c).cb;
    if(kind==0)cb.local_busy.nodes.setBit(id);
    if(kind==1)cb.joint_busy.nodes.setBit(id);
    if(kind==3)cb.src_busy.nodes.setBit(id);
    if(kind==4)cb.dst_busy.nodes.setBit(id);
  };
  for(auto& w:route) {
    init(f,w.from);init(f,w.to);
    if(w.type==W::WIRE_TILE_PIN) {
      lease(w.from,0,w.local);f.tile(w.from).pin_state.leased_nodes.setBit(w.local);
      SourceInputFixture::name(f.tile(w.from),fpga::CB_NODE_LOCAL,w.local);
    } else if(w.type==W::WIRE_CROSSBAR) {
      if(w.jump>=0) {
        arc(f,node(w.from,w.pos==0?0:4,w.local),node(w.from,3,w.jump));
        arc(f,node(w.from,3,w.jump),node(w.to,4,w.dst));
        lease(w.from,3,w.jump);
      } else if(w.joint>=0) {
        Node previous=node(w.from,4,w.local);
        for(int joint:{w.joint2,w.joint})if(joint>=0) {
          arc(f,previous,node(w.from,1,joint));previous=node(w.from,1,joint);
        }
        const size_t i=static_cast<size_t>(&w-route.data());
        require(i+1<route.size(),"terminal lacks endpoint");
        arc(f,previous,node(w.from,0,route[i+1].local));
      } else if(w.joint<0) {
        // The recorded terminal is direct; its following PIN defines LOCAL.
        const size_t i=static_cast<size_t>(&w-route.data());require(i+1<route.size(),"terminal lacks endpoint");
        arc(f,node(w.from,4,w.local),node(w.from,0,route[i+1].local));
      }
      if(w.pos!=0 && w.owns_dst)lease(w.from,4,w.local);
      if(w.owns_anchor)lease(w.to,4,w.dst);
      lease(w.from,1,w.joint);lease(w.from,1,w.joint2);
    } else if(w.type==W::WIRE_ROUTE_EDGE) {
      arc(f,node(w.from,w.from_node_type,w.from_node),node(w.to,w.to_node_type,w.to_node));
      lease(w.to,w.to_node_type,w.to_node);
    }
  }
  sink->wires.push_back(std::move(route));auto& stored=sink->wires.back();
  auto b=fpga::attachNetRoute(net,*sink,sink->wires.size()-1,source,sink,"O",port,
      SourceInputFixture::port(*sink,port).makeNetName());fpga::registerNetRouteTiles(net,stored,b);
}

}


// In Example 1, chunk 6, a register moved to a Tile where another register
// already had the same CE. Focused Moving failed after trying to continue the
// old source-connected prefix before checking the completed sibling's terminal.
// The fixture keeps the 17-fragment prefix, the portion shared with the
// sibling, and its DST -> JOINT -> CE terminal. Route bindings own the
// occupied nodes.
void destination_retained_shared_ce_regression(bool foreign) {
  SourceInputFixture f(false,0,16,45,27);
  slots(f,{42,17}); init(f,{35,11}); init(f,{36,11});init(f,{41,17});
  auto& bank=f.tile({35,11});
  for(int bit:{0,2}) {fpga::Element e;e.name="register_lane_"+std::to_string(bit);
    e.type=fpga::ELEMENT_FD;e.bitmap_pos=bit;bank.tile_type->elements.push_back(e);}
  for(auto [resource,cb]:std::vector<std::pair<C,C>>{{{42,17},{41,17}},{{35,11},{36,11}}}) {
    f.tile(resource).cb_coord=cb; f.tile(cb).attached_resource_tiles.push_back(&f.tile(resource));
  }
  f.tile({42,17}).tile_type->pin_map.output_nodes[
      f.tile({42,17}).getNodeNum("LUT6","O",131)].setBit(157);
  f.tile({41,17}).cb_type->local_output_nodes.setBit(157);
  for(int pos:{0,8}) bank.tile_type->pin_map.nodes[{"FDRE","CE",pos}].setBit(64);
  f.tile({36,11}).cb_type->local_input_nodes.setBit(64);
  auto* driver=f.cell("enable_driver_601","LUT6",{{"O",true}},{42,17},131);
  auto* peer=f.cell("completed_register_607","FDRE",{{"CE",false}},{35,11},0);
  auto* sink=f.cell("moved_register_613","FDRE",{{"CE",false}},{35,11},8);
  auto* net=f.connect(*driver,"O",*peer,"CE");
  auto& in=SourceInputFixture::port(*sink,"CE");
  in.set(&rtl::Conn::fromBase(SourceInputFixture::port(*driver,"O")));
  in.port_ref->designator=SourceInputFixture::port(*driver,"O").port_ref->designator;
  // Route the recorded retained prefix through a neighboring Tile at its
  // fourth jump. The private detour still returns to a different DST on
  // the previously visited Tile at (37,19).
  const std::vector<std::tuple<C,C,int,int,int>> hops={
    {{41,17},{37,17},157,3077,3074},{{37,17},{37,18},3074,22,26},
    {{37,18},{37,19},26,19,22},{{37,19},{38,19},22,23,23},
    {{38,19},{37,20},23,16,19},{{37,20},{37,22},19,64,64},
    {{37,22},{37,23},64,20,24},{{37,23},{37,24},24,17,20},
    {{37,24},{40,24},20,258,262},{{40,24},{41,25},262,546,546},
    {{41,25},{41,19},546,162,162},{{41,19},{37,19},162,3076,3073},
    {{37,19},{37,21},3073,65,65},{{37,21},{37,23},65,65,65},
    {{37,23},{37,22},65,242,246},{{37,22},{37,20},246,193,193}};
  Route retained{f.pin({41,17},157,true)};
  for(auto [a,b,input,src,dst]:hops) {init(f,a);init(f,b);
    retained.push_back(f.edge(a,b,input,src,dst,retained.size()==1));}
  Route complete(retained.begin(),retained.begin()+6);
  complete.push_back(f.edge({37,20},{36,11},19,901,1026));
  W terminal;terminal.from=terminal.to={36,11};terminal.local=1026;
  terminal.pos=1;terminal.joint=56;
  complete.push_back(terminal);complete.push_back(f.pin({36,11},64,false));
  complete.back().pos=peer->pos;
  install(f,*net,driver,peer,"CE",complete);
  for(size_t n=0;n<6;++n)retained[n].shared=true;
  install(f,*net,driver,sink,"CE",retained);
  for(auto& cb:f.device.cb_types)cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  f.auditAll();auto& r=f.tech.route;
  r.moving_stage=r.complete_routes_only=r.preserve_routes=true;
  r.moving_focus_inst=sink;r.route_preemption_enabled=false;
  r.iteration_limit=r.route_suffix_depth_limit=r.route_recursion_budget=200;
  r.indexSourceRoute(net,driver,"O");
  pnr::RouteDesign::RouteTask task{driver,sink,net,"O","CE",in.makeNetName()};
  task.fanout=true;task.endpoints_prepared=true;
  if(foreign)task.from=f.control;
  else {
    auto ordinary=task;
    require(!r.routeNetTask(ordinary),"ordinary tracing reused the occupied input LOCAL");
    f.auditAll();
  }
  const bool done = r.reuseMovedConnection(task);
  std::fprintf(stderr,"RETAINED_SHARED_CE done=%d foreign=%d continuations=%zu\n",
      done,foreign,size_t(r.route_stats.continuation_attempts));
  if(foreign) {require(!done,"borrowed a foreign CE terminal");f.auditAll();return;}
  auto found=net->findRouteBinding(driver,sink,"O","CE",task.net_name);
  require(done && found.index<net->routes.size(),"focused Moving missed the already completed shared CE input");
  auto& binding=net->routes[found.index];auto& result=binding.owner->wires[binding.route_index];
  require(fpga::isRouteComplete(result) && result.back().local==64 && result.back().shared,
      "shared CE replacement is not complete and shared");
  require(result.size()==2 && result.front().type==W::WIRE_FORK &&
      result.front().to==terminal.to && result.front().to_node_type==fpga::CB_NODE_JOINT &&
      result.front().to_node==terminal.joint && !result.front().owns_dst &&
      peer->wires.front().size()==complete.size(),
      "shared CE must branch at JOINT_56 and store only its input pin after that fork");
  require(r.route_stats.continuation_attempts==0 && r.route_stats.preempt_success==0,
      "shared CE replacement performed unnecessary prefix search or preemption");
  require(sink->coord.x==35 && sink->coord.y==11 && sink->pos==8,
      "shared CE replacement moved the register again");
  require(!f.tile({37,22}).cb.src_busy.nodes.testBit(20) &&
      !f.tile({37,20}).cb.dst_busy.nodes.testBit(193),"obsolete private prefix leases survived");
  f.auditAll();

  require(result.back().pos!=peer->wires.front().back().pos,
      "the shared input pins must represent different placement slots");
  const auto original=net->findRouteBinding(driver,peer,"O","CE",
      SourceInputFixture::port(*peer,"CE").makeNetName());
  require(fpga::unrouteNetRoute(*net,original.index),"cannot remove the original shared input");
  require(fpga::isRouteComplete(result) && result.size()==complete.size() &&
      result.front().type==W::WIRE_TILE_PIN && !result.back().shared &&
      f.tile({36,11}).isPinNodeLeased(64),
      "the surviving input lost its shared LOCAL lease when the owner was removed");
  f.auditAll();
}
// Verify same-source CE Repair and transfer the shared LOCAL when its owner is removed.
// Called by the destination_retained_shared_ce and destination_retained_shared_ce_foreign regressions.
