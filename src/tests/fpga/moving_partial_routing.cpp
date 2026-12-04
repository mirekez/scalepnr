#include "RoutePreemption.h"
#include "RouteDump.h"
#include "SourceInputFixture.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <set>
#include <tuple>
#include <iostream>
using namespace routing_tests;
namespace {
using C=fpga::Coord;
using W=fpga::Wire;
using N=std::tuple<int,int,int,int>;
void init(SourceInputFixture& f,C at) {
  auto& t=f.tile(at);if(t.cb_type)return;
  auto& cb=f.device.cb_types.emplace_back();cb.type_id=cb.base_type_id=f.device.cb_types.size()-1;
  cb.name="FILL_PARTIAL_MATRIX_"+std::to_string(cb.type_id);
  auto& tt=f.device.tile_types.emplace_back();tt.name="FILL_PARTIAL_RESOURCE_"+std::to_string(cb.type_id);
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
    j.target_cb_type_id=f.tile({u,v}).cb_type->type_id;j.dsts.nodes.setBit(m);
    auto& links=cb.dst_by_src[n];
    if(links.empty())links.push_back(j);
    else require(links.front().delta==j.delta && links.front().dsts.nodes==j.dsts.nodes,"conflicting captured jump");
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
  else if(k==1 && l==0)cb.joint_local[n].nodes.setBit(m);
  else require(false,"unsupported captured arc");
}

}

// Example 062, chunk 6: Destination Moving timed out relocating a six-input
// LUT although its original input had a complete 39-node alternative. The
// only obstruction was (49,19)/SRC736 -> (50,18)/DST736, in a detached tail
// of an already-incomplete route. Two completed siblings do NOT use that jump.
// Keep all four captured route vectors, ownership flags, GAPs, resource/CB
// coordinates and the replacement path. Names are abstract numeric patterns.
// Unrelated chip congestion/inputs are omitted: this isolates current-position
// completion after free relocation fails, not the full chip frontier's cost.
// Compare relocation failure with explicit Grounding repair of a partial transit.
// Used by moving_partial_routing and moving_partial_routing_witness.
void moving_partial_routing_regression(int mode) {
  SourceInputFixture f(false,0,32,90,40);
  std::array<std::vector<W>,4> routes;
  std::vector<N> witness;
  std::ifstream file(std::filesystem::path(__FILE__).parent_path()/"moving_partial_routing_snapshot.txt");
  require(bool(file),"missing captured partial-routing snapshot");
  for(std::string line;std::getline(file,line);) {
    if(line.empty() || line[0]=='#')continue;
    std::istringstream in(line);char tag;in>>tag;
    if(tag=='N') {int x,y,k,n;in>>x>>y>>k>>n;witness.emplace_back(x,y,k,n);}
    else {
      require(tag=='W',"unknown captured record");int r,type; W w;
      fpga::WireEndpoint endpoint;
      in>>r>>w.from.x>>w.from.y>>w.to.x>>w.to.y>>endpoint.resource.x>>endpoint.resource.y
        >>type>>w.local>>w.pos>>w.jump>>w.route_jump>>w.dst>>w.joint>>w.joint2
        >>w.from_node_type>>w.from_node>>w.to_node_type>>w.to_node
        >>endpoint.resource_node>>endpoint.pin_dir>>w.shared>>w.owns_dst>>w.owns_landing;
      w.setEndpoint(endpoint);
      w.type=W::Type(type);require(r>=0 && r<4,"bad captured route index");routes[r].push_back(w);
    }
    require(bool(in),"incomplete captured record");
  }
  std::set<N> nodes;
  auto node=[&](C c,int k,int n) {
    if(n<0)return;
    init(f,c);SourceInputFixture::name(f.tile(c),fpga::CBNodeNameType(k),n);
    nodes.emplace(c.x,c.y,k,n);
  };
  auto edge=[&](C c,int k,int n,C to,int l,int m) {
    node(c,k,n);node(to,l,m);arc(f,{c.x,c.y,k,n},{to.x,to.y,l,m});
  };
  for(const auto& route:routes)for(const auto& w:route) {
    init(f,w.from);init(f,w.to);
    if(w.type==W::WIRE_GAP)continue; // a gap is NOT a physical bypass
    if(w.type==W::WIRE_TILE_PIN) {node(w.from,0,w.local);continue;}
    if(w.type==W::WIRE_ROUTE_EDGE) {
      edge(w.from,w.from_node_type,w.from_node,w.to,w.to_node_type,w.to_node);continue;
    }
    int kind=w.pos==0?0:4, n=w.local;
    for(int j:{w.joint2,w.joint})if(j>=0) {edge(w.from,kind,n,w.from,1,j);kind=1;n=j;}
    if(w.jump>=0) {
      edge(w.from,kind,n,w.from,3,w.jump);edge(w.from,3,w.jump,w.to,4,w.dst);
    } else edge(w.from,kind,n,w.from,0,route.back().local);
  }
  // Give the requester a free SRC into the same occupied sink-CB DST.
  for(auto &[x,y,kind,node_id] : witness)
    if(x==49 && y==19 && kind==fpga::CB_NODE_SRC && node_id==736) node_id=737;
  for(size_t i=1;i<witness.size();++i) {
    auto[x,y,k,n]=witness[i-1];auto[u,v,l,m]=witness[i];
    edge({x,y},k,n,{u,v},l,m);
  }
  // The partial victim needs a route for its old GAP as well as the new cut.
  // Both bypasses begin at its own arrivals, outside the requester witness.
  const C blocker_from{57,18}, blocker_to{53,20};
  constexpr int blocker_out = 3990, blocker_in = 3991, blocker_dst = 3992;
  f.edge(blocker_from,blocker_to,96,4000,mode == 1 ? blocker_dst : 3616);
  f.edge({49,19},{50,16},241,4000,192);
  std::vector<W> blocker_route;
  if (mode == 1)
  {
    // Own the old GAP's otherwise viable jump independently of the requester.
    slots(f,blocker_from,blocker_from,1);
    slots(f,blocker_to,blocker_to,1);
    edge(blocker_to,4,blocker_dst,blocker_to,3,3074);
    blocker_route = {f.pin(blocker_from,blocker_out,true),
        f.edge(blocker_from,blocker_to,blocker_out,4000,blocker_dst,true),
        f.terminal(blocker_to,blocker_dst,blocker_in),f.pin(blocker_to,blocker_in,false)};
    node(blocker_from,0,blocker_out); node(blocker_from,3,4000);
    node(blocker_to,0,blocker_in);
  }
  // Preserve actual site/slot identities and the resource/CB split.
  const std::array<C,5> resources{{{61,5},{59,4},{55,16},{51,20},{33,2}}};
  const std::array<C,5> cbs{{{62,5},{58,4},{54,16},{50,20},{32,2}}};
  const std::array<int,5> positions{{131,135,15,131,143}};
  for(size_t i=0;i<resources.size();++i)slots(f,resources[i],cbs[i],positions[i]/128*4+(positions[i]%128)/4);
  slots(f,{51,18},{50,18},1);
  auto output=[&](C r,int pos,int local) {
    auto& t=f.tile(r);auto& cb=f.tile(t.cb_coord);
    t.tile_type->pin_map.output_nodes[t.getNodeNum("LUT6","O",pos)+(pos/128)*256].setBit(local);
    cb.cb_type->local_output_nodes.setBit(local);
  };
  auto input=[&](C r,int pos,int local) {
    auto& t=f.tile(r);t.tile_type->pin_map.nodes[{"LUT6","I0",pos}].setBit(local);
    f.tile(t.cb_coord).cb_type->local_input_nodes.setBit(local);
  };
  output(resources[0],positions[0],routes[0].front().local);
  output(resources[4],positions[4],routes[3].front().local);
  for(int i=0;i<3;++i)input(resources[i+1],positions[i+1],routes[i].back().local);
  input({51,18},7,104);
  for(auto& cb:f.device.cb_types)cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  auto* victim_source=f.cell("FILL_DRIVER_101","LUT6",{{"O",true}},resources[0],positions[0]);
  auto* source=f.cell("FILL_DRIVER_103","LUT6",{{"O",true}},resources[4],positions[4]);
  std::array<rtl::Inst*,4> sinks;
  for(int i=0;i<3;++i)sinks[i]=f.cell("FILL_LOAD_"+std::to_string(107+i),"LUT6",{{"I0",false}},resources[i+1],positions[i+1]);
  sinks[3]=f.cell("FILL_LOAD_113","LUT6",{{"I0",false}},{51,18},7);
  for(auto* inst:{victim_source,source,sinks[0],sinks[1],sinks[2],sinks[3]})inst->outline.fixed=inst->pnr_completed=true;
  auto* victim_net=f.connect(*victim_source,"O",*sinks[0],"I0");
  for(int i=1;i<3;++i) {
    auto& p=SourceInputFixture::port(*sinks[i],"I0");
    p.port_ref->designator=SourceInputFixture::port(*victim_source,"O").port_ref->designator;
    p.set(&rtl::Conn::fromBase(SourceInputFixture::port(*victim_source,"O")));
  }
  auto* request_net=f.connect(*source,"O",*sinks[3],"I0");
  rtl::Net *blocker_net = nullptr;
  if (mode == 1)
  {
    output(blocker_from,7,blocker_out);
    input(blocker_to,7,blocker_in);
    auto *driver=f.cell("GAP_BLOCK_DRIVER","LUT6",{{"O",true}},blocker_from,7);
    auto *sink=f.cell("GAP_BLOCK_SINK","LUT6",{{"I0",false}},blocker_to,7);
    driver->outline.fixed=sink->outline.fixed=true;
    blocker_net=f.connect(*driver,"O",*sink,"I0");
    sink->wires.push_back(blocker_route);
    const auto binding=fpga::attachNetRoute(*blocker_net,*sink,0,driver,sink,"O","I0","gap_blocker");
    fpga::registerNetRouteTiles(*blocker_net,sink->wires.front(),binding);
  }
  // Restore captured partial route storage rather than pretending its GAPs
  // can be committed as connected wires. Lease only nodes with real owners;
  // auditAll verifies every registration, lease and physical driver afterward.
  for(int i=0;i<4;++i) {
    sinks[i]->wires.push_back(routes[i]);auto* net=i==3?request_net:victim_net;
    auto id=fpga::attachNetRoute(*net,*sinks[i],0,i==3?source:victim_source,sinks[i],"O","I0",
        SourceInputFixture::port(*sinks[i],"I0").makeNetName());
    fpga::registerNetRouteTiles(*net,sinks[i]->wires.front(),id);
  }
  for(auto[x,y,k,n]:nodes) {
    auto& t=f.tile({x,y});if(fpga::findNetOwnersByNode(t,fpga::CBNodeNameType(k),n).empty())continue;
    if(k==0)t.cb.local_busy.nodes.setBit(n);
    else if(k==1)t.cb.joint_busy.nodes.setBit(n);
    else if(k==3)t.cb.src_busy.nodes.setBit(n);
    else if(k==4)t.cb.dst_busy.nodes.setBit(n);
  }
  f.auditAll();
  require(witness.size()==39 && routes[0].size()==105 && routes[1].size()==13 && routes[2].size()==11 && routes[3].size()==20,"captured geometry changed");
  require(fpga::isRouteComplete(sinks[0]->wires[0]) && fpga::isRouteComplete(sinks[2]->wires[0]) &&
      fpga::hasRouteGaps(sinks[1]->wires[0]) && fpga::hasRouteGaps(sinks[3]->wires[0]),"incorrect captured completion state");
  const std::vector<fpga::RouteCutNode> cuts{{{50,18},fpga::CB_NODE_DST,736}};
  std::ostringstream blocker_before;
  if (blocker_net)
    fpga::dumpNetRouteHistory(*blocker_net,blocker_before);
  auto victims=fpga::findNetRouteCutVictims(cuts);
  require(victims.size()==1 && victims[0].net==victim_net && victims[0].binding_index==1,"exact Grounding DST must affect only the incomplete sibling");
  auto& router=f.tech.route;router.moving_stage=router.complete_routes_only=router.preserve_routes=true;
  router.moving_trunks_stage=false;router.route_preemption_enabled=true;
  router.route_recursion_budget=router.iteration_limit=router.route_suffix_depth_limit=200;
  router.indexSourceRoute(victim_net,victim_source,"O");router.indexSourceRoute(request_net,source,"O");
  pnr::RouteDesign::RouteTask task{source,sinks[3],request_net,"O","I0",SourceInputFixture::port(*sinks[3],"I0").makeNetName()};
  task.fanout=true;task.endpoints_prepared=true;
  require(!tracePlacedMovingConnection(router, task),"snapshot unexpectedly has a free completion");
  bool already_complete=false;std::string reason;std::vector<pnr::RouteDesign::RouteTask> affected;
  bool done=mode==1 ? tracePlacedMovingConnection(router, task, true)
      : router.moveUnfinishedCell(task,&affected,&task,&reason,false,&already_complete);
  std::cout<<"partial-current done="<<done<<" already_complete="<<already_complete<<" placement_groups="<<router.move_tried_placements.size()
      <<" cuts="<<router.route_stats.preempt_success<<" pending="<<router.pending_route_todo.size()<<" reason="<<reason<<'\n';
  if (mode != 1)
  {
    require(!done && !already_complete && !router.routeTaskIsComplete(task) &&
        router.route_stats.preempt_success == 0 && router.pending_route_todo.empty() &&
        affected.empty() && source->coord == C{33,2} && sinks[3]->coord == C{51,18},
        "relocation attempted to finish the request at the old sink: " + reason);
    for (int i : {0, 1, 2})
      require(sinks[i]->wires[0].size() == routes[i].size() &&
          fpga::hasRouteGaps(sinks[i]->wires[0]) == (i == 1),
          "relocation failure changed the transit owner or its siblings");
    f.auditAll();
    return;
  }
  require(done && router.move_tried_placements.empty(),
      "explicit current-position routing failed or attempted relocation");
  require(router.routeTaskIsComplete(task),
      "the request did not complete through the supplied path");
  require(router.route_stats.preempt_partial_victims > 0 &&
      !router.route_stats.preempt_complete_victims &&
      router.preempted_route_blockers.size() == 1 &&
      router.preempted_route_blockers.contains(victim_net->routes[1].route_name),
      "the request did not cut exactly the already-incomplete victim binding");
  require(router.repair_restart_todo.size() == 3 &&
      std::ranges::all_of(router.repair_restart_todo, [&](const auto &retry)
      { return retry.net == victim_net; }),
      "the unrepairable GAP did not schedule all three bindings of its released net");
  require(affected.empty() && source->coord==C{33,2} && sinks[3]->coord==C{51,18},
      "wire-only repair changed placement");
  for (int i : {0, 1, 2}) {
    const auto &binding = victim_net->routes[i];
    require(!binding.owner || binding.route_index >= binding.owner->wires.size() ||
        binding.owner->wires[binding.route_index].empty(),
        "failed GAP left a physical binding of the displaced net behind");
  }
  std::ostringstream blocker_after;
  fpga::dumpNetRouteHistory(*blocker_net,blocker_after);
  require(blocker_before.str()==blocker_after.str(),
      "failed GAP Repair changed the independently owned blocker");
  f.auditAll();
}
// Check an unchanged relocation attempt and a direct completion with an independently blocked victim GAP.
// Called by grounding_preemption for moving_partial_routing and moving_partial_routing_witness.
