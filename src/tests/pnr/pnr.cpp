#include "RoutePreemption.h"
#include "pnr.h"
#include "Tech.h"
#include "Device.h"
#include "JumpEncoding.h"
#include "Wire.h"
#include "RouteVCC.h"
#include "RouteClocks.h"

#include <array>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

void routingPressureRegression();

namespace {
void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}
NodeMask bit(int node) { return NodeMask{0, 1} << node; }

enum class MeshJumpIds { recorded, encoded };

// Build a four-direction mesh with one register per Tile.
// Used by the PnR fixtures and the single-Tile failure case.
void mesh(int width=6, int height=6, MeshJumpIds ids=MeshJumpIds::recorded) {
    auto& device = fpga::Device::current();
    device.tile_grid.clear(); device.tile_types.clear(); device.cb_types.clear();
    device.size_width=width; device.size_height=height;
    device.grid_spec.size={width,height};
    auto& type = device.tile_types.emplace_back();
    type.name="RUN_LOGIC"; type.type=fpga::Tile::TILE_LUTS;
    fpga::Element element{};
    element.name="REG0"; element.type=fpga::ELEMENT_FD;
    element.elements_to_left=fpga::ELEMENT_FD;
    type.elements.push_back(element);
    auto pin = [&](fpga::TilePinNameType direction, int resource, int local, const char* name) {
        type.pin_map.rememberResourcePinName(direction,resource,name);
        if (direction==fpga::TILE_PIN_INPUT) type.pin_map.input_nodes[resource]=bit(local);
        else type.pin_map.output_nodes[resource]=bit(local);
        type.pin_map.rememberLocalNames(direction,local,"LOCAL_"+std::to_string(local),"REG0",name);
        type.pin_map.rememberEndpointNames(direction,resource,local,"LOCAL_"+std::to_string(local),"REG0",name);
        type.pin_map.rememberEndpointRouteRef(direction,resource,local,"RUN_BOX");
    };
    pin(fpga::TILE_PIN_OUTPUT,1,0,"AQ");
    pin(fpga::TILE_PIN_INPUT,31,1,"AX");
    auto& cb=device.cb_types.emplace_back();
    cb.name="RUN_BOX"; cb.type_id=0;
    cb.rememberNodeName(fpga::CB_NODE_LOCAL,0,"LOCAL_0");
    cb.rememberNodeName(fpga::CB_NODE_LOCAL,1,"LOCAL_1");
    std::array<fpga::Coord,4> dirs{{{0,-1},{1,0},{0,1},{-1,0}}};
    std::array<int,32> jump_nodes{};
    NodeMask sources{};
    for (size_t index = 0; index < jump_nodes.size(); ++index) {
        const auto delta = dirs[index / 8];
        const int node = ids == MeshJumpIds::encoded
            ? fpga::jumpIndexForDelta(delta.x, delta.y, index % 8)
            : static_cast<int>(index);
        jump_nodes[index] = node;
        sources |= bit(node);
    }
    cb.local_src[0].nodes=sources;
    cb.local_output_nodes=bit(0); cb.local_input_nodes=bit(1);
    for (size_t index = 0; index < jump_nodes.size(); ++index) {
        const int i = jump_nodes[index];
        cb.rememberNodeName(fpga::CB_NODE_SRC,i,"SRC_"+std::to_string(i));
        cb.rememberNodeName(fpga::CB_NODE_DST,i,"DST_"+std::to_string(i));
        cb.dst_src[i].nodes=sources;
        cb.dst_local[i].nodes=bit(1);
        fpga::CBType::ResolvedJump jump{};
        jump.delta=dirs[index/8]; jump.target_cb_type_id=0; jump.dsts.nodes=bit(i);
        cb.dst_by_src[i].push_back(jump);
    }
    auto arc = [&](fpga::CBNodeNameType from_type,int from,fpga::CBNodeNameType to_type,int to) {
        cb.rememberConnName(from_type,from,to_type,to,*cb.nodeName(from_type,from),*cb.nodeName(to_type,to));
    };
    for (int i : jump_nodes) {
        arc(fpga::CB_NODE_LOCAL,0,fpga::CB_NODE_SRC,i);
        arc(fpga::CB_NODE_SRC,i,fpga::CB_NODE_DST,i);
        arc(fpga::CB_NODE_DST,i,fpga::CB_NODE_LOCAL,1);
        for (int j : jump_nodes) arc(fpga::CB_NODE_DST,i,fpga::CB_NODE_SRC,j);
    }
    cb.rebuildOutgoingSrcs(); cb.ensureDerivedMasks();
    device.tile_grid.resize(width*height);
    for (int y=0;y<height;++y) for(int x=0;x<width;++x) {
        auto& tile=device.tile_grid[y*width+x];
        tile.coord={x,y}; tile.cb_coord=tile.coord; tile.name=tile.coord;
        tile.type=fpga::Tile::TILE_LUTS; tile.tile_type=&type;
        tile.cb_type=tile.cb.type=&cb;
        tile.full_name="TILE_"+std::to_string(x)+"_"+std::to_string(y);
    }
    device.rebuildIncomingDstMasks();
}

struct Fixture {
    technology::Tech tech;
    Referable<rtl::Module>* parent;
    Referable<rtl::Module>* primitive;
    std::list<Referable<rtl::Cell>> cells;
    std::vector<rtl::Inst*> insts;
    // Initialize a placed-design fixture on the requested mesh topology.
    // Used by the PnR, clock, constant and Moving regression cases.
    Fixture(size_t count, int side=6, MeshJumpIds ids=MeshJumpIds::recorded) {
        mesh(side,side,ids); tech.init();
        tech.design.GND=nullptr; tech.design.VCC=nullptr;
        tech.place.write_debug_images=false;
        tech.sorting.config.maximum_runtime_seconds=0.1;
        tech.swapping.config.maximum_runtime_seconds=0.1;
        parent=&tech.design.modules.emplace_back(); parent->name="run_top";
        parent->is_blackbox=false; parent->nets.reserve(count);
        primitive=&tech.design.modules.emplace_back(); primitive->name="run_primitive";
        primitive->is_blackbox=true; primitive->parent_ref.set(parent);
        tech.design.top_cell.name="top"; tech.design.top_cell.type="top";
        tech.design.top_cell.module_ref.set(parent);
        tech.design.top.cell_ref.set(&tech.design.top_cell); tech.design.top.depth=0;
        for(size_t i=0;i<count;++i) {
            auto& cell=cells.emplace_back(); cell.name="cell_"+std::to_string(i);
            cell.type="FD"; cell.module_ref.set(primitive);
            cell.ports.reserve(3);
            rtl::Port input{}; input.name="D"; input.type=rtl::Port::PORT_IN;
            rtl::Port output{}; output.name="Q"; output.type=rtl::Port::PORT_OUT;
            cell.ports.emplace_back(std::move(input)); cell.ports.emplace_back(std::move(output));
            auto& inst=tech.design.top.insts.emplace_back();
            inst.cell_ref.set(&cell); inst.parent_ref.set(&tech.design.top);
            inst.depth=1; inst.cnt_inputs=1; inst.cnt_outputs=1; inst.cnt_clocks=1;
            inst.pos=-1; inst.coord={-1,-1}; inst.outline={5,5,false};
            inst.stats.max_deficit=double(count-i);
            inst.conns.reserve(3);
            for(auto& port:cell.ports) {
                auto& conn=inst.conns.emplace_back(); conn.port_ref.set(&port); conn.inst_ref.set(&inst);
            }
            auto& bunch=tech.estimate.data_outs.emplace_back(pnr::RegBunch{});
            bunch.reg=&inst; bunch.size=1; bunch.size_regs=bunch.size_regs_own=1;
            bunch.x=bunch.y=5; inst.bunch_ref.set(&bunch);
            insts.push_back(&inst);
        }
    }
    rtl::Net& connect(size_t from,size_t to) {
        auto& output=insts[from]->conns[1]; auto& input=insts[to]->conns[0];
        int id=output.port_ref->designator;
        if(id<=0) {
            id=parent->nets.size()+1;
            auto& net=parent->nets.emplace_back(); net.name="net_"+std::to_string(id);
            net.designators.push_back(id); output.port_ref->designator=id;
        }
        input.port_ref->designator=id; input.set(&output);
        return parent->nets[id-1];
    }
    void clock() {
        auto& device=fpga::Device::current();
        auto& type=device.tile_types.front(); auto& cb=device.cb_types.front();
        fpga::SiteModel site;
        site.name="CLOCK_SITE"; site.type="CLOCK_BUFFER"; site.pos=0;
        for (auto [name,node] : {std::pair{"O",2}, {"CLK",3}}) {
            auto direction=node==2?fpga::TILE_PIN_OUTPUT:fpga::TILE_PIN_INPUT;
            auto& pin=site.pins.emplace_back(); pin.port=name; pin.site_pos=0;
            pin.direction=node==2?fpga::Pin::PIN_OUTPUT:fpga::Pin::PIN_INPUT;
            type.pin_map.rememberResourcePinName(direction,node,name);
            (node==2?type.pin_map.output_nodes:type.pin_map.input_nodes)[node]=bit(node);
            cb.rememberNodeName(fpga::CB_NODE_LOCAL,node,"CLOCK_"+std::to_string(node));
        }
        type.sites.push_back(site);
        for(int y=-5;y<=5;++y) for(int x=-5;x<=5;++x)
            cb.local_by_local[2].push_back({{x,y},0,fpga::CB_NODE_LOCAL,bit(3)});
        auto& cell=cells.emplace_back(); cell.name="clock_source"; cell.type="CLOCK_BUFFER";
        cell.module_ref.set(primitive);
        auto& port=cell.ports.emplace_back(); port.name="O"; port.type=rtl::Port::PORT_OUT;
        port.designator=parent->nets.size()+1;
        auto& net=parent->nets.emplace_back(); net.name="clock_net"; net.designators.push_back(port.designator);
        auto& source=tech.design.top.insts.emplace_back(); source.cell_ref.set(&cell);
        source.parent_ref.set(&tech.design.top); source.depth=1; source.pos=0;
        source.coord={5,5}; source.outline={5/0.6F,5/0.6F,true};
        device.tile_grid.back().assign(&source);
        auto& output=source.conns.emplace_back(); output.port_ref.set(&port); output.inst_ref.set(&source);
        tech.buffers_ports.emplace("CLOCK_BUFFER","O");
        for(auto* inst:insts) {
            auto& pin=inst->cell_ref->ports.emplace_back(); pin.name="C";
            pin.type=rtl::Port::PORT_IN; pin.designator=port.designator; pin.index=1;
            auto& input=inst->conns.emplace_back(); input.port_ref.set(&pin);
            input.inst_ref.set(static_cast<Referable<rtl::Inst>*>(inst)); input.set(&output);
            inst->cnt_inputs=2;
        }
        tech.clocks.clocks_list.emplace_back(rtl::Clock{
            .name="run_clock", .conn_ptr=&output, .conn_name="clock_source.O", .period_ns=10, .duty=50});
        tech.prepareTimingLists();
    }
};

void planner() {
    Fixture f(9);
    // Shuffled rank, stable ties, an indivisible bunch and an unestimated cell.
    f.insts[7]->stats.max_deficit=100;
    f.insts[1]->bunch_ref.set(f.insts[7]->bunch_ref.peer);
    f.insts[8]->bunch_ref.clear();
    pnr::Pnr flow(f.tech); flow.run_cells=3; flow.plan();
    require(flow.runs.front().cells.size()==3,"wrong first run size");
    require(std::find(flow.runs.front().cells.begin(),flow.runs.front().cells.end(),f.insts[7])!=flow.runs.front().cells.end(),"critical group not first");
    require(std::find(flow.runs.front().cells.begin(),flow.runs.front().cells.end(),f.insts[1])!=flow.runs.front().cells.end(),"bunch split");
    std::unordered_set<rtl::Inst*> seen;
    for(auto& run:flow.runs) for(auto* cell:run.cells) {
        require(seen.insert(cell).second,"duplicate cell");
        require(!cell->pnr_pending&&!cell->pnr_completed&&!cell->tile.peer,"plan mutated physical state");
    }
    require(seen.size()==9,"planner lost orphan cell");
    flow.run_cells=1; flow.plan();
    require(flow.runs.front().cells.size()==2,"oversized bunch was split");
    flow.run_cells=0;
    bool rejected=false; try {flow.plan();} catch(const std::invalid_argument&) {rejected=true;}
    require(rejected,"zero target accepted");
    Fixture chains(5);
    chains.insts[0]->cell_ref->type="LUT6";
    chains.insts[1]->cell_ref->type="MUXF7";
    chains.insts[2]->cell_ref->type="MUXF8";
    chains.insts[3]->cell_ref->type="CARRY4";
    chains.insts[4]->cell_ref->type="CARRY4";
    chains.connect(0,1); chains.connect(1,2); chains.connect(3,4);
    pnr::Pnr chain_plan(chains.tech); chain_plan.run_cells=1; chain_plan.plan();
    require(chain_plan.runs.size()==2 && chain_plan.runs[0].cells.size()==3 &&
            chain_plan.runs[1].cells.size()==2,"strict mux/carry chain split across runs");
    Fixture shared(5);
    shared.insts[0]->cell_ref->type="LUT4";
    shared.insts[1]->cell_ref->type="LUT4";
    shared.insts[0]->bunch_ref.set(shared.insts[2]->bunch_ref.peer);
    shared.insts[1]->bunch_ref.set(shared.insts[3]->bunch_ref.peer);
    shared.connect(0,1); shared.connect(1,3); shared.connect(3,4);
    pnr::Pnr shared_plan(shared.tech); shared_plan.run_cells=2; shared_plan.plan();
    require(shared_plan.runs.size()==2 && shared_plan.runs.front().cells.size()==4 &&
            shared_plan.runs.back().cells.size()==1 && shared_plan.runs.back().cells.front()==shared.insts[4],
            "shared COMB network split across runs or crossed a register boundary");
    Fixture captures(4);
    captures.insts[0]->cell_ref->type="LUT4";
    captures.insts[0]->bunch_ref.set(captures.insts[1]->bunch_ref.peer);
    captures.connect(0,1); captures.connect(0,2); captures.connect(2,3);
    pnr::Pnr capture_plan(captures.tech); capture_plan.run_cells=3; capture_plan.plan();
    require(capture_plan.runs.size()==2 && capture_plan.runs.front().cells.size()==3 &&
            capture_plan.runs.back().cells.front()==captures.insts[3],
            "shared output lost a capture register or merged through its launch boundary");
    capture_plan.run_cells=2; capture_plan.plan();
    for(const auto& run:capture_plan.runs)
        require(run.cells.size()<=2,"optional shared-capture grouping exceeded the run budget");
    Fixture domains(6);
    domains.insts[0]->cell_ref->type="CLOCK_BUFFER";
    domains.insts[1]->cell_ref->type="CLOCK_BUFFER";
    for(size_t i=2;i<6;++i) domains.insts[i]->conns[0].port_ref->name="C";
    domains.connect(0,2); domains.connect(0,3);
    domains.connect(1,4); domains.connect(1,5);
    pnr::Pnr domain_plan(domains.tech); domain_plan.run_cells=2; domain_plan.plan();
    require(domain_plan.runs.size()==3,"clock domain collapsed into one indivisible group");
    for(auto& run:domain_plan.runs) for(size_t source=0;source<2;++source)
        if(std::find(run.cells.begin(),run.cells.end(),domains.insts[source])!=run.cells.end())
            require(std::find(run.cells.begin(),run.cells.end(),domains.insts[source?4:2])!=run.cells.end(),
                    "clock source admitted without its first consumer");
}

void sharedConePlacement() {
    Fixture f(5);
    auto& device=fpga::Device::current();
    fpga::Element lut{}; lut.name="LOGIC0"; lut.type=fpga::ELEMENT_LUT1;
    lut.elements_to_left=fpga::ELEMENT_LUT1;
    device.tile_types.front().elements.push_back(lut);
    device.cnt_luts=device.cnt_regs=36;
    for(size_t i=0;i<2;++i) {
        f.insts[i]->cell_ref->type="LUT1";
        f.insts[i]->cnt_clocks=0;
        f.insts[i]->bunch_ref.set(f.insts[i+2]->bunch_ref.peer);
    }
    f.tech.estimate.data_outs.pop_front();
    f.tech.estimate.data_outs.pop_front();
    for(size_t i=2;i<4;++i)
        f.insts[i]->bunch_ref->size_comb=f.insts[i]->bunch_ref->size_comb_own=1;
    auto* left=f.insts[0]->bunch_ref.peer;
    auto* right=f.insts[1]->bunch_ref.peer;
    auto* shared_capture=f.insts[4]->bunch_ref.peer;
    f.connect(0,1); f.connect(0,2); f.connect(1,3); f.connect(1,4);
    size_t stages=0;
    f.tech.placement_stage_completed=[&](const std::string& stage) {
        if(stage=="outline") return;
        ++stages;
        for(auto* cell:f.insts)
            require(cell->bunch_ref.peer && cell->tile.peer,
                    "shared calculation left a member unplaced");
        require(f.insts[0]->bunch_ref.peer==f.insts[2]->bunch_ref.peer &&
                    f.insts[1]->bunch_ref.peer==f.insts[3]->bunch_ref.peer &&
                    f.insts[0]->bunch_ref.peer!=f.insts[1]->bunch_ref.peer &&
                    f.insts[4]->bunch_ref.peer!=f.insts[1]->bunch_ref.peer,
                "shared calculation changed original local bunch ownership");
        for (auto [from, to] : {std::pair{0,1}, {0,2}, {1,3}, {1,4}})
            require(std::abs(f.insts[from]->coord.x-f.insts[to]->coord.x) +
                        std::abs(f.insts[from]->coord.y-f.insts[to]->coord.y) <= 3,
                    "shared calculation scattered a connected local edge");
    };
    pnr::Pnr flow(f.tech); flow.run_cells=5;
    const bool success=flow.run(true);
    require(success,"shared calculation placement failed: "+flow.failure);
    require(stages==3 && flow.runs.size()==1,"shared calculation lost a placement stage");
    require(f.insts[0]->bunch_ref.peer==left && f.insts[2]->bunch_ref.peer==left &&
            f.insts[1]->bunch_ref.peer==right && f.insts[3]->bunch_ref.peer==right && left!=right &&
            f.insts[4]->bunch_ref.peer==shared_capture && shared_capture!=right,
            "temporary shared-cone view changed original Estimate ownership");
}

void sharedConePackingScale() {
    constexpr size_t frozen_count = 72;
    constexpr size_t shared_count = 128;
    constexpr int side = 24;
    Fixture f(frozen_count + shared_count, side);
    auto& device = fpga::Device::current();
    auto& elements = device.tile_types.front().elements;
    elements.front().clock_group = 0;
    elements.front().clock_port = "PACK_CONTROL";
    fpga::Element second{};
    second.name = "REG1"; second.type = fpga::ELEMENT_FD;
    second.bitmap_pos = 1; second.elements_to_left = fpga::ELEMENT_FD;
    second.clock_group = 0; second.clock_port = "PACK_CONTROL";
    elements.push_back(second);
    fpga::Element lut{}; lut.name = "LOGIC0"; lut.type = fpga::ELEMENT_LUT1;
    lut.elements_to_left = fpga::ELEMENT_LUT1;
    elements.push_back(lut);
    device.cnt_regs = 2*side*side;
    device.cnt_luts = side*side;
    for (size_t root : {size_t{0}, frozen_count}) {
        f.insts[root]->cell_ref->type = "LUT1";
        f.insts[root]->cnt_clocks = 0;
    }
    for (size_t i = 1; i < frozen_count; ++i) f.connect(0, i);
    for (size_t i = frozen_count + 1; i < f.insts.size(); ++i)
        f.connect(frozen_count, i);
    // Each half uses a different shared-control signal. A merged 128-cell
    // pack overestimates two FD slots per tile and retries late failures.
    for (size_t i = frozen_count + 1; i < f.insts.size(); ++i) {
        rtl::Inst* inst = f.insts[i];
        Referable<rtl::Conn>* signal = &f.insts[i < frozen_count + 1 + shared_count/2 ? 1 : 2]->conns[1];
        auto& port = inst->cell_ref->ports.emplace_back();
        port.name = "PACK_CONTROL"; port.type = rtl::Port::PORT_IN;
        port.designator = signal->port_ref->designator;
        auto& input = inst->conns.emplace_back();
        input.port_ref.set(&port);
        input.inst_ref.set(static_cast<Referable<rtl::Inst>*>(inst));
        input.set(signal);
        inst->cnt_inputs = 2;
    }
    auto* shared_driver = &f.insts[frozen_count]->conns[1];
    for (size_t i = frozen_count + 1; i < f.insts.size(); ++i)
        require(f.insts[i]->conns[0].follow() == shared_driver,
                "shared packing fixture lost its common driver");

    std::vector<pnr::RegBunch*> original_bunches;
    for (auto* inst : f.insts) original_bunches.push_back(inst->bunch_ref.peer);
    std::vector<std::pair<fpga::Tile*, int>> frozen_positions;
    size_t packing_stages = 0, completed_runs = 0;
    f.tech.placement_stage_completed = [&](const std::string& stage) {
        if (stage != "packing") return;
        ++packing_stages;
        if (packing_stages != 2) return;
        require(frozen_positions.size() == frozen_count,
                "second packing stage started before the first run froze");
        for (size_t i = 0; i < frozen_count; ++i)
            require(f.insts[i]->tile.peer == frozen_positions[i].first &&
                        f.insts[i]->pos == frozen_positions[i].second &&
                        f.insts[i]->pnr_completed,
                    "later shared-cone packing moved a frozen earlier chunk");
        std::unordered_map<pnr::RegBunch*, size_t> packing_units;
        for (size_t i = frozen_count; i < f.insts.size(); ++i) {
            require(f.insts[i]->tile.peer && f.insts[i]->bunch_ref.peer,
                    "shared-cone member was not packed in its admitted run");
            ++packing_units[f.insts[i]->bunch_ref.peer];
        }
        size_t largest = 0;
        for (const auto& [bunch, size] : packing_units)
            largest = std::max(largest, size);
        require(f.tech.place.last_pre_smear.precise_tile_trials <= shared_count*8,
                "shared-cone pre-smear exceeded eight tile trials per cell: " +
                std::to_string(f.tech.place.last_pre_smear.precise_tile_trials) +
                " bunches=" + std::to_string(f.tech.place.last_pre_smear.bunches) +
                " largest=" + std::to_string(largest));
        require(largest <= 8 && f.tech.place.last_pre_smear.bunches >= shared_count/8,
                "shared calculation became one oversized packing unit: largest=" +
                std::to_string(largest) + " bunches=" +
                std::to_string(f.tech.place.last_pre_smear.bunches) + " trials=" +
                std::to_string(f.tech.place.last_pre_smear.precise_tile_trials));
    };
    pnr::Pnr flow(f.tech); flow.run_cells = shared_count;
    flow.run_completed = [&](const pnr::Pnr::Run& run) {
        ++completed_runs;
        if (completed_runs == 1) {
            require(run.cells.size() == frozen_count,
                    "shared-cone fixture did not admit its first component alone");
            for (size_t i = 0; i < frozen_count; ++i)
                frozen_positions.push_back({f.insts[i]->tile.peer, f.insts[i]->pos});
        } else if (completed_runs == 2) {
            require(run.cells.size() == shared_count,
                    "shared-cone fixture split its shared calculation across runs");
            for (size_t i = 0; i < frozen_count; ++i)
                require(f.insts[i]->tile.peer == frozen_positions[i].first &&
                            f.insts[i]->pos == frozen_positions[i].second,
                        "shared-cone finalization changed a frozen placement");
        }
    };
    const bool success = flow.run(true);
    require(success, "shared-cone scale placement failed: " + flow.failure);
    require(packing_stages == 2 && completed_runs == 2 && flow.runs.size() == 2,
            "shared-cone fixture did not exercise both placement chunks");
    for (size_t i = 0; i < f.insts.size(); ++i)
        require(f.insts[i]->bunch_ref.peer == original_bunches[i],
                "temporary packing units changed original bunch ownership");
}

void carryChainPlacementAcrossBunches() {
    Fixture f(3);
    auto& device = fpga::Device::current();
    fpga::Element carry{};
    carry.name = "CARRY0"; carry.type = fpga::ELEMENT_CARRY;
    carry.elements_to_left = fpga::ELEMENT_CARRY;
    device.tile_types.front().elements.push_back(carry);
    device.cnt_regs = 36;
    f.insts[1]->cell_ref->type = f.insts[2]->cell_ref->type = "CARRY4";
    f.insts[1]->cnt_clocks = f.insts[2]->cnt_clocks = 0;
    f.connect(1, 2);
    f.insts[1]->conns[1].port_ref->name = "CO";
    f.insts[2]->conns[0].port_ref->name = "CI";
    auto& control_port = f.insts[2]->cell_ref->ports.emplace_back();
    control_port.name = "S0"; control_port.type = rtl::Port::PORT_IN;
    auto& control = f.insts[2]->conns.emplace_back();
    control.port_ref.set(&control_port);
    control.inst_ref.set(static_cast<Referable<rtl::Inst>*>(f.insts[2]));
    control.set(&f.insts[0]->conns[1]);
    require(control.follow() == &f.insts[0]->conns[1],
            "carry fixture lost its unrelated control input");

    auto* root_bunch = f.insts[1]->bunch_ref.peer;
    auto* sink_bunch = f.insts[2]->bunch_ref.peer;
    require(root_bunch != sink_bunch,
            "carry fixture did not start with separate original bunches");
    f.tech.placement_stage_completed = [&](const std::string& stage) {
        if (stage != "outline") return;
        auto set_home = [](rtl::Inst& inst, float x, float y) {
            inst.outline.x = x; inst.outline.y = y;
            inst.bunch_ref->x = x; inst.bunch_ref->y = y;
        };
        set_home(*f.insts[1], 5, 5);
        set_home(*f.insts[2], 0, 0);
    };
    fpga::Tile* frozen_tile = nullptr;
    int frozen_pos = -1;
    size_t completed = 0;
    pnr::Pnr flow(f.tech); flow.run_cells = 2;
    flow.run_completed = [&](const pnr::Pnr::Run& run) {
        ++completed;
        if (completed == 1) {
            require(run.cells.size() == 1 && run.cells.front() == f.insts[0],
                    "carry fixture did not freeze its control source first");
            frozen_tile = f.insts[0]->tile.peer;
            frozen_pos = f.insts[0]->pos;
        } else if (completed == 2) {
            require(run.cells.size() == 2 && frozen_tile &&
                        f.insts[0]->tile.peer == frozen_tile &&
                        f.insts[0]->pos == frozen_pos,
                    "carry placement moved a frozen earlier chunk");
        }
    };
    const bool success = flow.run(true);
    require(success, "carry-chain placement failed: " + flow.failure);
    std::cout << "carry placement driver=(" << f.insts[1]->coord.x << ','
              << f.insts[1]->coord.y << ") sink=(" << f.insts[2]->coord.x
              << ',' << f.insts[2]->coord.y << ")\n";
    require(completed == 2 && flow.runs.size() == 2 &&
                f.insts[1]->tile.peer && f.insts[2]->tile.peer &&
                f.insts[2]->coord == f.insts[1]->coord + Coord{0, -1},
            "separate carry bunches lost their dedicated vertical adjacency");
    require(f.insts[0]->tile.peer == frozen_tile && f.insts[0]->pos == frozen_pos &&
                f.insts[1]->bunch_ref.peer == root_bunch &&
                f.insts[2]->bunch_ref.peer == sink_bunch,
            "carry-chain placement changed frozen placement or original ownership");
}

// Extending a frozen clock tree must search once for the new batch, not
// rediscover the same graph separately for every admitted register.
void incrementalClockBatch(size_t count=65) {
    Fixture f(count,10);
    f.clock();
    auto& device=fpga::Device::current();
    auto& cb=device.cb_types.front();
    cb.local_by_local[2].clear();
    for(int y=-9;y<=9;++y) for(int x=-9;x<=9;++x)
        cb.local_by_local[2].push_back({{x,y},0,fpga::CB_NODE_LOCAL,bit(3)});
    for(size_t i=0;i<f.insts.size();++i) {
        auto& inst=*f.insts[i];
        inst.pos=0; inst.coord=device.tile_grid[i].coord;
        device.tile_grid[i].assign(&inst);
        inst.pnr_pending=i!=0;
    }
    pnr::RouteClocks router(f.tech,device);
    require(router.routeDesign(f.tech.clocks),"initial clock failed");
    require(router.stats().routed==1,"initial clock did not route one sink");
    auto& net=f.parent->nets.back();
    require(net.routes.size()==1,"initial binding count");
    const auto old_id=net.routes.front().route_id;
    const auto old_wires=f.insts.front()->wires;
    f.insts.front()->pnr_completed=true;
    for(auto* inst:f.insts) inst->pnr_pending=false;
    require(router.routeDesign(f.tech.clocks),"retained clock extension failed");
    require(router.stats().routed==count-1,"extension skipped sinks");
    require(net.routes.size()==count&&net.routes.front().route_id==old_id,
            "clock extension replaced or duplicated retained binding");
    const auto& wires=f.insts.front()->wires;
    require(wires.size()==old_wires.size()&&wires.front().size()==old_wires.front().size(),
            "retained clock path changed");
    for(size_t i=0;i<wires.front().size();++i) {
        const auto& a=wires.front()[i]; const auto& b=old_wires.front()[i];
        require(a.type==b.type&&a.from.x==b.from.x&&a.from.y==b.from.y&&
                a.to.x==b.to.x&&a.to.y==b.to.y&&a.local==b.local&&a.jump==b.jump,
                "retained clock wire changed");
    }
    std::cout<<"incremental clock batch visited="<<router.stats().graph_nodes<<'\n';
    require(router.stats().graph_nodes<=101,
            "retained clock graph was searched repeatedly for the new sinks: "+
            std::to_string(router.stats().graph_nodes));
}

// Exercise both the small-tree and batched clock routers: after sink 1 fails,
// no later (physically reachable) sink may acquire a route.
void clockFailureStopsSinks() {
    for (size_t count : {size_t{5}, size_t{40}}) {
        Fixture f(count,10);
        f.clock();
        auto& device=fpga::Device::current();
        auto& cb=device.cb_types.front();
        cb.local_by_local[2].clear();
        for(int y=-9;y<=9;++y) for(int x=-9;x<=9;++x)
            cb.local_by_local[2].push_back({{x,y},0,fpga::CB_NODE_LOCAL,bit(3)});
        for(size_t i=0;i<f.insts.size();++i) {
            f.insts[i]->pos=0;
            f.insts[i]->coord=device.tile_grid[i].coord;
            device.tile_grid[i].assign(f.insts[i]);
        }
        device.tile_grid[1].cb.local_busy.nodes |= bit(3);
        device.tile_grid[1].pin_state.lease(3);
        pnr::RouteClocks router(f.tech,device);
        require(!router.routeDesign(f.tech.clocks),"blocked clock sink did not fail");
        require(router.stats().routed==1 && router.stats().failed==1,
                "clock router continued after the first failed sink");
        require(!f.insts[0]->wires.empty(),"clock router lost its completed first sink");
        for(size_t i=1;i<count;++i)
            require(f.insts[i]->wires.empty(),"clock router routed beyond the failed sink");
    }
}

void clockSourceDeadendPolicy() {
    constexpr int source_exit = 24, clock_output = 2, clock_input = 3;
    for (int mode = 0; mode < 3; ++mode) {
        Fixture f(1,10);
        f.clock();
        auto& device = fpga::Device::current();
        auto& cb = device.cb_types.front();
        auto& source = device.tile_grid.back();
        auto& sink = *device.getTile(source.coord.x - 1, source.coord.y);
        f.insts.front()->pos = 0;
        f.insts.front()->coord = sink.coord;
        sink.assign(f.insts.front());
        cb.local_by_local[clock_output].clear();
        cb.local_src[clock_output].nodes = bit(source_exit);
        cb.dst_src[source_exit].nodes = {};
        cb.dst_local[source_exit].nodes = bit(clock_input);
        cb.rememberConnName(fpga::CB_NODE_LOCAL, clock_output,
            fpga::CB_NODE_SRC, source_exit, "CLOCK_2", "SRC_24");
        cb.rememberConnName(fpga::CB_NODE_DST, source_exit,
            fpga::CB_NODE_LOCAL, clock_input, "DST_24", "CLOCK_3");
        cb.rebuildOutgoingSrcs();
        device.rebuildIncomingDstMasks();
        if (mode == 0) source.cb.src_deadend.nodes.setBit(source_exit);
        if (mode == 2) {
            sink.cb.local_busy.nodes.setBit(clock_input);
            sink.pin_state.lease(clock_input);
        }
        pnr::RouteClocks router(f.tech,device);
        const bool complete = router.routeDesign(f.tech.clocks);
        require(complete == (mode != 2),
            "clock router confused destination completion with a blocked terminal");
        require(source.cb.src_deadend.nodes.testBit(source_exit) == (mode == 0),
            "clock routing changed a persistent deadend mask");
        if (mode != 2) {
            require(f.insts.front()->wires.size() == 1 &&
                        fpga::isRouteComplete(f.insts.front()->wires.front()) &&
                        source.cb.src_busy.nodes.testBit(source_exit) &&
                        sink.cb.dst_busy.nodes.testBit(source_exit),
                "clean clock SRC control did not commit its physical route");
        } else {
            require(f.insts.front()->wires.empty() &&
                        !source.cb.src_busy.nodes.testBit(source_exit) &&
                        !source.cb.src_deadend.nodes.testBit(source_exit),
                "failed clock route leaked leases or wrote a deadend mark");
        }
    }
}

void clockRepairCleanup() {
    Fixture f(2);
    f.clock();
    auto& device=fpga::Device::current();
    for(size_t i=0;i<f.insts.size();++i) {
        f.insts[i]->pos=0; f.insts[i]->coord=device.tile_grid[i].coord;
        device.tile_grid[i].assign(f.insts[i]);
    }
    pnr::RouteClocks router(f.tech,device);
    require(router.routeDesign(f.tech.clocks),"initial clock failed");
    auto& net=f.parent->nets.back();
    auto& root=device.tile_grid.back();
    require(fpga::unrouteNetRoute(net,0),"first clock branch not removed");
    require((root.cb.local_busy.nodes&bit(2))!=NodeMask{},"surviving clock root lost lease");
    require(fpga::unrouteNetRoute(net,1),"last clock branch not removed");
    require((root.cb.local_busy.nodes&bit(2))==NodeMask{},
            "removed clock tree left its root leased, preventing repair");
    require((root.pin_state.leased_nodes&bit(2))==NodeMask{},"clock root pin lease leaked");
    require(router.routeDesign(f.tech.clocks),"clock tree cannot be rebuilt after cleanup");
    require(router.stats().routed==2,"repaired clock sinks missing");
}

void routingAwarePacking() {
    // Packing space is free at the requested Tile; only its routing fabric
    // is occupied. Later-run packing must choose a nearby alternative, without
    // altering a single lease. First-run packing must retain its old choice.
    for (bool aware : {false, true}) {
        Fixture f(1);
        auto& device = fpga::Device::current();
        auto& place = f.tech.place;
        place.fpga = &device; place.tile_grid = &device.tile_grid;
        place.fpga_width = place.fpga_height = 6;
        place.aspect_x = place.aspect_y = 0.6F;
        place.routing.enabled = aware;
        auto& busy = device.tile_grid[3*6+3];
        for (int i=0; i<16; ++i) busy.cb.src_busy.nodes.setBit(i);
        const NodeMask leases = busy.cb.src_busy.nodes;
        auto result = place.preSmearBunches(f.insts);
        require(result.reserved_cells == 1, "routing-aware reservation lost a cell");
        auto& reservation = place.bunch_reservations.at(f.insts[0]->bunch_ref.peer);
        Coord selected = reservation.placements.front().coord;
        require((selected == Coord{3,3}) != aware,
                "packing ignored occupied routing, or changed first-run behavior");
        require(std::abs(selected.x-3)+std::abs(selected.y-3) <= 2,
                "congestion preference made a distant placement jump");
        require(busy.cb.src_busy.nodes == leases, "packing changed routing leases");
        // Exercise the ordinary per-cell fallback independently of reservations.
        require(place.tryAddTimingAware(*f.insts[0], fpga::ELEMENT_FD, {3,3}) >= 0,
                "routing-aware fallback could not pack");
        require((f.insts[0]->coord == Coord{3,3}) != aware,
                "per-cell fallback bypassed routing preference");
    }
    // A fixed home remains mandatory even if its CB is busy.
    Fixture f(1);
    auto& device = fpga::Device::current();
    auto& place = f.tech.place;
    place.fpga=&device; place.tile_grid=&device.tile_grid;
    place.fpga_width=place.fpga_height=6; place.aspect_x=place.aspect_y=0.6F;
    place.routing.enabled=true;
    f.insts[0]->outline.fixed=true;
    device.tile_grid[21].cb.dst_busy.nodes.setBit(0);
    require(place.preSmearBunches(f.insts).reserved_cells == 1,
            "fixed cell was rejected by a soft routing preference");
    require(place.bunch_reservations.at(f.insts[0]->bunch_ref.peer).placements.front().coord == Coord{3,3},
            "routing pressure moved a fixed cell");
}

void duplicateRectangleSearch() {
    Fixture f(3);
    auto& device = fpga::Device::current();
    auto& place = f.tech.place;
    place.fpga = &device; place.tile_grid = &device.tile_grid;
    place.fpga_width = place.fpga_height = 6;
    place.aspect_x = place.aspect_y = 0.6F;
    for (size_t i = 0; i < 2; ++i) f.insts[i]->outline.fixed = true;
    auto* bunch = f.insts[0]->bunch_ref.peer;
    f.insts[1]->bunch_ref.set(bunch);
    bunch->size = bunch->size_regs = bunch->size_regs_own = 2;
    std::vector<rtl::Inst*> members{f.insts[0], f.insts[1]};

    // The two fixed members demand one position. Every envelope must fail and
    // restore its preview, including transposed and expanded rectangles. The
    // 6x6 grid admits 13 distinct oriented shapes. The second member finds
    // its only fixed tile full, so only the first member reaches reserve.
    auto first = place.preSmearBunches(members);
    require(first.bunches == 1 && first.reserved_cells == 2 &&
                first.failed_bunches == 1 && first.precise_tile_trials == 13 &&
                place.bunch_reservations.empty(),
            "duplicate rectangle search repeated a failed shape");
    require(!f.insts[0]->tile.peer && !f.insts[1]->tile.peer,
            "failed rectangle search retained trial placements");

    // A later reservation call sees changed occupancy and must search afresh.
    require(device.getTile(4, 3)->tryAddAt(f.insts[2], 0) == 0,
            "cannot occupy rectangle regression tile");
    auto second = place.preSmearBunches(members);
    require(second.bunches == 1 && second.failed_bunches == 1 &&
                second.precise_tile_trials > 0 &&
                second.precise_tile_trials < first.precise_tile_trials &&
                place.bunch_reservations.empty(),
            "rectangle search reused stale shapes across reservation calls");
    require(!f.insts[0]->tile.peer && !f.insts[1]->tile.peer &&
                f.insts[2]->tile.peer == device.getTile(4, 3),
            "rectangle rollback changed fixed members or existing occupancy");
    require(device.getTile(4, 3)->unassign(f.insts[2]),
            "cannot clear rectangle regression occupancy");

    Fixture legal(2);
    auto& legal_device = fpga::Device::current();
    auto& legal_place = legal.tech.place;
    legal_place.fpga = &legal_device; legal_place.tile_grid = &legal_device.tile_grid;
    legal_place.fpga_width = legal_place.fpga_height = 6;
    legal_place.aspect_x = legal_place.aspect_y = 0.6F;
    legal.insts[1]->bunch_ref.set(legal.insts[0]->bunch_ref.peer);
    std::vector<rtl::Inst*> legal_members{legal.insts[0], legal.insts[1]};
    auto accepted = legal_place.preSmearBunches(legal_members);
    const auto& placements = legal_place.bunch_reservations.at(
        legal.insts[0]->bunch_ref.peer).placements;
    require(accepted.bunches == 1 && accepted.failed_bunches == 0 &&
                accepted.precise_tile_trials == 2 && placements.size() == 2 &&
                placements[0].inst == legal.insts[0] &&
                placements[0].coord == Coord{3, 3} && placements[0].pos == 0 &&
                placements[1].inst == legal.insts[1] &&
                placements[1].coord == Coord{4, 3} && placements[1].pos == 0,
            "rectangle dedup changed the first legal packing");

    Fixture independent(2);
    auto& independent_device = fpga::Device::current();
    auto& independent_place = independent.tech.place;
    independent_place.fpga = &independent_device;
    independent_place.tile_grid = &independent_device.tile_grid;
    independent_place.fpga_width = independent_place.fpga_height = 6;
    independent_place.aspect_x = independent_place.aspect_y = 0.6F;
    auto separate = independent_place.preSmearBunches(independent.insts);
    require(separate.bunches == 2 && separate.reserved_cells == 2 &&
                separate.failed_bunches == 0 &&
                independent_place.bunch_reservations.size() == 2,
            "rectangle search shared shape history between bunches");
    const auto& first_position = independent_place.bunch_reservations.at(
        independent.insts[0]->bunch_ref.peer).placements.front();
    const auto& second_position = independent_place.bunch_reservations.at(
        independent.insts[1]->bunch_ref.peer).placements.front();
    require(first_position.coord == Coord{3, 3} && first_position.pos == 0 &&
                second_position.coord != first_position.coord && second_position.pos == 0,
            "independent one-tile bunches lost their legal reservations");
}

void skipUnavailablePackingPreviews() {
    Fixture f(3);
    auto& device = fpga::Device::current();
    auto& place = f.tech.place;
    place.fpga = &device; place.tile_grid = &device.tile_grid;
    place.fpga_width = place.fpga_height = 6;
    place.aspect_x = place.aspect_y = 0.6F;
    for (auto& tile : device.tile_grid) tile.sparse = true;
    device.getTile(3, 3)->sparse = false;
    device.getTile(5, 4)->sparse = false;
    device.getTile(3, 4)->tile_type = nullptr;
    device.getTile(5, 3)->sparse = false;
    require(device.getTile(5, 3)->tryAddAt(f.insts[2], 0) == 0,
            "cannot occupy preview capacity regression tile");
    auto* bunch = f.insts[0]->bunch_ref.peer;
    f.insts[1]->bunch_ref.set(bunch);
    bunch->size = bunch->size_regs = bunch->size_regs_own = 2;
    std::vector<rtl::Inst*> members{f.insts[0], f.insts[1]};

    // The first viable 3x2 envelope crosses sparse, absent-type, and occupied
    // tiles; only its opposite corners can accept the two members.
    auto result = place.preSmearBunches(members);
    require(result.bunches == 1 && result.reserved_cells == 2 &&
                result.failed_bunches == 0 && result.precise_tile_trials == 2 &&
                result.preview_tiles_peak == 2 && result.preview_tiles_retained == 2 &&
                result.empty_previews_released == 0,
            "unavailable tiles created packing previews");
    const auto& placements = place.bunch_reservations.at(bunch).placements;
    require(placements.size() == 2 && placements[0].inst == f.insts[0] &&
                placements[0].coord == Coord{3, 3} && placements[0].pos == 0 &&
                placements[1].inst == f.insts[1] &&
                placements[1].coord == Coord{5, 4} && placements[1].pos == 0 &&
                f.insts[2]->tile.peer == device.getTile(5, 3),
            "capacity skip changed the first legal envelope or packing order");
}

void incremental(bool with_clock=false) {
    Fixture f(8);
    f.connect(0,1); f.connect(0,3); f.connect(0,6);
    f.connect(2,4); f.connect(5,2); // Future driver -> already admitted sink.
    f.connect(6,7);
    if (with_clock) f.clock();
    pnr::Pnr flow(f.tech); flow.run_cells=3;
    f.tech.outline.debug_snapshot = [&](const std::string&) {
        bool completed = std::ranges::any_of(f.insts, [](auto* cell) { return cell->pnr_completed; });
        require(f.tech.place.routing.enabled == completed,
                "route-aware placement was not confined to later runs");
    };
    struct Frozen {rtl::Inst* cell; int x,y,pos;};
    std::vector<Frozen> frozen;
    struct SavedRoute {rtl::Net* net; uint64_t id; std::vector<fpga::Wire> wires;};
    std::vector<SavedRoute> saved;
    size_t callbacks=0;
    flow.run_completed=[&](const pnr::Pnr::Run& run) {
        require(!f.tech.place.routing.enabled, "per-run placement policy leaked into routing");
        for (const auto& old : saved) {
            auto found=std::find_if(old.net->routes.begin(),old.net->routes.end(),
                [&](const auto& b){return b.route_id==old.id;});
            require(found!=old.net->routes.end(),"completed route binding disappeared");
            const auto& wires=found->owner->wires.at(found->route_index);
            require(wires.size()==old.wires.size(),"completed route length changed");
            for(size_t i=0;i<wires.size();++i) {
                const auto& a=wires[i]; const auto& b=old.wires[i];
                require(a.type==b.type&&a.from.x==b.from.x&&a.from.y==b.from.y&&
                    a.to.x==b.to.x&&a.to.y==b.to.y&&a.local==b.local&&a.jump==b.jump&&
                    a.dst==b.dst&&a.pos==b.pos&&a.shared==b.shared&&a.owns_dst==b.owns_dst,
                    "completed route was rewritten");
            }
        }
        for(auto& old:frozen)
            require(old.cell->coord.x==old.x&&old.cell->coord.y==old.y&&old.cell->pos==old.pos,
                    "completed placement changed in a later run");
        for(auto* cell:run.cells) {
            require(cell->pnr_completed&&cell->outline.fixed&&cell->tile.peer,"cell not frozen");
            frozen.push_back({cell,cell->coord.x,cell->coord.y,cell->pos});
        }
        for(auto* cell:f.insts) if(cell->pnr_pending) require(!cell->tile.peer,"pending cell got placed");
        for(auto& net:f.parent->nets) for(auto& binding:net.routes)
            require(binding.owner&&fpga::isRouteComplete(binding.owner->wires.at(binding.route_index)),"incomplete admitted route");
        saved.clear();
        std::vector<rtl::Net*> nets;
        for(auto& net:f.parent->nets) nets.push_back(&net);
        for(auto& tile:fpga::Device::current().tile_grid) {
            std::ostringstream proof;
            auto audit=fpga::auditTileCongestion(tile,proof,nets);
            require(!audit.orphan_leases&&!audit.missing_leases&&
                    !audit.missing_registrations&&!audit.stale_registrations,
                    "cross-run resource ownership mismatch: "+proof.str());
        }
        for(auto& net:f.parent->nets) for(auto& b:net.routes)
            saved.push_back({&net,b.route_id,b.owner->wires.at(b.route_index)});
        ++callbacks;
    };
    bool success=flow.run();
    require(success,"incremental flow failed: "+flow.failure);
    require(callbacks==3,"not all runs completed");
    require(flow.runs.front().deferred_connections>0,"no boundary edges reported");
    require(flow.runs.back().deferred_connections==0,"boundary edges remain at end");
    size_t routes=0;
    for(auto& net:f.parent->nets) {
        require(net.pnr_preserved, "completed net not retained across runs");
        require(net.routeCanBePreempted() == !net.route_protected,
                "completed-run flag changed transit preemption eligibility");
        routes+=net.routes.size();
    }
    require(routes==(with_clock?14:6),"lost or duplicated connection across runs");
}

void failureStopsAdmission() {
    Fixture f(3); mesh(1,1);
    pnr::Pnr flow(f.tech); flow.run_cells=1;
    require(!flow.run(),"over-capacity flow unexpectedly succeeded");
    require(flow.runs[0].success&&!flow.runs[1].success&&!flow.runs[2].success,
            "wrong run failed");
    require(f.insts[0]->pnr_completed&&f.insts[0]->outline.fixed,"lost successful first run");
    require(f.insts[2]->pnr_pending&&!f.insts[2]->tile.peer,"admitted work after failure");
    require(!f.tech.route.preserve_routes,"incremental mode leaked after failure");
    require(!f.tech.place.routing.enabled,"routing-aware placement leaked after failure");
}

void constantsForValue(bool one) {
    Fixture f(2);
    Referable<rtl::Port> port;
    port.name=one?"one":"zero"; port.type=rtl::Port::PORT_OUT; port.is_global=true;
    port.designator=one?-2:-1;
    Referable<rtl::Conn> constant;
    constant.port_ref.set(&port); constant.inst_ref.set(&f.tech.design.top);
    (one?f.tech.design.VCC:f.tech.design.GND)=&constant;
    for(auto* cell:f.insts) {
        cell->conns[0].port_ref->designator=port.designator;
        cell->conns[0].set(&constant);
    }
    auto& cb=fpga::Device::current().cb_types.front();
    (one?cb.constant_one_nodes:cb.constant_zero_nodes)=bit(4);
    cb.rememberNodeName(fpga::CB_NODE_LOCAL,4,one?"ONE":"ZERO");
    cb.local_local[4].nodes=bit(1);
    cb.ensureDerivedMasks();
    pnr::Pnr flow(f.tech); flow.run_cells=1;
    bool success=flow.run();
    require(success,"incremental constant flow failed: "+flow.failure);
    size_t branches=0;
    for(auto& net:f.parent->nets) if(net.distributed_source) {
        require(net.pnr_preserved,"constant route not preserved");
        for(auto& binding:net.routes) {
            require(fpga::isRouteComplete(binding.owner->wires.at(binding.route_index)),"lost constant branch");
            ++branches;
        }
    }
    require(branches==2,"constant sinks lost or rerouted across runs");
}

void constants() {
    constantsForValue(false);
    constantsForValue(true);
}

void movingConstantAliases() {
    std::vector<std::unique_ptr<Fixture>> fixtures;
    for (bool one : {false, true}) {
        auto& f = *fixtures.emplace_back(std::make_unique<Fixture>(1));
        const int designator = one ? -2 : -1;
        Referable<rtl::Port> constant_port;
        constant_port.name = one ? "one" : "zero";
        constant_port.type = rtl::Port::PORT_OUT;
        constant_port.is_global = true;
        constant_port.designator = designator;
        Referable<rtl::Conn> constant;
        constant.port_ref.set(&constant_port);
        constant.inst_ref.set(&f.tech.design.top);
        (one ? f.tech.design.VCC : f.tech.design.GND) = &constant;

        auto& input = f.insts.front()->conns.front();
        input.port_ref->designator = designator;
        input.set(&constant);
        auto& alias = f.parent->nets.emplace_back();
        alias.name = one ? "literal_one_alias" : "literal_zero_alias";
        alias.designators.push_back(designator);

        auto& cb = fpga::Device::current().cb_types.front();
        (one ? cb.constant_one_nodes : cb.constant_zero_nodes) = bit(4);
        pnr::RouteVCC constants(f.tech, fpga::Device::current());
        auto prepared = one ? constants.prepareDesign() : constants.prepareGroundDesign();
        require(prepared && prepared.sinks.size() == 1 &&
                    prepared.sinks.front().inst == f.insts.front(),
                "RouteVCC lost the logical constant sink");

        auto& router = f.tech.route;
        const auto unbound = router.movingInputTasks(*f.insts.front());
        require(unbound.empty(), "unbound constant alias admitted the top-level source");

        rtl::NetRouteBinding binding;
        binding.owner = f.insts.front();
        binding.route_index = 0;
        binding.from = prepared.source;
        binding.to = f.insts.front();
        binding.from_port = "O";
        binding.to_port = input.port_ref->makeName();
        binding.route_name = prepared.sinks.front().route_name;
        prepared.net->routes.push_back(binding);
        const auto bound = router.movingInputTasks(*f.insts.front());
        require(bound.size() == 1 && bound.front().net == prepared.net &&
                    bound.front().from == prepared.source &&
                    bound.front().to == f.insts.front(),
                "bound constant input did not retain exactly its physical task");
    }
}

// Verify that all connections survive eight incremental PnR runs.
// Used by pnr.mesh and pnr.mesh_fanout.
// Each logical connection has its own endpoints and binding.
void largerMesh(bool branching=false) {
    Fixture f(240,20,MeshJumpIds::encoded);
    for(size_t i=1;i<f.insts.size();++i) f.connect(branching?(i-1)/3:i-1,i);
    pnr::Pnr flow(f.tech); flow.run_cells=30;
    rtl::Net* storage=nullptr;
    flow.run_completed=[&](const auto&) {
        if (storage) require(storage==&f.parent->nets.front(),"retained Net addresses changed");
        storage=&f.parent->nets.front();
    };
    bool success=flow.run();
    require(success,"240-cell mesh failed: "+flow.failure);
    require(flow.runs.size()==8&&flow.runs.back().completed_cells==240,"scale coverage incorrect");
    size_t routes=0;
    for(auto& net:f.parent->nets) routes+=net.routes.size();
    require(routes==239,"scale run lost connections");
}

void movingWithDeferredInput() {
    // The current source must relocate, but its data driver belongs to a
    // later run. Route only admitted inputs; the future edge must stay
    // deferred through both placement selection and relocation commit.
    Fixture f(3,3);
    f.connect(0,1);
    auto& output=f.connect(1,2);
    f.insts[0]->pnr_pending=true;
    auto& device=fpga::Device::current();
    fpga::CBType isolated=device.cb_types.front();
    isolated.local_src[0].nodes={};
    isolated.rebuildOutgoingSrcs();
    auto* old=device.getTile(0,0);
    old->cb_type=old->cb.type=&isolated;
    for(auto [cell,tile]:{std::pair{f.insts[1],old},
                        std::pair{f.insts[2],device.getTile(2,2)}}) {
        cell->pos=0;
        tile->assign(cell);
        cell->coord=tile->coord;
    }
    auto& router=f.tech.route;
    router.fpga=&device;
    router.fpga_width=router.fpga_height=3;
    router.aspect_x=router.aspect_y=0.3F;
    router.preserve_routes=true;
    pnr::RouteDesign::RouteTask task{
        f.insts[1],f.insts[2],&output,"Q","D","current_run_edge"};
    std::vector<pnr::RouteDesign::RouteTask> tasks;
    std::string reason;
    bool moved=false;
    f.insts[0]->pnr_pending=false;
    // Missing placement does not turn an admitted dependency into deferred work.
    const auto admitted=router.movingInputTasks(*f.insts[1]);
    require(admitted.size()==1 && admitted.front().from==f.insts[0],
            "task collection silently omitted an admitted unplaced input");
    require(!router.moveUnfinishedTrunk(task,&tasks,&reason,nullptr,&moved)
                && reason.find("invalid endpoint")!=std::string::npos,
            "an admitted unplaced driver must still reject relocation: "+reason);
    require(f.insts[1]->tile.peer==old && output.routes.empty(),
            "invalid input endpoint mutated the source");
    f.insts[0]->pnr_pending=true;
    // Only the explicit future-chunk flag permits excluding this dependency.
    require(router.movingInputTasks(*f.insts[1]).empty(),
            "task collection admitted a future-chunk input");
    bool success=router.moveUnfinishedTrunk(task,&tasks,&reason,nullptr,&moved);
    require(success,"source relocation included future input: "+reason);
    require(moved && f.insts[1]->tile.peer!=old,"fixture did not force relocation");
    require(!f.insts[0]->tile.peer && f.parent->nets.front().routes.empty(),
            "relocation admitted a future driver or routed its boundary edge");
    require(!output.routes.empty(),"relocated source lost current output");
    for(const auto& binding:output.routes)
        require(fpga::isRouteComplete(binding.owner->wires.at(binding.route_index)),
                "source relocation left current output incomplete");
    for(const auto& queued:tasks)
        require(!queued.from->pnr_pending && !queued.to->pnr_pending,
                "relocation queued deferred connection");
}

// Check that Outline and routing use the appropriate per-run cell counts.
// Used by pnr.run_budget.
// Every instance needs its own predecessor and bunch assignment.
void perRunBudgets() {
    // Outline sees all 240 registers once; only routing/packing are chunked.
    Fixture f(240,20,MeshJumpIds::encoded);
    for(size_t i=1;i<f.insts.size();++i) {
        f.connect(i,i-1);
        f.insts[i]->bunch_ref.set(f.insts[1]->bunch_ref.peer);
    }
    pnr::Pnr flow(f.tech); flow.run_cells=1;
    size_t callbacks=0;
    size_t outlines=0;
    f.tech.placement_stage_completed=[&](const std::string& stage) {
        if(stage!="outline") return;
        ++outlines;
        for(auto* cell:f.insts)
            require(!cell->pnr_pending,"Outline ran after chunk admission");
    };
    flow.run_completed=[&](const auto&) {
        require(f.tech.outline.iteration_limit==24 && outlines==1,
                "Outline did not retain its whole-design budget");
        if(callbacks++==0) {
            require(f.tech.route.iteration_limit==16,
                    "routing budget includes future-run cells: "+
                    std::to_string(f.tech.route.iteration_limit));
        } else {
            require(f.tech.route.iteration_limit==23,
                    "second routing run was not sized from its 239 admitted cells");
        }
    };
    bool success=flow.run();
    require(success,"per-run budget regression failed: "+flow.failure);
    require(callbacks==2,"budget test did not exercise both runs");
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1||std::string(argv[1])=="planner") planner();
        if(argc==1||std::string(argv[1])=="shared_cone") sharedConePlacement();
        if(argc==1||std::string(argv[1])=="shared_cone_scale") sharedConePackingScale();
        if(argc==1||std::string(argv[1])=="carry_chain_placement") carryChainPlacementAcrossBunches();
        if(argc==1||std::string(argv[1])=="routing_pressure") routingPressureRegression();
        if(argc==1||std::string(argv[1])=="routing_aware") routingAwarePacking();
        if(argc==1||std::string(argv[1])=="duplicate_rectangle") duplicateRectangleSearch();
        if(argc==1||std::string(argv[1])=="preview_capacity_skip") skipUnavailablePackingPreviews();
        if(argc==1||std::string(argv[1])=="incremental") incremental();
        if(argc==1||std::string(argv[1])=="clock") incremental(true);
        if(argc==1||std::string(argv[1])=="clock_batch") {
            incrementalClockBatch(30); // below the fresh-tree batch threshold
            incrementalClockBatch();
        }
        if(argc==1||std::string(argv[1])=="clock_cleanup") clockRepairCleanup();
        if(argc==1||std::string(argv[1])=="clock_fail_fast") clockFailureStopsSinks();
        if(argc==1||std::string(argv[1])=="clock_src_deadend") clockSourceDeadendPolicy();
        if(argc==1||std::string(argv[1])=="failure") failureStopsAdmission();
        if(argc==1||std::string(argv[1])=="constants") constants();
        if(argc>1&&std::string(argv[1])=="moving_constant_alias") movingConstantAliases();
        if(argc==1||std::string(argv[1])=="mesh") largerMesh();
        if(argc>1&&std::string(argv[1])=="mesh_fanout") largerMesh(true);
        if(argc>1&&std::string(argv[1])=="moving_deferred") movingWithDeferredInput();
        if(argc>1&&std::string(argv[1])=="run_budget") perRunBudgets();
        std::cout<<"\nPnR run regressions passed\n"; return 0;
    } catch(const std::exception& e) {std::cerr<<"\nFAIL: "<<e.what()<<'\n'; return 1;}
}
