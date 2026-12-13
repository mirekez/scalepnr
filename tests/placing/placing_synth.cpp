#include "ElapsedClock.h"
#include "Tech.h"
#include "Device.h"
#include "Element.h"
#include "Tile.h"
#include "pnr.h"
#include "json/json.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace {
void require(bool ok, std::string_view message) {
    if (!ok) throw std::runtime_error(std::string(message));
}
// Reports a failed placement acceptance check.
// Called by the fixture and main().
using Clock = scalepnr::ElapsedClock;
struct Fixture {
    technology::Tech tech;
    fpga::TileType tile_type;
    Referable<rtl::Module>* top;
    Referable<rtl::Module>* primitive;
    std::list<Referable<rtl::Cell>> cells;
    std::vector<rtl::Inst*> core;
    std::map<int, Referable<rtl::Conn>*> drivers;
    std::vector<std::pair<Referable<rtl::Conn>*, int>> sinks;
    std::unordered_map<rtl::Inst*, std::pair<fpga::Coord,int>> fixed;
    std::unordered_map<rtl::Inst*, std::string> pin_domains;
    Json::Value metrics{Json::objectValue};
    size_t expected_endpoints = 0, outlined = 0, packed = 0, sorted = 0, swapped = 0;
    std::map<std::string, size_t> expected_by_clock;
    std::map<int, std::string> clock_nets;
    Json::Value constraints;
    int side = 0;
    Clock::time_point last_stage = Clock::now();

    static int bit(const Json::Value& value) {
        if (value.isInt() || value.isUInt()) return value.asInt();
        auto text = value.asString();
        require(text == "0" || text == "1", "unknown/high-impedance bit in synthesized design");
        return text == "0" ? -2 : -3;
    }

    Referable<rtl::Inst>& cell(const std::string& name, const std::string& type,
                             const std::vector<std::tuple<std::string,bool,int>>& ports) {
        auto& c = cells.emplace_back(); c.name = name; c.type = type; c.module_ref.set(primitive);
        c.ports.reserve(ports.size());
        auto& inst = tech.design.top.insts.emplace_back();
        inst.cell_ref.set(&c); inst.parent_ref.set(&tech.design.top);
        inst.depth = 1; inst.pos = -1; inst.coord = {-1,-1}; inst.outline={-1,-1,false};
        inst.conns.reserve(ports.size());
        int inputs = 0, outputs = 0;
        for (const auto& [name, input, id] : ports) {
            auto& port = c.ports.emplace_back();
            port.name=name; port.type=input ? rtl::Port::PORT_IN : rtl::Port::PORT_OUT;
            port.index=input ? inputs++ : outputs++; port.designator=id;
            auto& conn = inst.conns.emplace_back(); conn.port_ref.set(&port); conn.inst_ref.set(&inst);
            if (input) sinks.emplace_back(&conn,id);
            else {
                require(!drivers.contains(id), "multiple drivers for net " + std::to_string(id));
                drivers[id]=&conn;
            }
        }
        inst.cnt_inputs=inputs; inst.cnt_outputs=outputs;
        return inst;
    }

    void device(const Json::Value& module) {
        size_t luts=0, small=0, regs=0;
        for (const auto& c : module["cells"]) {
            if (c["type"] == "$lut") {
                if (c["connections"]["A"].size()==1) ++small; else ++luts;
            } else ++regs;
        }
        side=std::max(4, int(std::ceil(std::sqrt(std::max({luts,small,regs})/(16*.65)))));
        tile_type.name="GENERIC_LOGIC"; tile_type.type=fpga::Tile::TILE_LUTS;
        for (int i=0;i<16;++i) {
            for (auto type : {fpga::ELEMENT_LUT5,fpga::ELEMENT_LUT1,fpga::ELEMENT_FD}) {
                fpga::Element e{}; e.name=std::to_string(type)+"_"+std::to_string(i);
                e.type=type; e.bitmap_pos=i; e.elements_to_left=type;
                tile_type.elements.push_back(e);
            }
            tile_type.sites.push_back(fpga::SiteModel{.name="IO_"+std::to_string(i),.type="IO",.pos=1024+i});
        }
        auto& d=fpga::Device::current();
        d.tile_grid.clear(); d.tile_types.clear(); d.cb_types.clear(); d.pins.clear();
        d.size_width=side; d.size_height=side; d.grid_spec.size={side,side};
        // Outline's scalar LUT budget describes general logic sites. Separate
        // inverter slots cannot substitute for LUT2..4 and must not double it.
        d.cnt_luts=side*side*16; d.cnt_regs=side*side*16;
        d.tile_grid.resize(side*side);
        for (int y=0;y<side;++y) for(int x=0;x<side;++x) {
            auto& tile=d.tile_grid[y*side+x]; tile.coord={x,y}; tile.cb_coord=tile.coord;
            tile.name=tile.coord; tile.type=fpga::Tile::TILE_LUTS; tile.tile_type=&tile_type;
            tile.full_name="GENERIC_X"+std::to_string(x)+"Y"+std::to_string(y);
            for (const auto& s:tile_type.sites) { tile.sites.push_back(s.name); tile.site_types.push_back(s.type); }
        }
        for (auto& tile:d.tile_grid) tile.attached_resource_tiles={&tile};
        metrics["device_side"]=side; metrics["luts"]=Json::UInt64(luts+small);
        metrics["registers"]=Json::UInt64(regs);
    }

    void anchor(Referable<rtl::Inst>& inst, fpga::Coord coord, int pos) {
        inst.coord=coord; inst.pos=pos;
        inst.outline={float(coord.x)*10/side,float(coord.y)*10/side,true};
        fpga::Device::current().tile_grid[coord.y*side+coord.x].assign(&inst);
        fixed[&inst]={coord,pos};
    }

    struct IoSite { fpga::Coord coord; int pos; };

    std::array<std::vector<IoSite>, 2> ioSites(
        const std::array<size_t, 2>& counts, std::string_view layout, unsigned seed) const
    {
        const bool opposite_edges = layout == "tight" || layout == "split";
        const bool random = layout == "random";
        const bool skip_corners = layout == "split" || layout == "shared";
        require(opposite_edges || random || layout == "bangle" || layout == "shared", "invalid I/O layout");
        std::array<std::vector<IoSite>, 2> sites;
        for (int slot = 0; slot < 16; ++slot) {
            for (int y = skip_corners; y < side - skip_corners; ++y) {
                sites[0].push_back({{0, y}, 1024 + slot});
                if (opposite_edges || random)
                    sites[opposite_edges ? 1 : 0].push_back({{side - 1, y}, 1024 + slot});
            }
            if (random) {
                for (int x = 1; x < side - 1; ++x) {
                    sites[0].push_back({{x, 0}, 1024 + slot});
                    sites[0].push_back({{x, side - 1}, 1024 + slot});
                }
            }
        }
        if (random) {
            std::mt19937 generator(seed);
            std::shuffle(sites[0].begin(), sites[0].end(), generator);
        }
        if (!opposite_edges) {
            require(counts[0] + counts[1] <= sites[0].size(), "I/O layout exceeds available shared sites");
            const auto second_group = sites[0].begin() + counts[0];
            sites[1].assign(second_group, second_group + counts[1]);
        }
        for (size_t group = 0; group < sites.size(); ++group) {
            require(counts[group] <= sites[group].size(), "I/O layout exceeds edge capacity");
            sites[group].resize(counts[group]);
        }
        return sites;
    }
    // Allocates distinct perimeter sites for two directions or clock domains.
    // Called by Fixture() for spider I/O constraints.
    // Each edge coordinate and slot must be enumerated to assign individual pins.

    Fixture(const Json::Value& module, const Json::Value& spec) : constraints(spec) {
        device(module);
        tech.init(); tech.design.GND=nullptr; tech.design.VCC=nullptr;
        tech.comb_delays.map["LUT1"]={1,{0.05}};
        tech.estimate.clocks=&tech.clocks;
        tech.place.place_timing.tech=&tech;
        tech.place.write_debug_images=false;
        top=&tech.design.modules.emplace_back(); top->name="top"; top->is_blackbox=false;
        primitive=&tech.design.modules.emplace_back(); primitive->name="generic_primitives";
        primitive->is_blackbox=true; primitive->parent_ref.set(top);
        tech.design.top_cell.name="top"; tech.design.top_cell.type="top";
        tech.design.top_cell.module_ref.set(top); tech.design.top.cell_ref.set(&tech.design.top_cell);
        tech.design.top.depth=0;
        std::array<size_t, 2> port_counts{};
        for (const auto& port : module["ports"])
            port_counts[port["direction"] == "output"] += port["bits"].size();
        tech.design.top_cell.ports.reserve(port_counts[1]); tech.design.top.conns.reserve(port_counts[1]);
        const bool spider = constraints.isMember("io_layout");
        const auto& io_domains = std::as_const(constraints)["io_clock_domains"];
        std::map<std::string, size_t> port_groups;
        std::array<size_t, 2> group_indices{};
        std::array<std::vector<IoSite>, 2> io_sites;
        if (spider) {
            require(constraints["io_seed"].isUInt(), "invalid I/O seed");
            const auto layout = constraints["io_layout"].asString();
            const auto seed = constraints["io_seed"].asUInt();
            auto site_counts = port_counts;
            if (!io_domains.isNull()) {
                const auto clocks = constraints["clocks"].getMemberNames();
                require(clocks.size() == 2 && io_domains.isObject() && io_domains.size() == module["ports"].size(),
                        "clock-specific placement requires one domain for every port and two clocks");
                site_counts = {};
                for (const auto& name : module["ports"].getMemberNames()) {
                    const auto clock = io_domains[name].asString();
                    require(clock == clocks[0] || clock == clocks[1], "invalid I/O clock domain for " + name);
                    const size_t group = clock == clocks[1];
                    port_groups.emplace(name, group);
                    site_counts[group] += module["ports"][name]["bits"].size();
                }
            }
            io_sites = ioSites(site_counts, layout, seed);
            metrics["io"]["layout"] = layout;
            metrics["io"]["seed"] = seed;
            tech.outline.legalize_capacity_in_outline = constraints.get("outline_capacity", false).asBool();
        }
        auto anchor_bit = [&](Referable<rtl::Inst>& inst, const std::string& name,
                              size_t bit, bool output, size_t index) {
            if (!spider) {
                anchor(inst, {output ? side - 1 : 0, int(index % side)}, 1024 + index / side);
                return;
            }
            const auto group = port_groups.empty() ? size_t(output) : port_groups.at(name);
            const auto& site = io_sites[group][group_indices[group]++];
            anchor(inst, site.coord, site.pos);
            Json::Value pin;
            pin["port"] = name;
            pin["bit"] = Json::UInt64(bit);
            pin["output"] = output;
            pin["x"] = site.coord.x;
            pin["y"] = site.coord.y;
            pin["slot"] = site.pos - 1024;
            if (!port_groups.empty()) {
                pin["clock_domain"] = io_domains[name];
                pin_domains.emplace(&inst, io_domains[name].asString());
            }
            metrics["io"]["pins"].append(std::move(pin));
        };
        int next=10000000;
        for (const auto& [name,id] : {std::pair{"GND",-2}, {"VCC",-3}}) {
            auto& inst=cell(name,name,{{"O",false,id}});
            inst.cell_ref->attributes["scalepnr_constant"]="1";
            inst.cell_ref->attributes["scalepnr_constant_role"]="source";
            inst.conns[0].port_ref->is_global=true;
            if (id==-2) tech.design.GND=&inst.conns[0]; else tech.design.VCC=&inst.conns[0];
        }
        size_t input_index=0, output_index=0;
        for (const auto& name:module["ports"].getMemberNames()) {
            const auto& p=module["ports"][name];
            require(p["direction"]=="input" || p["direction"]=="output", "inout unsupported");
            size_t port_bit = 0;
            for (const auto& b:p["bits"]) {
                int id=bit(b);
                if (p["direction"]=="input") {
                    auto& inst=cell(name+"_"+std::to_string(input_index),"IBUF",{{"O",false,id}});
                    anchor_bit(inst, name, port_bit, false, input_index);
                    ++input_index;
                    if (constraints["clocks"].isMember(name)) {
                        require(p["bits"].size()==1,"clock port must be scalar");
                        const double period=constraints["clocks"][name].asDouble();
                        require(std::isfinite(period) && period>0,"invalid clock period");
                        clock_nets[id]=name;
                        tech.clocks.clocks_list.emplace_back(rtl::Clock{
                            .name=name,.conn_ptr=&inst.conns[0],.conn_name=name+".O",.period_ns=period,.duty=50});
                    }
                } else {
                    auto& inst=cell(name+"_"+std::to_string(output_index),"OBUF",{{"I",true,id},{"O",false,next++}});
                    anchor_bit(inst, name, port_bit, true, output_index);
                    auto& port=tech.design.top_cell.ports.emplace_back(); port.name="out_"+std::to_string(output_index);
                    port.type=rtl::Port::PORT_OUT; port.index=output_index++; port.designator=next-1;
                    auto& conn=tech.design.top.conns.emplace_back(); conn.port_ref.set(&port); conn.inst_ref.set(&tech.design.top);
                    conn.set(&inst.conns[1]);
                }
                ++port_bit;
            }
        }
        require(tech.clocks.clocks_list.size()==constraints["clocks"].size(),"missing clock input");
        for (const auto& limit:constraints["max_delays"])
            tech.clocks.setMaxDelay(limit["source"].asString(),limit["capture"].asString(),limit["ns"].asDouble());
        for (const auto& name:module["cells"].getMemberNames()) {
            const auto& c=module["cells"][name]; const auto original=c["type"].asString();
            const bool lut=original=="$lut";
            require(lut || original.starts_with("$_DFF_") || original.starts_with("$_DFFE_") ||
                    original.starts_with("$_SDFF_") || original.starts_with("$_SDFFE_") ||
                    original.starts_with("$_SDFFCE_"), "unsupported primitive "+original);
            std::string type=lut ? "LUT"+std::to_string(c["connections"]["A"].size()) : "FD"+original;
            if (!lut && !tech.clocked_ports.contains(type)) tech.clocked_ports.emplace(type,"C");
            std::string domain;
            if (!lut) {
                const int clock_id=bit(c["connections"]["C"][0]);
                require(clock_nets.contains(clock_id),"register uses an undeclared clock");
                domain=clock_nets.at(clock_id);
            }
            std::vector<std::tuple<std::string,bool,int>> ports;
            for (const auto& pname:c["connections"].getMemberNames()) {
                int index=0;
                for (const auto& b:c["connections"][pname]) {
                    auto port_name=lut ? (pname=="A" ? "I"+std::to_string(index++) : "O") : pname;
                    bool input=c["port_directions"][pname]=="input";
                    ports.emplace_back(port_name,input,bit(b));
                    if (!lut && input && pname!="C" && bit(b)>=0) {
                        ++expected_endpoints; ++expected_by_clock[domain];
                    }
                }
            }
            auto& inst=cell(name,type,ports);
            inst.cell_ref->attributes["yosys_type"]=original;
            for (const auto& parameter:c["parameters"].getMemberNames())
                inst.cell_ref->parameters[parameter]=c["parameters"][parameter].asString();
            core.push_back(&inst);
        }
        top->nets.reserve(drivers.size());
        for (const auto& [id,driver]:drivers) {
            auto& net=top->nets.emplace_back(); net.name="net_"+std::to_string(id); net.designators.push_back(id);
        }
        for (auto [sink,id]:sinks) {
            require(drivers.contains(id),"undriven net "+std::to_string(id)); sink->set(drivers.at(id));
        }
        tech.prepareTimingLists(); tech.timings.calculateTimings();
        auto before=tech.place.place_timing.analyze(tech.timings);
        require(before.endpoints==expected_endpoints,"initial timing endpoint count mismatch: "+
                std::to_string(before.endpoints)+" vs "+std::to_string(expected_endpoints));
        require(expected_by_clock.size()==constraints["clocks"].size(),"a declared clock has no endpoints");
        metrics["cells"]=Json::UInt64(core.size());
        metrics["constraints"]=constraints;
        if (constraints["clocks"].isMember("clk")) metrics["period_ns"]=constraints["clocks"]["clk"];
        for (const auto& [name,count]:expected_by_clock)
            metrics["expected_by_clock"][name]=Json::UInt64(count);
        metrics["expected_endpoints"]=Json::UInt64(expected_endpoints);
        metrics["stages"]=Json::Value(Json::arrayValue);
        tech.placement_stage_completed=[&](const std::string& name) { stage(name); };
    }
    // Builds the synthetic device and imports fixed IOBs, netlist, and clock constraints.
    // Called by main() for each synthesized placement case.

    Json::Value clockResults(const pnr::PlaceTimingAnalysis& timing) {
        Json::Value result(Json::objectValue);
        for (const auto& endpoint:timing.endpoint_details) {
            require(endpoint.clock,"endpoint has no capture clock");
            const auto& name=endpoint.clock->name;
            auto& row=result[name];
            const size_t count=row.get("endpoints",Json::UInt64(0)).asUInt64();
            row["period_ns"]=endpoint.clock->period_ns;
            row["endpoints"]=Json::UInt64(count+1);
            row["wns_ns"]=count ? std::min(row["wns_ns"].asDouble(),endpoint.slack_ns) : endpoint.slack_ns;
            row["tns_ns"]=row.get("tns_ns",0.0).asDouble()+std::max(0.0,-endpoint.slack_ns);
            require(std::abs(endpoint.required_ns-constraints["clocks"][name].asDouble())<1e-9,
                    "wrong capture-clock requirement");
        }
        require(result.size()==expected_by_clock.size(),"lost a capture domain");
        for (const auto& [name,count]:expected_by_clock)
            require(result[name]["endpoints"].asUInt64()==count,"endpoint count changed in "+name);
        return result;
    }
    // Summarizes setup timing and verifies endpoint coverage for every clock.
    // Called by stage() and run().
    // Every endpoint contributes independently to its clock's count and slack totals.

    // Independently recompute physical data delays for EVERY launch domain in
    // each endpoint cone. A non-critical crossing must not escape its own limit.
    Json::Value crossingResults(const pnr::PlaceTimingAnalysis& timing) {
        using Arrivals=std::map<std::string,double>;
        std::unordered_map<clk::TimingPath*,Arrivals> memo;
        auto evaluate=[&](auto&& self,clk::TimingPath& input)->Arrivals {
            auto& output=input.precalculated ? *input.precalculated : input;
            auto it=memo.find(&output);
            if(it==memo.end()) {
                Arrivals values;
                if(output.sub_paths.empty()) values[output.launch_clock ? output.launch_clock->name : ""]=0;
                for(auto& branch:output.sub_paths) {
                    if(!branch.data_in) continue;
                    auto arrival=self(self,branch);
                    auto* port=output.data_output;
                    const double intrinsic=tech.comb_delays.getDelay(port->inst_ref->cell_ref->type,
                        branch.data_in->port_ref->index,port->port_ref->index);
                    for(auto [name,ns]:arrival) {
                        auto [found,added]=values.emplace(name,ns+intrinsic);
                        if(!added) found->second=std::max(found->second,ns+intrinsic);
                    }
                }
                it=memo.emplace(&output,std::move(values)).first;
            }
            auto values=it->second;
            auto* driver=input.data_in->follow();
            require(driver,"missing timing driver");
            const double wire=tech.place.place_timing.estimateWireDelay(*input.data_in,*driver);
            for(auto& [name,ns]:values) ns+=wire;
            return values;
        };
        Json::Value result(Json::arrayValue);
        std::map<std::pair<std::string,std::string>,size_t> rows;
        for(const auto& endpoint:timing.endpoint_details) {
            double predicted=-std::numeric_limits<double>::infinity();
            for(auto [launch,delay]:evaluate(evaluate,*endpoint.timing_path)) {
                const auto capture=endpoint.clock->name;
                double budget=endpoint.required_ns;
                auto limit=tech.clocks.datapath_max_delays.find({launch,capture});
                if(limit!=tech.clocks.datapath_max_delays.end()) budget=limit->second;
                else require(launch.empty() || launch==capture,"unexpected unconstrained crossing");
                predicted=std::max(predicted,endpoint.required_ns-budget+delay);
                if(launch.empty() || launch==capture) continue;
                auto [it,added]=rows.emplace(std::pair{launch,capture},result.size());
                if(added) {
                    Json::Value row;
                    row["source"]=launch; row["capture"]=capture; row["max_delay_ns"]=budget;
                    row["endpoints"]=Json::UInt64(0); row["worst_delay_ns"]=0.0;
                    result.append(row);
                }
                auto& row=result[Json::ArrayIndex(it->second)];
                row["endpoints"]=Json::UInt64(row["endpoints"].asUInt64()+1);
                row["worst_delay_ns"]=std::max(row["worst_delay_ns"].asDouble(),delay);
                row["wns_ns"]=budget-row["worst_delay_ns"].asDouble();
                require(delay<=budget+0.10,"cross-clock maximum delay failed: "+launch+" -> "+capture);
            }
            require(std::abs(predicted-endpoint.arrival_ns)<1e-7,
                    "independent domain evaluator disagrees with placed timing");
        }
        for(const auto& limit:constraints["max_delays"])
            require(rows.contains({limit["source"].asString(),limit["capture"].asString()}),
                    "declared inter-clock constraint has no exercised paths");
        return result;
    }

    void legality() {
        std::vector<std::array<uint16_t, fpga::ELEMENT_TYPE_COUNT>> occupied(side * side);
        for (auto& inst:tech.design.top.insts) {
            if (inst.pnr_pending) { require(!inst.tile.peer || inst.outline.fixed,"pending core cell was placed"); continue; }
            auto type=fpga::elementTypeForInst(inst);
            if (!type) continue;
            if (!inst.tile.peer)
                throw std::runtime_error("unplaced admitted cell: "+inst.makeName());
            require(inst.coord==inst.tile->coord,"coordinate/Tile mismatch");
            require(inst.coord.x>=0 && inst.coord.x<side && inst.coord.y>=0 && inst.coord.y<side,
                    "out-of-bounds placed cell");
            // Positions encode site/column/BEL, not a raw resource bitmap bit.
            const bool reg=*type==fpga::ELEMENT_FD;
            const int lane=reg ? inst.pos/128*8 + (inst.pos%128>=64 ? 4:0) + inst.pos%16/4
                               : inst.pos/128*4 + inst.pos%16/4;
            require(inst.pos>=0 && lane>=0 && lane<16 && inst.pos%4==(reg ? 0:3),"invalid element position");
            auto& lanes = occupied[inst.coord.y * side + inst.coord.x][*type];
            const uint16_t lane_mask = 1u << lane;
            require((lanes & lane_mask) == 0,"element collision");
            lanes |= lane_mask;
            inst.tile->freeElementCount(*type); // Refresh lazily invalidated occupancy.
            require((inst.tile->elements_pos[*type] & lane_mask)!=0,"element does not exist");
            require((inst.tile->elements_free[*type] & lane_mask)==0,"placed element marked free");
        }
        checkFixed();
    }
    // Checks exact resource occupancy and the positions of frozen cells.
    // Called by stage() and run().
    // Each cell must be checked against its individual Tile and slot.

    void checkFixed() {
        for (const auto& [inst,where]:fixed)
            if (!inst->tile.peer || inst->coord!=where.first || inst->pos!=where.second)
                throw std::runtime_error("fixed/completed cell moved: "+inst->makeName());
    }
    // Verifies the Tile and position of every fixed pin and frozen cell.
    // Called by stage() at Outline and by legality() during placement.
    // Only an individual lookup can detect which fixed cell was moved.

    Json::Value spatialResults(bool outline) {
        using Density = std::array<unsigned, fpga::ELEMENT_TYPE_COUNT>;
        std::vector<Density> density(side * side);
        std::vector<int> core_wires, io_wires;
        std::map<std::string, std::vector<int>> clock_io_wires;
        std::array<size_t, 4> quadrants{};
        double sx = 0, sy = 0, sxx = 0, syy = 0;
        const double span = side - 1;
        auto position = [&](const rtl::Inst& inst) -> fpga::Coord {
            if (inst.tile.peer || !outline)
                return inst.coord;
            return {std::clamp(int(inst.outline.x * side / pnr::OutlineDesign::mesh_width), 0, side - 1),
                    std::clamp(int(inst.outline.y * side / pnr::OutlineDesign::mesh_height), 0, side - 1)};
        };
        auto distance = [&](const rtl::Inst& source, const rtl::Inst& sink) {
            const auto [x0, y0] = position(source);
            const auto [x1, y1] = position(sink);
            return std::abs(x0 - x1) + std::abs(y0 - y1);
        };
        auto record_io_wire = [&](rtl::Inst& pin, int length) {
            io_wires.push_back(length);
            if (auto domain = pin_domains.find(&pin); domain != pin_domains.end())
                clock_io_wires[domain->second].push_back(length);
        };
        for (auto* inst : core) {
            const auto [x, y] = position(*inst);
            const auto type = *fpga::elementTypeForInst(*inst);
            ++density[y * side + x][type];
            const double nx = x / span, ny = y / span;
            ++quadrants[(nx >= 0.5) + 2 * (ny >= 0.5)];
            sx += nx;
            sy += ny;
            sxx += nx * nx;
            syy += ny * ny;
            for (auto& input : inst->conns) {
                if (input.port_ref->type != rtl::Port::PORT_IN
                    || tech.check_clocked(inst->cell_ref->type, input.port_ref->name)) continue;
                auto* driver = input.follow()->inst_ref.peer;
                if (fpga::isPlaceableElement(*driver))
                    core_wires.push_back(distance(*driver, *inst));
                else if (driver->cell_ref->type == "IBUF")
                    record_io_wire(*driver, distance(*driver, *inst));
            }
        }
        for (auto& inst : tech.design.top.insts) {
            if (inst.cell_ref->type != "OBUF") continue;
            auto* driver = inst.conns.front().follow()->inst_ref.peer;
            record_io_wire(inst, distance(*driver, inst));
        }
        Json::Value result(Json::objectValue);
        const auto count = static_cast<double>(core.size());
        result["variance_x"] = sxx / count - (sx / count) * (sx / count);
        result["variance_y"] = syy / count - (sy / count) * (sy / count);
        result["max_quadrant_fraction"] = *std::max_element(quadrants.begin(), quadrants.end()) / count;
        Json::UInt occupied = 0, overflow = 0, peak = 0;
        for (const auto& tile : density) {
            const auto cells = std::accumulate(tile.begin(), tile.end(), 0u);
            occupied += cells > 0;
            peak = std::max(peak, cells);
            for (auto demand : tile)
                if (demand > fpga::ELEMENT_BITMAP_BITS) overflow += demand - fpga::ELEMENT_BITMAP_BITS;
            result["cell_density"].append(cells);
            result["register_density"].append(tile[fpga::ELEMENT_FD]);
        }
        result["occupied_tiles"] = occupied;
        result["peak_cells_per_tile"] = peak;
        result["overflow_cells"] = overflow;
        auto wires = [](std::vector<int>& lengths) {
            require(!lengths.empty(), "no data wires for spatial measurement");
            Json::Value row;
            row["edges"] = Json::UInt64(lengths.size());
            row["mean_tiles"] = std::accumulate(lengths.begin(), lengths.end(), 0.0) / lengths.size();
            auto percentile = lengths.begin() + (lengths.size() - 1) * 95 / 100;
            std::nth_element(lengths.begin(), percentile, lengths.end());
            row["p95_tiles"] = *percentile;
            return row;
        };
        result["core_wire"] = wires(core_wires);
        result["io_wire"] = wires(io_wires);
        if (!pin_domains.empty()) {
            for (const auto& [clock, endpoints] : tech.timings.clocked_inputs) {
                std::vector<unsigned> registers(side * side);
                for (const auto& endpoint : endpoints) {
                    if (!endpoint.constrained) continue;
                    const auto [x, y] = position(*endpoint.data_in->inst_ref.peer);
                    ++registers[y * side + x];
                }
                auto& grid = result["clock_register_density"][clock->name];
                for (auto count : registers) grid.append(count);
                result["clock_io_wire"][clock->name] = wires(clock_io_wires.at(clock->name));
            }
        }
        return result;
    }
    // Measures density and data-wire geometry at Outline targets and placed Tiles.
    // Called by stage() and run() for spider cases.

    void stage(const std::string& name) {
        Json::Value row; row["stage"]=name;
        row["seconds"]=std::chrono::duration<double>(Clock::now()-last_stage).count();
        last_stage=Clock::now();
        size_t active=0;
        if (name=="outline") {
            require(++outlined==1,"Outline repeated per chunk");
            checkFixed();
            size_t estimated_combs=0;
            for (const auto& bunch:tech.estimate.data_outs) estimated_combs+=bunch.size_comb;
            require(estimated_combs==metrics["luts"].asUInt64(),"Estimate double-counted or missed shared logic");
            for (auto* inst:core) {
                require(!inst->pnr_pending,"Outline did not see whole design");
                require(inst->bunch_ref.peer,"Estimate missed core cell: "+inst->makeName());
                require(std::isfinite(inst->outline.x) && std::isfinite(inst->outline.y) &&
                        inst->outline.x>=0 && inst->outline.x<=10 && inst->outline.y>=0 && inst->outline.y<=10,
                        "invalid Outline coordinate: "+inst->makeName()+" x="+std::to_string(inst->outline.x)
                        +" y="+std::to_string(inst->outline.y)+" bunch=("+std::to_string(inst->bunch_ref->x)
                        +","+std::to_string(inst->bunch_ref->y)+")");
                require(!inst->tile.peer,"Outline prematurely assigned a core resource");
            }
            std::vector<int> lut_demand(side*side);
            for (auto* inst:core) if (inst->cell_ref->type.starts_with("LUT") && inst->cell_ref->type!="LUT1") {
                const int x=std::clamp(int(inst->outline.x*side/10),0,side-1);
                const int y=std::clamp(int(inst->outline.y*side/10),0,side-1);
                ++lut_demand[y*side+x];
            }
            int excess=0;
            for (int demand:lut_demand) excess+=std::max(0,demand-16);
            row["outline_peak_luts_per_tile"]=*std::max_element(lut_demand.begin(),lut_demand.end());
            row["outline_excess_luts"]=excess;
            row["cells"]=Json::UInt64(core.size());
            if (constraints.isMember("io_layout")) {
                metrics["spatial"]["outline"] = spatialResults(true);
                auto timing = tech.place.place_timing.analyze(tech.timings, side, side);
                require(timing.endpoints == expected_endpoints && timing.unplaced_edges == 0
                        && std::isfinite(timing.worst_slack_ns) && std::isfinite(timing.total_negative_slack_ns),
                        "incomplete Outline timing estimate");
                row["wns_ns"] = timing.worst_slack_ns;
                row["tns_ns"] = timing.total_negative_slack_ns;
                row["endpoints"] = Json::UInt64(timing.endpoints);
                row["clocks"] = clockResults(timing);
            }
        } else {
            legality();
            for (auto* inst:core) active+=!inst->pnr_pending;
            if(name=="packing") ++packed;
            if(name=="sorting") { ++sorted; require(sorted==packed,"Sorting order mismatch"); }
            if(name=="swapping") { ++swapped; require(swapped==sorted,"Swapping order mismatch"); }
            if(name=="post_swap_sorting") {
                const auto& stages=metrics["stages"];
                require(swapped==packed && !stages.empty() &&
                        stages[stages.size()-1]["stage"]=="swapping",
                        "post-swap Sorting order mismatch");
            }
            auto timing=tech.place.place_timing.analyze(tech.timings);
            require(timing.endpoints==expected_endpoints,"timing endpoints lost at "+name);
            require(std::isfinite(timing.worst_slack_ns) && std::isfinite(timing.total_negative_slack_ns),"non-finite timing");
            row["cells"]=Json::UInt64(active); row["wns_ns"]=timing.worst_slack_ns;
            row["tns_ns"]=timing.total_negative_slack_ns;
            row["violations"]=Json::UInt64(timing.violated_endpoints);
            row["unplaced_edges"]=Json::UInt64(timing.unplaced_edges);
            row["endpoints"]=Json::UInt64(timing.endpoints);
            row["clocks"]=clockResults(timing);
            row["run"]=Json::UInt64(packed);
        }
        metrics["stages"].append(row);
        std::cout << "\nSYNTH_STAGE " << Json::writeString(Json::StreamWriterBuilder{},row) << std::endl;
    }
    // Checks placement and timing at each stage and records its measurements.
    // Called by the placement_stage_completed callback installed by Fixture().

    void run() {
        pnr::Pnr pnr(tech);
        pnr.run_completed=[&](const pnr::Pnr::Run& run) {
            for (auto* inst:run.cells) fixed[inst]={inst->coord,inst->pos};
        };
        const bool success = pnr.run(true);
        require(success,"placement run failed: "+pnr.failure);
        legality();
        require(outlined==1 && packed==pnr.runs.size() && sorted==packed && swapped==packed,
                "missing placement stages");
        auto final=tech.place.place_timing.analyze(tech.timings);
        require(final.endpoints==expected_endpoints && final.unplaced_edges==0,"incomplete final timing graph");
        metrics["clocks"]=clockResults(final);
        metrics["runs"]=Json::UInt64(pnr.runs.size());
        metrics["final_wns_ns"]=final.worst_slack_ns;
        metrics["final_tns_ns"]=final.total_negative_slack_ns;
        metrics["final_violations"]=Json::UInt64(final.violated_endpoints);
        if (constraints.isMember("io_layout")) metrics["spatial"]["placed"] = spatialResults(false);
        if (final.worst_slack_ns < -0.10) {
            std::sort(final.endpoint_details.begin(),final.endpoint_details.end(),
                      [](const auto& a,const auto& b) { return a.slack_ns<b.slack_ns; });
            for (size_t i=0;i<std::min(size_t{3},final.endpoint_details.size());++i) {
                const auto& endpoint=final.endpoint_details[i];
                std::cout<<"\nFAILING_PATH slack="<<endpoint.slack_ns<<" arrival="<<endpoint.arrival_ns<<'\n';
                for (const auto& edge:endpoint.critical_edges)
                    std::cout<<edge.driver->makeName()<<" ("<<edge.driver->coord.x<<','<<edge.driver->coord.y
                             <<") -> "<<edge.sink->makeName()<<" ("<<edge.sink->coord.x<<','<<edge.sink->coord.y
                             <<") wire_ns="<<edge.wire_delay_ns<<'\n';
            }
        }
        for (const auto& [name,count]:expected_by_clock) {
            const auto slack=metrics["clocks"][name]["wns_ns"].asDouble();
            require(slack>=-0.10,"setup failed in "+name+": "+std::to_string(slack)+" ns");
        }
        metrics["crossings"]=crossingResults(final);
        require(final.worst_slack_ns>=-0.10,"setup slack below -0.10 ns: "+std::to_string(final.worst_slack_ns));
        metrics["passed"]=true;
    }
    // Runs incremental placement, records final metrics, and checks timing closure.
    // Called by main() for each synthesized netlist.
    // Each failing endpoint and edge has individual diagnostic data to print.
};
}

int main(int argc, char** argv) {
    try {
        require(argc==4,"usage: placing_synth_test netlist.json period_ns_or_constraints.json metrics.json");
        Json::Value json; std::ifstream input(argv[1]); require(bool(input),"cannot open netlist"); input>>json;
        require(json["modules"].size()==1 && json["modules"].isMember("top"),"expected flattened top");
        Json::Value constraints;
        std::ifstream config(argv[2]);
        if (config) config>>constraints;
        else constraints["clocks"]["clk"]=std::stod(argv[2]);
        if (!constraints.isMember("max_delays")) constraints["max_delays"]=Json::Value(Json::arrayValue);
        require(constraints["clocks"].isObject() && !constraints["clocks"].empty(),"missing clock constraints");
        Fixture fixture(json["modules"]["top"],constraints);
        json.clear();
        try { fixture.run(); }
        catch (...) { std::ofstream(argv[3])<<fixture.metrics; throw; }
        std::ofstream(argv[3])<<fixture.metrics;
        std::cout<<"\nSynthesized placement passed\n";
    } catch (const std::exception& error) {
        std::cerr<<"\nplacing_synth_test: "<<error.what()<<'\n'; return 1;
    }
}
// Imports a synthesized netlist and writes its acceptance measurements.
// Called by CTest through run.py.
