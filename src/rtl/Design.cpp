#include "Design.h"
#include "Wire.h"
#include "TimingPath.h"
#include "RegBunch.h"

using namespace rtl;

namespace
{
void addUnboundRouteNames(const Inst &inst, Design::RouteNames &names)
{
    for (const auto &[index, name] : inst.unbound_route_names)
    {
        if (index < inst.wires.size() && !name.empty())
            names.try_emplace(&inst.wires[index], name);
    }

    for (const Inst &child : inst.insts)
        addUnboundRouteNames(child, names);
}

}

Design::RouteNames Design::routeNames() const
{
    RouteNames names;
    for (const Module &module : modules)
    {
        for (const Net &net : module.nets)
        {
            for (const NetRouteBinding &binding : net.routes)
            {
                if (binding.owner && binding.route_index < binding.owner->wires.size()
                    && !binding.route_name.empty())
                {
                    names.try_emplace(&binding.owner->wires[binding.route_index],
                                      binding.route_name);
                }

            }

        }

    }

    addUnboundRouteNames(top, names);
    return names;
}

bool Design::build(const std::string& top_module)
{
    auto bus0_it = global_ports.emplace("GND", std::make_pair(Port{.name = "GND", .type = Port::PORT_OUT, .index = -1, .bitnum = -1, .designator = -1, .is_global = true},Conn{})).first;
    bus0_it->second.second.port_ref.set(&bus0_it->second.first);
    bus0_it->second.second.inst_ref.set(&top);
    GND = &bus0_it->second.second;
    auto busV_it = global_ports.emplace("VCC", std::make_pair(Port{.name = "VCC", .type = Port::PORT_OUT, .index = -1, .bitnum = -1, .designator = -2, .is_global = true},Conn{})).first;
    busV_it->second.second.port_ref.set(&busV_it->second.first);
    busV_it->second.second.inst_ref.set(&top);
    VCC = &busV_it->second.second;

    PNR_LOG1("RTL ", "building hierarchy...");
    std::unordered_map<std::string,Referable<Module>&> modules_map;
    for (auto& module : modules) {
        modules_map.emplace(module.name, module);
    }

    for (auto& module : modules) {
        PNR_LOG2("RTL ", "checking module '{}'...", module.name);
        // set cells to modules refs
        for (auto& cell : module.cells) {
            auto submod_it = modules_map.find(cell.type);
            if (submod_it == modules_map.end()) {
                PNR_ERROR("Cant find module with name '{}' for cell '{}'\n", cell.name, cell.type);
                return false;
            }
            cell.module_ref.set(&submod_it->second);
            bool found = false;
            for (auto& submod : module.submodules_ref) {
                if (submod->name == cell.type) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                module.submodules_ref.emplace_back(Ref<Module>());
                module.submodules_ref.back().set(&submod_it->second);
                submod_it->second.parent_ref.set(&module);
                PNR_LOG2("RTL ", "adding submodule '{}' to {}", submod_it->second.name, module.name);
            }
        }
    }

    // find top module
    auto topmod_it = modules_map.find(top_module);
    if (topmod_it == modules_map.end()) {
        PNR_ERROR("Cant find module with name '{}' for being a top module\n", top_module);
        return false;
    }

    PNR_LOG1("RTL ", "found top module: '{}', creating top cell...", topmod_it->second.name);
    top_cell.name = "top";
    top_cell.type = topmod_it->second.name;
    top_cell.module_ref.set(&topmod_it->second);
    int in_cnt = 0;
    int out_cnt = 0;
    int index = 0;
    top_cell.ports.reserve(topmod_it->second.interface.size());
    for (auto& port : topmod_it->second.interface) {
        PNR_LOG2("RTL ", "creating top cell port '{}'({})", port.makeName(), port.getType());
        if (port.type == rtl::Port::PORT_IN) {
            index = in_cnt;
            ++in_cnt;
        }
        if (port.type == rtl::Port::PORT_OUT) {
            index = out_cnt;
            ++out_cnt;
        }
        if (port.type == rtl::Port::PORT_IO) {  // consider IO as out in timings, assume IO input timing = 0 of the BEL
            index = out_cnt;
            ++out_cnt;
        }

        top_cell.ports.emplace_back(
            Port{.name = port.name, .type = port.type, .index = index, .bitnum = port.bitnum, .designator = -1 /*top is alone*/}
            );
    }

    if (build_hier(&top, top_cell) == 0) {
        return false;
    }

    if (!connect_hier(top)) {
        return false;
    }

    check_conns(top);
    return true;
}

int Design::build_hier(Referable<Inst>* inst, Referable<Cell>& cell, int level, std::string hier_name)
{
    inst->depth = level++;
    inst->cell_ref.set(&cell);
    hier_name = level != 0 ? (hier_name != "" ? hier_name + "|" : "") + cell.name : hier_name;

    PNR_LOG2_("RTL ", level, "instantiating cell: '{}'({}) level: {}...", hier_name, cell.type, level);

    // repeat connections in inst after cell
    inst->conns.reserve(cell.ports.size());
    for (auto& port : cell.ports) {
        PNR_LOG4("RTL ", " '{}'", port.makeName());
        auto* conn = &inst->conns.emplace_back(Conn{});
        conn->port_ref.set(&port);
        conn->inst_ref.set(inst);
    }

    // set up insts
    int max_height = 0;
    for (auto& sub_cell : inst->cell_ref->module_ref->cells) {
        auto* sub_inst = &inst->insts.emplace_back(Inst{});
        sub_inst->cell_ref.set(&sub_cell);
        sub_inst->parent_ref.set(inst);

        int height = 0;
        if ((height = build_hier(sub_inst, sub_cell, level, hier_name)) == 0) {
            return 0;
        }
        if (height > max_height) {
            max_height = height;
        }
//            sub_inst->parent.set(inst);
    }
    inst->height = max_height;
    return max_height + 1;
}

bool Design::connect_hier(Referable<Inst>& inst, int level)
{
    if (inst.cell_ref->module_ref->is_blackbox) {
        return true;
    }

    std::unordered_map<int,Referable<Conn>*> conns_map;

    PNR_LOG2_("RTL ", level, "mapping connections in '{}'({}), level: {}...", inst.cell_ref->name, inst.cell_ref->type, level);
    level++;

    // making a map of designators on current level
    // ports
    for (auto& conn : inst.conns) {  // looking for internal designators corresponding to cell's external connections
        bool found = false;
        for (auto& mod_port : inst.cell_ref->module_ref->interface) {  // corresponding module ports
            if (mod_port.name == conn.port_ref->name && mod_port.bitnum == conn.port_ref->bitnum) {
                conn.port_ref->sub_designator = mod_port.designator;

                if (mod_port.designator >= 0) {
                    if (mod_port.type == Port::PORT_IN) {  // we make negative key for inputs (we dont want to search them)
                        PNR_LOG4("RTL ", " <{}>='{}'", mod_port.designator, mod_port.makeName());
                        conns_map[mod_port.designator] = &conn;  // input port becomes output inside module
                    }
                    else {  // output port becomes input inside module, inout ports are considered as inputs
                        conns_map[-mod_port.designator] = &conn;
                    }
                    if (mod_port.type == Port::PORT_IO) {
                        std::string inst_name = inst.makeName();
                        std::string bus_name = inst_name + "|" + std::to_string(mod_port.designator);
                        PNR_LOG2_("RTL ", level, "creating global bus '{}' for inout signal '{}' of cell '{}'({}) designator <{}>", bus_name,
                            mod_port.makeName(), inst.cell_ref->name, inst.cell_ref->type, mod_port.designator);
                        auto bus_it = global_ports.emplace(bus_name,
                            std::make_pair(
                                Port{.name = bus_name, .type = Port::PORT_OUT, .index = -1, .bitnum = mod_port.bitnum, .designator = mod_port.designator, .is_global = true},
                                Conn{}
                                )
                            ).first;
                        bus_it->second.second.port_ref.set(&bus_it->second.first);
                        bus_it->second.second.inst_ref.set(&top);
                    }
                } else {
                    PNR_ERROR("designator for port '{}' of module '{}' is set to GND/VCC/X/Z", mod_port.makeName(), inst.cell_ref->type);
                    return false;
                }
                found = true;
                break;
            }
        }
        if (!found) {
            PNR_ERROR("cant find port '{}' in module '{}' for connection of inst '{}'", conn.port_ref->makeName(), inst.cell_ref->type, inst.cell_ref->name);
            return false;
        }
    }

    // cells
    for (auto& sub_inst : inst.insts) {
        for (auto& conn : sub_inst.conns) {
            if (conn.port_ref->designator >= 0) {
                if (conn.port_ref->type == Port::PORT_OUT) {  // we make negative key for inputs (we dont want to search them)
                    PNR_LOG4("RTL ", " <{}>='{}.{}'{}", conn.port_ref->designator, sub_inst.cell_ref->name, conn.port_ref->makeName(), conn.port_ref->getTypeChar());
                    conns_map[conn.port_ref->designator] = &conn;  // outputs
                }
                else {  // inputs, inout ports are considered as inputs and become outputs
                    conns_map[-conn.port_ref->designator] = &conn;
                }
                if (conn.port_ref->type == Port::PORT_IO) {
                    std::string inst_name = inst.makeName();
                    std::string bus_name = inst_name + "|" + std::to_string(conn.port_ref->designator);
                    PNR_LOG2_("RTL ", level, "creating global bus '{}' for inout signal '{}' of subcell '{}'({}) designator <{}>", bus_name,
                        conn.port_ref->makeName(), sub_inst.cell_ref->name, sub_inst.cell_ref->type, conn.port_ref->designator);
                    auto bus_it = global_ports.emplace(bus_name,
                        std::make_pair(
                            Port{.name = bus_name, .type = Port::PORT_OUT, .index = -1, .bitnum = conn.port_ref->bitnum, .designator = conn.port_ref->designator, .is_global = true},
                            Conn{}
                            )
                        ).first;
                    bus_it->second.second.port_ref.set(&bus_it->second.first);
                    bus_it->second.second.inst_ref.set(&top);
                }
            }
        }
    }

    PNR_LOG2_("RTL ", level, "linking connections in '{}'({}), level: {}... ", inst.cell_ref->name, inst.cell_ref->type, level);

    // linking connections
    // ports
    int cnt_inputs = 0;
    int cnt_outputs = 0;
    for (auto& conn : inst.conns) {  // we use internal sub_designator inside a cell
        cnt_inputs += conn.port_ref->type == Port::PORT_IN;
        cnt_outputs += conn.port_ref->type == Port::PORT_OUT;
        if (conn.port_ref->type != Port::PORT_IN) {  // need OUTs and IOs, output becomes input inside module, inputs/ios need to be connected and possibly to one point
            if (conn.port_ref->sub_designator < 0) {  // tied to const
                if (conn.port_ref->sub_designator == -1) {
                    PNR_LOG2_("RTL ", level, "output port '{}' connected to '{}' (sub_designator: <{}>)", conn.port_ref->makeName(), GND->port_ref->name, conn.port_ref->sub_designator);
                    conn./*output_ref.*/set(GND);
                }
                if (conn.port_ref->sub_designator == -2) {
                    PNR_LOG2_("RTL ", level, "output port '{}' connected to '{}' (sub_designator: <{}>)", conn.port_ref->makeName(), VCC->port_ref->name, conn.port_ref->sub_designator);
                    conn./*output_ref.*/set(VCC);
                }
                continue;
            }
            auto it = conns_map.find(conn.port_ref->sub_designator);  // looking for corresponding outputs
            bool found = false;
            while (it != conns_map.end() && it->first == conn.port_ref->sub_designator) {
                PNR_LOG2_("RTL ", level, "output port '{}' connected to cell '{}' input port '{}' (sub_designator: <{}>)", conn.port_ref->makeName(),
                    it->second->inst_ref->cell_ref->name, it->second->inst_ref->cell_ref->type, it->second->port_ref->makeName(),
                    conn.port_ref->sub_designator);
                conn./*output_ref.*/set(it->second);
                ++it;
                found = true;
            }
            if (!found) {
                PNR_WARNING("cant find input for output '{}' sub_designator <{}>\n", conn.port_ref->makeName(), conn.port_ref->sub_designator);
            }
        }
    }
    inst.cnt_inputs = cnt_inputs;
    inst.cnt_outputs = cnt_outputs;

    // cells
    for (auto& sub_inst : inst.insts) {
        int cnt_inputs = 0;
        int cnt_outputs = 0;
        for (auto& conn : sub_inst.conns) {
            cnt_inputs += conn.port_ref->type == Port::PORT_IN;
            cnt_outputs += conn.port_ref->type == Port::PORT_OUT;
            if (conn.port_ref->type != Port::PORT_OUT) {  // need INs and IOs, they all need to be connected and possibly to one point
                if (conn.port_ref->designator < 0) {  // tied to const
                    if (conn.port_ref->designator == -1) {
                        PNR_LOG2_("RTL ", level, "cell '{}'({}) input port '{}' connected to '{}' (designator: <{}>)", sub_inst.cell_ref->name,
                            sub_inst.cell_ref->type, conn.port_ref->makeName(), GND->port_ref->name, conn.port_ref->designator);
                        conn./*output_ref.*/set(GND);
                    }
                    if (conn.port_ref->designator == -2) {
                        PNR_LOG2_("RTL ", level, "cell '{}'({}) input port '{}' connected to '{}' (designator: <{}>)", sub_inst.cell_ref->name,
                            sub_inst.cell_ref->type, conn.port_ref->makeName(), VCC->port_ref->name, conn.port_ref->designator);
                        conn./*output_ref.*/set(VCC);
                    }
                    continue;
                }
                auto it = conns_map.find(conn.port_ref->designator);  // looking for corresponding outputs
                bool found = false;
                while (it != conns_map.end() && it->first == conn.port_ref->designator) {
                    PNR_LOG2_("RTL ", level, "cell '{}'({}) input port '{}' connected to cell '{}'({}) output port '{}' (designator: <{}>)",
                        sub_inst.cell_ref->name, sub_inst.cell_ref->type, conn.port_ref->makeName(), it->second->inst_ref->cell_ref->name,
                        it->second->inst_ref->cell_ref->type, it->second->port_ref->makeName(), conn.port_ref->designator);
                    conn./*output_ref.*/set(it->second);
                    ++it;
                    found = true;
                }
                if (!found) {
                    PNR_WARNING("cant find output for input '{}' designator <{}> of cell '{}'({})\n", conn.port_ref->makeName(),
                        sub_inst.cell_ref->name, sub_inst.cell_ref->type, conn.port_ref->designator);
                }
            }
        }
        sub_inst.cnt_inputs = cnt_inputs;
        sub_inst.cnt_outputs = cnt_outputs;
    }

    ++level;
    // recursion
    for (auto& sub_inst : inst.insts) {
        if (!connect_hier(sub_inst, level)) {
            return false;
        }
    }

    return true;
}

bool Design::check_conns(Referable<Inst>& inst, int level)
{
    if (inst.cell_ref->name != "top") {
        for (auto& conn : inst.conns) {
            if (conn.port_ref->type != Port::PORT_OUT && conn./*output_ref.*/get() == nullptr) {
                if (conn.port_ref->designator >= -2) {  // dont report on 'x' and 'z'
                    PNR_WARNING("connection '{}'{} of cell '{}'({})' is floating, tied to GND", conn.port_ref->makeName(), conn.port_ref->getTypeChar(),
                        conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type);
                }
                conn./*output_ref.*/set(GND);
            }
            else {
                for (auto* peer_ptr: conn.getPeers()) {
                    Referable<Conn>& peer = Conn::fromBase(*peer_ptr);
                    if (peer.inst_ref.peer == conn.inst_ref->parent_ref.peer) {
                        if (peer.port_ref->type != Port::PORT_OUT && conn.port_ref->type == Port::PORT_OUT ) {
                            PNR_ERROR("internal error: input port '{}' of '{}'({}) is connected to output port '{}' of '{}'",
                                peer.port_ref->makeName(), peer.inst_ref->cell_ref->name, peer.inst_ref->cell_ref->type,
                                conn.port_ref->makeName(), conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type);
                            return false;
                        }
                        if (peer.port_ref->type == Port::PORT_OUT && conn.port_ref->type != Port::PORT_OUT ) {
                            PNR_ERROR("internal error: output port '{}' of '{}'({}) is connected to input port '{}' of '{}'",
                                peer.port_ref->makeName(), peer.inst_ref->cell_ref->name, peer.inst_ref->cell_ref->type,
                                conn.port_ref->makeName(), conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type);
                            return false;
                        }
                    } else
                    if (conn.inst_ref.peer == peer.inst_ref->parent_ref.peer) {
                        if (conn.port_ref->type != Port::PORT_OUT && peer.port_ref->type == Port::PORT_OUT ) {
                            PNR_ERROR("internal error: input port '{}' of '{}'({}) is connected to output port '{}' of '{}'",
                                conn.port_ref->makeName(), conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type,
                                peer.port_ref->makeName(), peer.inst_ref->cell_ref->name, peer.inst_ref->cell_ref->type);
                            return false;
                        }
                        if (conn.port_ref->type == Port::PORT_OUT && peer.port_ref->type != Port::PORT_OUT ) {
                            PNR_ERROR("internal error: output port '{}' of '{}'({}) is connected to input port '{}' of '{}'",
                                conn.port_ref->makeName(), conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type,
                                peer.port_ref->makeName(), peer.inst_ref->cell_ref->name, peer.inst_ref->cell_ref->type);
                            return false;
                        }
                    } else
                    if (conn.inst_ref->parent_ref.peer == peer.inst_ref->parent_ref.peer) {
                        if (conn.port_ref->type != Port::PORT_OUT && peer.port_ref->type != Port::PORT_OUT ) {
                            PNR_ERROR("internal error: input port '{}' of '{}'({}) is connected to input port '{}' of '{}'",
                                conn.port_ref->makeName(), conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type,
                                peer.port_ref->makeName(), peer.inst_ref->cell_ref->name, peer.inst_ref->cell_ref->type);
                            return false;
                        }
                        if (conn.port_ref->type == Port::PORT_OUT && peer.port_ref->type == Port::PORT_OUT ) {
                            PNR_ERROR("internal error: output port '{}' of '{}'({}) is connected to output port '{}' of '{}'",
                                conn.port_ref->makeName(), conn.inst_ref->cell_ref->name, conn.inst_ref->cell_ref->type,
                                peer.port_ref->makeName(), peer.port_ref->bitnum, peer.inst_ref->cell_ref->name, peer.inst_ref->cell_ref->type);
                            return false;
                        }
                    } else {
                        // only case of global Conns possible or error
                    }
                }
            }
        }
    }

    for (auto& sub_inst : inst.insts) {
        if (!check_conns(sub_inst, level + 1)) {
            return false;
        }
    }
    return true;
}

void Design::countBlackboxes(std::map<std::string,size_t>* report, Referable<Inst>* inst)
{
    for (auto& sub_inst : inst->insts) {
        if (sub_inst.cell_ref->module_ref->is_blackbox) {
            ++(*report)[sub_inst.cell_ref->type];
            continue;
        }
        countBlackboxes(report, &sub_inst);
    }
}

void Design::printReport(reporter::builder* report, Referable<Inst>* inst, std::vector<std::pair<double,std::string>>* keys)
{
    bool master = false;
    ;
    if (!inst && !report && !keys) {
        inst = &top;
        report = new reporter::builder{};
        keys = new std::vector<std::pair<double,std::string>>();
        master = true;
    }

    std::map<std::string,size_t> cnt;
    countBlackboxes(&cnt, inst);

    std::string summary;
    size_t overal = 0;
    for (auto& count : cnt)
    {
        cnt[count.first] += count.second;
        summary += count.first + ": " + std::to_string(count.second) + " ";
        ++overal;
    }
    std::string name = inst->makeName();
    keys->push_back({overal, ""});
    reporter::key_line line{*keys, {std::move(name), std::move(summary)}, true};
    report->insert(std::move(line));

    for (auto& sub_inst : inst->insts) {
        if (sub_inst.cell_ref->module_ref->is_blackbox) {
            continue;
        }

        printReport(report, &sub_inst, keys);
    }

    if (master) {
        std::print("\nRtl usage:\n");
        report->print_table();
        delete report;
        delete keys;
    }
}

//void Design::printDesign(Inst* inst, bool noident, int level)
//{
//    if (inst == 0) {
//        inst = &top;
//    }
//    if (!noident) {
//        std::print("\n");
//        for (int i=0; i < level; ++i) {
//            std::print("  ");
//        }
//    }
//    std::print("'{}'('{}') ", inst->makeName(), inst->cell_ref->type, level);
//    for (auto& sub_inst : inst->insts) {
//        printDesign(&sub_inst, inst->insts.size() == 1, level+1);
//    }
//}
