#include "RouteEndpoints.h"
#include "RouteDiagnostic.h"
#include "RoutePreemption.h"
#include "Tech.h"
#include "RouteClocks.h"
#include "Device.h"
#include "Timings.h"
#include "RtlFormat.h"
#include "PnrDb.h"
#include "PrintDesign.h"
#include "getInsts.h"
#include "json/json.h"

#include <algorithm>
#include <fstream>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <memory>
#include <optional>
#include <vector>
#include <functional>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

using namespace technology;

namespace {

constexpr size_t FULL_NAME_LIMIT = std::numeric_limits<size_t>::max();

std::string fullInstName(rtl::Inst& inst)
{
    return inst.makeName(FULL_NAME_LIMIT);
}

std::string fullConnNetName(rtl::Conn& conn)
{
    return conn.makeNetName(nullptr, FULL_NAME_LIMIT);
}

void collectInsts(rtl::Inst& inst, std::vector<rtl::Inst*>& insts)
{
    insts.push_back(&inst);
    for (auto& sub_inst : inst.insts) {
        collectInsts(sub_inst, insts);
    }
}

rtl::Inst* findInst(rtl::Inst& inst, const std::string& name)
{
    if (fullInstName(inst) == name) {
        return &inst;
    }
    for (auto& sub_inst : inst.insts) {
        if (rtl::Inst* found = findInst(sub_inst, name)) {
            return found;
        }
    }
    return nullptr;
}

struct DesignStateCounts
{
    size_t insts = 0;
    size_t placed = 0;
    size_t routes = 0;
    size_t route_fragments = 0;
};

DesignStateCounts countDesignState(rtl::Inst& root)
{
    std::vector<rtl::Inst*> insts;
    collectInsts(root, insts);

    DesignStateCounts counts;
    counts.insts = insts.size();
    for (rtl::Inst* inst : insts) {
        if (inst->tile.peer) {
            ++counts.placed;
        }
        counts.routes += inst->wires.size();
        for (const auto& route : inst->wires) {
            counts.route_fragments += route.size();
        }
    }
    return counts;
}

Json::Value coordToJson(const fpga::Coord& coord)
{
    Json::Value value(Json::arrayValue);
    value.append(coord.x);
    value.append(coord.y);
    return value;
}

fpga::Coord coordFromJson(const Json::Value& value)
{
    return fpga::Coord{value[0].asInt(), value[1].asInt()};
}

Json::Value stringMapToJson(const std::map<std::string,std::string>& values)
{
    Json::Value out(Json::objectValue);
    for (const auto& [key, value] : values) {
        out[key] = value;
    }
    return out;
}

Json::Value ioAssignmentsToJson(const std::map<std::string,std::map<std::string,std::string>>& values)
{
    Json::Value out(Json::arrayValue);
    for (const auto& [port, properties] : values) {
        Json::Value item(Json::objectValue);
        item["port"] = port;
        item["properties"] = stringMapToJson(properties);
        if (auto it = properties.find("PACKAGE_PIN"); it != properties.end()) {
            item["package_pin"] = it->second;
        }
        if (auto it = properties.find("IOSTANDARD"); it != properties.end()) {
            item["iostandard"] = it->second;
        }
        out.append(item);
    }
    return out;
}

std::string cbTileName(const fpga::Tile* tile)
{
    if (!tile || !tile->cb_type) {
        return {};
    }
    if (!tile->cb_full_name.empty()) {
        return tile->cb_full_name;
    }
    if (!tile->full_name.empty()) {
        const std::string prefix = tile->cb_type->name + "_";
        if (tile->full_name.compare(0, prefix.size(), prefix) == 0) {
            return tile->full_name;
        }
    }
    return std::format("{}_X{}Y{}", tile->cb_type->name, tile->name.x, tile->name.y);
}

std::string resourceTileName(const fpga::Tile* tile)
{
    if (!tile || !tile->tile_type) {
        return {};
    }
    return std::format("{}_X{}Y{}", tile->tile_type->name, tile->name.x, tile->name.y);
}

std::string resourceTileName(const fpga::Tile* tile, const fpga::TileType* type)
{
    if (!tile || !type) {
        return {};
    }
    return std::format("{}_X{}Y{}", type->name, tile->name.x, tile->name.y);
}

Json::Value connectionToJson(rtl::Conn& sink_conn)
{
    Json::Value out(Json::objectValue);
    out["sink_port"] = sink_conn.port_ref.peer ? sink_conn.port_ref->makeName() : "";
    out["net"] = fullConnNetName(sink_conn);

    rtl::Conn* driver = sink_conn.follow();
    if (driver && driver->inst_ref.peer && driver->port_ref.peer) {
        out["driver_inst"] = fullInstName(*driver->inst_ref);
        out["driver_type"] = driver->inst_ref->cell_ref.peer ? driver->inst_ref->cell_ref->type : "";
        out["driver_port"] = driver->port_ref->makeName();
        out["same_tile"] = sink_conn.inst_ref.peer && sink_conn.inst_ref->tile.peer && driver->inst_ref->tile.peer
            && sink_conn.inst_ref->tile.peer == driver->inst_ref->tile.peer;
        if (driver->inst_ref->tile.peer) {
            out["driver_tile"] = resourceTileName(&*driver->inst_ref->tile);
            out["driver_pos"] = driver->inst_ref->pos;
        }
    }
    return out;
}

const std::string* cbNodeName(const fpga::Tile* tile, fpga::CBNodeNameType type, int value)
{
    if (!tile || !tile->cb_type || value < 0) {
        return nullptr;
    }
    return tile->cb_type->nodeName(type, value);
}

void appendString(Json::Value& array, const std::string& value)
{
    if (!value.empty()) {
        array.append(value);
    }
}

Json::Value namedNodeJson(const std::string& kind, const std::string& tile, const std::string& node, int value)
{
    Json::Value out(Json::objectValue);
    out["kind"] = kind;
    out["value"] = value;
    if (!tile.empty()) {
        out["tile"] = tile;
    }
    if (!node.empty()) {
        out["node"] = node;
        out["full_name"] = tile.empty() ? node : tile + "." + node;
    }
    return out;
}

std::string inferredJumpEndName(const std::string* src)
{
    if (!src) {
        return {};
    }
    std::string name = *src;
    size_t pos = name.find("BEG");
    if (pos == std::string::npos) {
        return {};
    }
    name.replace(pos, 3, "END");
    return name;
}

std::string connectionFeature(const std::string& tile, const std::string* dst, const std::string* src)
{
    if (tile.empty() || !dst || !src) {
        return {};
    }
    return tile + "." + *dst + "." + *src;
}

std::string connectionFeature(const std::string& tile, const std::string& dst, const std::string& src)
{
    if (tile.empty() || dst.empty() || src.empty()) {
        return {};
    }
    return tile + "." + dst + "." + src;
}

bool hasJointPath(const fpga::CBNodeState& from_joints, const fpga::CBNodeState& to_joints)
{
    return (from_joints.nodes & to_joints.nodes) != NodeMask{};
}

bool hasLocalToSrcPath(const fpga::CBType* type, int local, int src)
{
    if (!type || local < 0 || local >= CB_MAX_NODES || src < 0 || src >= CB_MAX_NODES) {
        return false;
    }
    if ((type->local_src.get(local).nodes & (NodeMask{0,1} << src)) != NodeMask{}) {
        return true;
    }
    return hasJointPath(type->local_joint.get(local), type->src_joint.get(src));
}

bool hasDstToSrcPath(const fpga::CBType* type, int dst, int src)
{
    if (!type || dst < 0 || dst >= CB_MAX_NODES || src < 0 || src >= CB_MAX_NODES) {
        return false;
    }
    if ((type->dst_src.get(dst).nodes & (NodeMask{0,1} << src)) != NodeMask{}) {
        return true;
    }
    return hasJointPath(type->dst_joint.get(dst), type->src_joint.get(src));
}

const fpga::CBConnName* selectConcreteConn(const fpga::CBType* type,
                                           fpga::CBNodeNameType from_type, int from_value,
                                           fpga::CBNodeNameType to_type, int to_value,
                                           const std::string& preferred_from = {},
                                           const std::string& preferred_to = {})
{
    if (!type) {
        return nullptr;
    }
    const std::vector<fpga::CBConnName>* conns = pnr::RouteEndpoints::connNames(*(type), from_type, from_value, to_type, to_value);
    if (!conns || conns->empty()) {
        return nullptr;
    }
    auto matches = [&](const fpga::CBConnName& conn, bool match_from, bool match_to) {
        return (!match_from || conn.from == preferred_from)
            && (!match_to || conn.to == preferred_to);
    };
    if (!preferred_from.empty() && !preferred_to.empty()) {
        for (const fpga::CBConnName& conn : *conns) {
            if (matches(conn, true, true)) {
                return &conn;
            }
        }
        return nullptr;
    }
    if (!preferred_from.empty()) {
        for (const fpga::CBConnName& conn : *conns) {
            if (matches(conn, true, false)) {
                return &conn;
            }
        }
        return nullptr;
    }
    if (!preferred_to.empty()) {
        for (const fpga::CBConnName& conn : *conns) {
            if (matches(conn, false, true)) {
                return &conn;
            }
        }
        return nullptr;
    }
    return &conns->front();
}

Json::Value tilePinAnnotationForType(const fpga::Tile* tile, const fpga::TileType* type, int local, int resource_node, int pin_dir)
{
    Json::Value out(Json::objectValue);
    if (!tile || !type || local < 0) {
        return out;
    }

    std::string tile_name = resourceTileName(tile, type);
    out["tile"] = tile_name;
    out["tile_type"] = type->name;

    for (auto dir : {fpga::TILE_PIN_INPUT, fpga::TILE_PIN_OUTPUT}) {
        if (pin_dir >= 0 && pin_dir != dir) {
            continue;
        }
        const std::string* resource = resource_node >= 0 ? type->pin_map.localResourceName(dir, resource_node, local) : nullptr;
        const std::string* wire = resource_node >= 0 ? type->pin_map.localWireName(dir, resource_node, local) : nullptr;
        const std::string* pin = resource_node >= 0 ? type->pin_map.localPinName(dir, resource_node, local) : nullptr;
        if (!resource && !wire && !pin) {
            resource = type->pin_map.localResourceName(dir, local);
            wire = type->pin_map.localWireName(dir, local);
            pin = type->pin_map.localPinName(dir, local);
        }
        if (!resource && !wire && !pin) {
            continue;
        }

        Json::Value dir_json(Json::objectValue);
        if (resource) {
            dir_json["resource_node"] = *resource;
            dir_json["resource_full_name"] = tile_name + "." + *resource;
        }
        if (wire) {
            dir_json["local_wire"] = *wire;
            dir_json["local_wire_full_name"] = tile_name + "." + *wire;
        }
        if (pin) {
            dir_json["pin"] = *pin;
        }
        if (resource && wire) {
            dir_json["fasm_feature"] = dir == fpga::TILE_PIN_INPUT
                ? tile_name + "." + *resource + "." + *wire
                : tile_name + "." + *wire + "." + *resource;
        }

        out[dir == fpga::TILE_PIN_INPUT ? "input" : "output"] = dir_json;
    }

    return out;
}

std::optional<fpga::ElementType> instElementTypeForAnnotation(const rtl::Inst& inst)
{
    if (!inst.cell_ref.peer) {
        return std::nullopt;
    }
    const std::string& type = inst.cell_ref.peer->type;
    if (type.find("FD") == 0) {
        return fpga::ELEMENT_FD;
    }
    if (type.find("CARRY") == 0) {
        return fpga::ELEMENT_CARRY;
    }
    if (type.find("MUXF8") == 0) {
        return fpga::ELEMENT_MUXF8;
    }
    if (type.find("MUX") == 0) {
        return fpga::ELEMENT_MUXF7;
    }
    if (type == "INV") {
        return fpga::ELEMENT_LUT5;
    }
    if (type == "LUT1" || inst.cnt_inputs == 1) {
        return fpga::ELEMENT_LUT1;
    }
    if (type.find("LUT") == 0) {
        return fpga::ELEMENT_LUT5;
    }
    return std::nullopt;
}

int elementBitFromAnnotatedPos(fpga::ElementType type, int pos)
{
    if (pos < 0) {
        return -1;
    }
    int site = pos / 128;
    int local = pos % 128;
    int bel = (local % 64) / 4;
    if (site < 0 || bel < 0 || bel > 3) {
        return -1;
    }
    if (type == fpga::ELEMENT_FD) {
        int fd_column = local >= 64 ? 1 : 0;
        int bit = site * 8 + fd_column * 4 + bel;
        return bit < fpga::ELEMENT_BITMAP_BITS ? bit : -1;
    }
    if (type == fpga::ELEMENT_CARRY || type == fpga::ELEMENT_MUXF8) {
        bel = 0;
    }
    else if (type == fpga::ELEMENT_MUXF7) {
        bel = bel < 2 ? 0 : 2;
    }
    int bit = site * 4 + bel;
    return bit < fpga::ELEMENT_BITMAP_BITS ? bit : -1;
}

Json::Value elementPlacementAnnotation(const rtl::Inst& inst)
{
    Json::Value out(Json::objectValue);
    std::optional<fpga::ElementType> type = instElementTypeForAnnotation(inst);
    if (!type || inst.pos < 0) {
        return out;
    }
    int bit = elementBitFromAnnotatedPos(*type, inst.pos);
    if (bit < 0) {
        return out;
    }
    out["type"] = fpga::elementTypeName(*type);
    out["type_id"] = static_cast<int>(*type);
    out["bit"] = bit;
    out["site_index"] = *type == fpga::ELEMENT_FD ? bit / 8 : bit / 4;
    out["lane_index"] = *type == fpga::ELEMENT_FD ? bit % 8 : bit % 4;
    out["pos"] = inst.pos;
    return out;
}

Json::Value tilePinAnnotation(const fpga::Tile* tile, int local, int resource_node, int pin_dir)
{
    Json::Value out(Json::objectValue);
    if (!tile || local < 0) {
        return out;
    }

    if (tile->tile_type) {
        out = tilePinAnnotationForType(tile, tile->tile_type, local, resource_node, pin_dir);
    }

    return out;
}

const fpga::Tile* wireResourceTile(const fpga::Wire& wire)
{
    if (wire.endpoint().resource.x >= 0 && wire.endpoint().resource.y >= 0) {
        return fpga::Device::current().getTile(wire.endpoint().resource.x, wire.endpoint().resource.y);
    }
    return fpga::Device::current().getTile(wire.from.x, wire.from.y);
}

Json::Value wireAnnotation(const fpga::Wire& wire)
{
    const fpga::WireEndpoint &endpoint = wire.endpoint();
    fpga::Device& device = fpga::Device::current();
    const fpga::Tile* from = device.getTile(wire.from.x, wire.from.y);
    const fpga::Tile* to = device.getTile(wire.to.x, wire.to.y);
    const fpga::Tile* resource = wire.type == fpga::Wire::WIRE_TILE_PIN ? wireResourceTile(wire) : from;
    fpga::TileJumpTarget resolved_jump;
    const fpga::Tile* annotation_to = to;
    if (wire.type == fpga::Wire::WIRE_CROSSBAR && wire.jump >= 0 && from) {
        int route_jump = wire.route_jump >= 0 ? wire.route_jump : wire.jump;
        resolved_jump = device.resolveJump(*from, route_jump);
        if (resolved_jump.tile && resolved_jump.dst_node >= 0) {
            annotation_to = resolved_jump.tile;
        }
    }

    Json::Value out(Json::objectValue);
    out["from_cb_tile"] = cbTileName(from);
    out["to_cb_tile"] = cbTileName(annotation_to);
    out["from_resource_tile"] = resourceTileName(resource);
    if (wire.type == fpga::Wire::WIRE_TILE_PIN) {
        out["resource_tile"] = resourceTileName(resource);
        out["resource_coord"] = coordToJson(resource ? resource->coord : fpga::Coord{});
        out["resource_vendor_coord"] = coordToJson(resource ? resource->name : fpga::Coord{});
        out["resource_cell_type"] = endpoint.cell_type.str();
        out["resource_port"] = endpoint.port.str();
        out["resource_pos"] = wire.pos;
        out["resource_node"] = endpoint.resource_node;
        out["resource_pin_dir"] = endpoint.pin_dir == fpga::TILE_PIN_OUTPUT ? "output"
            : (endpoint.pin_dir == fpga::TILE_PIN_INPUT ? "input" : "");
    }
    Json::Value nodes(Json::arrayValue);
    Json::Value features(Json::arrayValue);

    if (wire.type == fpga::Wire::WIRE_TILE_PIN) {
        const std::string* local = cbNodeName(from, fpga::CB_NODE_LOCAL, wire.local);
        nodes.append(namedNodeJson("crossbar_local", cbTileName(from), local ? *local : "", wire.local));
        out["tile_resource"] = tilePinAnnotation(resource, wire.local, endpoint.resource_node, endpoint.pin_dir);
        const Json::Value& pin_info = out["tile_resource"];
        if ((endpoint.pin_dir < 0 || endpoint.pin_dir == fpga::TILE_PIN_INPUT)
            && pin_info.isMember("input") && pin_info["input"].isMember("fasm_feature")) {
            appendString(features, pin_info["input"]["fasm_feature"].asString());
        }
        if ((endpoint.pin_dir < 0 || endpoint.pin_dir == fpga::TILE_PIN_OUTPUT)
            && pin_info.isMember("output") && pin_info["output"].isMember("fasm_feature")) {
            appendString(features, pin_info["output"]["fasm_feature"].asString());
        }
    }
    else if (wire.type == fpga::Wire::WIRE_FORK) {
        const auto *name = cbNodeName(from, static_cast<fpga::CBNodeNameType>(wire.to_node_type), wire.to_node);
        nodes.append(namedNodeJson("route_node", cbTileName(from), name ? *name : "", wire.to_node));
    }
    else if (wire.type == fpga::Wire::WIRE_ROUTE_EDGE) {
        const fpga::Tile* edge_from = device.getTile(wire.from.x, wire.from.y);
        const fpga::Tile* edge_to = device.getTile(wire.to.x, wire.to.y);
        auto from_type = static_cast<fpga::CBNodeNameType>(wire.from_node_type);
        auto to_type = static_cast<fpga::CBNodeNameType>(wire.to_node_type);
        const std::string* from_name = cbNodeName(edge_from, from_type, wire.from_node);
        const std::string* to_name = cbNodeName(edge_to, to_type, wire.to_node);
        nodes.append(namedNodeJson("route_node", cbTileName(edge_from),
            from_name ? *from_name : "", wire.from_node));
        nodes.append(namedNodeJson("route_node", cbTileName(edge_to),
            to_name ? *to_name : "", wire.to_node));
        if (wire.from.x == wire.to.x && wire.from.y == wire.to.y) {
            appendString(features, connectionFeature(cbTileName(edge_from), to_name, from_name));
        }
    }
    else if (wire.jump >= 0) {
        const std::string* src = cbNodeName(from, fpga::CB_NODE_SRC, wire.jump);
        if (!src) {
            src = cbNodeName(from, fpga::CB_NODE_JUMP, wire.jump);
        }
        int dst_node = resolved_jump.tile && resolved_jump.dst_node >= 0
            ? resolved_jump.dst_node
            : (wire.dst >= 0 ? wire.dst : wire.jump);
        const fpga::Tile* dst_tile = resolved_jump.tile ? resolved_jump.tile : to;
        const std::string* dst = cbNodeName(dst_tile, fpga::CB_NODE_DST, dst_node);
        const std::string* local = cbNodeName(from, fpga::CB_NODE_LOCAL, wire.local);
        const std::string* prev_dst = cbNodeName(from, fpga::CB_NODE_DST, wire.local);
        bool use_prev_dst = wire.pos == 1
            || (prev_dst && hasDstToSrcPath(from ? from->cb_type : nullptr, wire.local, wire.jump)
                && !hasLocalToSrcPath(from ? from->cb_type : nullptr, wire.local, wire.jump));
        const std::string* from_node = use_prev_dst ? prev_dst : (local ? local : prev_dst);
        fpga::CBNodeNameType from_type = use_prev_dst || !local ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL;

        std::string from_name = from_node ? *from_node : "";
        if (from_type == fpga::CB_NODE_DST && !wire.from_wire_name.empty()) {
            from_name = wire.from_wire_name;
        }
        std::string src_name = src ? *src : "";
        if (!wire.src_wire_name.empty()) {
            src_name = wire.src_wire_name;
        }
        if (wire.joint2 >= 0 && wire.joint >= 0) {
            const std::string* first_joint = cbNodeName(from, fpga::CB_NODE_JOINT, wire.joint2);
            const std::string* second_joint = cbNodeName(from, fpga::CB_NODE_JOINT, wire.joint);
            std::string first_name = first_joint ? *first_joint : "";
            std::string second_name = second_joint ? *second_joint : "";
            appendString(features, connectionFeature(cbTileName(from), first_name, from_name));
            appendString(features, connectionFeature(cbTileName(from), second_name, first_name));
            appendString(features, connectionFeature(cbTileName(from), src_name, second_name));
            nodes.append(namedNodeJson(use_prev_dst || !local ? "crossbar_dst" : "crossbar_local",
                cbTileName(from), from_name, wire.local));
            nodes.append(namedNodeJson("crossbar_joint", cbTileName(from), first_name, wire.joint2));
            nodes.append(namedNodeJson("crossbar_joint", cbTileName(from), second_name, wire.joint));
        }
        else if (wire.joint >= 0) {
            const std::string* joint = cbNodeName(from, fpga::CB_NODE_JOINT, wire.joint);
            std::string joint_name = joint ? *joint : "";
            if (from && from->cb_type) {
                std::string preferred_from = from_type == fpga::CB_NODE_DST
                    ? wire.from_wire_name.str() : std::string{};
                if (const fpga::CBConnName* conn = selectConcreteConn(from->cb_type, from_type, wire.local,
                        fpga::CB_NODE_JOINT, wire.joint, preferred_from)) {
                    from_name = conn->from;
                    joint_name = conn->to;
                    appendString(features, connectionFeature(cbTileName(from), conn->to, conn->from));
                }
                else {
                    appendString(features, connectionFeature(cbTileName(from), joint_name, from_name));
                }
                if (const fpga::CBConnName* conn = selectConcreteConn(from->cb_type, fpga::CB_NODE_JOINT, wire.joint,
                        fpga::CB_NODE_SRC, wire.jump, joint_name, wire.src_wire_name)) {
                    joint_name = conn->from;
                    src_name = conn->to;
                    appendString(features, connectionFeature(cbTileName(from), conn->to, conn->from));
                }
                else {
                    appendString(features, connectionFeature(cbTileName(from), src_name, joint_name));
                }
            }
            else {
                appendString(features, connectionFeature(cbTileName(from), joint_name, from_name));
                appendString(features, connectionFeature(cbTileName(from), src_name, joint_name));
            }
            nodes.append(namedNodeJson(use_prev_dst || !local ? "crossbar_dst" : "crossbar_local", cbTileName(from), from_name, wire.local));
            nodes.append(namedNodeJson("crossbar_joint", cbTileName(from), joint_name, wire.joint));
        }
        else {
            if (from && from->cb_type) {
                std::string preferred_from = from_type == fpga::CB_NODE_DST
                    ? wire.from_wire_name.str() : std::string{};
                if (const fpga::CBConnName* conn = selectConcreteConn(from->cb_type, from_type, wire.local,
                        fpga::CB_NODE_SRC, wire.jump, preferred_from, wire.src_wire_name)) {
                    from_name = conn->from;
                    src_name = conn->to;
                    appendString(features, connectionFeature(cbTileName(from), conn->to, conn->from));
                }
                else {
                    appendString(features, connectionFeature(cbTileName(from), src_name, from_name));
                }
            }
            else {
                appendString(features, connectionFeature(cbTileName(from), src_name, from_name));
            }
            nodes.append(namedNodeJson(use_prev_dst || !local ? "crossbar_dst" : "crossbar_local", cbTileName(from), from_name, wire.local));
        }
        if (!wire.src_wire_name.empty()) {
            src_name = wire.src_wire_name;
        }
        nodes.append(namedNodeJson("crossbar_src_jump", cbTileName(from), src_name, wire.jump));
        std::string dst_name = resolved_jump.dst_wire.empty()
            ? wire.dst_wire_name.str() : resolved_jump.dst_wire;
        if (dst_name.empty()) {
            dst_name = inferredJumpEndName(src_name.empty() ? nullptr : &src_name);
        }
        if (dst_name.empty() && dst) {
            dst_name = *dst;
        }
        nodes.append(namedNodeJson("crossbar_dst_jump", cbTileName(dst_tile), dst_name, dst_node));
    }
    else {
        const std::string* local = cbNodeName(from, fpga::CB_NODE_LOCAL, wire.local);
        const std::string* prev_dst = cbNodeName(from, fpga::CB_NODE_DST, wire.local);
        bool use_prev_dst = wire.pos == 1 && prev_dst;
        fpga::CBNodeNameType from_type = use_prev_dst ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL;
        const std::string* from_node = use_prev_dst ? prev_dst : local;
        std::string from_name = from_node ? *from_node : "";
        if (use_prev_dst && !wire.dst_wire_name.empty()) {
            from_name = wire.dst_wire_name;
        }
        nodes.append(namedNodeJson(use_prev_dst ? "crossbar_dst" : "crossbar_local",
            cbTileName(from), from_name, wire.local));
        if (wire.joint2 >= 0 && wire.joint >= 0) {
            const std::string* first_joint = cbNodeName(from, fpga::CB_NODE_JOINT, wire.joint2);
            const std::string* second_joint = cbNodeName(from, fpga::CB_NODE_JOINT, wire.joint);
            std::string first_name = first_joint ? *first_joint : "";
            std::string second_name = second_joint ? *second_joint : "";
            appendString(features, connectionFeature(cbTileName(from), first_name, from_name));
            appendString(features, connectionFeature(cbTileName(from), second_name, first_name));
            nodes.append(namedNodeJson("crossbar_joint", cbTileName(from), first_name, wire.joint2));
            nodes.append(namedNodeJson("crossbar_joint", cbTileName(from), second_name, wire.joint));
        }
        else if (wire.joint >= 0) {
            const std::string* joint = cbNodeName(from, fpga::CB_NODE_JOINT, wire.joint);
            std::string joint_name = joint ? *joint : "";
            if (from && from->cb_type) {
                std::string preferred_from = use_prev_dst ? from_name : std::string{};
                if (const fpga::CBConnName* conn = selectConcreteConn(from->cb_type, from_type, wire.local,
                        fpga::CB_NODE_JOINT, wire.joint, preferred_from)) {
                    from_name = conn->from;
                    joint_name = conn->to;
                    appendString(features, connectionFeature(cbTileName(from), conn->to, conn->from));
                }
                else {
                    appendString(features, connectionFeature(cbTileName(from), joint_name, from_name));
                }
            }
            else {
                appendString(features, connectionFeature(cbTileName(from), joint_name, from_name));
            }
            nodes[static_cast<Json::ArrayIndex>(nodes.size() - 1)] =
                namedNodeJson(use_prev_dst ? "crossbar_dst" : "crossbar_local", cbTileName(from), from_name, wire.local);
            nodes.append(namedNodeJson("crossbar_joint", cbTileName(from), joint_name, wire.joint));
        }
    }

    out["nodes"] = nodes;
    out["fasm_features"] = features;
    return out;
}
// Name the departure node of a branch without generating a second physical connection.
// Called by wireToJson() and routeBindingRootKey().

Json::Value wireToJson(const fpga::Wire& wire, const std::string& route_name)
{
    const fpga::WireEndpoint &endpoint = wire.endpoint();
    Json::Value value(Json::objectValue);
    value["type"] = wire.type == fpga::Wire::WIRE_FORK ? "fork" : wire.type == fpga::Wire::WIRE_TILE_PIN ? "tile_pin"
        : (wire.type == fpga::Wire::WIRE_ROUTE_EDGE ? "route_edge" : "crossbar");
    value["from"] = coordToJson(wire.from);
    value["to"] = coordToJson(wire.to);
    value["local"] = wire.local;
    value["pos"] = wire.pos;
    value["jump"] = wire.jump;
    value["route_jump"] = wire.route_jump;
    value["dst"] = wire.dst;
    value["joint"] = wire.joint;
    value["joint2"] = wire.joint2;
    value["from_node_type"] = wire.from_node_type;
    value["from_node"] = wire.from_node;
    value["to_node_type"] = wire.to_node_type;
    value["to_node"] = wire.to_node;
    value["resource"] = coordToJson(endpoint.resource);
    value["resource_node"] = endpoint.resource_node;
    value["pin_dir"] = endpoint.pin_dir;
    value["cell_type"] = endpoint.cell_type.str();
    value["port"] = endpoint.port.str();
    value["net"] = route_name;
    value["from_wire"] = wire.from_wire_name.str();
    value["src_wire"] = wire.src_wire_name.str();
    value["dst_wire"] = wire.dst_wire_name.str();
    value["shared"] = wire.shared;
    value["owns_dst"] = wire.owns_dst;
    value["owns_anchor"] = wire.owns_anchor;
    value["annotation"] = wireAnnotation(wire);
    return value;
}
// Store the exact fork kind and number with its branch.
// Called by appendRoutePathToTree() and physical route export.

std::vector<fpga::Wire>* routeBindingRoute(const rtl::NetRouteBinding& binding)
{
    if (!binding.owner || binding.route_index >= binding.owner->wires.size()) {
        return nullptr;
    }
    return &binding.owner->wires[binding.route_index];
}

std::string routeNodeKey(const Json::Value& node)
{
    std::string tile = node.get("tile", "").asString();
    std::string name = node.get("full_name", node.get("node", "")).asString();
    if (!tile.empty() || !name.empty()) {
        return tile + "|" + name;
    }
    return node.get("kind", "").asString() + "|" + std::to_string(node.get("value", -1).asInt());
}

// A distributed driver can feed several disconnected physical roots.  The
// resolved source instance and port identify the driver, not a unique tree.
// routeTreesToJson() adds this key to the source identity BEFORE building
// any graph.  This is a grouping rule, not a connected-component search.
//
// The route producer must put the physical root first.  Skip wires without
// annotated nodes and use the first node of the first remaining wire, with
// the same Tile coordinate convention as the graph builder.  In particular,
// a crossbar_dst_jump belongs to wire.to, not wire.from.  A distributed
// binding without a usable key is rejected by the caller.
//
// If a branch starts at a shared interior node instead of the root, it can
// be written as a separate tree even when it belongs to an existing one.
// Conversely, reusing a key can group unrelated branches.  Finalization
// cannot repair such grouping errors: it checks each group in isolation
// for one zero-indegree node and connectivity ignoring edge direction.
// It neither compares that node with this key nor proves that every node
// is reachable from it along directed edges or that the graph is acyclic.
//
// When changing route ordering or annotations, exercise the writer with
// two branches sharing a root and a third on another root of the same
// driver.  Round-tripping already constructed DB trees does not test this
// partition or the association of logical bindings with their branches.
std::string routeBindingRootKey(const rtl::NetRouteBinding& binding)
{
    std::vector<fpga::Wire>* route = routeBindingRoute(binding);
    if (!route) {
        return {};
    }
    for (const fpga::Wire& wire : *route) {
        const Json::Value annotation = wireAnnotation(wire);
        const Json::Value& nodes = annotation["nodes"];
        if (nodes.empty()) {
            continue;
        }
        const Json::Value& node = nodes[0];
        fpga::Coord coord = node.get("kind", "").asString() == "crossbar_dst_jump"
            ? wire.to : wire.from;
        return std::to_string(coord.x) + "," + std::to_string(coord.y)
            + "|" + routeNodeKey(node);
    }
    return {};
}

db::PnrDbRouteNode routeNodeFromAnnotation(const Json::Value& node, const fpga::Coord& coord, uint32_t id)
{
    db::PnrDbRouteNode out;
    out.id = id;
    out.coord = db::PnrDbCoord{coord.x, coord.y};
    out.kind = node.get("kind", "").asString();
    out.node = node.get("value", -1).asInt();
    out.name = node.get("full_name", node.get("node", "")).asString();
    return out;
}

db::PnrDbEndpoint routeEndpoint(rtl::Inst* inst, const std::string& port)
{
    return db::PnrDbEndpoint{inst ? fullInstName(*inst) : std::string{}, port};
}

db::PnrDbEndpoint physicalRouteSource(rtl::Inst* inst, std::string port)
{
    // Generated source passthroughs are route-tree nodes, not physical net roots.
    // Follow their tile-local input links until reaching the original driver pin.
    for (int depth = 0; inst && depth < 32; ++depth) {
        if (!inst->cell_ref.peer
            || !inst->cell_ref->attributes.contains("scalepnr_passthrough")
            || inst->cell_ref->attributes.at("scalepnr_passthrough") != "source") {
            break;
        }
        rtl::Conn* input = nullptr;
        for (rtl::Conn& conn : inst->conns) {
            if (conn.port_ref.peer && conn.port_ref->type == rtl::Port::PORT_IN) {
                input = &conn;
                break;
            }
        }
        rtl::Conn* driver = input ? input->follow() : nullptr;
        if (!driver || !driver->inst_ref.peer || !driver->port_ref.peer) {
            break;
        }
        inst = driver->inst_ref.peer;
        port = driver->port_ref->makeName();
    }
    return routeEndpoint(inst, port);
}

void appendUniqueEndpoint(std::vector<db::PnrDbEndpoint>& endpoints, const db::PnrDbEndpoint& endpoint)
{
    for (const db::PnrDbEndpoint& current : endpoints) {
        if (current.inst == endpoint.inst && current.port == endpoint.port) {
            return;
        }
    }
    endpoints.push_back(endpoint);
}

uint32_t routeTreeNodeId(db::PnrDbRouteTree& tree,
                         std::unordered_map<std::string, uint32_t>& ids,
                         const Json::Value& node,
                         const fpga::Coord& coord)
{
    std::string key = routeNodeKey(node);
    auto found = ids.find(key);
    if (found != ids.end()) {
        return found->second;
    }

    uint32_t id = static_cast<uint32_t>(tree.nodes.size());
    ids.emplace(std::move(key), id);
    tree.nodes.push_back(routeNodeFromAnnotation(node, coord, id));
    return id;
}

void appendRouteTreeEdge(db::PnrDbRouteTree& tree,
                         std::unordered_set<std::string>& edges,
                         uint32_t from,
                         uint32_t to,
                         const Json::Value& wire_json)
{
    std::string key = std::to_string(from) + ">" + std::to_string(to);
    if (!edges.insert(key).second) {
        return;
    }

    db::PnrDbRouteEdge edge;
    edge.from = from;
    edge.to = to;
    edge.wire = wire_json;
    tree.edges.push_back(std::move(edge));
}

std::pair<uint32_t, uint32_t> appendRoutePathToTree(db::PnrDbRouteTree& tree,
                                                    std::unordered_map<std::string, uint32_t>& node_ids,
                                                    std::unordered_set<std::string>& edge_ids,
                                                    const std::vector<fpga::Wire>& route,
                                                    const std::string& route_name)
{
    bool have_prev = false;
    uint32_t first = std::numeric_limits<uint32_t>::max();
    uint32_t prev = 0;
    for (const fpga::Wire& wire : route) {
        Json::Value wire_json = wireToJson(wire, route_name);
        const Json::Value& nodes = wire_json["annotation"]["nodes"];
        for (const Json::Value& node : nodes) {
            fpga::Coord coord = wire.from;
            if (node.get("kind", "").asString() == "crossbar_dst_jump") {
                coord = wire.to;
            }
            uint32_t current = routeTreeNodeId(tree, node_ids, node, coord);
            if (first == std::numeric_limits<uint32_t>::max()) {
                first = current;
            }
            if (have_prev && prev != current) {
                appendRouteTreeEdge(tree, edge_ids, prev, current, wire_json);
            }
            prev = current;
            have_prev = true;
        }
    }
    return {first, have_prev ? prev : std::numeric_limits<uint32_t>::max()};
}

void finalizePhysicalRouteTree(db::PnrDbRouteTree& tree)
{
    if (tree.nodes.empty()) {
        return;
    }
    std::unordered_map<uint32_t, std::vector<uint32_t>> adjacent;
    std::unordered_map<uint32_t, size_t> indegree;
    for (const db::PnrDbRouteNode& node : tree.nodes) {
        adjacent[node.id];
        indegree[node.id] = 0;
    }
    for (const db::PnrDbRouteEdge& edge : tree.edges) {
        adjacent[edge.from].push_back(edge.to);
        adjacent[edge.to].push_back(edge.from);
        ++indegree[edge.to];
    }

    std::vector<uint32_t> roots;
    for (const auto& [node, count] : indegree) {
        if (count == 0) {
            roots.push_back(node);
        }
    }
    PNR_ASSERT(roots.size() == 1,
        "physical route tree '{}' from '{}.{}' has {} roots for {} branches",
        tree.id, tree.source.inst, tree.source.port, roots.size(), tree.branches.size());

    std::unordered_set<uint32_t> visited;
    std::vector<uint32_t> pending{roots.front()};
    visited.insert(roots.front());
    while (!pending.empty()) {
        uint32_t node = pending.back();
        pending.pop_back();
        for (uint32_t next : adjacent[node]) {
            if (visited.insert(next).second) {
                pending.push_back(next);
            }
        }
    }
    PNR_ASSERT(visited.size() == tree.nodes.size(),
        "physical route tree '{}' from '{}.{}' is disconnected: reached {} of {} nodes",
        tree.id, tree.source.inst, tree.source.port, visited.size(), tree.nodes.size());
    tree.source.node = roots.front();
}

Json::Value routeTreesToJson(rtl::Inst& root)
{
    Json::Value out(Json::arrayValue);
    if (!root.cell_ref.peer || !root.cell_ref->module_ref.peer) {
        return out;
    }

    struct RouteRef
    {
        rtl::Net* net = nullptr;
        uint32_t net_index = 0;
        const rtl::NetRouteBinding* binding = nullptr;
    };
    struct PhysicalNet
    {
        db::PnrDbEndpoint source;
        std::string component;
        std::vector<RouteRef> routes;
    };

    std::vector<PhysicalNet> physical_nets;
    std::unordered_map<std::string, size_t> physical_net_by_source;
    uint32_t net_index = 0;
    for (rtl::Net& net : root.cell_ref->module_ref->nets) {
        for (const rtl::NetRouteBinding& binding : net.routes) {
            PNR_ASSERT(binding.from && !binding.from_port.empty(),
                "routed net '{}' has no physical driver endpoint", net.name);
            db::PnrDbEndpoint source = physicalRouteSource(binding.from, binding.from_port);
            std::string source_key = source.inst + "\n" + source.port;
            std::string component;
            if (net.distributed_source) {
                component = routeBindingRootKey(binding);
                PNR_ASSERT(!component.empty(),
                    "distributed route '{}' has no physical root node", binding.route_name);
                source_key += "\n" + component;
            }
            auto [it, inserted] = physical_net_by_source.emplace(source_key, physical_nets.size());
            if (inserted) {
                PhysicalNet physical_net;
                physical_net.source = source;
                physical_net.component = component;
                physical_nets.push_back(std::move(physical_net));
            }
            physical_nets[it->second].routes.push_back(RouteRef{&net, net_index, &binding});
        }
        ++net_index;
    }

    for (const PhysicalNet& physical_net : physical_nets) {
        db::PnrDbRouteTree tree;
        tree.id = physical_net.source.inst + "/" + physical_net.source.port;
        if (!physical_net.component.empty()) {
            tree.id += "/" + physical_net.component;
        }
        tree.source = physical_net.source;
        std::unordered_map<std::string, uint32_t> node_ids;
        std::unordered_set<std::string> edge_ids;
        for (const RouteRef& route_ref : physical_net.routes) {
            const rtl::NetRouteBinding& binding = *route_ref.binding;
            std::vector<fpga::Wire>* route = routeBindingRoute(binding);
            if (!route || route->empty()) {
                continue;
            }
            PNR_ASSERT(fpga::isRouteComplete(*route),
                "cannot write incomplete physical route '{}' from '{}.{}' to '{}.{}' with {} fragments",
                binding.route_name,
                binding.from ? fullInstName(*binding.from) : std::string{}, binding.from_port,
                binding.to ? fullInstName(*binding.to) : std::string{}, binding.to_port,
                route->size());
            auto add_alias = [&](const std::string& alias) {
                if (!alias.empty() && std::find(tree.aliases.begin(), tree.aliases.end(), alias) == tree.aliases.end()) {
                    tree.aliases.push_back(alias);
                }
            };
            add_alias(route_ref.net->name);
            add_alias(binding.route_name);
            if (tree.net.empty()) {
                tree.net = !binding.route_name.empty() ? binding.route_name : route_ref.net->name;
            }

            db::PnrDbRouteBranch branch;
            branch.logical_net_index = route_ref.net_index;
            branch.owner_route_index = static_cast<uint32_t>(binding.route_index);
            branch.logical_net = route_ref.net->name;
            branch.route_name = binding.route_name;
            branch.owner = binding.owner ? fullInstName(*binding.owner) : std::string{};
            branch.source = routeEndpoint(binding.from, binding.from_port);
            branch.sink = routeEndpoint(binding.to, binding.to_port);
            for (const fpga::Wire& wire : *route) {
                branch.wires.push_back(wireToJson(wire, binding.route_name));
            }

            auto [first, last] = appendRoutePathToTree(tree, node_ids, edge_ids, *route, binding.route_name);
            branch.source.node = first;
            branch.sink.node = last;
            appendUniqueEndpoint(tree.sinks, branch.sink);
            tree.branches.push_back(std::move(branch));
        }

        if (!tree.nodes.empty() || !tree.edges.empty()) {
            finalizePhysicalRouteTree(tree);
            out.append(db::routeTreeToJson(tree));
        }
    }
    return out;
}

fpga::Wire wireFromJson(const Json::Value& value)
{
    fpga::Wire wire;
    std::string type = value.get("type", "crossbar").asString();
    wire.type = type == "fork" ? fpga::Wire::WIRE_FORK : type == "tile_pin" ? fpga::Wire::WIRE_TILE_PIN
        : (type == "route_edge" ? fpga::Wire::WIRE_ROUTE_EDGE : fpga::Wire::WIRE_CROSSBAR);
    wire.from = coordFromJson(value["from"]);
    wire.to = coordFromJson(value["to"]);
    wire.local = value.get("local", -1).asInt();
    wire.pos = value.get("pos", -1).asInt();
    wire.jump = value.get("jump", -1).asInt();
    wire.route_jump = value.get("route_jump", -1).asInt();
    wire.dst = value.get("dst", -1).asInt();
    wire.joint = value.get("joint", -1).asInt();
    wire.joint2 = value.get("joint2", -1).asInt();
    wire.from_node_type = value.get("from_node_type", -1).asInt();
    wire.from_node = value.get("from_node", -1).asInt();
    wire.to_node_type = value.get("to_node_type", -1).asInt();
    wire.to_node = value.get("to_node", -1).asInt();
    wire.setEndpoint({
        .resource = value.isMember("resource") ? coordFromJson(value["resource"])
                                              : fpga::Coord{},
        .resource_node = value.get("resource_node", -1).asInt(),
        .pin_dir = value.get("pin_dir", -1).asInt(),
        .cell_type = value.get("cell_type", "").asString(),
        .port = value.get("port", "").asString(),
    });
    wire.from_wire_name = value.get("from_wire", "").asString();
    wire.src_wire_name = value.get("src_wire", "").asString();
    wire.dst_wire_name = value.get("dst_wire", "").asString();
    wire.shared = value.get("shared", false).asBool();
    wire.owns_dst = value.get("owns_dst", true).asBool();
    wire.owns_anchor = value.get("owns_anchor", false).asBool();
    return wire;
}
// Restore the original step type including non-owning fork references.
// Called by Tech::readDesignState().

void resetDeviceState(fpga::Device& device)
{
    for (auto& tile_ref : device.tile_grid) {
        tile_ref.cb = {};
        tile_ref.cb.type = tile_ref.cb_type;
        tile_ref.pin_state = {};
        tile_ref.clearRoutedNets();
    }
}

void clearInstState(rtl::Inst& inst)
{
    inst.tile.clear();
    inst.coord = fpga::Coord{};
    inst.pos = -1;
    inst.wires.clear();
    inst.unbound_route_names.clear();
    for (auto& sub_inst : inst.insts) {
        clearInstState(sub_inst);
    }
}

void markBit(NodeMask& bits, int index)
{
    if (index >= 0 && index < CB_MAX_NODES) {
        bits |= NodeMask{0,1} << index;
    }
}

void markJump(fpga::CBNodeState& state, int index)
{
    if (index >= 0 && index < CB_MAX_NODES) {
        state.nodes = state.nodes | (NodeMask{0,1} << index);
    }
}

void restoreWireState(const fpga::Wire& wire)
{
    if (wire.shared || wire.type == fpga::Wire::WIRE_FORK) {
        return;
    }
    fpga::Device& device = fpga::Device::current();
    fpga::Tile* from = device.getTile(wire.from.x, wire.from.y);
    fpga::Tile* to = device.getTile(wire.to.x, wire.to.y);

    if (wire.type == fpga::Wire::WIRE_TILE_PIN) {
        if (from && (wire.endpoint().pin_dir < 0 || wire.endpoint().pin_dir == fpga::TILE_PIN_INPUT)) {
            markBit(from->pin_state.leased_nodes, wire.local);
            markBit(from->cb.local_busy.nodes, wire.local);
        }
        return;
    }

    if (wire.type == fpga::Wire::WIRE_ROUTE_EDGE) {
        if (!to || wire.to_node < 0) {
            return;
        }
        switch (wire.to_node_type) {
        case fpga::CB_NODE_LOCAL: markBit(to->cb.local_busy.nodes, wire.to_node); break;
        case fpga::CB_NODE_JOINT: markJump(to->cb.joint_busy, wire.to_node); break;
        case fpga::CB_NODE_SRC: markJump(to->cb.src_busy, wire.to_node); break;
        case fpga::CB_NODE_DST: markJump(to->cb.dst_busy, wire.to_node); break;
        default: break;
        }
        return;
    }

    if (from) {
        markBit(from->cb.local_busy.nodes, wire.local);
        if (wire.owns_dst) {
            markJump(from->cb.dst_busy, wire.local);
        }
        markJump(from->cb.src_busy, wire.jump);
        markJump(from->cb.joint_busy, wire.joint);
        markJump(from->cb.joint_busy, wire.joint2);
    }
    if (to && wire.owns_anchor && (wire.dst >= 0 || wire.jump >= 0)) {
        markJump(to->cb.dst_busy, wire.dst >= 0 ? wire.dst : wire.jump);
    }
}
// Restore each physical lease once, skipping references to an existing node.
// Called by Tech::readDesignState().

}

CombDelays Tech::comb_delays;
std::multimap<std::string,std::string> Tech::clocked_ports;
std::multimap<std::string,std::string> Tech::buffers_ports;

Tech& Tech::current()
{
    static bool inited = false;
    static Tech tech;
    if (!inited) {
        tech.init();
        inited = true;
    }
    return tech;
}

void Tech::recursivePrintTimingReport(clk::TimingPath& path, unsigned limit, int level)
{
    std::vector<clk::TimingPath*> paths;
    paths.reserve(path.sub_paths.size());
    for (auto& sub_path : path.sub_paths) {
        if (!sub_path.data_output && !sub_path.precalculated) {
            continue;
        }
        paths.push_back(&sub_path);
    }

    sort(paths.begin(), paths.end(), [](clk::TimingPath* a, clk::TimingPath* b) { return a->max_setup_time > b->max_setup_time; });

    unsigned cnt = 0;
    for (auto& sub_path : paths) {
        if (++cnt == limit) {
            break;
        }

        if (path.sub_paths.size() > 1) {
            std::print("\n");
            for (int i=0; i < level + 1; ++i) {
                std::print("  ");
            }
        }

        if (sub_path->precalculated) {
            if (sub_path->precalculated->max_length < (int)limit) {
                std::print("*<- '{}'({})::: {:.3f}/{:.3f} ns, fanout: {}, fanin: {}", sub_path->precalculated->data_output->inst_ref->makeName(),
                    sub_path->precalculated->data_output->inst_ref->cell_ref->type, sub_path->precalculated->max_setup_time, sub_path->precalculated->min_setup_time,
                    (static_cast<Referable<rtl::Conn>*>(sub_path->precalculated->data_output))->getPeers().size(), sub_path->precalculated->sub_paths.size());
                if (sub_path->precalculated->sub_paths.size() > 1) {
                    std::print(" :");
                }
                recursivePrintTimingReport(*sub_path->precalculated, limit, level + 1);
            }
            else {
                std::print(" <- '{}'({}) ...(depth {}/{} is hidden)::: {:.3f}/{:.3f} ns, fanout: {}, fanin: {}", sub_path->precalculated->data_output->inst_ref->makeName(),
                    sub_path->precalculated->data_output->inst_ref->cell_ref->type, sub_path->precalculated->max_length, sub_path->precalculated->min_length,
                    sub_path->precalculated->max_setup_time, sub_path->precalculated->min_setup_time, (static_cast<Referable<rtl::Conn>*>(sub_path->precalculated->data_output))->getPeers().size(),
                    sub_path->precalculated->sub_paths.size());
            }
        }
        else {
            std::print(" <- '{}'({})::: {:.3f}/{:.3f} ns, fanout: {}, fanin: {}", sub_path->data_output->inst_ref->makeName(), sub_path->data_output->inst_ref->cell_ref->type,
                sub_path->max_setup_time, sub_path->min_setup_time, (static_cast<Referable<rtl::Conn>*>(sub_path->data_output))->getPeers().size(), sub_path->sub_paths.size());
            if (sub_path->sub_paths.size() > 1) {
                std::print(" :");
            }
            recursivePrintTimingReport(*sub_path, limit, level + 1);
        }
    }
    if (paths.size() > limit) {
        std::print("\n");
        for (int i=0; i < level + 1; ++i) {
            std::print("  ");  //??
        }
        std::print(" ...");
    }
}

void Tech::prepareTimingLists()
{
    timings.makeTimingsList(design, clocks);
}

void Tech::estimateTimings(unsigned limit_paths, unsigned limit_rows)
{
    timings.calculateTimings();
    for (auto& conns : timings.clocked_inputs) {
        std::print("\nclock: {}", conns.first->name);

        std::vector<clk::Timings::TimingInfo*> infos;
        infos.reserve(conns.second.size());
        for (auto& info : conns.second) {
            if (!info.path.data_output) {
                continue;
            }
            infos.push_back(&info);
        }

        sort(infos.begin(), infos.end(), [](clk::Timings::TimingInfo* a, clk::Timings::TimingInfo* b) { return a->path.max_setup_time > b->path.max_setup_time; });

        unsigned cnt = 0;
        for (auto& info : infos) {
            if (++cnt == limit_paths) {
                break;
            }
            std::print("\nconn: '{}' ('{}')::: {:.3f}/{:.3f}ns, length: {}/{}", info->data_in->makeName(), info->data_in->inst_ref->cell_ref->type,
                info->path.max_setup_time, info->path.min_setup_time, info->path.max_length, info->path.min_length);
            recursivePrintTimingReport(info->path, limit_rows);
        }
        if (infos.size() > limit_paths) {
            std::print("\n...");
        }
    }
}

void Tech::openDesign()
{
    std::print("\nOpening design...");
    estimate.clocks = &clocks;
    estimate.estimateDesign(design);
    estimate.printBunches();
}

void Tech::outlineDesign()
{
    outline.placeIOBs(estimate.data_outs, assignments);
    outline.placeInstIOBs(design.top, assignments);
    outline.optimizeOutline(estimate.data_outs);
    if (placement_stage_completed) placement_stage_completed("outline");
}

void Tech::placeDesign(bool outline_first)
{
    std::print("\nPlacing design...");
    // Opt-in diagnostics for the normal Tcl/example flow, using the same
    // placement renderer as the puzzle tests. The directory must exist.
    const char* png_prefix = std::getenv("SCALEPNR_PLACE_PNG_PREFIX");
    const bool render_stages = png_prefix && *png_prefix;
    auto previous_snapshot = outline.debug_snapshot;
    std::vector<rtl::Inst*> image_cells;
    if (render_stages) {
        collectInsts(design.top, image_cells);
        place.write_debug_images = true;
        place.movement_png_prefix = png_prefix;
        place.movement_snapshot_cells = image_cells;
        place.movement_snapshots.clear();
        place.fpga_width = fpga::Device::current().size_width;
        place.fpga_height = fpga::Device::current().size_height;
        place.aspect_x = float(place.fpga_width)/pnr::PlaceDesign::mesh_width;
        place.aspect_y = float(place.fpga_height)/pnr::PlaceDesign::mesh_height;
        outline.debug_snapshot = [&, frame = 0](const std::string& label) mutable {
            if (previous_snapshot) previous_snapshot(label);
            std::unordered_map<rtl::Inst*, std::pair<double, double>> positions;
            for (rtl::Inst* inst : image_cells) {
                if (inst->tile.peer) {
                    positions[inst] = {inst->coord.x, inst->coord.y};
                } else if (inst->bunch_ref.peer &&
                           (label.starts_with("outline_bunch") ||
                            inst->outline.x < 0 || inst->outline.y < 0)) {
                    positions[inst] = {inst->bunch_ref->x*place.aspect_x,
                                       inst->bunch_ref->y*place.aspect_y};
                } else {
                    positions[inst] = {inst->outline.x*place.aspect_x,
                                       inst->outline.y*place.aspect_y};
                }
            }
            place.drawPlacementSnapshot(image_cells, place.movementPngFilename(
                std::format("{:03d}_{}", frame++, label)), nullptr, 1.0,
                &positions);
        };
    }
    auto draw_stage = [&](const std::string& label) {
        if (render_stages) {
            place.drawPlacementSnapshot(image_cells,
                                         place.movementPngFilename(label));
        }
    };
    if (outline_first) outlineDesign();
    outline.debug_snapshot = std::move(previous_snapshot);
    std::unordered_map<pnr::RegBunch*, pnr::RegBunch*> shared_reservations;
    place.placeDesign(estimate.data_outs, outline_first ? nullptr : &shared_reservations);
    if (placement_stage_completed) placement_stage_completed("packing");
    sorting.run(timings);
    if (placement_stage_completed) placement_stage_completed("sorting");
    draw_stage("140_sorted");
    const auto swapped = swapping.run(timings, shared_reservations);
    if (placement_stage_completed) placement_stage_completed("swapping");
    // A bunch exchange can open a local repair that Sorting could not make
    // before the exchange. Finish that repair before Pnr freezes this run.
    // Reuse Sorting's legal cascades and non-regressing affected-path guard.
    if (swapped.accepted_swaps && swapped.actionable_violations_after) {
        std::print("\nPLACE_POST_SWAP_SORTING accepted_swaps={} remaining_violations={} before_wns_ns={:.6f}\n",
            swapped.accepted_swaps, swapped.actionable_violations_after,
            swapped.after.worst_slack_ns);
        sorting.run(timings);
        if (placement_stage_completed) placement_stage_completed("post_swap_sorting");
    }
    draw_stage("160_swapped_final");
    DesignStateCounts counts = countDesignState(design.top);
    std::print("\nPLACE_STATE insts={} placed={} routes={} fragments={}",
        counts.insts, counts.placed, counts.routes, counts.route_fragments);
}
// Runs the placement stages on the whole design or the cells admitted by PnR.
// Called by place_design, Pnr::run(), and placement fixtures.

void Tech::routeDesign()
{
    std::print("\nRouting design...");
    route.routeDesign(estimate.data_outs);
    DesignStateCounts counts = countDesignState(design.top);
    std::print("\nROUTE_STATE insts={} placed={} routes={} fragments={}",
        counts.insts, counts.placed, counts.routes, counts.route_fragments);
}

bool Tech::routeClocks()
{
    pnr::RouteClocks clock_router(*this, fpga::Device::current());
    return clock_router.routeDesign(clocks);
}

void Tech::printDesign(std::string& inst_name, int limit)
{
    rtl::PrintDesign printer;
    printer.tech = this;
    printer.limit = limit;

    if (inst_name == "*") {
        for (auto& out : estimate.data_outs) {
            printer.print(out.reg);
        }
    }
    else {
        std::vector<rtl::Inst*> insts;
        std::vector<rtl::instFilter> filters;
        filters.emplace_back(rtl::instFilter{});
        filters.back().blackbox = true;
        filters.back().regexp = true;
        filters.back().name = inst_name;

        rtl::getInsts(&insts, filters, &design.top);
        for (auto& inst : insts) {
            printer.print(inst);
            break;
        }
    }
}

void Tech::loadDesign(const std::string& filename, const std::string& top_module)
{
    std::print("\nLoading design from '{}' ('{}')...", filename, top_module);
    rtl::Design& rtl = Tech::current().design;
    RtlFormat rtl_format;
    rtl_format.loadFromJson(filename, &rtl);
    rtl.build(top_module);
    rtl.printReport();
}

void Tech::writeDesignState(const std::string& filename)
{
    Json::Value root(Json::objectValue);
    root["format"] = "scalepnr-design-state";
    root["version"] = 2;

    Json::Value insts(Json::arrayValue);
    std::vector<rtl::Inst*> all_insts;
    collectInsts(design.top, all_insts);
    DesignStateCounts counts;
    counts.insts = all_insts.size();
    for (rtl::Inst* inst : all_insts) {
        Json::Value inst_json(Json::objectValue);
        inst_json["name"] = fullInstName(*inst);
        inst_json["cell"] = inst->cell_ref.peer ? inst->cell_ref->name : "";
        inst_json["type"] = inst->cell_ref.peer ? inst->cell_ref->type : "";
        if (inst->cell_ref.peer) {
            inst_json["params"] = stringMapToJson(inst->cell_ref->parameters);
            inst_json["attrs"] = stringMapToJson(inst->cell_ref->attributes);
        }
        inst_json["pos"] = inst->pos;
        inst_json["placed"] = inst->tile.peer != nullptr;
        if (inst->tile.peer) {
            ++counts.placed;
        }
        Json::Value connections(Json::arrayValue);
        for (auto& conn_ref : inst->conns) {
            rtl::Conn& conn = conn_ref;
            if (conn.port_ref.peer && conn.port_ref->type == rtl::Port::PORT_IN) {
                connections.append(connectionToJson(conn));
            }
        }
        inst_json["connections"] = connections;
        if (inst->tile.peer) {
            inst_json["coord"] = coordToJson(inst->tile->coord);
            inst_json["tile_name"] = coordToJson(inst->tile->name);
            inst_json["tile_type"] = inst->tile->tile_type ? inst->tile->tile_type->name : "";
            inst_json["cb_type"] = inst->tile->cb_type ? inst->tile->cb_type->name : "";
            Json::Value annotation(Json::objectValue);
            annotation["cb_tile"] = cbTileName(&*inst->tile);
            annotation["resource_tile"] = resourceTileName(&*inst->tile);
            annotation["grid_coord"] = coordToJson(inst->tile->coord);
            annotation["vendor_coord"] = coordToJson(inst->tile->name);
            annotation["pos"] = inst->pos;
            if (inst->tile->tile_type) {
                const fpga::SiteModel* site = inst->tile->tile_type->siteForPlacedPos(inst->pos);
                if (site) {
                    Json::Value site_json(Json::objectValue);
                    auto site_it = std::find_if(inst->tile->tile_type->sites.begin(),
                        inst->tile->tile_type->sites.end(),
                        [&](const fpga::SiteModel& candidate) { return &candidate == site; });
                    site_json["index"] = site_it == inst->tile->tile_type->sites.end()
                        ? -1 : static_cast<int>(site_it - inst->tile->tile_type->sites.begin());
                    site_json["name"] = site->name;
                    site_json["type"] = site->type;
                    site_json["pos"] = site->pos;
                    annotation["site"] = site_json;
                }
            }
            Json::Value element = elementPlacementAnnotation(*inst);
            if (!element.empty()) {
                annotation["element"] = element;
            }
            annotation["connections"] = connections;
            inst_json["annotation"] = annotation;
        }

        for (const auto& route : inst->wires) {
            ++counts.routes;
            counts.route_fragments += route.size();
        }
        insts.append(inst_json);
    }
    root["insts"] = insts;

    Json::Value nets(Json::arrayValue);
    if (design.top.cell_ref.peer && design.top.cell_ref->module_ref.peer) {
        for (const auto& net : design.top.cell_ref->module_ref->nets) {
            if (!net.void_net && net.void_designators.empty()
                && !net.route_protected && !net.distributed_source) {
                continue;
            }
            Json::Value net_json(Json::objectValue);
            net_json["name"] = net.name;
            net_json["void"] = net.void_net;
            net_json["route_protected"] = net.route_protected;
            net_json["distributed_source"] = net.distributed_source;
            net_json["distributed_one"] = net.distributed_one;
            Json::Value designators(Json::arrayValue);
            for (int designator : net.designators) {
                designators.append(designator);
            }
            net_json["designators"] = designators;
            Json::Value void_designators(Json::arrayValue);
            for (int designator : net.void_designators) {
                void_designators.append(designator);
            }
            net_json["void_designators"] = void_designators;
            nets.append(net_json);
        }
    }
    root["nets"] = nets;
    root["route_trees"] = routeTreesToJson(design.top);
    root["io_assignments"] = ioAssignmentsToJson(io_properties);
    std::print("\nWRITE_STATE file='{}' insts={} placed={} routes={} fragments={}",
        filename, counts.insts, counts.placed, counts.routes, counts.route_fragments);

    errno = 0;
    std::ofstream out(filename);
    PNR_ASSERT(out, "cant open '{}' for writing design state: errno={} ({}) fail={} bad={}",
        filename, errno, std::strerror(errno), out.fail(), out.bad());
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    writer->write(root, &out);
}

// Restore placed instances, routing paths, and ownership from a design state.
// Used by the Tcl design-state read command.
void Tech::readDesignState(const std::string& filename)
{
    std::ifstream in(filename);
    PNR_ASSERT(in, "cant open '{}' for reading design state", filename);

    Json::Value root;
    Json::Reader reader;
    PNR_ASSERT(reader.parse(in, root), "cant parse design state '{}'", filename);
    PNR_ASSERT(root.get("format", "").asString() == "scalepnr-design-state", "unknown design state format in '{}'", filename);

    fpga::Device& device = fpga::Device::current();
    clearInstState(design.top);
    resetDeviceState(device);
    assignments.clear();
    io_properties.clear();

    std::vector<rtl::Inst*> all_insts;
    collectInsts(design.top, all_insts);
    std::unordered_map<std::string, rtl::Inst*> inst_by_name;
    inst_by_name.reserve(all_insts.size());
    for (rtl::Inst* inst : all_insts) {
        PNR_ASSERT(inst, "null instance while indexing design state");
        std::string name = fullInstName(*inst);
        bool inserted = inst_by_name.emplace(name, inst).second;
        PNR_ASSERT(inserted, "duplicate full instance name '{}' while reading design state",
            name);
    }
    auto lookup_inst = [&](const std::string& name) -> rtl::Inst* {
        auto found = inst_by_name.find(name);
        return found == inst_by_name.end() ? nullptr : found->second;
    };

    if (design.top.cell_ref.peer && design.top.cell_ref->module_ref.peer) {
        for (auto& net : design.top.cell_ref->module_ref->nets) {
            net.clearVoidDesignators();
            net.route_protected = false;
            net.distributed_source = false;
            net.distributed_one = true;
            net.clearRouteBindings();
            net.src_port.clear();
            net.dst_port.clear();
        }
        for (const auto& net_json : root["nets"]) {
            if (!net_json.get("void", false).asBool()
                && net_json["void_designators"].empty()
                && !net_json.get("route_protected", false).asBool()
                && !net_json.get("distributed_source", false).asBool()) {
                continue;
            }
            for (auto& net : design.top.cell_ref->module_ref->nets) {
                bool matched = net.name == net_json.get("name", "").asString();
                if (!matched) {
                    for (int net_designator : net.designators) {
                        for (const auto& designator_json : net_json["designators"]) {
                            if (net_designator == designator_json.asInt()) {
                                matched = true;
                                break;
                            }
                        }
                        if (matched) {
                            break;
                        }
                    }
                }
                if (matched) {
                    net.route_protected = net_json.get(
                        "route_protected", false).asBool();
                    net.distributed_source = net_json.get(
                        "distributed_source", false).asBool();
                    net.distributed_one = net_json.get(
                        "distributed_one", true).asBool();
                    if (!net_json["void_designators"].empty()) {
                        for (const auto& designator_json : net_json["void_designators"]) {
                            int designator = designator_json.asInt();
                            if (std::find(net.designators.begin(), net.designators.end(), designator)
                                != net.designators.end()) {
                                net.markDesignatorVoid(designator);
                            }
                        }
                    }
                    else if (net_json.get("void", false).asBool()) {
                        for (int designator : net.designators) {
                            net.markDesignatorVoid(designator);
                        }
                    }
                }
            }
        }
    }

    for (const auto& io_json : root["io_assignments"]) {
        std::string port = io_json.get("port", "").asString();
        if (port.empty() || !io_json.isMember("properties")) {
            continue;
        }
        for (const auto& prop : io_json["properties"].getMemberNames()) {
            std::string value = io_json["properties"][prop].asString();
            io_properties[port][prop] = value;
            if (prop == "PACKAGE_PIN") {
                assignments[port] = value;
            }
        }
    }

    for (const auto& inst_json : root["insts"]) {
        std::string name = inst_json["name"].asString();
        rtl::Inst* inst = lookup_inst(name);
        PNR_ASSERT(inst, "design state references unknown inst '{}'", name);

        inst->pos = inst_json.get("pos", -1).asInt();
        if (inst_json.get("placed", false).asBool()) {
            fpga::Coord coord = coordFromJson(inst_json["coord"]);
            fpga::Tile* tile = device.getTile(coord.x, coord.y);
            PNR_ASSERT(tile, "design state references tile out of range ({},{}) for '{}'", coord.x, coord.y, name);
            inst->tile.set(static_cast<Referable<fpga::Tile>*>(tile));
            inst->coord = coord;
        }

        if (root.get("version", 1).asInt() < 2) {
            for (const auto& route_json : inst_json["routes"]) {
                std::vector<fpga::Wire> route;
                for (const auto& wire_json : route_json) {
                    fpga::Wire wire = wireFromJson(wire_json);
                    restoreWireState(wire);
                    route.push_back(std::move(wire));
                }
                if (!route.empty())
                {
                    auto route_name = route_json[0].get("net", "").asString();
                    pnr::warnLongRoute(route_name, route);
                    if (!route_name.empty())
                        inst->unbound_route_names.emplace_back(
                            inst->wires.size(), std::move(route_name));
                }

                inst->wires.push_back(std::move(route));
            }
        }
    }

    if (root.get("version", 1).asInt() >= 2 && design.top.cell_ref.peer && design.top.cell_ref->module_ref.peer) {
        auto& nets = design.top.cell_ref->module_ref->nets;
        for (const Json::Value& tree_json : root["route_trees"]) {
            db::PnrDbRouteTree tree = db::routeTreeFromJson(tree_json);
            rtl::Inst* physical_source = lookup_inst(tree.source.inst);
            PNR_ASSERT(physical_source, "design state route tree '{}' references unknown source inst '{}'",
                tree.id, tree.source.inst);
            for (const db::PnrDbRouteBranch& branch : tree.branches) {
                rtl::Net* net = nullptr;
                if (branch.logical_net_index < nets.size()) {
                    net = &nets[branch.logical_net_index];
                    PNR_ASSERT(branch.logical_net.empty() || net->name == branch.logical_net,
                        "design state route tree '{}' net index {} names '{}' instead of '{}'",
                        tree.id, branch.logical_net_index, net->name, branch.logical_net);
                }
                if (!net) {
                    for (rtl::Net& candidate : nets) {
                        if (candidate.name == branch.logical_net) {
                            net = &candidate;
                            break;
                        }
                    }
                }
                PNR_ASSERT(net, "design state route tree '{}' references unknown logical net '{}'",
                    tree.id, branch.logical_net);

                rtl::Inst* sink = lookup_inst(branch.sink.inst);
                rtl::Inst* owner = lookup_inst(branch.owner);
                rtl::Inst* source = branch.source.inst.empty()
                    ? physical_source : lookup_inst(branch.source.inst);
                PNR_ASSERT(source, "design state route tree '{}' references unknown branch source inst '{}'",
                    tree.id, branch.source.inst);
                PNR_ASSERT(sink, "design state route tree '{}' references unknown sink inst '{}'",
                    tree.id, branch.sink.inst);
                if (!owner) {
                    owner = sink;
                }

                std::vector<fpga::Wire> route;
                route.reserve(branch.wires.size());
                for (const Json::Value& wire_json : branch.wires) {
                    fpga::Wire wire = wireFromJson(wire_json);
                    restoreWireState(wire);
                    route.push_back(std::move(wire));
                }
                size_t route_index = branch.owner_route_index;
                PNR_ASSERT(route_index != std::numeric_limits<uint32_t>::max(),
                    "design state route tree '{}' branch has no owner route index", tree.id);
                if (owner->wires.size() <= route_index) {
                    owner->wires.resize(route_index + 1);
                }
                PNR_ASSERT(owner->wires[route_index].empty(),
                    "design state route tree '{}' duplicates owner '{}' route index {}",
                    tree.id, branch.owner, route_index);
                owner->wires[route_index] = std::move(route);
                size_t binding_index = fpga::attachNetRoute(
                    *net, *owner, route_index, source, sink,
                    branch.source.port.empty() ? tree.source.port
                                               : branch.source.port,
                    branch.sink.port, branch.route_name);
                fpga::registerNetRouteTiles(*net, owner->wires[route_index],
                                            binding_index);
            }
        }
    }
}

//void Tech::printDesign(std::string& inst_name, int limit)
//{
//}

void Tech::init()
{
//    design.tech = this;
    clocks.tech = this;
    timings.tech = this;
    estimate.tech = this;
    outline.tech = this;
    place.tech = this;
    sorting.tech = this;
    swapping.tech = this;
    route.tech = this;
    route.fpga = &fpga::Device::current();

    comb_delays = {{  // this is just for RTL timing estimation testing
        {"INV", {1, {0.05,0.05}}},
        {"LUT2", {2, {0.08,0.08}}},
        {"LUT3", {3, {0.1,0.1,0.1}}},
        {"LUT4", {4, {0.1,0.1,0.1,0.1}}},
        {"LUT5", {5, {0.1,0.1,0.1,0.1,0.1}}},
        {"LUT6", {6, {0.1,0.1,0.1,0.1,0.1,0.1}}},
        {"LUT6_2", {6, {0.1,0.1,0.1,0.1,0.1,0.1, 0.1,0.1,0.1,0.1,0.1,0.1}}},
        {"MUXF7", {3, {0.02,0.02,0.02}}},
        {"MUXF8", {3, {0.02,0.02,0.02}}},
        {"CARRY4", {10, {0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02, 0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02, 0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02, 0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,
                         0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02, 0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02, 0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02, 0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,0.02,}}}
    }};

    clocked_ports = {  // yosys RTL ports
    {"FD", "C"},
    {"FDCE", "C"},
    {"FDCE_1", "C"},
    {"FDPE", "C"},
    {"FDPE_1", "C"},
    {"FDRE", "C"},
    {"FDRE_1", "C"},
    {"FDSE", "C"},
    {"FDSE_1", "C"},
    {"FDRSE", "C"},
    {"FDRSE_1", "C"},
    {"FDDRCPE", "C0"},
    {"FDDRCPE", "C1"},
    {"FDDRRSE", "C0"},
    {"FDDRRSE", "C1"},
    {"SRL16E", "CLK"},
    {"SRLC16", "CLK"},
    {"SRLC16E", "CLK"},
    {"SRL32E", "CLK"},
    {"RAM128X1D", "WCLK"},
    {"RAM128X1S", "WCLK"},
    {"RAM128X1S_1", "WCLK"},
    {"RAM16X1D", "WCLK"},
    {"RAM16X1D_1", "WCLK"},
    {"RAM16X1S", "WCLK"},
    {"RAM16X1S_1", "WCLK"},
    {"RAM16X2S", "WCLK"},
    {"RAM16X4S", "WCLK"},
    {"RAM16X8S", "WCLK"},
    {"RAM256X1D", "WCLK"},
    {"RAM256X1S", "WCLK"},
    {"RAM32M", "WCLK"},
    {"RAM32M16", "WCLK"},
    {"RAM32X16DR8", "WCLK"},
    {"RAM32X1D", "WCLK"},
    {"RAM32X1D_1", "WCLK"},
    {"RAM32X1S", "WCLK"},
    {"RAM32X1S_1", "WCLK"},
    {"RAM32X2S", "WCLK"},
    {"RAM32X4S", "WCLK"},
    {"RAM32X8S", "WCLK"},
    {"RAM512X1S", "WCLK"},
    {"RAM64M", "WCLK"},
    {"RAM64M8", "WCLK"},
    {"RAM64X1D", "WCLK"},
    {"RAM64X1D_1", "WCLK"},
    {"RAM64X1S", "WCLK"},
    {"RAM64X1S_1", "WCLK"},
    {"RAM64X2S", "WCLK"},
    {"RAM64X8SW", "WCLK"},
    {"RAMB16", "CLKA"},
    {"RAMB16", "CLKB"},
    {"RAMB16BWER", "CLKA"},
    {"RAMB16BWER", "CLKB"},
    {"RAMB16BWE_S18", "CLK"},
    {"RAMB16BWE_S18_S18", "CLKA"},
    {"RAMB16BWE_S18_S18", "CLKB"},
    {"RAMB16BWE_S18_S9", "CLKA"},
    {"RAMB16BWE_S18_S9", "CLKB"},
    {"RAMB16BWE_S36", "CLK"},
    {"RAMB16BWE_S36_S18", "CLKA"},
    {"RAMB16BWE_S36_S18", "CLKB"},
    {"RAMB16BWE_S36_S36", "CLKA"},
    {"RAMB16BWE_S36_S36", "CLKB"},
    {"RAMB16BWE_S36_S9", "CLKA"},
    {"RAMB16BWE_S36_S9", "CLKB"},
    {"RAMB16_S1", "CLK"},
    {"RAMB16_S18", "CLK"},
    {"RAMB16_S18_S18", "CLKA"},
    {"RAMB16_S18_S18", "CLKB"},
    {"RAMB16_S18_S36", "CLKA"},
    {"RAMB16_S18_S36", "CLKB"},
    {"RAMB16_S1_S1", "CLKA"},
    {"RAMB16_S1_S1", "CLKB"},
    {"RAMB16_S1_S18", "CLKA"},
    {"RAMB16_S1_S18", "CLKB"},
    {"RAMB16_S1_S2", "CLKA"},
    {"RAMB16_S1_S2", "CLKB"},
    {"RAMB16_S1_S36", "CLKA"},
    {"RAMB16_S1_S36", "CLKB"},
    {"RAMB16_S1_S4", "CLKA"},
    {"RAMB16_S1_S4", "CLKB"},
    {"RAMB16_S1_S9", "CLKA"},
    {"RAMB16_S1_S9", "CLKB"},
    {"RAMB16_S2", "CLK"},
    {"RAMB16_S2_S18", "CLKA"},
    {"RAMB16_S2_S18", "CLKB"},
    {"RAMB16_S2_S2", "CLKA"},
    {"RAMB16_S2_S2", "CLKB"},
    {"RAMB16_S2_S36", "CLKA"},
    {"RAMB16_S2_S36", "CLKB"},
    {"RAMB16_S2_S4", "CLKA"},
    {"RAMB16_S2_S4", "CLKB"},
    {"RAMB16_S2_S9", "CLKA"},
    {"RAMB16_S2_S9", "CLKB"},
    {"RAMB16_S36", "CLK"},
    {"RAMB16_S36_S36", "CLKA"},
    {"RAMB16_S36_S36", "CLKB"},
    {"RAMB16_S4", "CLK"},
    {"RAMB16_S4_S18", "CLKA"},
    {"RAMB16_S4_S18", "CLKB"},
    {"RAMB16_S4_S36", "CLKA"},
    {"RAMB16_S4_S36", "CLKB"},
    {"RAMB16_S4_S4", "CLKA"},
    {"RAMB16_S4_S4", "CLKB"},
    {"RAMB16_S4_S9", "CLKA"},
    {"RAMB16_S4_S9", "CLKB"},
    {"RAMB16_S9", "CLK"},
    {"RAMB16_S9_S18", "CLKA"},
    {"RAMB16_S9_S18", "CLKB"},
    {"RAMB16_S9_S36", "CLKA"},
    {"RAMB16_S9_S36", "CLKB"},
    {"RAMB16_S9_S9", "CLKA"},
    {"RAMB16_S9_S9", "CLKB"},
    {"RAMB18", "CLKA"},
    {"RAMB18", "CLKB"},
    {"RAMB18E1", "CLKARDCLK"},
    {"RAMB18E1", "CLKAWRCLK"},
    {"RAMB18E2", "CLKARDCLK"},
    {"RAMB18E2", "CLKAWRCLK"},
    {"RAMB18SDP", "RDCLK"},
    {"RAMB18SDP", "WRCLK"},
    {"RAMB32_S64_ECC", "RDCLK"},
    {"RAMB32_S64_ECC", "WRCLK"},
    {"RAMB36", "CLKA"},
    {"RAMB36", "CLKB"},
    {"RAMB36E1", "CLKARDCLK"},
    {"RAMB36E1", "CLKAWRCLK"},
    {"RAMB36E2", "CLKARDCLK"},
    {"RAMB36E2", "CLKAWRCLK"},
    {"RAMB36SDP", "RDCLK"},
    {"RAMB36SDP", "WRCLK"},
    {"RAMB4_S1", "CLK"},
    {"RAMB4_S16", "CLK"},
    {"RAMB4_S16_S16", "CLKA"},
    {"RAMB4_S16_S16", "CLKB"},
    {"RAMB4_S1_S1", "CLKA"},
    {"RAMB4_S1_S1", "CLKB"},
    {"RAMB4_S1_S16", "CLKA"},
    {"RAMB4_S1_S16", "CLKB"},
    {"RAMB4_S1_S2", "CLKA"},
    {"RAMB4_S1_S2", "CLKB"},
    {"RAMB4_S1_S4", "CLKA"},
    {"RAMB4_S1_S4", "CLKB"},
    {"RAMB4_S1_S8", "CLKA"},
    {"RAMB4_S1_S8", "CLKB"},
    {"RAMB4_S2", "CLK"},
    {"RAMB4_S2_S16", "CLKA"},
    {"RAMB4_S2_S16", "CLKB"},
    {"RAMB4_S2_S2", "CLKA"},
    {"RAMB4_S2_S2", "CLKB"},
    {"RAMB4_S2_S4", "CLKA"},
    {"RAMB4_S2_S4", "CLKB"},
    {"RAMB4_S2_S8", "CLKA"},
    {"RAMB4_S2_S8", "CLKB"},
    {"RAMB4_S4", "CLK"},
    {"RAMB4_S4_S16", "CLKA"},
    {"RAMB4_S4_S16", "CLKB"},
    {"RAMB4_S4_S4", "CLKA"},
    {"RAMB4_S4_S4", "CLKB"},
    {"RAMB4_S4_S8", "CLKA"},
    {"RAMB4_S4_S8", "CLKB"},
    {"RAMB4_S8", "CLK"},
    {"RAMB4_S8_S16", "CLKA"},
    {"RAMB4_S8_S16", "CLKB"},
    {"RAMB4_S8_S8", "CLKA"},
    {"RAMB4_S8_S8", "CLKB"},
    {"RAMB8BWER", "CLKARDCLK"},
    {"RAMB8BWER", "CLKAWRCLK"},
    };

    buffers_ports = {
    {"BUFG", "O"},
    {"IBUF", "O"},
    {"OBUF", "O"},
    };

}

void technology::readTechMap(std::string maptext, TechMap& map)
{
    map.clear();
    std::stringstream ss(maptext);
    std::string line;
    while (std::getline(ss, line, '\n')) {
        map.resize(map.size()+1);
        auto& lineref = map.back();
        std::string expr;
        std::stringstream ss1(line);
        while (std::getline(ss1, expr, ';')) {
            lineref.resize(lineref.size()+1);
            auto& exprref = lineref.back();
            std::string equal;
            std::stringstream ss2(expr);
            while (std::getline(ss2, equal, '=')) {
                exprref.resize(exprref.size()+1);
                auto& equalref = exprref.back();
                std::string token;
                std::stringstream ss3(equal);
                while (std::getline(ss3, token, ':')) {
                    equalref.resize(equalref.size()+1);
                    auto& tokenref = equalref.back();
                    std::string part;
                    std::stringstream ss4(token);
                    while (std::getline(ss4, part, ',')) {
                        tokenref.emplace_back(part);
//                        std::print("\nemplacing {} {} {} {} {}", line, expr, equal, token, part);
                    }
                }
            }
        }
    }
}

// Describe nominal jump offsets and wire aliases for the device spec.
// Used by the load_cb_spec and load_local_cb_spec commands.
const char* technology::a7CBTechMapText()
{
    // Direction rules can end with a anchor lane and its implicit row shift.
    return "BEG=SRC;END=DST;_S0=_SA;_S3=_SD;_N3=_ND;_S1_=_SD_;_N1_=_ND_;BOUNCE=JOINTA;ALT=JOINTB\n"
           "WL=6:1,1,1,1:3,1;WR=6:1,1,1,1:0,-1;EL=2:1,1,1,1:3,1;ER=2:1,1,1,1:0,-1;"
           "NL=0:1,1,1,1;NR=0:1,1,1,1;SL=4:1,1,1,1;SR=4:1,1,1,1;"
           "W=6:1,2,4,6,7;E=2:1,2,4,6,7;NW=7:1,1,1,4;NE=1:1,1,1,4;"
           "N=0:1,2,2,6;SW=5:1,2,1,4;SE=3:1,2,1,4;S=4:1,2,2,6\n"
           "LOGIC_OUTS=0;IMUX=1;BYP=2;GFAN=2";
}

const char* technology::a7TilePortsTechMapText()
{
    return "39WE,17AI,16A,17A1,18A2,19A3,20A4,21A5,22A6,17AMUX,1AQ,31AX,"
           "80B,81B1,82B2,83B3,84B4,85B5,86B6,81BMUX,65BQ,95BX,"
           "144C,145C1,146C2,147C3,148C4,149C5,150C6,1CE,9CIN,0CLK,145CMUX,63COUT,129CQ,130CX,"
           "212D,213D1,214D2,215D3,216D4,217D5,218D6,213DMUX,197DQ,198DX,199SR,"
           "240I,241O,242T";
}

const char* technology::a7SitePinTechMapText()
{
    return "MUXF7.S[0]=AX;MUXF7.S[2]=CX;MUXF8.S=BX";
}

const char* a7RouteEndpointAliasText()
{
    return "LIOB33.I[0]=LIOI3:IOI_LOGIC_OUTS18_1;"
           "LIOB33.I[1]=LIOI3:IOI_LOGIC_OUTS18_0;"
           "LIOB33_SING.I[0]=LIOI3_SING:IOI_LOGIC_OUTS18_0;"
           "RIOB33.I[0]=RIOI3:IOI_LOGIC_OUTS18_1;"
           "RIOB33.I[1]=RIOI3:IOI_LOGIC_OUTS18_0;"
           "RIOB33_SING.I[0]=RIOI3_SING:IOI_LOGIC_OUTS18_0;"
           "LIOB33.O[0]=LIOI3:IOI_OLOGIC1_D1;"
           "LIOB33.O[1]=LIOI3:IOI_OLOGIC0_D1;"
           "LIOB33_SING.O[0]=LIOI3_SING:IOI_OLOGIC0_D1;"
           "RIOB33.O[0]=RIOI3:IOI_OLOGIC1_D1;"
           "RIOB33.O[1]=RIOI3:IOI_OLOGIC0_D1;"
           "RIOB33_SING.O[0]=RIOI3_SING:IOI_OLOGIC0_D1";
}

std::string technology::mappedSitePinName(const std::string& cell_type, const std::string& port,
                                          int pos, const std::string& fallback)
{
    struct SitePinRule
    {
        std::string cell_type;
        std::string port;
        int bel = -1;
        std::string pin;
    };

    static std::vector<SitePinRule> rules;
    static bool inited = false;
    if (!inited) {
        std::stringstream ss(a7SitePinTechMapText());
        std::string expr;
        while (std::getline(ss, expr, ';')) {
            if (expr.empty()) {
                continue;
            }
            size_t equal = expr.find('=');
            size_t dot = expr.find('.');
            if (equal == std::string::npos || dot == std::string::npos || dot > equal) {
                continue;
            }

            SitePinRule rule;
            rule.cell_type = expr.substr(0, dot);
            std::string port_expr = expr.substr(dot + 1, equal - dot - 1);
            size_t bracket = port_expr.find('[');
            if (bracket != std::string::npos && port_expr.back() == ']') {
                rule.port = port_expr.substr(0, bracket);
                rule.bel = std::stoi(port_expr.substr(bracket + 1, port_expr.size() - bracket - 2));
            }
            else {
                rule.port = port_expr;
            }
            rule.pin = expr.substr(equal + 1);
            rules.push_back(std::move(rule));
        }
        inited = true;
    }

    int bel = pos >= 0 ? (pos % 128) / 4 : -1;
    for (const SitePinRule& rule : rules) {
        if (rule.cell_type != cell_type || rule.port != port) {
            continue;
        }
        if (rule.bel >= 0 && rule.bel != bel) {
            continue;
        }
        return rule.pin;
    }
    return fallback;
}

std::vector<std::pair<std::string, std::string>> technology::mappedRouteEndpointAliases(
    const std::string& tile_type, const std::string& pin, int site_pos, const std::string& wire)
{
    struct EndpointAliasRule
    {
        std::string tile_type;
        std::string pin;
        int site_pos = -1;
        std::string route_type;
        std::string route_wire;
    };

    static std::vector<EndpointAliasRule> rules;
    static bool inited = false;
    if (!inited) {
        std::stringstream ss(a7RouteEndpointAliasText());
        std::string expr;
        while (std::getline(ss, expr, ';')) {
            if (expr.empty()) {
                continue;
            }
            size_t equal = expr.find('=');
            size_t dot = expr.find('.');
            size_t colon = expr.find(':', equal == std::string::npos ? 0 : equal + 1);
            if (equal == std::string::npos || dot == std::string::npos || colon == std::string::npos || dot > equal) {
                continue;
            }

            EndpointAliasRule rule;
            rule.tile_type = expr.substr(0, dot);
            std::string pin_expr = expr.substr(dot + 1, equal - dot - 1);
            size_t bracket = pin_expr.find('[');
            if (bracket != std::string::npos && pin_expr.back() == ']') {
                rule.pin = pin_expr.substr(0, bracket);
                rule.site_pos = std::stoi(pin_expr.substr(bracket + 1, pin_expr.size() - bracket - 2));
            }
            else {
                rule.pin = pin_expr;
            }
            rule.route_type = expr.substr(equal + 1, colon - equal - 1);
            rule.route_wire = expr.substr(colon + 1);
            rules.push_back(std::move(rule));
        }
        inited = true;
    }

    std::vector<std::pair<std::string, std::string>> aliases;
    for (const EndpointAliasRule& rule : rules) {
        if (rule.tile_type != tile_type || rule.pin != pin) {
            continue;
        }
        if (rule.site_pos >= 0 && rule.site_pos != site_pos) {
            continue;
        }
        if (rule.route_wire == wire) {
            continue;
        }
        aliases.push_back({rule.route_type, rule.route_wire});
    }
    return aliases;
}
