#pragma once

#include "Tech.h"

#include <cstdint>
#include <ranges>
#include <utility>
#include <vector>

namespace pnr
{

inline void visitDesignImageInstances(technology::Tech& tech, rtl::Inst& root,
                                      RegBunch* root_bunch, uint64_t mark,
                                      const auto& draw_instance)
{
    if (root.mark == mark) return;
    std::vector<std::pair<rtl::Inst*, RegBunch*>> pending{{&root, root_bunch}};
    while (!pending.empty()) {
        const auto [inst, bunch] = pending.back();
        pending.pop_back();
        if (inst->mark == mark) continue;
        inst->mark = mark;
        draw_instance(*inst);

        // The last pushed input is painted first, before child bunches.
        if (bunch) {
            for (auto& child : std::views::reverse(bunch->sub_bunches)) {
                pending.emplace_back(child.reg, &child);
            }
        }
        for (auto& input : inst->conns) {
            if (input.port_ref->type != rtl::Port::PORT_IN ||
                tech.check_clocked(inst->cell_ref->type, input.port_ref->name)) continue;
            const auto* driver = input.follow();
            if (!driver || driver->port_ref.peer->is_global) continue;
            auto* driver_instance = driver->inst_ref.peer;
            if (driver_instance->cell_ref->module_ref->is_blackbox && driver_instance->mark != mark) {
                pending.emplace_back(driver_instance, nullptr);
            }
        }
    }
}
// Visit the input cone and child bunches in their image drawing order.
// Called by PlaceDesign::drawConnectedPlacement() and RouteDesign::drawConnectedRouting().
// Each input connection and child bunch leads to a separate instance that a mask cannot enumerate.

inline void drawDesignImageCell(png_draw& image, const rtl::Inst& inst,
                                float aspect_x, float aspect_y, float zoom)
{
    const auto& type = inst.cell_ref.peer->type;
    const int x = inst.outline.x*aspect_x*zoom;
    const int y = inst.outline.y*aspect_y*zoom;
    if (type.find("BUF") != std::string::npos) {
        image.set_pixel(x, y, 0, 255, 255, 255);
    }
    else if (type.find("LUT") != std::string::npos) {
        image.set_pixel(x, y, 0, 255, 0, 255);
    }
    else {
        image.set_pixel(x, y, 0, 0, 255, 255);
    }
}
// Paint the primitive at its outline coordinates using its instance type.
// Called by PlaceDesign::drawConnectedPlacement() and RouteDesign::drawConnectedRouting().

} // namespace pnr
