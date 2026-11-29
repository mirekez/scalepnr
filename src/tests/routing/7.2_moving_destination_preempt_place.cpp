#include "Mesh.h"
#include "on_return.h"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <streambuf>
#include <thread>

namespace routing_engines
{
namespace
{

enum class Grounding
{
    free,
    released_joint,
    alternate_joint,
};

class CutRepairDelay : public std::streambuf
{
    std::streambuf *previous = std::cout.rdbuf(this);
    std::string line;

public:
    bool delayed = false;

    ~CutRepairDelay() override { std::cout.rdbuf(previous); }
    // Restore the original routing trace stream.
    // Called when checkTakeoffGrounding() ends.

private:
    int_type overflow(int_type value) override
    {
        if (traits_type::eq_int_type(value, traits_type::eof()))
            return traits_type::not_eof(value);
        const char character = traits_type::to_char_type(value);
        if (character == '\n')
        {
            if (!delayed && line.starts_with("TASK_TIME_BEGIN ") &&
                line.contains("phase=\"repairCutRoute\""))
            {
                delayed = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(1100));
            }
            line.clear();
        }
        else
            line += character;
        return previous->sputc(character);
    }
    // Exhaust the shared attempt once the cut binding starts its own Repair.
    // Called by std::cout while the victim's timing scope writes its start event.
};

void checkTakeoffGrounding(Grounding grounding, bool expire_cut_repair = false)
{
    using namespace fpga;
    Mesh m;
    const bool same_crossbar = grounding == Grounding::alternate_joint;
    const Coord source{3, 3}, selected = same_crossbar ? source : Coord{4, 3}, old{9, 3};
    const int driver_pos = same_crossbar ? 11 : 3;
    auto &driver = m.cell(source, "driver", {{"O", true}}, false, "LUT6", driver_pos);
    auto &source_tile = m.tile(source);
    source_tile.tile_type->pin_map.output_nodes[
        source_tile.getNodeNum("LUT6", "O", driver_pos)].setBit(output_local);
    auto &sink = m.cell(old, "sink", {{"I0", false}}, true);
    auto &net = m.net(driver, "O", sink, "I0", "moving_sink");
    auto task = m.task(net, driver, sink);
    m.packable(selected);
    constexpr int shared_joint = 50, alternate_joint = 51;
    Route proposed{m.pin(source, output_local, true),
                   m.jump(source, selected, output_local, landing_node, 0, true,
                          same_crossbar ? shared_joint : -1)};
    Transit owner = occupyJump(m, proposed[1]);
    if (grounding != Grounding::free)
    {
        Route alternate;
        m.ground(proposed, selected, landing_node, input_local,
                 same_crossbar ? alternate_joint : shared_joint);
        if (same_crossbar)
        {
            // The preferred Grounding JOINT is already needed by this Takeoff.
            m.ground(alternate, selected, landing_node, input_local, shared_joint);
        }
        else
        {
            // Packing has input capacity through another arrival that the
            // requesting connection cannot reach.
            constexpr int alternate_dst = 53;
            m.jump({3, 4}, selected, background_dst + 10, alternate_dst, 11);
            m.ground(alternate, selected, alternate_dst);
        }
        auto &contested = owner.original[same_crossbar ? 3 : 4];
        m.arc(selected, CB_NODE_DST, contested.local, CB_NODE_JOINT, shared_joint);
        m.arc(selected, CB_NODE_JOINT, shared_joint, CB_NODE_SRC, contested.jump);
        contested.joint = shared_joint;
    }
    else
        m.ground(proposed, selected, landing_node);
    m.finalize();
    if (grounding != Grounding::free)
    {
        require(fpga::discardNetBranch(*owner.task.net, owner.binding),
                "could not install the victim's JOINT at the Takeoff landing");
        m.store(owner.task, owner.original);
    }
    m.router.moving_stage = true;
    m.router.route_preemption_enabled = true;
    std::string reason;
    std::optional<CutRepairDelay> delay;
    if (expire_cut_repair)
        delay.emplace();
    const bool completed = m.router.moveUnfinishedCell(task, nullptr, &task, &reason);
    if (delay)
    {
        require(delay->delayed && !completed, "cut Repair did not exhaust the enclosing attempt");
        require(m.router.routeTaskIsComplete(task), "cut Repair lost the triggering input");
        require(m.router.repair_restart_todo.size() == 1 &&
                    m.router.repair_restart_todo.front().net == owner.task.net,
                "expired cut Repair did not queue the affected physical net");
        require(reason.contains("one-second net routing attempt budget exhausted") &&
                    reason.contains("blocking Repair"),
                "a finished trigger lost the cut Repair timeout reason: " + reason);
        require(std::ranges::any_of(m.router.failure_decisions, [&](const auto &decision)
        {
            return decision.contains("NET_BUDGET_TASK") &&
                   decision.contains("Moving blocking Repair") && decision.contains(task.net_name);
        }), "the timeout lost the enclosing request during cut Repair");
        expectPath(m.route(task), proposed);
        m.audit();
        return;
    }
    require(completed, reason);
    require(sink.coord == selected && m.router.route_stats.preempt_success == 1,
            "occupied Takeoff did not lead to the proposed placement");
    expectPath(m.route(task), proposed);
    require(m.route(task).at(proposed.size() - 2).joint == proposed[proposed.size() - 2].joint,
            "the moved sink did not lease the expected Grounding JOINT");
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.pending_route_todo.empty(), "Destination Moving deferred a Takeoff victim");
    m.audit();
}
// Prove Grounding from the occupied Takeoff and keep the victim's Repair outcome visible.
// Called by case72() for each landing topology and the cut Repair timeout.

} // namespace

void case72()
{
    constexpr const char *profile = "SCALEPNR_PROFILE_TASK_NET";
    std::optional<std::string> previous;
    if (const char *value = std::getenv(profile))
        previous = value;
    setenv(profile, "transit", 1);
    on_return restore_profile([&]
    {
        if (previous)
            setenv(profile, previous->c_str(), 1);
        else
            unsetenv(profile);
    });
    checkTakeoffGrounding(Grounding::free);
    checkTakeoffGrounding(Grounding::released_joint);
    checkTakeoffGrounding(Grounding::alternate_joint);
    checkTakeoffGrounding(Grounding::free, true);
}
// Prove Grounding at a first physical landing before cutting its transit owner.
// Called by runRoutingEngineRegression() for 7.2_moving_destination_preempt_place.

} // namespace routing_engines
