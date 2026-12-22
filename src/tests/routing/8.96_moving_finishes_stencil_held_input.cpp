#include "Mesh.h"
#include "MovingRollback.h"
#include "RouteMoving.h"
#include "RouteTaskTiming.h"
#include "on_return.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <format>
#include <iostream>
#include <optional>
#include <streambuf>
#include <thread>

namespace routing_engines
{
namespace
{

// Measure published driver relocations and run the outer deadline on a repeated Landing failure.
// Used by case896() while it calls the production Moving entry point.
class ObserveStencilMoving final : public std::streambuf
{
public:
    ObserveStencilMoving(const Mesh &mesh, const rtl::Inst &driver,
                         const Task &nested_trigger, const Task &held_input, bool reproduce_timeout)
        : router(mesh.router), driver(driver), original_site(driver.coord), previous_site(driver.coord),
          trigger_field(std::format("route=\"{}\"", nested_trigger.net_name)),
          net_field(std::format("net=\"{}\"", nested_trigger.net_name)),
          held_rejection(std::format("CONNECTION_REJECT reason=no_available_terminal net=\"{}\"", held_input.net_name)),
          reproduce_timeout(reproduce_timeout),
          output(std::cout.rdbuf(this))
    {
    }
    // Attach to the published Moving task timings.
    // Called by case896().

    ~ObserveStencilMoving() override
    {
        std::cout.rdbuf(output);
    }
    // Restore the runner's output stream.
    // Called on exit from case896().

    unsigned moves = 0;
    bool resumed_trace = true;

private:
    void observeCharacter(char character)
    {
        if (character != '\n')
        {
            line += character;
            return;
        }

        if (depth == 1 && line.starts_with("MOVING_TRUNK_TRACE ") && line.contains(net_field))
            ++backward_search;
        if (line.contains("phase=\"driverMoving\"") && line.contains(trigger_field))
        {
            if (line.starts_with("TASK_TIME_BEGIN ") && depth++ == 0)
                ++trace;
            if (line.starts_with("TASK_TIME_END "))
            {
                if (driver.coord == original_site)
                    previous_site = original_site;
                else if (driver.coord != previous_site)
                {
                    ++moves;
                    previous_site = driver.coord;
                    resumed_trace &= depth > 1 && (moves == 1 ||
                        (last_move_trace == trace && last_move_search == backward_search));
                    last_move_trace = trace;
                    last_move_search = backward_search;
                    const auto message = std::format("STENCIL_MOVING driver_site=({},{}) move={}\n",
                                                     driver.coord.x, driver.coord.y, moves);
                    output->sputn(message.data(), static_cast<std::streamsize>(message.size()));
                }
                --depth;
            }
            if (reproduce_timeout && line.starts_with("TASK_TIME_BEGIN ") && moves == 3 &&
                std::ranges::count_if(router.failure_decisions, [&](const std::string &decision)
                {
                    return decision.contains(held_rejection);
                }) == 3)
            {
                std::clog << "STENCIL_MOVING three driver sites hit the same held Landing; "
                             "waiting for the outer connection deadline\n";
                std::this_thread::sleep_for(std::chrono::seconds(pnr::RouteSearchBudget::Connection::timeoutSeconds()));
            }
        }
        line.clear();
    }
    // Count new driver sites, excluding a return to the original site during rollback.
    // Called by xsputn() and overflow() for each fragment of the Moving trace.

    std::streamsize xsputn(const char *data, std::streamsize size) override
    {
        const auto written = output->sputn(data, size);
        for (const char character : std::string_view(data, static_cast<size_t>(written)))
            observeCharacter(character);
        return written;
    }
    // Forward timing output and assemble its split lines.
    // Called by std::cout.
    // An insertion can start or end partway through a timing line, so process each written character in order.

    int_type overflow(int_type value) override
    {
        if (traits_type::eq_int_type(value, traits_type::eof()))
            return traits_type::not_eof(value);
        const char character = traits_type::to_char_type(value);
        const auto written = output->sputc(character);
        if (!traits_type::eq_int_type(written, traits_type::eof()))
            observeCharacter(character);
        return written;
    }
    // Observe separate characters such as the task timing line terminator.
    // Called by std::cout.

    const pnr::RouteDesign &router;
    const rtl::Inst &driver;
    const Coord original_site;
    Coord previous_site;
    const std::string trigger_field;
    const std::string net_field;
    const std::string held_rejection;
    const bool reproduce_timeout;
    unsigned depth = 0, trace = 0, last_move_trace = 0;
    unsigned backward_search = 0, last_move_search = 0;
    std::string line;
    std::streambuf *const output;
};

// Exercise a nested move with limited depth for retries at the last driver.
// Called by case896() for the accepted, retried and depth-limited cases.
void routeStencilHeldInput(bool reject_first_position, int depth_limit)
{
    Mesh mesh;
    constexpr Coord source_site{0, 3}, old_held_site{9, 3}, new_held_site{5, 3};
    constexpr Coord old_first_site{1, 6}, new_first_site{4, 6}, old_input_relay{4, 4};
    constexpr Coord old_fanout_site{7, 7}, new_fanout_site{7, 5};
    constexpr Coord old_nested_site{8, 8};
    constexpr Coord guard_site{9, 6}, relay{7, 4};
    constexpr std::array nested_sites{Coord{6, 6}, Coord{6, 5}, Coord{8, 5}, Coord{8, 4}};
    constexpr int held_input_local = 22, first_input_dst = 45, held_input_dst = 46;
    constexpr int nested_input_dst = 47;

    auto &source = mesh.cell(source_site, "trigger_driver", {{"O", true}});
    auto &held = mesh.cell(old_held_site, "held_sink",
                           {{"I0", false}, {"I1", false}, {"I2", false}}, true);
    auto &first = mesh.cell(old_first_site, "first_input_driver", {{"O", true}}, true);
    auto &fanout = mesh.cell(old_fanout_site, "moved_fanout",
                             {{"I0", false}, {"I1", false}}, true);
    auto &nested = mesh.cell(old_nested_site, "nested_driver", {{"O", true}}, true);
    source.outline.fixed = true;
    for (const auto site : {new_held_site, new_first_site, new_fanout_site})
        mesh.packable(site);
    for (const auto site : nested_sites)
        mesh.packable(site);
    for (const auto site : {old_held_site, new_held_site})
        mesh.tile(site).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(held_input_local);

    auto trigger = mesh.task(mesh.net(source, "O", held, "I0", "trigger"), source, held);
    auto &first_net = mesh.net(first, "O", held, "I1", "first_input");
    mesh.net(first, "O", fanout, "I0", "first_input");
    const auto first_input = mesh.task(first_net, first, held, "I1");
    const auto first_fanout = mesh.task(first_net, first, fanout);
    auto &nested_net = mesh.net(nested, "O", held, "I2", "nested_output");
    mesh.net(nested, "O", fanout, "I1", "nested_output");
    const auto held_input = mesh.task(nested_net, nested, held, "I2");
    const auto nested_trigger = mesh.task(nested_net, nested, fanout, "I1");

    const auto direct = [&](Coord from, Coord to, int dst, int local, int lane)
    {
        Route route{mesh.pin(from, output_local, true),
                    mesh.jump(from, to, output_local, dst, lane, true)};
        mesh.ground(route, to, dst, local);
        return route;
    };
    // Wire a direct connection into a chosen Landing terminal.
    // Called by case896() to build the original and replacement paths.

    const auto trigger_route = mesh.line({source_site, {2, 3}, new_held_site});
    Route old_first{mesh.pin(old_first_site, output_local, true),
                    mesh.jump(old_first_site, old_input_relay, output_local, anchor_node, 1, true),
                    mesh.jump(old_input_relay, old_held_site, anchor_node, first_input_dst, 1)};
    mesh.ground(old_first, old_held_site, first_input_dst, secondary_local);
    const auto new_first = direct(new_first_site, new_held_site, first_input_dst, secondary_local, 1);
    const auto old_fanout = mesh.line({old_first_site, {4, 7}, old_fanout_site});
    const auto new_fanout = mesh.line({new_first_site, new_fanout_site}, output_local, input_local, 2);
    const auto old_held_input = direct(old_nested_site, old_held_site, held_input_dst, held_input_local, 3);
    const auto old_nested_trigger = direct(old_nested_site, old_fanout_site, nested_input_dst, secondary_local, 4);
    std::array<Route, nested_sites.size()> held_paths, trigger_paths;
    for (size_t i = 0; i < nested_sites.size(); ++i)
    {
        held_paths[i] = direct(nested_sites[i], new_held_site, held_input_dst, held_input_local, 3);
        if (reject_first_position)
        {
            trigger_paths[i] = {mesh.pin(nested_sites[i], output_local, true),
                                mesh.jump(nested_sites[i], relay, output_local, nested_input_dst, 4, true),
                                mesh.jump(relay, new_fanout_site, nested_input_dst, nested_input_dst, 4)};
            mesh.ground(trigger_paths[i], new_fanout_site, nested_input_dst, secondary_local);
        }
        else
            trigger_paths[i] = direct(nested_sites[i], new_fanout_site, nested_input_dst, secondary_local, 4);
    }
    std::optional<Task> guard_input;
    Route old_guard;
    std::array<Route, nested_sites.size()> guard_paths;
    if (reject_first_position)
    {
        auto &guard = mesh.cell(guard_site, "fixed_fanout", {{"I0", false}});
        guard.outline.fixed = true;
        mesh.net(nested, "O", guard, "I0", "nested_output");
        guard_input = mesh.task(nested_net, nested, guard);
        old_guard = direct(old_nested_site, guard_site, anchor_node, input_local, 5);
        for (size_t i = 0; i < nested_sites.size(); ++i)
            if (nested_sites[i] != Coord{8, 5})
                guard_paths[i] = direct(nested_sites[i], guard_site, anchor_node, input_local, 5);
    }
    mesh.finalize();
    mesh.store(first_input, old_first);
    mesh.store(first_fanout, old_fanout);
    mesh.store(held_input, old_held_input);
    mesh.store(nested_trigger, old_nested_trigger);
    if (guard_input)
        mesh.store(*guard_input, old_guard);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    constexpr const char *profile = "SCALEPNR_PROFILE_TASK_NET";
    const char *setting = std::getenv(profile);
    const std::optional<std::string> previous = setting ? std::optional<std::string>{setting} : std::nullopt;
    const on_return restore_profile([&]
    {
        if (previous)
            setenv(profile, previous->c_str(), 1);
        else
            unsetenv(profile);
    });
    require(setenv(profile, nested_trigger.net_name.c_str(), 1) == 0, "failed to set the task timing filter");
    const size_t saved_limit = pnr::route_detail::moving_depth_limit;
    const on_return restore_limit([&] { pnr::route_detail::moving_depth_limit = saved_limit; });
    pnr::route_detail::moving_depth_limit = depth_limit;
    ObserveStencilMoving observe(mesh, nested, nested_trigger, held_input, !reject_first_position);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool complete = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason,
                                                      false, nullptr, &failure);
    if (reject_first_position && depth_limit == 1)
    {
        require(!complete && observe.moves == 1, "the nested driver must get exactly one placement");
        require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
        {
            return decision.contains("MOVING_TRUNK_REJECT net=\"" + nested_trigger.net_name + "\"") &&
                   decision.contains(guard_input->net_name) &&
                   decision.contains("search_stop=\"driver move reached the placement depth limit\"");
        }), "the nested rejection must identify both the failed Fanout and the placement limit");
        require(held.coord == old_held_site && first.coord == old_first_site &&
                fanout.coord == old_fanout_site && nested.coord == old_nested_site,
                "a rejected recursive placement left a cell at a trial site");
        expectPath(mesh.route(first_input), old_first);
        expectPath(mesh.route(first_fanout), old_fanout);
        expectPath(mesh.route(held_input), old_held_input);
        expectPath(mesh.route(nested_trigger), old_nested_trigger);
        if (guard_input)
            expectPath(mesh.route(*guard_input), old_guard);
        require(!router.routeTaskIsComplete(trigger), "a rejected placement retained the trigger");
        mesh.audit();
        return;
    }
    require(complete, reason);
    require(observe.moves == (reject_first_position ? 2u : 1u),
            "the nested driver tried an unexpected number of sites");
    require(observe.resumed_trace, "the driver attempts did not share the active backward trace");
    require(held.coord == new_held_site && first.coord == new_first_site &&
            fanout.coord == new_fanout_site, "the outer Moving chain did not reach the required sites");
    const auto selected = std::ranges::find(nested_sites, nested.coord);
    require(selected != nested_sites.end(), "the nested driver did not relocate");
    const auto index = static_cast<size_t>(selected - nested_sites.begin());
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("MOVING_HELD_INPUT_HANDOFF") &&
               decision.contains(held_input.net_name);
    }), "the nested output did not use the still-held input reservation");
    for (const Task *connection : std::initializer_list<const Task *>{
             &trigger, &first_input, &first_fanout, &nested_trigger, &held_input})
        require(router.routeTaskIsComplete(*connection), connection->net_name);
    expectPath(mesh.route(trigger), trigger_route);
    expectPath(mesh.route(first_input), new_first);
    expectPath(mesh.route(first_fanout), new_fanout);
    expectPath(mesh.route(nested_trigger), trigger_paths[index]);
    expectPath(mesh.route(held_input), held_paths[index]);
    if (guard_input)
    {
        require(router.routeTaskIsComplete(*guard_input), guard_input->net_name);
        expectPath(mesh.route(*guard_input), guard_paths[index]);
    }
    mesh.audit();
}
// Reconnect a held input and optionally reject the first reached site's additional fixed Fanout.
// Called by case896().
// Each candidate has its own pair of physical paths, even though both Landing terminals are shared.

} // namespace

void case896()
{
    // Exercise the production count as well as the small limits used in the Mesh.
    const auto consume_search = []
    {
        const auto limit = pnr::route_detail::moving_depth_limit;
        require(limit == 15, "unexpected default placement limit");
        for (size_t trial = 0; trial < limit; ++trial)
            require(pnr::MovingRollback::beginPlacement(limit), "a search inherited spent trials");
        require(!pnr::MovingRollback::beginPlacement(limit), "a search accepted a sixteenth placement");
    };
    // Use every placement trial in the active search and check its boundary.
    // Called by case896() for the parent, nested search and restart.
    // Each call advances the counter and must independently report whether the trial is allowed.
    {
        pnr::MovingRollback parent;
        consume_search();
        {
            pnr::MovingRollback child;
            consume_search();
            child.restartWithChildMoves();
            consume_search();
        }
        require(!pnr::MovingRollback::canMove(pnr::route_detail::moving_depth_limit),
                "returning from a child reset the parent search");
    }

    routeStencilHeldInput(false, 1);
    routeStencilHeldInput(true, 1);
    routeStencilHeldInput(true, 2);
}
// Each nested connection gets a fresh limit, and two placements on one trace still cost two.
// Called by runRoutingEngineRegression() for 8.96_moving_finishes_stencil_held_input.

} // namespace routing_engines
