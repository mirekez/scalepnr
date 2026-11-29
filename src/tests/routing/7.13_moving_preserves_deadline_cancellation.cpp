#include "Mesh.h"
#include "RouteTaskTiming.h"
#include "on_return.h"

#include <cstdlib>
#include <iostream>
#include <optional>
#include <streambuf>

namespace routing_engines
{
namespace
{

// Expire the routing stage when the published driver's input starts its live route probe.
// Called by checkDeadlineAfterPublishedMove() through the selected connection profile.
class ExpireOnInputTrace : public std::streambuf
{
    pnr::RouteDesign &router;
    std::streambuf *previous;

public:
    // Observe the existing profile stream while the regression runs.
    // Called by checkDeadlineAfterPublishedMove().
    explicit ExpireOnInputTrace(pnr::RouteDesign &route)
        : router(route), previous(std::cout.rdbuf(this)) {}

    // Leave the current output stream in place for the rest of the runner.
    // Called on scope exit in checkDeadlineAfterPublishedMove().
    ~ExpireOnInputTrace() override { std::cout.rdbuf(previous); }

private:
    // Trigger cancellation at the nested input's first forward attempt.
    // Called by std::cout when traceMovingConnection() writes its selected profile.
    std::streamsize xsputn(const char *data, std::streamsize size) override
    {
        const std::string_view line(data, static_cast<size_t>(size));
        if (line.starts_with("CONNECTION_BEGIN ") && line.contains("deadline_input"))
        {
            router.route_stage_deadline_enabled = true;
            router.route_stage_deadline = std::chrono::steady_clock::now() - std::chrono::seconds(1);
        }
        return previous->sputn(data, size);
    }

    // Forward a single profile character to the original output buffer.
    // Called by std::cout when it terminates the profile line.
    int_type overflow(int_type value) override
    {
        return traits_type::eq_int_type(value, traits_type::eof())
            ? traits_type::not_eof(value) : previous->sputc(traits_type::to_char_type(value));
    }
};

// Expire Moving destinations after the sink and one of its drivers publish new placements.
// Called by case713() to check cancellation inside recursive Moving Trunks.
void checkDeadlineAfterPublishedMove()
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3};
    const Coord upstream{0, 7}, driver_old{1, 6}, driver_new{4, 4};
    auto &stationary = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    auto &driver = mesh.cell(driver_old, "moving_input", {{"I0", false}, {"O", true}}, true);
    auto &control = mesh.cell(upstream, "upstream_driver", {{"O", true}});
    stationary.outline.fixed = control.outline.fixed = true;
    mesh.packable(selected);
    mesh.packable(driver_new);

    auto &trigger = mesh.net(stationary, "O", sink, "I0", "trigger");
    auto &input = mesh.net(driver, "O", sink, "I1", "other_input");
    auto &deadline = mesh.net(control, "O", driver, "I0", "deadline_input");
    const auto trigger_task = mesh.task(trigger, stationary, sink);
    const auto driver_task = mesh.task(input, driver, sink, "I1");
    const auto nested_task = mesh.task(deadline, control, driver);

    const auto grounded = mesh.line({source, {2, 3}, selected});
    mesh.jump(driver_old, {2, 6}, output_local, 40, 1, true);
    Route other{mesh.pin(driver_new, output_local, true),
                mesh.jump(driver_new, selected, output_local, 45, 1, true)};
    mesh.ground(other, selected, 45, secondary_local);
    mesh.line({{2, 7}, driver_new});
    mesh.finalize();

    constexpr const char *profile = "SCALEPNR_PROFILE_TASK_NET";
    std::optional<std::string> previous;
    if (const char *setting = std::getenv(profile))
        previous = setting;
    on_return restore_profile([&]
    {
        if (previous)
            setenv(profile, previous->c_str(), 1);
        else
            unsetenv(profile);
    });
    setenv(profile, "deadline_input", 1);

    auto &router = mesh.router;
    router.moving_stage = true;
    ExpireOnInputTrace expire(router);
    std::string reason;
    const bool complete = router.moveUnfinishedCell(trigger_task, nullptr, &trigger_task, &reason);
    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed,
            "a nested input reported a hard failure instead of returning the expired stage: " + reason);
    require(sink.coord == selected && driver.coord == driver_new,
            "deadline cancellation discarded a published endpoint placement");
    expectPath(mesh.route(trigger_task), grounded);
    expectPath(mesh.route(driver_task), other);
    require(!router.routeTaskIsComplete(nested_task), "the expired input was marked complete");
    mesh.audit();
}

// Return an expired Moving destination attempt to the stage scheduler for its timeout report.
// Called by case713() to check cancellation before publishing a placement.
void checkDeadlineBeforePlacement()
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "data");
    const auto task = mesh.task(net, driver, sink);
    mesh.line({source, {2, 3}, selected});
    mesh.finalize();

    auto &router = mesh.router;
    router.preserve_routes = router.moving_stage = true;
    router.moving_focus_inst = &sink;
    router.route_todo.push_back(task);
    router.route_stage_deadline_enabled = true;
    router.route_stage_deadline = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    bool ordinary_failure_reported = false;
    const bool complete = router.performMovingRelocation(moving, low_progress, reports,
        [&](const char *) { ordinary_failure_reported = true; });

    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed &&
                !ordinary_failure_reported,
            "Moving did not hand its expired search back for the stage timeout report");
    require(sink.coord == old && !router.routeTaskIsComplete(task),
            "deadline cancellation moved the sink or completed the outstanding task");
    mesh.audit();
}

} // namespace

// Keep Moving stage cancellation with the scheduler both before and after publishing placements.
// Called by runRoutingEngineRegression() for 7.13_moving_preserves_deadline_cancellation.
void case713()
{
    checkDeadlineBeforePlacement();
    checkDeadlineAfterPublishedMove();
}

} // namespace routing_engines
