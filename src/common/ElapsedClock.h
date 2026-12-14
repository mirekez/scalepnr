#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <sys/time.h>
#include <thread>
#include <utility>

#if defined(__x86_64__)
#include <cpuid.h>
#endif

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/resource.h>
#endif

namespace scalepnr
{

// Read wall time for timestamps and one-time counter calibration.
// Called by ElapsedClock initialization and the portable fallback.
inline std::int64_t wallTimeMicroseconds() noexcept
{
    timeval value{};
    gettimeofday(&value, nullptr);
    return std::int64_t{value.tv_sec} * 1'000'000 + value.tv_usec;
}

// Measure elapsed time with the invariant x86 timestamp counter when available.
// The portable fallback uses a nondecreasing wall-time reading per thread.
class ElapsedClock
{
public:
    using duration = std::chrono::nanoseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = std::chrono::time_point<ElapsedClock, duration>;
    static constexpr bool is_steady = false;

    static time_point now() noexcept
    {
        const auto &parameters = calibration();
#if defined(__x86_64__)
        if (parameters.nanoseconds_per_tick)
        {
            const auto ticks = readTicks();
            const auto elapsed = ticks >= parameters.tick_origin ? ticks - parameters.tick_origin : 0;
            const auto scaled = static_cast<__uint128_t>(elapsed) * parameters.nanoseconds_per_tick;
            return time_point{duration{1 + static_cast<rep>(scaled >> fractional_bits)}};
        }
#endif
        thread_local std::int64_t last = 0;
        last = std::max(last, wallTimeMicroseconds() - parameters.wall_origin);
        return time_point{duration{1} + std::chrono::microseconds(last)};
    }
    // Read elapsed nanoseconds in the common process time domain.
    // Called by routing deadlines, placement timers, diagnostics and regressions.

    static bool usesTimestampCounter() noexcept
    {
        return calibration().nanoseconds_per_tick != 0;
    }
    // Report which clock the process selected.
    // Called by timer diagnostics and the clock check.

private:
    static constexpr unsigned fractional_bits = 32;
    struct Calibration
    {
        std::uint64_t tick_origin = 0;
        std::uint64_t nanoseconds_per_tick = 0;
        std::int64_t wall_origin = 0;
    };

#if defined(__x86_64__)
    static std::uint64_t readTicks() noexcept
    {
        return __builtin_ia32_rdtsc();
    }
    // Read the x86 timestamp counter.
    // Called by now() and frequency calibration.

    static std::uint64_t ticksPerSecond() noexcept
    {
        unsigned a, b, c, d;
        if (!__get_cpuid(0x80000007, &a, &b, &c, &d) || !(d & (1u << 8)))
            return 0;
        if (__get_cpuid(0x15, &a, &b, &c, &d) && a && b && c)
            return std::uint64_t{c} * b / a;

        // Some virtual CPUs expose an invariant counter without a frequency.
        const auto sample = []
        {
            const auto before = readTicks();
            const auto wall = wallTimeMicroseconds();
            const auto after = readTicks();
            return std::pair{before + (after - before) / 2, wall};
        };
        std::array<std::uint64_t, 3> frequencies{};
        for (auto &frequency : frequencies)
        {
            const auto [start_tick, start_wall] = sample();
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            const auto [end_tick, end_wall] = sample();
            const auto elapsed = end_wall - start_wall;
            if (elapsed >= 10'000 && elapsed <= 1'000'000 && end_tick > start_tick)
                frequency = (end_tick - start_tick) * 1'000'000ull / elapsed;
        }
        std::ranges::sort(frequencies);
        return frequencies[1];
    }
    // Find the invariant counter frequency using CPUID or a one-time wall-time calibration.
    // Called during the first elapsed-clock read.
    // Three independent intervals let the median discard an isolated clock adjustment.
#endif

    static const Calibration &calibration() noexcept
    {
        static const Calibration parameters = []
        {
#if defined(__x86_64__)
            if (const auto frequency = ticksPerSecond())
            {
                const auto scale = ((1'000'000'000ull << fractional_bits) + frequency / 2) / frequency;
                return Calibration{readTicks(), scale, 0};
            }
#endif
            return Calibration{0, 0, wallTimeMicroseconds()};
        }();
        return parameters;
    }
    // Select and calibrate the clock once for the process.
    // Called by now() and usesTimestampCounter().
};

inline std::int64_t processCpuMicroseconds() noexcept
{
#ifdef _WIN32
    FILETIME created, exited, kernel, user;
    if (!GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user))
        return -1;
    const auto ticks = [](FILETIME time)
    {
        return (std::uint64_t{time.dwHighDateTime} << 32) | time.dwLowDateTime;
    };
    return static_cast<std::int64_t>((ticks(kernel) + ticks(user)) / 10);
#else
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0)
        return -1;
    return (std::int64_t{usage.ru_utime.tv_sec} + usage.ru_stime.tv_sec) * 1'000'000 +
           usage.ru_utime.tv_usec + usage.ru_stime.tv_usec;
#endif
}
// Read scheduled process CPU time for diagnostics and benchmark output.
// Called by route failure diagnostics and the Moving replay benchmarks.

} // namespace scalepnr
