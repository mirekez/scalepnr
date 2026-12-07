#pragma once

#include <cstdint>

#if defined(__linux__) || defined(__APPLE__)
#include <pthread.h>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace pnr
{

inline std::uintptr_t routeSearchStackFloor()
{
#if defined(__linux__)
    pthread_attr_t attributes;
    if (pthread_getattr_np(pthread_self(), &attributes) == 0)
    {
        void *base = nullptr;
        size_t size = 0;
        const int status = pthread_attr_getstack(&attributes, &base, &size);
        pthread_attr_destroy(&attributes);
        if (status == 0 && base && size != 0)
            return reinterpret_cast<std::uintptr_t>(base);
    }
#elif defined(__APPLE__)
    const auto top = reinterpret_cast<std::uintptr_t>(pthread_get_stackaddr_np(pthread_self()));
    return top - pthread_get_stacksize_np(pthread_self());
#elif defined(_WIN32)
    MEMORY_BASIC_INFORMATION region{};
    if (VirtualQuery(&region, &region, sizeof(region)) != 0)
        return reinterpret_cast<std::uintptr_t>(region.AllocationBase);
#endif
    return 0;
}
// Read the lower bound of the current thread's stack reservation.
// Called once per thread by routeSearchHasStackRoom().

inline bool routeSearchHasStackRoom()
{
    static thread_local const auto floor = routeSearchStackFloor();
    constexpr std::uintptr_t headroom = 64 * 1024;
    const char frame = 0;
    return !floor || reinterpret_cast<std::uintptr_t>(&frame) >= floor + headroom;
}
// Keep stack space for a search callback, its local masks and unwinding.
// Called by recursive transit, terminal, physical trace and preemption replacement searches.

} // namespace pnr
