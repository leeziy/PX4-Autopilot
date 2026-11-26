#pragma once

#if defined(__PX4_LINUX)
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace px4
{
class TraceMarkerScope
{
public:
    explicit TraceMarkerScope(int start) : _start(start) { emit(_start); }
    ~TraceMarkerScope() { emit(_start + 1); }

    TraceMarkerScope(const TraceMarkerScope &) = delete;
    TraceMarkerScope &operator=(const TraceMarkerScope &) = delete;

private:
    static void emit(int marker)
    {
#if defined(__PX4_LINUX)
        syscall(SYS_kill, marker, 0);
#else
        (void) marker;
#endif
    }

    const int _start;
};
} // namespace px4
