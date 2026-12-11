#ifndef PS2X_PROFILE_H
#define PS2X_PROFILE_H

// PS2X_PROFILE=1 prints one line a second showing where the host CPU time goes
// per subsystem. Every number is a percentage of one core, so a subsystem that
// runs on several worker threads (the software GS rasterizer) can exceed 100%.
//
// Timers nest: a VU1 MSCAL executed from a VIF1 UNPACK is counted under VU1 and
// not again under the VIF1 scope that encloses it. Different threads accumulate
// independently, which is why GS draw is additive across the raster workers.
//
// The header is deliberately header-only and allocation-free so it can be
// included by the runtime, the kernel stubs, the VU and the GS without adding a
// translation unit, and so that leaving it compiled in costs a load per scope.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace ps2x::profile
{
    enum class Category : uint32_t
    {
        Ee = 0,
        Vu1,
        Vif,
        Gif,
        GsDraw,
        Present,
        Count,
    };

    inline const char *categoryName(Category category)
    {
        switch (category)
        {
        case Category::Ee: return "ee";
        case Category::Vu1: return "vu1";
        case Category::Vif: return "vif";
        case Category::Gif: return "gif";
        case Category::GsDraw: return "gsdraw";
        case Category::Present: return "present";
        default: return "?";
        }
    }

    inline bool envFlag(const char *name)
    {
        const char *setting = std::getenv(name);
        return setting != nullptr && setting[0] != '\0' && setting[0] != '0';
    }

    inline bool enabled()
    {
        static const bool value = envFlag("PS2X_PROFILE") || envFlag("PS2X_PROF_UI");
        return value;
    }

    // Latest one-second profile summary for the on-screen HUD (PS2X_PROF_UI).
    // Empty until the first reportIfDue window completes.
    inline const char *hudText()
    {
        static char text[384] = "";
        return text;
    }

    inline void setHudText(const char *line)
    {
        char *text = const_cast<char *>(hudText());
        std::snprintf(text, 384, "%s", line);
    }

    namespace detail
    {
        constexpr uint32_t kCategoryCount = static_cast<uint32_t>(Category::Count);

        struct Counters
        {
            std::atomic<uint64_t> timeNs[kCategoryCount]{};
            std::atomic<uint64_t> hostFrames{0};
        };

        inline Counters &counters()
        {
            static Counters instance;
            return instance;
        }

        struct Frame
        {
            std::chrono::steady_clock::time_point start;
            uint64_t childNs = 0u;
        };

        // One stack per thread. Timers only nest (a guest dispatch runs a stub
        // that runs the VU), so a fixed depth of 16 is plenty; deeper nesting is
        // treated as top-level rather than corrupting the accounting.
        inline thread_local std::array<Frame, 16> t_stack{};
        inline thread_local int t_depth = 0;
    } // namespace detail

    inline void add(Category category, uint64_t ns) noexcept
    {
        detail::counters().timeNs[static_cast<uint32_t>(category)].fetch_add(ns, std::memory_order_relaxed);
    }

    class Scope
    {
    public:
        explicit Scope(Category category) : m_category(category), m_enabled(enabled())
        {
            if (!m_enabled)
                return;
            if (detail::t_depth >= static_cast<int>(detail::t_stack.size()))
            {
                m_enabled = false;
                return;
            }
            detail::Frame &frame = detail::t_stack[static_cast<size_t>(detail::t_depth++)];
            frame.start = std::chrono::steady_clock::now();
            frame.childNs = 0u;
        }

        ~Scope()
        {
            if (!m_enabled)
                return;
            const auto end = std::chrono::steady_clock::now();
            detail::Frame frame = detail::t_stack[static_cast<size_t>(--detail::t_depth)];
            const uint64_t elapsed = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(end - frame.start).count());
            add(m_category, elapsed - std::min(elapsed, frame.childNs));
            if (detail::t_depth > 0)
                detail::t_stack[static_cast<size_t>(detail::t_depth - 1)].childNs += elapsed;
        }

        Scope(const Scope &) = delete;
        Scope &operator=(const Scope &) = delete;

    private:
        Category m_category;
        bool m_enabled;
    };

    // Called once per host frame. Prints at most once a second; guestTick is the
    // scheduler's vsync counter so the line also shows whether the guest or the
    // host is the slow side.
    inline void reportIfDue(uint64_t guestTick) noexcept
    {
        if (!enabled())
            return;
        detail::Counters &counters = detail::counters();
        counters.hostFrames.fetch_add(1u, std::memory_order_relaxed);
        static auto lastReport = std::chrono::steady_clock::now();
        static uint64_t lastTick = guestTick;
        const auto now = std::chrono::steady_clock::now();
        const double seconds = std::chrono::duration<double>(now - lastReport).count();
        if (seconds < 1.0)
            return;

        const uint64_t hostFrames = counters.hostFrames.exchange(0u, std::memory_order_relaxed);
        char line[512];
        int written = std::snprintf(line, sizeof(line), "[profile] %.2fs", seconds);
        for (uint32_t i = 0; i < detail::kCategoryCount && written > 0; ++i)
        {
            const uint64_t ns = counters.timeNs[i].exchange(0u, std::memory_order_relaxed);
            const double percent = static_cast<double>(ns) * 1e-9 / seconds * 100.0;
            written += std::snprintf(line + written, sizeof(line) - static_cast<size_t>(written), " %s=%.1f%%",
                                     categoryName(static_cast<Category>(i)), percent);
            if (written < 0 || static_cast<size_t>(written) >= sizeof(line))
                break;
        }
        if (written > 0 && static_cast<size_t>(written) < sizeof(line))
        {
            std::snprintf(line + written, sizeof(line) - static_cast<size_t>(written),
                          " | host_fps=%.1f guest_vps=%.1f\n",
                          static_cast<double>(hostFrames) / seconds,
                          static_cast<double>(guestTick - lastTick) / seconds);
        }
        setHudText(line);
        std::fprintf(stderr, "%s", line);
        std::fflush(stderr);

        lastReport = now;
        lastTick = guestTick;
    }
} // namespace ps2x::profile

#endif // PS2X_PROFILE_H
